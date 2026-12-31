#include <XiaomiLidar_cpp/lidar_node.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

using namespace XiaomiLidar_cpp;
using State = MotorController::State;

namespace {

double declare_ranged(rclcpp::Node& node, const std::string& name, double value,
                      double from, double to) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.floating_point_range.resize(1);
    descriptor.floating_point_range[0].from_value = from;
    descriptor.floating_point_range[0].to_value = to;
    return node.declare_parameter(name, value, descriptor);
}

}  // namespace

LidarNode::LidarNode(const PwmFactory& make_pwm) : Node("lidar_node") {
    const auto port = declare_parameter<std::string>("serial_port", "/dev/ttyS0");
    const auto baud_rate = declare_parameter<int>("baud_rate", 115200);
    frame_id_ = declare_parameter<std::string>("frame_id", "Xiaomi_lidar");
    clockwise_ = declare_parameter<bool>("clockwise", false);
    range_min_ = static_cast<float>(declare_ranged(*this, "range_min", 0.15, 0.0, 16.0));
    range_max_ = static_cast<float>(declare_ranged(*this, "range_max", 6.0, 0.0, 16.0));
    min_packets_ = static_cast<size_t>(declare_ranged(*this, "min_scan_completeness", 0.7, 0.0, 1.0) *
                                       kPacketsPerRevolution);
    assembler_ = std::make_unique<ScanAssembler>(
        declare_parameter<bool>("keep_weak_readings", true));

    // Shallow, because an old scan is worthless. A reliable publisher also
    // matches best-effort subscribers.
    scan_publisher_ = create_publisher<sensor_msgs::msg::LaserScan>(
        "scan", rclcpp::SensorDataQoS().reliable());
    rpm_publisher_ = create_publisher<std_msgs::msg::Float32>("lidar/rpm", 10);
    duty_publisher_ = create_publisher<std_msgs::msg::Float32>("lidar/pwm_duty", 10);

    MotorConfig config;
    // Below 180 rpm the lidar sends nothing; above 320 it starts skipping readings.
    config.target_rpm = declare_ranged(*this, "motor.target_rpm", config.target_rpm, 180.0, 320.0);
    config.pwm_frequency_hz =
        declare_ranged(*this, "motor.pwm_frequency", config.pwm_frequency_hz, 1.0, 1e6);
    config.initial_duty = declare_ranged(*this, "motor.initial_duty", config.initial_duty, 0.0, 1.0);
    config.min_duty = declare_ranged(*this, "motor.min_duty", config.min_duty, 0.0, 1.0);
    config.max_duty = declare_ranged(*this, "motor.max_duty", config.max_duty, 0.0, 1.0);
    config.gains.kp = declare_ranged(*this, "motor.kp", config.gains.kp, 0.0, 1.0);
    config.gains.ki = declare_ranged(*this, "motor.ki", config.gains.ki, 0.0, 1.0);
    config.gains.kd = declare_ranged(*this, "motor.kd", config.gains.kd, 0.0, 1.0);
    const double control_rate = declare_ranged(*this, "motor.control_rate", 50.0, 5.0, 200.0);
    gains_ = config.gains;

    motor_ = std::make_unique<MotorController>(make_pwm(*this), config);
    last_control_ = std::chrono::steady_clock::now();
    control_timer_ = create_wall_timer(
        std::chrono::duration<double>(1.0 / control_rate), [this] { control_motor(); });
    parameter_callback_ = add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter>& parameters) {
            return on_parameters(parameters);
        });

    lidar_ = std::make_unique<Slidar>(
        port, static_cast<uint32_t>(baud_rate),
        [this](const Packet& packet, SteadyTime sent) { on_packet(packet, sent); },
        [this](const std::string& error) {
            RCLCPP_ERROR(get_logger(), "%s (retrying)", error.c_str());
        });
}

void LidarNode::on_packet(const Packet& packet, SteadyTime sent) {
    {
        const std::lock_guard<std::mutex> lock(rpm_mutex_);
        rpm_sum_ += static_cast<double>(packet.rpm);
        ++rpm_count_;
    }
    if (const auto revolution = assembler_->add(packet, sent)) {
        if (revolution->packets >= min_packets_ && revolution->duration_s > 0.0) {
            publish_scan(*revolution);
        } else {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                "Dropped an incomplete scan (%zu of %zu packets)",
                revolution->packets, kPacketsPerRevolution);
        }
    }
}

void LidarNode::publish_scan(const Revolution& revolution) {
    constexpr size_t n = kReadingsPerRevolution;
    constexpr double degree = M_PI / 180.0;

    // Move the start of the turn from the steady clock to ROS time.
    auto age = std::chrono::steady_clock::now() - revolution.start;

    auto scan = std::make_unique<sensor_msgs::msg::LaserScan>();
    scan->header.frame_id = frame_id_;
    scan->angle_min = 0.0F;
    scan->angle_max = static_cast<float>((n - 1) * degree);  // 359: the last ray, not 360
    scan->angle_increment = static_cast<float>(degree);
    scan->scan_time = static_cast<float>(revolution.duration_s);
    scan->time_increment = static_cast<float>(revolution.duration_s / n);
    scan->range_min = range_min_;
    scan->range_max = range_max_;

    if (!clockwise_) {
        scan->ranges.assign(revolution.ranges_m.begin(), revolution.ranges_m.end());
        scan->intensities.assign(revolution.intensities.begin(), revolution.intensities.end());
    } else {
        // ROS angles grow counterclockwise, so mirror. The rays are then no longer
        // in time order: give them all the time of the middle of the turn.
        scan->ranges.resize(n);
        scan->intensities.resize(n);
        for (size_t i = 0; i < n; ++i) {
            scan->ranges[(n - i) % n] = revolution.ranges_m[i];
            scan->intensities[(n - i) % n] = revolution.intensities[i];
        }
        scan->time_increment = 0.0F;
        age -= std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(revolution.duration_s / 2.0));
    }

    scan->header.stamp = now() - rclcpp::Duration(age);
    scan_publisher_->publish(std::move(scan));
}

void LidarNode::control_motor() {
    std::optional<double> rpm;
    {
        const std::lock_guard<std::mutex> lock(rpm_mutex_);
        if (rpm_count_ > 0) {
            rpm = rpm_sum_ / rpm_count_;
        }
        rpm_sum_ = 0.0;
        rpm_count_ = 0;
    }

    const auto time = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(time - last_control_).count();
    last_control_ = time;

    const State before = motor_->state();
    try {
        motor_->update(rpm, dt);
    } catch (const std::exception& error) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
    }

    if (motor_->state() != before) {
        switch (motor_->state()) {
            case State::Running:
                RCLCPP_INFO(get_logger(), "Lidar is sending data, speed control active");
                break;
            case State::SpinUp:
                RCLCPP_WARN(get_logger(), "No data from the lidar, spinning up the motor");
                break;
            case State::Stalled:
                RCLCPP_ERROR(get_logger(),
                    "No data after spin-up, motor stopped; will retry. Check wiring, "
                    "serial_port and motor.initial_duty");
                break;
        }
    }

    std_msgs::msg::Float32 message;
    if (rpm) {
        message.data = static_cast<float>(*rpm);
        rpm_publisher_->publish(message);
    }
    message.data = static_cast<float>(motor_->duty());
    duty_publisher_->publish(message);
}

rcl_interfaces::msg::SetParametersResult LidarNode::on_parameters(
    const std::vector<rclcpp::Parameter>& parameters) {
    // Limits were already checked against the ranges given at declaration.
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    PidGains gains = gains_;
    std::optional<double> target;
    for (const auto& parameter : parameters) {
        const auto& name = parameter.get_name();
        if (name == "motor.target_rpm") {
            target = parameter.as_double();
        } else if (name == "motor.kp") {
            gains.kp = parameter.as_double();
        } else if (name == "motor.ki") {
            gains.ki = parameter.as_double();
        } else if (name == "motor.kd") {
            gains.kd = parameter.as_double();
        } else if (has_parameter(name) && name != "use_sim_time") {
            result.successful = false;
            result.reason = name + " can only be set at startup";
            return result;
        }
    }
    gains_ = gains;
    motor_->set_gains(gains);
    if (target) {
        motor_->set_target_rpm(*target);
    }
    return result;
}
