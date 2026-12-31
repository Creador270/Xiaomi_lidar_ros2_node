#pragma once

#include <XiaomiLidar_cpp/Slidar.h>
#include <XiaomiLidar_cpp/motor_controller.h>

#include <functional>
#include <memory>
#include <mutex>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/float32.hpp"

/// Publishes /scan and keeps the lidar spinning at a constant speed.
class LidarNode : public rclcpp::Node {
public:
    /// Creates the PWM output. It receives the node so that each implementation
    /// can declare its own parameters (chip, pin, ...).
    using PwmFactory =
        std::function<std::unique_ptr<XiaomiLidar_cpp::PwmOutput>(rclcpp::Node&)>;

    explicit LidarNode(const PwmFactory& make_pwm);

private:
    // Reader thread
    void on_packet(const XiaomiLidar_cpp::Packet& packet, XiaomiLidar_cpp::SteadyTime sent);
    void publish_scan(const XiaomiLidar_cpp::Revolution& revolution);

    // Executor thread
    void control_motor();
    rcl_interfaces::msg::SetParametersResult on_parameters(
        const std::vector<rclcpp::Parameter>& parameters);

    std::string frame_id_;
    bool clockwise_;
    float range_min_;
    float range_max_;
    size_t min_packets_;

    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_publisher_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr rpm_publisher_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr duty_publisher_;

    // Speed samples handed from the reader thread to control_motor().
    std::mutex rpm_mutex_;
    double rpm_sum_ = 0.0;
    int rpm_count_ = 0;

    XiaomiLidar_cpp::PidGains gains_;
    std::unique_ptr<XiaomiLidar_cpp::MotorController> motor_;
    std::chrono::steady_clock::time_point last_control_;
    rclcpp::TimerBase::SharedPtr control_timer_;
    OnSetParametersCallbackHandle::SharedPtr parameter_callback_;

    std::unique_ptr<XiaomiLidar_cpp::ScanAssembler> assembler_;
    // Last, so its thread is stopped before anything it uses is destroyed.
    std::unique_ptr<XiaomiLidar_cpp::Slidar> lidar_;
};
