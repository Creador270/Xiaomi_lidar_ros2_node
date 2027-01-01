#include <XiaomiLidar_cpp/lidar_node.h>
#include <XiaomiLidar_cpp/sysfs_pwm.h>

#include <memory>
#include <stdexcept>
#include <string>

using namespace XiaomiLidar_cpp;

/// The only place that knows which PWM library is in use.
/// To switch, implement PwmOutput and add a branch here.
std::unique_ptr<PwmOutput> make_pwm(rclcpp::Node& node) {
    const auto backend = node.declare_parameter<std::string>("pwm.backend", "lgpio");
    if (backend == "lgpio") {
      const auto chip = node.declare_parameter<int>("pwm.chip", 0);
      const auto get_pin = node.declare_parameter<int>("pwm.pin", 18);
      return std::make_unique<PWMgpio>(static_cast<int>(chip), static_cast<int>(get_pin));
    }
    if (backend == "sysfs") {
        const auto chip =
            node.declare_parameter<std::string>("pwm.chip", "/sys/class/pwm/pwmchip0");
        const auto channel = node.declare_parameter<int>("pwm.channel", 0);
        return std::make_unique<SysfsPwm>(chip, static_cast<int>(channel));
    }
    if (backend == "none") {
        return std::make_unique<NullPwm>();
    }
    throw std::invalid_argument("unknown pwm.backend: " + backend);
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    int result = 0;
    try {
        rclcpp::spin(std::make_shared<LidarNode>(make_pwm));
    } catch (const std::exception& error) {
        RCLCPP_FATAL(rclcpp::get_logger("lidar_node"), "%s", error.what());
        result = 1;
    }
    rclcpp::shutdown();
    return result;
}
