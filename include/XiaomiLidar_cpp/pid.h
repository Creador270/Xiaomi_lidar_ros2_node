#pragma once

#include <algorithm>

namespace XiaomiLidar_cpp {

struct PidGains {
    double kp = 0.0015; // duty per rpm
    double ki = 0.003;  // duty per rpm per second
    double kd = 0.0;    // duty per rpm/s
};

/// PID with a limited output, anti-windup, and the derivative taken on the
/// measurement so that changing the setpoint does not kick the motor.
class Pid {
public:
    Pid(const PidGains& gains, double out_min, double out_max)
        : gains_(gains), out_min_(out_min), out_max_(out_max) {}

    /// Restart so that the output continues from `output` with no jump.
    void reset(double output, double setpoint, double measurement) {
        integral_ = std::clamp(output - gains_.kp * (setpoint - measurement), out_min_, out_max_);
        last_measurement_ = measurement;
    }

    double update(double setpoint, double measurement, double dt) {
        const double error = setpoint - measurement;
        const double pd =
            gains_.kp * error - gains_.kd * (measurement - last_measurement_) / dt;
        last_measurement_ = measurement;

        // Only integrate when that does not push further into a limit.
        const double step = gains_.ki * error * dt;
        const double unlimited = pd + integral_ + step;
        if ((unlimited <= out_max_ || step < 0.0) && (unlimited >= out_min_ || step > 0.0)) {
            integral_ = std::clamp(integral_ + step, out_min_, out_max_);
        }
        return std::clamp(pd + integral_, out_min_, out_max_);
    }

    void set_gains(const PidGains& gains) { gains_ = gains; }

private:
    PidGains gains_;
    double out_min_;
    double out_max_;
    double integral_ = 0.0;
    double last_measurement_ = 0.0;
};

}  // namespace XiaomiLidar_cpp
