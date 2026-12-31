#pragma once

#include <XiaomiLidar_cpp/pid.h>
#include <XiaomiLidar_cpp/pwm_output.h>

#include <memory>
#include <optional>

namespace XiaomiLidar_cpp {

struct MotorConfig {
    double target_rpm = 300.0;
    double pwm_frequency_hz = 10000.0;
    double initial_duty = 0.5;      // applied until the lidar starts talking
    double min_duty = 0.0;
    double max_duty = 0.8;          // protects the ~3 V motor
    PidGains gains;

    double spinup_hold_s = 2.0;     // time at initial_duty before ramping up
    double spinup_ramp_per_s = 0.1; // duty added per second after that
    double spinup_timeout_s = 8.0;  // no data by then: stop the motor
    double retry_delay_s = 5.0;     // rest before trying again
    double feedback_timeout_s = 0.5;
};

/// Holds the lidar at a constant speed.
///
/// The lidar only reports its rpm once it is already turning in its working
/// band, so there is no feedback to start with: spin up in open loop, then hand
/// over to the PID. If the data stops, never leave the PID running blind.
class MotorController {
public:
    enum class State { SpinUp, Running, Stalled };

    MotorController(std::unique_ptr<PwmOutput> pwm, const MotorConfig& config);
    ~MotorController();

    MotorController(const MotorController&) = delete;
    MotorController& operator=(const MotorController&) = delete;

    /// Call at a steady rate.
    /// @param rpm mean speed since the last call, or nullopt if no packet arrived
    /// @param dt  seconds since the last call
    void update(std::optional<double> rpm, double dt);

    void set_target_rpm(double rpm) { config_.target_rpm = rpm; }
    void set_gains(const PidGains& gains) { config_.gains = gains; pid_.set_gains(gains); }

    State state() const { return state_; }
    double duty() const { return duty_; }

private:
    void enter(State state);
    void apply(double duty);

    std::unique_ptr<PwmOutput> pwm_;
    MotorConfig config_;
    Pid pid_;
    State state_ = State::SpinUp;
    double time_in_state_ = 0.0;
    double time_without_feedback_ = 0.0;
    double duty_ = 0.0;
};

}  // namespace XiaomiLidar_cpp
