#include <XiaomiLidar_cpp/motor_controller.h>

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace XiaomiLidar_cpp {

MotorController::MotorController(std::unique_ptr<PwmOutput> pwm, const MotorConfig& config)
    : pwm_(std::move(pwm)), config_(config), pid_(config.gains, config.min_duty, config.max_duty) {
    if (!pwm_) {
        throw std::invalid_argument("MotorController needs a PwmOutput");
    }
    if (config_.min_duty > config_.initial_duty || config_.initial_duty > config_.max_duty) {
        throw std::invalid_argument("duty limits must satisfy min <= initial <= max");
    }
    pwm_->start(config_.pwm_frequency_hz);
    apply(config_.initial_duty);
}

MotorController::~MotorController() { pwm_->stop(); }

void MotorController::update(std::optional<double> rpm, double dt) {
    if (dt <= 0.0) {
        return;
    }
    time_in_state_ += dt;

    switch (state_) {
        case State::SpinUp:
            if (rpm) {
                pid_.reset(duty_, config_.target_rpm, *rpm);
                enter(State::Running);
            } else if (time_in_state_ > config_.spinup_timeout_s) {
                enter(State::Stalled);
                apply(0.0);
            } else {
                const double ramp_time = std::max(0.0, time_in_state_ - config_.spinup_hold_s);
                apply(std::min(config_.initial_duty + ramp_time * config_.spinup_ramp_per_s,
                               config_.max_duty));
            }
            break;

        case State::Running:
            if (rpm) {
                time_without_feedback_ = 0.0;
                apply(pid_.update(config_.target_rpm, *rpm, dt));
            } else if ((time_without_feedback_ += dt) > config_.feedback_timeout_s) {
                enter(State::SpinUp);
                apply(config_.initial_duty);
            }
            break;

        case State::Stalled:
            if (time_in_state_ > config_.retry_delay_s) {
                enter(State::SpinUp);
                apply(config_.initial_duty);
            }
            break;
    }
}

void MotorController::enter(State state) {
    state_ = state;
    time_in_state_ = 0.0;
    time_without_feedback_ = 0.0;
}

void MotorController::apply(double duty) {
    pwm_->set_duty(duty);
    duty_ = duty;
}

}  // namespace XiaomiLidar_cpp
