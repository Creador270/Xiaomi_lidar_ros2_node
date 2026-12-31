#pragma once

#include <XiaomiLidar_cpp/pwm_output.h>

#include <cstdint>
#include <filesystem>

namespace XiaomiLidar_cpp {

/// Hardware PWM through the Linux kernel (/sys/class/pwm). Needs no extra library.
class SysfsPwm : public PwmOutput {
public:
    /// @param chip_path e.g. /sys/class/pwm/pwmchip0
    SysfsPwm(std::filesystem::path chip_path, int channel);
    ~SysfsPwm() override;

    SysfsPwm(const SysfsPwm&) = delete;
    SysfsPwm& operator=(const SysfsPwm&) = delete;

    void start(double frequency_hz) override;
    void set_duty(double duty) override;
    void stop() noexcept override;

private:
    std::filesystem::path chip_path_;
    std::filesystem::path channel_path_;
    int channel_;
    int64_t period_ns_ = 0;
    int64_t duty_ns_ = 0;
    bool running_ = false;
};

}  // namespace XiaomiLidar_cpp
