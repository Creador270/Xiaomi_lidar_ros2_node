#include <XiaomiLidar_cpp/sysfs_pwm.h>

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>

namespace XiaomiLidar_cpp {
namespace {

std::error_code try_write(const std::filesystem::path& file, int64_t value) noexcept {
    const int fd = ::open(file.c_str(), O_WRONLY | O_TRUNC | O_CLOEXEC);
    if (fd < 0) {
        return {errno, std::generic_category()};
    }
    char text[24];
    const int length = std::snprintf(text, sizeof(text), "%lld", static_cast<long long>(value));
    const bool ok = ::write(fd, text, static_cast<size_t>(length)) == length;
    const int error = ok ? 0 : errno;
    ::close(fd);
    return {error, std::generic_category()};
}

void write_or_throw(const std::filesystem::path& file, int64_t value) {
    if (const auto error = try_write(file, value)) {
        throw std::system_error(error, "PWM: cannot write " + std::to_string(value) +
                                           " to " + file.string());
    }
}

}  // namespace

SysfsPwm::SysfsPwm(std::filesystem::path chip_path, int channel)
    : chip_path_(std::move(chip_path)),
      channel_path_(chip_path_ / ("pwm" + std::to_string(channel))),
      channel_(channel) {}

SysfsPwm::~SysfsPwm() { stop(); }

void SysfsPwm::start(double frequency_hz) {
    if (!(frequency_hz > 0.0)) {
        throw std::invalid_argument("PWM: frequency must be positive");
    }
    if (!std::filesystem::exists(channel_path_)) {
        write_or_throw(chip_path_ / "export", channel_);
    }

    // After an export, udev may need a moment to grant this user write access.
    const auto period_file = channel_path_ / "period";
    for (int i = 0; i < 100 && ::access(period_file.c_str(), W_OK) != 0; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // Clear whatever a previous user left behind. The kernel rejects a period
    // shorter than the current duty, and may reject these two on a fresh channel.
    try_write(channel_path_ / "duty_cycle", 0);
    try_write(channel_path_ / "enable", 0);

    period_ns_ = std::llround(1e9 / frequency_hz);
    duty_ns_ = 0;
    write_or_throw(period_file, period_ns_);
    write_or_throw(channel_path_ / "duty_cycle", 0);
    write_or_throw(channel_path_ / "enable", 1);
    running_ = true;
}

void SysfsPwm::set_duty(double duty) {
    if (!running_) {
        throw std::logic_error("PWM: set_duty() called before start()");
    }
    const auto duty_ns =
        std::llround(std::clamp(duty, 0.0, 1.0) * static_cast<double>(period_ns_));
    if (duty_ns != duty_ns_) {
        write_or_throw(channel_path_ / "duty_cycle", duty_ns);
        duty_ns_ = duty_ns;
    }
}

void SysfsPwm::stop() noexcept {
    if (running_) {
        try_write(channel_path_ / "duty_cycle", 0);
        try_write(channel_path_ / "enable", 0);
        running_ = false;
    }
}

}  // namespace XiaomiLidar_cpp
