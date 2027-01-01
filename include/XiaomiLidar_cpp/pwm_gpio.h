#pragma once

#include <XiaomiLidar_cpp/pwm_output.h>

#include <lgpio.h>
#include <iostream>

namespace XiaomiLidar_cpp {

class PWMgpio : public XiaomiLidar_cpp::PwmOutput {
  private:
    int h = -1;
    double frec_ = 0.0;
    bool running_ = false;

    //gpio chip
    int pin_;

  public:
    PWMgpio(int gpio_chip, int pin);
    //explicit PWMgpio(int pin);
    ~PWMgpio() override;

    PWMgpio(const PWMgpio&) = delete;
    PWMgpio& operator=(const PWMgpio&) = delete;
    
    void start(double frequency_hz) override;  // output on, 0 % duty
    void set_duty(double duty) override;       // 0.0 to 1.0
    void stop() noexcept override;             // output off
};
}
