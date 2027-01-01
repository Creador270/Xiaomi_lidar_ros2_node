#include <XiaomiLidar_cpp/pwm_gpio.h>

#include <lgpio.h>
#include <iostream>
namespace XiaomiLidar_cpp {
namespace {
int check(int result, const std::string& action){
  if (result < 0){
    throw std::runtime_error("PWM: cannot " + action + ": " + lguErrorText(result));
  }
  return result;
} 
}
PWMgpio(int gpio_chip, int pin):pin_(pin){
  if(pin < 0){
    throw std::invalid_argument("gpio pin index must be positive");
  }

  h = check(lgGpiochipOpen(gpio_chip), "opening gpio chip: " + std:to_string(chip)); //opening gpio_chip
  const int claim = lgGpioClaimOutput(h, 0, pin_, 0);//seting as pwm output pin
  if (claim < 0){
    lgGpiochipClose(h);
  }
  check(claim, "use gpio: " + std:to_string(pin_));
}

PWMgpio::~PWMgpio(){
  stop();
  lgGpiochipClose(h);
}

void PWMgpio::start(double frequency_hz){
  if(!(frequency_hz >= 0.1 && frequency_hz <= 10000.0)){
    throw std::invalid_argument("PWM: frequency must be in the range 0.1 - 10000.0 Hz");
  }
  frec_ = frequency_hz;
  running_ = true;
  set_duty(0.0);
}

void PWMgpio::set_duty(double duty){
  if(running_){
    const double duty_percent = 100.0 * std::clamp(duty, 0.0, 1.0);
    check(lgTxPwm(h, pin_, static_cast<float>(frec_), static_cast<float>(duty_percent), 0, 0), "set the duty on GPIO " + std::to_string(pin_));
  }
  throw std::logic_error("PWM: set_duty() called before start()");
}

void PWMgpio::stop() noexcept {
  if(running_){
    running_ = false;
    lgTxPwm(h, pin_, 0.0F, 0.0F, 0, 0);
    lgGpioWrite(h, pin_, 0);
  }
  return;
}

}
