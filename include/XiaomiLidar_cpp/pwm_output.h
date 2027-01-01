#pragma once

namespace XiaomiLidar_cpp {

/// Interface to whatever drives the motor's PWM pin.
///
/// The rest of the package only knows this class. To use another library, write
/// one subclass and create it in main.cpp; nothing else has to change.
/// start() and set_duty() report failure by throwing std::exception.
class PwmOutput {
public:
    virtual ~PwmOutput() = default;

    /// Start the output at 0 % duty. The frequency stays fixed from here on.
    virtual void start(double frequency_hz) = 0;

    /// @param duty fraction of the period the output is on, 0.0 to 1.0
    virtual void set_duty(double duty) = 0;

    /// Turn the output off. Must be safe to call more than once.
    virtual void stop() noexcept = 0;
};

/// Does nothing. For a motor powered some other way, or for running without hardware.
class NullPwm : public PwmOutput {
public:
    void start(double) override {}
    void set_duty(double) override {}
    void stop() noexcept override {}
};

class PWMgpio : public XiaomiLidar_cpp::PwmOutput {
public:
    explicit PWMgpio(int pin);
    ~PWMgpio() override { stop(); }
    void start(double frequency_hz) override;  // output on, 0 % duty
    void set_duty(double duty) override;       // 0.0 to 1.0
    void stop() noexcept override;             // output off
};

}

