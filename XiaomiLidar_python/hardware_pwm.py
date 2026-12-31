import sys
import RPi.GPIO as GPIO

class pwm_controller:
    def __init__(self, int: pin_out, int: freq):
        GPIO.setmode(GPIO.BCM)
        try:
            GPIO.setup(pin_out, GPIO.OUT)
        except:
            print(f"Error assing pin output {repr(sys.exception())}")
        
        self.pwm = GPIO.PWM(pin_out, freq)
        self.pwm.start(0)

    def set_duty(self, float:duty):
        try:
            self.pwm.ChangeDutyCycle(min(max(duty, 0.0), 1.0) * 100.0)
        except ValueError:
            print(f"Invalid Duty cycle {duty}%")

    def stop(self) --> None:
        self.pwm.stop()
        GPIO.cleanup()
