# motors.py
# TB6612FNG driver. speed in [-1, 1] per side, sign = direction.
#   IN1 IN2
#    1   0   forward
#    0   1   reverse
#    1   1   short brake
#    0   0   coast
from gpiozero import PWMOutputDevice, DigitalOutputDevice
from . import config


class _Channel:
    def __init__(self, pwm_pin, in1_pin, in2_pin):
        self.pwm = PWMOutputDevice(pwm_pin, frequency=config.MOTOR_PWM_HZ)
        self.in1 = DigitalOutputDevice(in1_pin)
        self.in2 = DigitalOutputDevice(in2_pin)

    def set(self, speed):
        speed = max(-1.0, min(1.0, speed))
        if abs(speed) < config.MIN_DUTY:
            self.brake()
            return
        self.in1.value = speed > 0
        self.in2.value = speed < 0
        self.pwm.value = abs(speed)

    def brake(self):
        self.in1.on()
        self.in2.on()
        self.pwm.value = 1.0     # PWM high + both INs high = short brake

    def close(self):
        self.pwm.off()
        self.in1.off()
        self.in2.off()


class Motors:
    def __init__(self):
        self.stby = DigitalOutputDevice(config.STBY)
        self.left = _Channel(config.PWMA, config.AIN1, config.AIN2)
        self.right = _Channel(config.PWMB, config.BIN1, config.BIN2)
        self.stby.on()

    def set(self, left, right):
        self.left.set(left)
        self.right.set(right)

    def brake(self):
        self.left.brake()
        self.right.brake()

    def close(self):
        self.brake()
        self.left.close()
        self.right.close()
        self.stby.off()
