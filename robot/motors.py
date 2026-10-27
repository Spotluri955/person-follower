# motors.py
# TB6612FNG driver. speed in [-1, 1] per side, sign = direction.
#   IN1 IN2  -> CW / CCW / short brake (1,1) / stop (0,0)
from gpiozero import PWMOutputDevice, DigitalOutputDevice
from . import config


class Motors:
    def __init__(self):
        self.stby = DigitalOutputDevice(config.STBY)
        # TODO: PWMOutputDevice for PWMA/PWMB (frequency ~ 1-20 kHz),
        # DigitalOutputDevice for the IN pins

    def set(self, left, right):
        # TODO: clamp, set direction pins from sign, duty from abs()
        raise NotImplementedError

    def brake(self):
        # TODO: short brake both channels
        raise NotImplementedError

    def close(self):
        # TODO: stop, STBY low
        raise NotImplementedError
