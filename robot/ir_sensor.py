# ir_sensor.py
# Sharp GP2Y0A21YK0F through an ADS1115.
import board
import busio
import adafruit_ads1x15.ads1115 as ADS
from adafruit_ads1x15.analog_in import AnalogIn
from . import config


class IRSensor:
    def __init__(self):
        i2c = busio.I2C(board.SCL, board.SDA)
        self.ads = ADS.ADS1115(i2c, address=config.ADS_ADDR)
        self.ads.gain = 1  # +-4.096 V
        self.chan = AnalogIn(self.ads, ADS.P0)

    def voltage(self):
        return self.chan.voltage

    def distance_cm(self):
        # TODO: your calibration fit from tools/calibrate_ir.py.
        # Return None when out of the valid 10-80 cm range.
        # Filter: the sensor only updates every ~38 ms, median of 3-5 helps.
        raise NotImplementedError
