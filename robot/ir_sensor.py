# ir_sensor.py
# Sharp GP2Y0A21YK0F through an ADS1115. A background thread reads the ADC at
# IR_SAMPLE_HZ and keeps the last few readings, so distance_cm() is a median
# of fresh samples instead of one reading per (slow) camera frame.
# The conversion math lives in ir_cal.py so the simulator uses the same code.
import os
import threading
import time
from collections import deque

import board
import busio
# adafruit-circuitpython-ads1x15 >= 3.0 API (ADS.P0 was removed; pins are ads1x15.Pin.*)
from adafruit_ads1x15 import ADS1115, AnalogIn, ads1x15

from . import config
from .ir_cal import load_table, voltage_to_cm, median


class IRSensor:
    def __init__(self):
        i2c = busio.I2C(board.SCL, board.SDA)
        self.ads = ADS1115(i2c, address=config.ADS_ADDR)
        self.ads.gain = 1                  # +-4.096 V full scale
        self.ads.data_rate = 250
        self.chan = AnalogIn(self.ads, ads1x15.Pin.A0)
        # use your own calibration if tools/calibrate_ir.py has been run
        path = "ir_cal.csv" if os.path.exists("ir_cal.csv") else config.IR_CAL_FILE
        self.table = load_table(path)
        self.samples = deque(maxlen=config.IR_MEDIAN_N)
        self.lock = threading.Lock()
        self.running = True
        threading.Thread(target=self._sample_loop, daemon=True).start()

    def _sample_loop(self):
        period = 1.0 / config.IR_SAMPLE_HZ
        while self.running:
            v = self.chan.voltage
            with self.lock:
                self.samples.append(v)
            time.sleep(period)

    def voltage(self):
        return self.chan.voltage

    def distance_cm(self):
        with self.lock:
            if not self.samples:
                return None
            v = median(self.samples)
        return voltage_to_cm(v, self.table)

    def close(self):
        self.running = False
