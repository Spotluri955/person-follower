# config.py
# Pins (BCM) and tuning constants in one place.

PWMA, AIN1, AIN2 = 12, 5, 6
PWMB, BIN1, BIN2 = 13, 20, 21
STBY = 16

ADS_ADDR = 0x48
IR_CHANNEL = 0

FRAME_W, FRAME_H = 640, 480
YOLO_IMGSZ = 320
YOLO_MODEL = "yolov8n.pt"
CONF_MIN = 0.5

STOP_CM = 12.5          # stop threshold. Target is <= 15.24 cm (6 in); at exactly 15
                        # an uncalibrated sensor (+-10%) overshot in ~1/3 of sim runs,
                        # 12.5 leaves margin (see sim/RESULTS.md)
# Starting values -- tune on the floor and note what you changed and why.
APPROACH_CM = 40.0      # inside this, slow down
STOP_HYST_CM = 3.0      # leave STOP only once > STOP_CM + this
IR_MIN_CM, IR_MAX_CM = 10.0, 80.0   # datasheet valid range
CONTROL_HZ = 50         # controller loop rate (camera is slower, IR is faster)
LOST_STEPS = 25         # control steps (0.5 s) without a person before SEARCH
AREA_CLOSE = 0.70       # box area / frame area above this = person is under ~0.5 m
                        # (used to tell "IR folded back, too close" from "too far")
FOLDBACK_RISE_CM = 2.0  # IR distance rising this much while driving at a close person = fold-back
FOLDBACK_ARM_CM = 18.0  # ...but only if we already got this close: fold-back happens under 10 cm,
                        # and even a -17% unit reads <= ~14 cm at the fold (a person stepping
                        # back from 30 cm must not trigger it)
CENTER_DEADBAND = 0.25  # in STOP, rotate in place only if |cx| is bigger than this
MIN_DUTY = 0.18         # TT motors don't turn below about this duty

BASE_SPEED = 0.75       # TRACK forward duty (~0.4 m/s on TT motors; 0.45 couldn't keep up with a slow walk in sim)
APPROACH_SPEED = 0.25
SEARCH_TURN = 0.30      # in-place rotation duty
STEER_GAIN = 0.35       # left/right = base -/+ gain * cx, cx in [-1, 1]
MOTOR_PWM_HZ = 10_000   # TB6612 allows up to 100 kHz

IR_CAL_FILE = "robot/ir_cal_default.csv"
IR_MEDIAN_N = 5         # median of the last 5 ADC reads
IR_SAMPLE_HZ = 100      # background ADC read rate (sensor itself updates every ~38 ms)

TELEMETRY_HOST = "192.168.1.100"   # laptop
TELEMETRY_PORT = 5005
