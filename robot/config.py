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

STOP_CM = 15.0          # 6 in
# Starting values -- tune on the floor and note what you changed and why.
APPROACH_CM = 40.0      # inside this, slow down
STOP_HYST_CM = 3.0      # leave STOP only once > STOP_CM + this
IR_MIN_CM, IR_MAX_CM = 10.0, 80.0   # datasheet valid range
LOST_FRAMES = 5         # frames without a person before going back to SEARCH

BASE_SPEED = 0.45       # TRACK forward duty
APPROACH_SPEED = 0.25
SEARCH_TURN = 0.30      # in-place rotation duty
STEER_GAIN = 0.35       # left/right = base -/+ gain * cx, cx in [-1, 1]
MOTOR_PWM_HZ = 10_000   # TB6612 allows up to 100 kHz

IR_CAL_FILE = "robot/ir_cal_default.csv"

TELEMETRY_HOST = "192.168.1.100"   # laptop
TELEMETRY_PORT = 5005
