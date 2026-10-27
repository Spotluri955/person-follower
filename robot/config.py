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
# TODO: APPROACH_CM, hysteresis margin, steering gain, base speeds

TELEMETRY_HOST = "192.168.1.100"   # laptop
TELEMETRY_PORT = 5005
