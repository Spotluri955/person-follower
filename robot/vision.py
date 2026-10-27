# vision.py
# Camera + YOLOv8 person detection.
from picamera2 import Picamera2
from ultralytics import YOLO
from . import config


class Vision:
    def __init__(self):
        self.cam = Picamera2()
        self.cam.configure(self.cam.create_preview_configuration(
            main={"format": "RGB888", "size": (config.FRAME_W, config.FRAME_H)}))
        self.cam.start()
        self.model = YOLO(config.YOLO_MODEL)

    def detect(self):
        """Return (cx, area, conf) of the person to follow, or None."""
        frame = self.cam.capture_array()
        # TODO: run model with classes=[0], pick a target (largest box?
        # closest to last target?), normalize cx to [-1, 1]
        raise NotImplementedError
