# vision.py
# Camera + YOLOv8 person detection in a background thread. The control loop
# just reads `latest`, which is (cx, area, conf) or None.
import threading
import time

from picamera2 import Picamera2
from ultralytics import YOLO

from . import config
from .targeting import pick_target


class Vision:
    def __init__(self):
        self.cam = Picamera2()
        self.cam.configure(self.cam.create_preview_configuration(
            main={"format": "RGB888", "size": (config.FRAME_W, config.FRAME_H)}))
        self.cam.start()
        self.model = YOLO(config.YOLO_MODEL)
        self.last_cx = None
        self.latest = None
        self.fps = 0.0
        self.running = True
        threading.Thread(target=self._loop, daemon=True).start()

    def detect_once(self):
        frame = self.cam.capture_array()
        r = self.model(frame, classes=[0], imgsz=config.YOLO_IMGSZ,
                       conf=config.CONF_MIN, verbose=False)[0]
        boxes = [(*b.xyxy[0].tolist(), float(b.conf[0])) for b in r.boxes]
        target = pick_target(boxes, config.FRAME_W, config.FRAME_H, self.last_cx)
        self.last_cx = target[0] if target else None
        return target

    def _loop(self):
        while self.running:
            t0 = time.perf_counter()
            self.latest = self.detect_once()
            dt = time.perf_counter() - t0
            if dt > 0:
                self.fps = 0.9 * self.fps + 0.1 / dt

    def close(self):
        self.running = False
        self.cam.stop()
