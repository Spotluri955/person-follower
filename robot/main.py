# main.py
# Control loop at CONTROL_HZ: latest camera detection + fresh IR distance ->
# controller -> motors. Vision and IR each run in their own thread.
import time

from . import config
from .controller import Ctx, step
from .ir_sensor import IRSensor
from .motors import Motors
from .telemetry import Telemetry
from .vision import Vision

TELEMETRY_PERIOD = 0.1


def main():
    motors = Motors()
    ir = IRSensor()
    vision = Vision()
    tel = Telemetry()
    ctx = Ctx()
    period = 1.0 / config.CONTROL_HZ
    last_tel = 0.0
    loops = 0
    t_start = time.time()

    try:
        while True:
            t0 = time.perf_counter()
            detection = vision.latest
            dist = ir.distance_cm()
            ctx, left, right = step(ctx, detection, dist)
            motors.set(left, right)
            loops += 1

            now = time.time()
            if now - last_tel >= TELEMETRY_PERIOD:
                tel.send(state=ctx.state.name,
                         cx=None if detection is None else round(detection[0], 3),
                         area=None if detection is None else round(detection[1], 3),
                         ir_cm=None if dist is None else round(dist, 1),
                         left=round(left, 2), right=round(right, 2),
                         fps=round(vision.fps, 1),
                         loop_hz=round(loops / (now - t_start), 1))
                last_tel = now

            sleep = period - (time.perf_counter() - t0)
            if sleep > 0:
                time.sleep(sleep)
    except KeyboardInterrupt:
        pass
    finally:
        motors.close()
        vision.close()
        ir.close()


if __name__ == "__main__":
    main()
