# main.py
# Main loop: detect -> range -> step controller -> drive -> telemetry.
import time
from .motors import Motors
from .ir_sensor import IRSensor
from .vision import Vision
from .controller import State, step
from .telemetry import Telemetry


def main():
    motors = Motors()
    ir = IRSensor()
    vision = Vision()
    tel = Telemetry()
    state = State.SEARCH

    try:
        while True:
            # TODO: detection = vision.detect(); dist = ir.distance_cm()
            # TODO: state, l, r = step(state, detection, dist); motors.set(l, r)
            # TODO: tel.send(...) at ~10 Hz, measure loop rate
            pass
    finally:
        motors.close()


if __name__ == "__main__":
    main()
