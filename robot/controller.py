# controller.py
# 4-state follow controller. step() is a pure function of
# (ctx, detection, distance) so tests and the simulator can drive it
# without any hardware.
#
#   detection: None, or (cx, area, conf)
#       cx   = box center, -1 (left edge) .. +1 (right edge)
#       area = box area / frame area, 0..1
#   distance_cm: IR distance, or None if outside the sensor's 10-80 cm range
#
# Transition table (checked top to bottom):
#
#   person seen?  IR distance               -> next state
#   ------------  ------------------------     ----------
#   no, < LOST_STEPS in a row                  stay (motors off, except SEARCH keeps turning)
#   no, >= LOST_STEPS in a row                 SEARCH
#   yes           <= STOP_CM                    STOP
#   yes           None and box area big         STOP     (IR folded back: too close to read)
#   yes           in STOP and < STOP+HYST       STOP     (hysteresis)
#   yes           <= APPROACH_CM                APPROACH
#   yes           anything else                 TRACK
from dataclasses import dataclass
from enum import Enum, auto

from . import config


class State(Enum):
    SEARCH = auto()
    TRACK = auto()
    APPROACH = auto()
    STOP = auto()


@dataclass(frozen=True)
class Ctx:
    state: State = State.SEARCH
    lost: int = 0            # consecutive steps with no person
    last_cx: float = 0.0     # where the person was last seen, for SEARCH direction


def _clamp(x, lo=-1.0, hi=1.0):
    return max(lo, min(hi, x))


def _steer(base, cx):
    s = config.STEER_GAIN * cx
    return _clamp(base + s), _clamp(base - s)


def _next_state(ctx, detection, dist):
    if detection is None:
        if ctx.lost + 1 >= config.LOST_STEPS:
            return State.SEARCH
        return ctx.state

    _, area, _ = detection
    if dist is not None and dist <= config.STOP_CM:
        return State.STOP
    if dist is None and area >= config.AREA_CLOSE:
        return State.STOP
    if ctx.state == State.STOP and dist is not None and dist < config.STOP_CM + config.STOP_HYST_CM:
        return State.STOP
    if dist is not None and dist <= config.APPROACH_CM:
        return State.APPROACH
    return State.TRACK


def step(ctx, detection, distance_cm):
    """Return (next_ctx, left_speed, right_speed), speeds in [-1, 1]."""
    state = _next_state(ctx, detection, distance_cm)
    lost = 0 if detection is not None else ctx.lost + 1
    last_cx = detection[0] if detection is not None else ctx.last_cx
    new = Ctx(state, lost, last_cx)

    if state == State.SEARCH:
        turn = config.SEARCH_TURN if last_cx >= 0 else -config.SEARCH_TURN
        return new, turn, -turn

    if detection is None:
        # briefly lost: hold still instead of driving blind
        return new, 0.0, 0.0

    cx = detection[0]

    if state == State.STOP:
        if abs(cx) > config.CENTER_DEADBAND:
            turn = config.MIN_DUTY if cx > 0 else -config.MIN_DUTY
            return new, turn, -turn
        return new, 0.0, 0.0

    if state == State.APPROACH:
        # slow down linearly from APPROACH_SPEED at APPROACH_CM to MIN_DUTY at STOP_CM
        frac = (distance_cm - config.STOP_CM) / (config.APPROACH_CM - config.STOP_CM)
        base = config.MIN_DUTY + _clamp(frac, 0.0, 1.0) * (config.APPROACH_SPEED - config.MIN_DUTY)
        return (new,) + _steer(base, cx)

    return (new,) + _steer(config.BASE_SPEED, cx)
