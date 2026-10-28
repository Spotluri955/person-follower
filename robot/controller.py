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
#   yes           IR rising while approaching   STOP, latched (fold-back that still looks
#                 a close person                       like a valid distance; clears once
#                                                      the box shrinks below AREA_CLOSE)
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
    min_dist: float = None   # closest IR reading during this approach, for fold-back detection
    foldback: bool = False   # latched "too close for the IR to read" 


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
    if ctx.foldback:
        return State.STOP
    if dist is not None and dist <= config.STOP_CM:
        return State.STOP
    if dist is None and area >= config.AREA_CLOSE:
        return State.STOP
    if ctx.state == State.STOP and dist is not None and dist < config.STOP_CM + config.STOP_HYST_CM:
        return State.STOP
    if dist is not None and dist <= config.APPROACH_CM:
        return State.APPROACH
    return State.TRACK


def _foldback(ctx, detection, dist):
    """Under ~10 cm the Sharp curve folds back: voltage drops again, so the
    reading climbs while we're actually getting closer. With an off-spec unit
    the folded value can still look valid (say 14 cm), so the 'out of range'
    check alone doesn't catch it. Catch it by direction instead: if we were
    driving at a close person and the distance went UP, believe the camera."""
    if detection is None:
        return ctx.foldback             # one missed frame doesn't clear the latch
    if detection[1] < config.AREA_CLOSE:
        return False                    # box shrank: person really moved away
    if ctx.foldback:
        return True
    # the rise is gradual, so compare against the closest reading of this approach
    return (ctx.state == State.APPROACH and dist is not None and ctx.min_dist is not None
            and ctx.min_dist <= config.FOLDBACK_ARM_CM
            and dist - ctx.min_dist > config.FOLDBACK_RISE_CM)


def _min_dist(ctx, state, dist):
    if state not in (State.APPROACH, State.STOP) or dist is None:
        return None if state not in (State.APPROACH, State.STOP) else ctx.min_dist
    return dist if ctx.min_dist is None else min(ctx.min_dist, dist)


def step(ctx, detection, distance_cm):
    """Return (next_ctx, left_speed, right_speed), speeds in [-1, 1]."""
    foldback = _foldback(ctx, detection, distance_cm)
    state = _next_state(Ctx(ctx.state, ctx.lost, ctx.last_cx, ctx.min_dist, foldback),
                        detection, distance_cm)
    lost = 0 if detection is not None else ctx.lost + 1
    last_cx = detection[0] if detection is not None else ctx.last_cx
    new = Ctx(state, lost, last_cx, _min_dist(ctx, state, distance_cm), foldback)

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
