# controller.py
# 4-state follow controller. Keep step() a pure function of
# (state, detection, distance) so tests can drive it without hardware.
from enum import Enum, auto


class State(Enum):
    SEARCH = auto()
    TRACK = auto()
    APPROACH = auto()
    STOP = auto()


def step(state, detection, distance_cm):
    """Return (next_state, left_speed, right_speed)."""
    # TODO: implement your transition table from the README
    raise NotImplementedError
