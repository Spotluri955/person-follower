# test_controller.py
# Drive the controller with fake inputs. No hardware needed.
from robot.controller import State, step


def test_no_person_searches():
    # TODO
    pass


def test_close_enough_stops():
    # TODO: distance 14 cm, person centered -> STOP, both speeds 0
    pass


def test_stop_hysteresis():
    # TODO: at 15.5 cm while in STOP it should stay in STOP
    pass


def test_person_left_turns_left():
    # TODO: cx = -0.5 -> left speed < right speed
    pass
