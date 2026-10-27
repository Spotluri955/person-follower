# test_targeting.py
from robot.targeting import pick_target

W, H = 640, 480


def test_nothing():
    assert pick_target([], W, H) is None


def test_biggest_box_when_not_tracking():
    small = (0, 0, 50, 100, 0.9)
    big = (300, 0, 500, 400, 0.8)
    cx, area, _ = pick_target([small, big], W, H)
    assert cx > 0 and area > 0.2


def test_sticks_with_current_person():
    # we were following someone on the left; a bigger person appears on the right
    left = (40, 100, 140, 400, 0.9)
    right = (400, 0, 640, 480, 0.9)
    cx, _, _ = pick_target([left, right], W, H, last_cx=-0.7)
    assert cx < 0


def test_center_maps_to_zero():
    cx, _, _ = pick_target([(270, 0, 370, 480, 0.9)], W, H)
    assert abs(cx) < 1e-9
