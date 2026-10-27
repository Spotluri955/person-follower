# test_controller.py
# Drive the controller with fake inputs. No hardware needed.
from robot import config
from robot.controller import Ctx, State, step

CENTER = (0.0, 0.3, 0.9)        # person centered, mid-size box


def run(ctx, det, dist, n=1):
    for _ in range(n):
        ctx, l, r = step(ctx, det, dist)
    return ctx, l, r


def test_no_person_searches():
    ctx, l, r = run(Ctx(), None, None, n=config.LOST_STEPS)
    assert ctx.state == State.SEARCH
    assert l == -r and l != 0          # spinning in place


def test_brief_dropout_holds_state_and_stops():
    ctx = Ctx(State.TRACK)
    ctx, l, r = step(ctx, None, None)
    assert ctx.state == State.TRACK
    assert (l, r) == (0.0, 0.0)


def test_search_turns_toward_last_seen_side():
    ctx = Ctx(State.TRACK, last_cx=-0.8)
    ctx, l, r = run(ctx, None, None, n=config.LOST_STEPS)
    assert ctx.state == State.SEARCH
    assert l < 0 < r                   # turning left


def test_far_person_tracks():
    ctx, l, r = step(Ctx(), CENTER, None)
    assert ctx.state == State.TRACK
    assert l == r == config.BASE_SPEED


def test_close_enough_stops():
    ctx, l, r = step(Ctx(State.APPROACH), CENTER, config.STOP_CM - 1)
    assert ctx.state == State.STOP
    assert (l, r) == (0.0, 0.0)


def test_stop_hysteresis():
    ctx = Ctx(State.STOP)
    ctx, _, _ = step(ctx, CENTER, config.STOP_CM + config.STOP_HYST_CM / 2)
    assert ctx.state == State.STOP
    ctx, _, _ = step(ctx, CENTER, config.STOP_CM + config.STOP_HYST_CM + 1)
    assert ctx.state == State.APPROACH


def test_ir_out_of_range_but_huge_box_means_too_close():
    # under ~10 cm the IR curve folds back and reads "nothing"
    ctx, l, r = step(Ctx(State.APPROACH), (0.0, 0.95, 0.9), None)
    assert ctx.state == State.STOP


def test_approach_slows_down_near_target():
    _, l_far, _ = step(Ctx(), CENTER, config.APPROACH_CM - 1)
    _, l_near, _ = step(Ctx(), CENTER, config.STOP_CM + 1)
    assert config.MIN_DUTY <= l_near < l_far <= config.APPROACH_SPEED


def test_person_left_turns_left():
    _, l, r = step(Ctx(), (-0.5, 0.3, 0.9), None)
    assert l < r


def test_stop_recenters_in_place():
    ctx, l, r = step(Ctx(State.STOP), (0.6, 0.9, 0.9), config.STOP_CM - 1)
    assert ctx.state == State.STOP
    assert l > 0 > r                   # rotate right toward the person
