"""Terminal outcomes of the guarded descent and what the sorter does with each (issue #72, external review finding 3).

cell.guarded.guarded_descent ends in one Outcome decided from live reads: command acceptance (set_position returning 0)
is never arrival. cell.sorting releases only after ARRIVED or CONTACT and grips only after the same; any other outcome
keeps the vacuum as it is and stops the run (a timed-out pick descent, nothing on the cup, abandons that pick). The
reviewer's own cases are docs/review-2026-12-19/verification/cases/test_guarded_descent_v1.py; these cover each
outcome on its own.
"""
import math
from unittest.mock import Mock

import pytest

from cell import geometry as G
from cell import guarded as GD
from cell.arm import CODE_HAS_ERROR, STATE_MOVING, STATE_PAUSED, STATE_STOPPED
from cell.arm_fake import FakeArm
from cell.guarded import Outcome, guarded_descent
from cell.perception import Detection
from cell.sorting import SortSettings, pick_and_place, sort_pile


@pytest.fixture
def arm():
    a = FakeArm()
    a.motion_enable(True)
    a.set_mode(0)
    a.set_state(0)
    a.object_under_cup = True
    a.auto_recover_allowed = False
    a.ft_reading = [0.] * 6
    return a


def at(a, z):
    a.move_to_pose_mm(400, 0, z)
    a.calls.clear()
    return a


def moves(a, wait=None):
    return [kw["z"] for n, kw in a.calls if n == "set_position" and (wait is None or kw["wait"] == wait)]


def vacuum_calls(a):
    return [kw.get("on") for n, kw in a.calls if n == "set_vacuum_gripper"]


def phone(path="phone0"):
    return Detection(path, "bravo", .5, 0., .008, .004, 0., True)


def pick(a, settings, **kw):
    return pick_and_place(a, phone(), G.drop_zones()["bravo"], 0., settings, **kw)


def surface(mm, k_n_per_mm=3.0):
    return lambda a: [0, 0, -k_n_per_mm * max(0.0, mm - a.get_position()[1][2]), 0, 0, 0]


# --- the guard on its own --------------------------------------------------------------------------------------------

def test_arrival_is_verified_by_a_live_position_read(arm):
    g = guarded_descent(at(arm, 100), 400, 0, 80, 0)
    assert g.outcome == Outcome.ARRIVED and g.ok and g.reached and not g.tripped and g.guard_code == 0
    assert math.dist(g.xyz_stop_mm, (400, 0, 80)) < 1e-6 and g.baseline_n == 0.0 and g.last_fz_n == 0.0


@pytest.mark.parametrize("reading, outcome", [((-1, STATE_STOPPED), Outcome.LOST_FEEDBACK),
                                              ((0, STATE_PAUSED), Outcome.INTERRUPTED),
                                              ((0, STATE_STOPPED), Outcome.INTERRUPTED)])
def test_a_state_that_is_not_arrival_is_not_arrival(arm, reading, outcome):
    at(arm, 100).get_state = lambda: reading
    g = guarded_descent(arm, 400, 0, 80, 0)
    assert g.outcome == outcome and not g.ok and g.z_stop_mm > 99.0 and g.guard_code == GD.GUARD_CODES[outcome]


def test_an_accepted_move_that_never_runs_is_not_arrival(arm):
    """set_position says 0, the controller reads idle, the TCP stays: after the start-up grace, INTERRUPTED."""
    at(arm, 100).set_position = lambda **kw: 0
    g = guarded_descent(arm, 400, 0, 80, 0)
    assert g.code == 0 and g.outcome == Outcome.INTERRUPTED and abs(g.z_stop_mm - 100) < 1e-6


def test_a_failed_position_read_mid_descent_is_lost_feedback(arm):
    orig = at(arm, 100).get_position
    arm.get_position = lambda **kw: (-1, []) if arm.get_state()[1] == STATE_MOVING else orig()
    g = guarded_descent(arm, 400, 0, 80, 0)
    assert g.outcome == Outcome.LOST_FEEDBACK and "position" in g.note


def test_sensor_loss_while_moving_stops_the_arm(arm):
    read = at(arm, 100).get_ft_sensor_data
    arm.get_ft_sensor_data = lambda: (-1, []) if arm.get_state()[1] == STATE_MOVING else read()
    g = guarded_descent(arm, 400, 0, 80, 0)
    assert g.outcome == Outcome.LOST_FEEDBACK and g.z_stop_mm > 97.0 and g.stop_ok
    assert arm.get_state()[1] != STATE_MOVING and abs(arm.get_position()[1][2] - g.z_stop_mm) < 1e-9


def test_non_finite_samples_count_as_missing(arm):
    at(arm, 100).ft_fn = lambda a: [0, 0, float("nan") if a.get_state()[1] == STATE_MOVING else 0.0, 0, 0, 0]
    g = guarded_descent(arm, 400, 0, 80, 0)
    assert g.outcome == Outcome.LOST_FEEDBACK


def test_a_dropout_shorter_than_the_staleness_window_is_tolerated(arm):
    n = {"k": 0}
    read = at(arm, 100).get_ft_sensor_data

    def flaky():
        n["k"] += 1
        return (-1, []) if n["k"] % 4 == 0 else read()      # one sample in four lost: 5 ms gaps, under the 50 ms window
    arm.get_ft_sensor_data = flaky
    assert guarded_descent(arm, 400, 0, 80, 0).outcome == Outcome.ARRIVED


def test_moving_with_no_motion_is_a_stall(arm):
    at(arm, 100).set_position = lambda **kw: 0
    arm.get_state = lambda: (0, STATE_MOVING)
    g = guarded_descent(arm, 400, 0, 80, 0)
    assert g.outcome == Outcome.STALLED and abs(g.z_stop_mm - 100) < 1e-6 and g.guard_code == GD.GUARD_CODES[Outcome.STALLED]


def test_slow_motion_times_out_and_is_stopped(arm):
    orig = at(arm, 100).set_position
    arm.set_position = lambda **kw: orig(**{**kw, "speed": kw["speed"] / 10})     # the arm runs at a tenth of the speed
    g = guarded_descent(arm, 400, 0, 80, 0)
    assert g.outcome == Outcome.TIMEOUT and g.stop_ok and 80.5 < g.z_stop_mm < 99.0


def test_a_timeout_whose_stop_fails_is_a_stop_failure(arm):
    orig = at(arm, 100).set_position
    arm.set_position = lambda **kw: orig(**{**kw, "speed": kw["speed"] / 10})
    arm.set_state = Mock(return_value=CODE_HAS_ERROR)
    assert guarded_descent(arm, 400, 0, 80, 0).outcome == Outcome.STOP_FAILED


def test_contact_stops_verified_then_presses(arm):
    at(arm, 60).ft_fn = surface(40)
    g = guarded_descent(arm, 400, 0, 20, 0, press_mm=2.0, press_max_n=4.5)
    assert g.outcome == Outcome.CONTACT and g.tripped and g.stop_ok and 0.3 < g.press_mm < 2.0
    assert len(moves(arm)) == 2                                     # the descent, then the press


def test_a_stop_error_skips_the_press(arm):
    at(arm, 60).ft_fn = surface(40)
    arm.set_state = Mock(return_value=CODE_HAS_ERROR)
    g = guarded_descent(arm, 400, 0, 20, 0, press_mm=2.0)
    assert g.outcome == Outcome.STOP_FAILED and g.tripped and g.stop_ok is False and moves(arm) == [20]


def test_a_stop_the_arm_ignores_skips_the_press(arm):
    """set_state answers 0 but the line runs on: the position still changes after the stop."""
    at(arm, 60).ft_fn = surface(40)
    arm.set_state = Mock(return_value=0)
    g = guarded_descent(arm, 400, 0, 20, 0, press_mm=2.0)
    assert g.outcome == Outcome.STOP_FAILED and moves(arm) == [20]


@pytest.mark.parametrize("break_it", ["no sensor", "zero fails", "nan"])
def test_no_valid_baseline_refuses_before_any_motion(arm, break_it):
    at(arm, 100)
    if break_it == "no sensor":
        arm.ft_reading = None
    elif break_it == "zero fails":
        arm.set_ft_sensor_zero = lambda: CODE_HAS_ERROR
    else:
        arm.ft_fn = lambda a: [0, 0, float("nan"), 0, 0, 0]
    g = guarded_descent(arm, 400, 0, 80, 0)
    assert g.outcome == Outcome.NO_BASELINE and not g.ok and moves(arm) == [] and abs(g.z_stop_mm - 100) < 1e-9


def test_a_rejected_move_keeps_its_code(arm):
    at(arm, 100).set_position = lambda **kw: CODE_HAS_ERROR
    g = guarded_descent(arm, 400, 0, 80, 0)
    assert g.outcome == Outcome.REJECTED and g.code == CODE_HAS_ERROR and g.guard_code == CODE_HAS_ERROR


# --- the sorter ------------------------------------------------------------------------------------------------------

def test_guards_on_without_a_sensor_refuse_before_any_motion(arm):
    arm.ft_reading = None
    for s in (SortSettings(guarded_setdown=True), SortSettings(guarded_pick=True)):
        arm.calls.clear()
        r = pick(arm, s)
        assert r.stopped and not r.ok and r.fault_code == GD.CODE_GUARD_UNAVAILABLE and "guard unavailable" in r.stop_reason
        assert not any(n in ("set_position", "set_servo_angle", "set_vacuum_gripper") for n, _ in arm.calls)


def test_guards_off_without_a_sensor_run_as_before(arm):
    arm.ft_reading = None
    assert pick(arm, SortSettings()).ok


def guard_on_setdown(arm, fault):
    """Break the guarded set-down (the one wait=False line with the phone on the cup) the way `fault` says."""
    orig, read = arm.set_position, arm.get_ft_sensor_data

    def move(**kw):
        if not kw["wait"] and arm.vacuum_on:
            if fault == "slow":
                kw = {**kw, "speed": kw["speed"] / 10}
            elif fault == "sensor":
                arm.get_ft_sensor_data = lambda: (-1, []) if arm.get_state()[1] == STATE_MOVING else read()
            elif fault == "paused":
                arm.get_state = lambda: (0, STATE_PAUSED)
        return orig(**kw)
    arm.set_position = move


@pytest.mark.parametrize("fault, outcome", [("slow", Outcome.TIMEOUT), ("sensor", Outcome.LOST_FEEDBACK),
                                            ("paused", Outcome.INTERRUPTED)])
def test_setdown_fault_keeps_the_phone_and_stops(arm, fault, outcome):
    guard_on_setdown(arm, fault)
    lines = []
    r = pick(arm, SortSettings(guarded_setdown=True), log=lines.append)
    assert False not in vacuum_calls(arm) and arm.vacuum_on          # never released
    assert r.stopped and not r.ok and r.fault_code == GD.GUARD_CODES[outcome] and outcome in r.stop_reason
    assert any(outcome.upper() in m for m in lines)


def test_setdown_timeout_backs_up_to_the_hover_when_the_arm_answers(arm):
    guard_on_setdown(arm, "slow")
    r = pick(arm, SortSettings(guarded_setdown=True))
    assert "backed up to the hover" in r.stop_reason and abs(arm.get_position()[1][2] - SortSettings().hover_mm) < 1e-6


def test_setdown_with_a_paused_controller_does_not_move_again(arm):
    guard_on_setdown(arm, "paused")
    r = pick(arm, SortSettings(guarded_setdown=True))
    assert "left where it stopped" in r.stop_reason
    assert [kw["wait"] for n, kw in arm.calls if n == "set_position"][-1] is False   # no move after the guarded line


def test_setdown_fault_stops_the_run(arm):
    guard_on_setdown(arm, "sensor")

    class OnePhone:
        def find_phones(self):
            return [] if False in vacuum_calls(arm) else [phone()]
        pick_order = find_phones

        def classify(self, det):
            return det.model
    res = sort_pile(arm, OnePhone(), G.drop_zones(), SortSettings(guarded_setdown=True, cleanup=False, park_mm=None),
                    log=lambda _: None)
    assert len(res) == 1 and res[0].stopped and "lost feedback" in res.stop_reason
    assert res.stop_code == GD.GUARD_CODES[Outcome.LOST_FEEDBACK] and arm.vacuum_on


def guard_on_pick(arm, fault):
    """Break the guarded pick descent (the wait=False line with no radius and the vacuum off)."""
    orig = arm.set_position

    def move(**kw):
        if not kw["wait"] and kw.get("radius") is None and not arm.vacuum_on:
            if fault == "slow":
                kw = {**kw, "speed": kw["speed"] / 10}
            elif fault == "stall":
                arm.get_state = lambda: (0, STATE_MOVING)
                return 0
        return orig(**kw)
    arm.set_position = move


def test_pick_timeout_abandons_the_pick_with_no_vacuum(arm):
    guard_on_pick(arm, "slow")
    r = pick(arm, SortSettings(guarded_pick=True))
    assert not r.ok and not r.stopped and not r.stop_reason and not vacuum_calls(arm)
    assert "timeout" in r.note and abs(arm.get_position()[1][2] - SortSettings().hover_mm) < 1e-6


def test_pick_stall_stops_with_no_vacuum(arm):
    guard_on_pick(arm, "stall")
    r = pick(arm, SortSettings(guarded_pick=True))
    assert r.stopped and r.fault_code == GD.GUARD_CODES[Outcome.STALLED] and not vacuum_calls(arm)


def test_pick_stop_failure_skips_the_press_and_the_grip(arm):
    pile_top = 14.0                                           # the phone's top is 6 mm above its estimate: a contact
    arm.ft_fn = lambda a: [0, 0, -3.0 * max(0.0, pile_top - a.get_position()[1][2]) if not a.vacuum_on else 0.0, 0, 0, 0]
    stop = arm.set_state
    arm.set_state = lambda st=0: CODE_HAS_ERROR if st == 4 else stop(st)
    r = pick(arm, SortSettings(guarded_pick=True))
    assert r.stopped and r.fault_code == GD.GUARD_CODES[Outcome.STOP_FAILED] and not vacuum_calls(arm)
    guarded_lines = [kw for n, kw in arm.calls if n == "set_position" and not kw["wait"] and kw.get("radius") is None]
    assert len(guarded_lines) == 1                            # the descent only: no press after the failed stop


def test_release_on_contact_and_on_arrival_still_happens(arm):
    """The good paths are unchanged: a guarded set-down with no contact arrives and releases."""
    r = pick(arm, SortSettings(guarded_setdown=True, guarded_pick=True))
    assert r.ok and vacuum_calls(arm)[-1] is False
