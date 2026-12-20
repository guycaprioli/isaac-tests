"""The first-motion guard in real-v1.py (issue #70, external review finding 1).

Mock SDK only: real-v1.py is loaded by path, as the reviewer's cases do, and main() never
runs, so no xarm import and no controller. Run with
``python -m pytest tests/test_real_v1_first_motion.py -q``.

Acceptance: zero motion requests on each failed prerequisite; no automatic return after
invalid feedback, a controller fault or a missed settling deadline; the nominal path sends
exactly its two joint commands. The first case is the reviewer's
(docs/review-2026-12-19/test_review_v1.py::test_first_motion_preconditions), unchanged in
substance; the rest are the cases the review says are missing.
"""
import math
import runpy
import sys
from pathlib import Path
from unittest.mock import Mock

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

MOTION = ("set_servo_angle", "set_position", "move_joint_space_to_pose_mm", "set_position_aa",
          "vc_set_joint_velocity", "vc_set_cartesian_velocity", "move_gohome", "reset", "emergency_stop",
          "clean_error")


@pytest.fixture(scope="module")
def module():
    return runpy.run_path(str(ROOT / "real-v1.py"))


@pytest.fixture(autouse=True)
def no_sleep(module, monkeypatch):
    monkeypatch.setattr(module["time"], "sleep", lambda _: None)


class Clock:
    """Virtual time: sleep advances it, so a missed deadline costs no wall time."""

    def __init__(self):
        self.t = 0.0

    def now(self):
        return self.t

    def sleep(self, s):
        self.t += s


def controller(q=None, send=None):
    """A Mock SDK that is idle, clear and at q; set_servo_angle moves joint 1 to the angle sent
    (or calls ``send(q, kw)``) and returns 0."""
    a = Mock()
    q = [0.0] * 6 if q is None else q
    a.q = q
    a.get_state.return_value = (0, 2)
    a.get_err_warn_code.return_value = (0, [0, 0])
    a.get_servo_angle.side_effect = lambda: (0, list(q))
    a.motion_enable.return_value = 0
    a.set_mode.return_value = 0
    a.set_state.return_value = 0
    a.get_position.return_value = (0, [150.0, 0.0, 238.0, 180.0, 0.0, 0.0])

    def _send(**kw):
        if send:
            return send(q, kw)
        q[0] = kw["angle"]
        return 0
    a.set_servo_angle.side_effect = _send
    return a


def motion_calls(a):
    return [c for c in a.method_calls if c[0] in MOTION]


def run(module, a, q_seen=None, **kw):
    clock = Clock()
    rep = module["do_move"](a, list(a.q) if q_seen is None else q_seen, clock=clock.now, sleep=clock.sleep, **kw)
    return rep


# ---- the reviewer's case -------------------------------------------------------------------

@pytest.mark.parametrize("bad", ["none", "error_read", "angle_read", "enable", "mode", "state"])
def test_first_motion_preconditions(module, bad):
    a = Mock()
    a.get_state.return_value = (0, 2)
    a.get_err_warn_code.return_value = (-1 if bad == "error_read" else 0, [0, 0])
    q = [0.0] * 6
    a.get_servo_angle.side_effect = lambda: (-1 if bad == "angle_read" else 0, q.copy())
    a.motion_enable.return_value = int(bad == "enable")
    a.set_mode.return_value = int(bad == "mode")
    a.set_state.return_value = int(bad == "state")
    a.get_position.return_value = (0, [0.0] * 6)

    def send(**kw):
        q[0] = kw["angle"]
        return 0
    a.set_servo_angle.side_effect = send
    module["do_move"](a, q.copy())                 # the reviewer's call signature, real clock
    assert a.set_servo_angle.call_count == (2 if bad == "none" else 0)


# ---- nominal ------------------------------------------------------------------------------

def test_nominal_sends_exactly_two_joint_commands(module):
    a = controller([10.0, -20.0, -30.0, 0.0, 15.0, 5.0])
    rep = run(module, a)
    assert rep["outcome"] == "done" and rep["motion_requests"] == 2
    calls = motion_calls(a)
    assert [c[0] for c in calls] == ["set_servo_angle", "set_servo_angle"]
    assert [c[2]["angle"] for c in calls] == [15.0, 10.0]
    assert all(c[2]["servo_id"] == 1 and c[2]["wait"] is True for c in calls)
    # bring-up in order, once each
    names = [c[0] for c in a.method_calls]
    assert names.index("motion_enable") < names.index("set_mode") < names.index("set_state") < names.index("set_servo_angle")


def test_trace_records_every_call(module):
    a = controller()
    rep = run(module, a)
    assert [e["call"] for e in rep["trace"]] == [c[0] for c in a.method_calls]
    assert all("result" in e for e in rep["trace"])
    assert module["format_trace"](rep["trace"])


# ---- failed prerequisites: zero motion requests --------------------------------------------

def _stale_angles(a):            # the SDK's cached angles with a non-zero status: unchanged values
    a.get_servo_angle.side_effect = lambda: (-1, list(a.q))


def _short_angles(a):
    a.get_servo_angle.side_effect = lambda: (0, list(a.q)[:5])


def _nan_angle(a):
    a.get_servo_angle.side_effect = lambda: (0, [math.nan] + list(a.q)[1:])


def _inf_angle(a):
    a.get_servo_angle.side_effect = lambda: (0, list(a.q)[:5] + [math.inf])


def _none_angles(a):
    a.get_servo_angle.side_effect = lambda: (0, None)


def _state_read(a):
    a.get_state.return_value = (-1, 2)


def _state_stopped(a):
    a.get_state.return_value = (0, 4)


def _state_moving(a):
    a.get_state.return_value = (0, 1)


def _error_code(a):
    a.get_err_warn_code.return_value = (0, [22, 0])


def _warn_code(a):
    a.get_err_warn_code.return_value = (0, [0, 11])


def _stale_error_read(a):       # cached "no error" with a non-zero status
    a.get_err_warn_code.return_value = (-1, [0, 0])


def _enable_none(a):
    a.motion_enable.return_value = None


PREREQ_FAULTS = {
    "stale_angles": (_stale_angles, "joint angles"),
    "short_angles": (_short_angles, "joint angles"),
    "nan_angle": (_nan_angle, "joint angles"),
    "inf_angle": (_inf_angle, "joint angles"),
    "none_angles": (_none_angles, "joint angles"),
    "state_read": (_state_read, "controller ready"),
    "state_stopped": (_state_stopped, "controller ready"),
    "state_moving": (_state_moving, "controller ready"),
    "error_code": (_error_code, "controller ready"),
    "warn_code": (_warn_code, "controller ready"),
    "stale_error_read": (_stale_error_read, "controller ready"),
    "enable_returns_none": (_enable_none, "bring-up motion_enable"),
}


@pytest.mark.parametrize("fault", sorted(PREREQ_FAULTS))
def test_failed_prerequisite_sends_no_motion(module, fault):
    a = controller()
    setup, prereq = PREREQ_FAULTS[fault]
    setup(a)
    rep = run(module, a)
    assert rep["outcome"] == "refused", rep["reason"]
    assert rep["motion_requests"] == 0 and not motion_calls(a)
    assert prereq in rep["reason"]


@pytest.mark.parametrize("q_seen", [[], None, [0.0] * 5, [0.0] * 5 + [math.nan], [math.inf] + [0.0] * 5])
def test_invalid_starting_pose_sends_nothing(module, q_seen):
    a = controller()
    rep = module["do_move"](a, q_seen)
    assert rep["outcome"] == "refused" and "starting pose" in rep["reason"]
    assert not a.method_calls


def test_arm_moved_since_read_sends_nothing(module):
    a = controller([0.0, 0.0, 2.0, 0.0, 0.0, 0.0])
    rep = run(module, a, q_seen=[0.0] * 6)
    assert rep["outcome"] == "refused" and "starting pose" in rep["reason"] and not motion_calls(a)


@pytest.mark.parametrize("step", ["motion_enable", "set_mode", "set_state"])
def test_bring_up_stops_at_first_failure(module, step):
    a = controller()
    getattr(a, step).return_value = 9
    rep = run(module, a)
    assert rep["outcome"] == "refused" and step in rep["reason"] and not motion_calls(a)
    order = ["motion_enable", "set_mode", "set_state"]
    called = {c[0] for c in a.method_calls}
    assert all(s not in called for s in order[order.index(step) + 1:])


def test_fault_raised_by_bring_up_blocks_motion(module):
    """set_state(0) returns 0 but the controller then reports an error."""
    a = controller()
    a.set_state.side_effect = lambda s: (setattr(a.get_err_warn_code, "return_value", (0, [1, 0])), 0)[1]
    rep = run(module, a)
    assert rep["outcome"] == "refused" and "after bring-up" in rep["reason"] and not motion_calls(a)


# ---- after the outward move: no automatic return -------------------------------------------

def test_missed_settling_deadline_no_return(module):
    def short(q, kw):            # wait=True returns 3 degrees early and the joint never arrives
        q[0] = kw["angle"] - 3.0
        return 0
    a = controller(send=short)
    rep = run(module, a)
    assert rep["outcome"] == "stopped" and "settling deadline" in rep["reason"]
    assert a.set_servo_angle.call_count == 1


def test_never_still_misses_deadline(module):
    a = controller()
    ticks = iter(range(10 ** 6))

    def wobble():
        return (0, [5.0 + (0.01 if next(ticks) % 2 else -0.01)] + list(a.q)[1:])

    def send(q, kw):
        a.get_servo_angle.side_effect = wobble
        return 0
    a.set_servo_angle.side_effect = lambda **kw: send(a.q, kw)
    rep = run(module, a)
    assert rep["outcome"] == "stopped" and "settling deadline" in rep["reason"]
    assert a.set_servo_angle.call_count == 1


def test_late_arrival_within_deadline_returns(module):
    """wait=True returns early but the joint arrives within the deadline: the nominal path."""
    reads = {"n": 0}
    a = controller()

    def send(q, kw):
        target = kw["angle"]
        q[0] = target - 3.0
        reads["n"] = 0

        def creeping():
            reads["n"] += 1
            if reads["n"] > 20:
                q[0] = target
            return (0, list(q))
        a.get_servo_angle.side_effect = creeping
        return 0
    a.set_servo_angle.side_effect = lambda **kw: send(a.q, kw)
    rep = run(module, a)
    assert rep["outcome"] == "done" and a.set_servo_angle.call_count == 2


def _after_out(a, change):
    def send(q, kw):
        q[0] = kw["angle"]
        change(a)
        return 0
    a.set_servo_angle.side_effect = lambda **kw: send(a.q, kw)


AFTER_OUT = {
    "stale_angles": lambda a: _stale_angles(a),
    "nan_angle": lambda a: _nan_angle(a),
    "error_appears": lambda a: setattr(a.get_err_warn_code, "return_value", (0, [31, 0])),
    "warn_appears": lambda a: setattr(a.get_err_warn_code, "return_value", (0, [0, 2])),
    "error_read_fails": lambda a: setattr(a.get_err_warn_code, "return_value", (-1, [0, 0])),
    "state_read_fails": lambda a: setattr(a.get_state, "return_value", (-1, 2)),
    "state_stopped": lambda a: setattr(a.get_state, "return_value", (0, 4)),
    "other_joint_moves": lambda a: a.q.__setitem__(2, 3.0),
}


@pytest.mark.parametrize("fault", sorted(AFTER_OUT))
def test_fault_between_the_two_requests_no_return(module, fault):
    a = controller()
    _after_out(a, AFTER_OUT[fault])
    rep = run(module, a)
    assert rep["outcome"] == "stopped", rep["reason"]
    assert a.set_servo_angle.call_count == 1 and rep["motion_requests"] == 1
    # nothing else is sent to "recover": the arm is left for the operator
    assert [c[0] for c in motion_calls(a)] == ["set_servo_angle"]


def test_nonzero_move_code_no_return(module):
    a = controller(send=lambda q, kw: 1)
    rep = run(module, a)
    assert rep["outcome"] == "stopped" and a.set_servo_angle.call_count == 1


def test_fault_after_return_is_reported(module):
    """A fault after the return move cannot cause a third request; it is reported as stopped."""
    n = {"moves": 0}

    def send(q, kw):
        q[0] = kw["angle"]
        n["moves"] += 1
        if n["moves"] == 2:
            a.get_err_warn_code.return_value = (0, [31, 0])
        return 0
    a = controller(send=send)
    rep = run(module, a)
    assert rep["outcome"] == "stopped" and a.set_servo_angle.call_count == 2


# ---- the dry run exercises the same decision logic -----------------------------------------

def test_dry_run_cases_all_behave(module):
    results = module["dry_run_first_motion"]([0.0] * 6)
    assert set(results) == set(module["DRY_RUN_CASES"]) and all(results.values()), results
