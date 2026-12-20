"""The refusal and fault policy of the sorting loop (issue #71, external review finding 2, work package B3).

Every arm command result is ok / soft / refused / fault (cell.motion_outcome). A refused hover is retried with another
candidate from a verified pose; exhaustion abandons the pick before any descent; a fault (controller error with recovery
off, e-stop, disconnect, unknown code) ends the run at once with a stop reason, no gripper command. The first three cases
are the reviewer's (docs/review-2026-12-19/verification/cases/test_motion_adapters_v1.py), adapted; the rest are added.
"""
from unittest.mock import Mock

import pytest

from cell import geometry as G
from cell import motion_outcome as MO
from cell import topness as TP
from cell.arm import CODE_EMERGENCY_STOP, CODE_HAS_ERROR, CODE_JOINT_LIMIT, CODE_NOT_CONNECTED, CODE_TCP_LIMIT
from cell.arm_fake import FakeArm
from cell.perception import Detection
from cell.sorting import SortSettings, pick_and_place, sort_pile, summarize


@pytest.fixture
def arm():
    a = FakeArm()
    a.motion_enable(True)
    a.set_mode(0)
    a.set_state(0)
    a.object_under_cup = True
    a.auto_recover_allowed = False          # a real controller: nothing is cleared unattended
    a.ft_reading = [0.] * 6
    return a


def phone(path="phone0", x=.5, y=0.):
    return Detection(path, 'bravo', x, y, .008, .004, 0., True)


def pick(a, settings=None, det=None, **kwargs):
    return pick_and_place(a, det or phone(), G.drop_zones()['bravo'], 0., settings or SortSettings(), **kwargs)


def names(a):
    return [n for n, _ in a.calls]


def vacuum_calls(a):
    return [kw.get("on") for n, kw in a.calls if n == "set_vacuum_gripper"]


class OnePhone:
    """A perception with one phone in the pile until the cup has been released once."""

    def __init__(self, arm, det=None):
        self.arm, self.det = arm, det or phone()

    def find_phones(self):
        return [] if False in vacuum_calls(self.arm) else [self.det]

    def pick_order(self):
        return self.find_phones()

    def classify(self, det):
        return det.model


# --- the classification ------------------------------------------------------------------------------------------

@pytest.mark.parametrize("code, outcome", [
    (0, MO.OK), (100, MO.SOFT), (41, MO.SOFT), (101, MO.SOFT),
    (-6, MO.REFUSED), (-7, MO.REFUSED), (-8, MO.REFUSED), (12, MO.REFUSED),
    (1, MO.FAULT), (2, MO.FAULT), (9, MO.FAULT), (22, MO.FAULT), (-1, MO.FAULT), (-2, MO.FAULT), (-9, MO.FAULT),
    (-42, MO.FAULT), (None, MO.FAULT), ("0", MO.FAULT), (True, MO.FAULT)])
def test_one_classification_for_every_code(code, outcome):
    assert MO.classify(code) == outcome


def test_check_recovers_only_positive_codes_when_allowed():
    a = Mock()
    assert MO.check(a, 1, "x", auto_recover=True) == MO.RECOVERED and a.recover.called
    a.get_err_warn_code.return_value = (0, [0, 0])
    for code in (CODE_EMERGENCY_STOP, CODE_NOT_CONNECTED, -42):     # never cleared unattended, even on a sim backend
        with pytest.raises(MO.ControllerError):
            MO.check(a, code, "x", auto_recover=True)
    with pytest.raises(MO.ControllerError) as e:
        MO.check(a, CODE_JOINT_LIMIT, "lift", escalate="the phone is on the cup")
    assert e.value.refused and "refused" in e.value.stop_reason()
    assert MO.check(a, CODE_JOINT_LIMIT, "hover") == MO.REFUSED


# --- the reviewer's cases ----------------------------------------------------------------------------------------

@pytest.mark.parametrize('code', [CODE_JOINT_LIMIT, CODE_EMERGENCY_STOP])
def test_no_descent_without_hover(arm, code):
    arm.move_joint_space_to_pose_mm = lambda *args, **kw: code
    r = pick(arm)
    assert not any(k == 'set_position' for k, v in arm.calls), r
    assert True not in vacuum_calls(arm)
    if code == CODE_JOINT_LIMIT:
        assert not r.stopped and r.refused_code == CODE_JOINT_LIMIT and "every hover candidate refused" in r.note
    else:
        assert r.stopped and r.fault_code == CODE_EMERGENCY_STOP and "emergency stop" in r.stop_reason
        assert not vacuum_calls(arm)                         # no gripper command at all after a fault


def test_cleanup_stops_on_controller_error(arm):
    per = Mock()
    per.find_phones.return_value = per.pick_order.return_value = []
    arm.move_joint_space_to_pose_mm = Mock(return_value=CODE_HAS_ERROR)
    settings = SortSettings(cleanup=True, cleanup_always=True, park_mm=None, auto_recover=False)
    res = sort_pile(arm, per, G.drop_zones(), settings, scan_frame=lambda: [], log=lambda _: None)
    assert arm.move_joint_space_to_pose_mm.call_count == 1
    assert res.stop_reason.startswith("clean-up fault") and res.stop_code == CODE_HAS_ERROR


# --- refused hovers ------------------------------------------------------------------------------------------------

def test_refused_candidate_then_the_next_one_succeeds(arm):
    orig, yaws = arm.move_joint_space_to_pose_mm, []

    def hover(x, y, z, **kw):
        yaws.append(kw.get("yaw_deg"))
        return CODE_JOINT_LIMIT if len(yaws) == 1 else orig(x, y, z, **kw)
    arm.move_joint_space_to_pose_mm = hover
    r = pick(arm)
    assert r.ok and not r.refused_code and r.codes[:2] == [CODE_JOINT_LIMIT, 0], r
    assert yaws[1] == pytest.approx(90.0)                   # the quarter turn, the cup's second candidate


def test_exhaustion_abandons_before_descent_and_the_loop_goes_on(arm):
    arm.move_joint_space_to_pose_mm = lambda *a, **kw: CODE_TCP_LIMIT
    lines = []
    res = sort_pile(arm, OnePhone(arm), G.drop_zones(), SortSettings(max_picks=2, cleanup=False, park_mm=None), log=lines.append)
    assert len(res) == 2 and all(not r.ok and r.refused_code == CODE_TCP_LIMIT and not r.stopped for r in res)
    assert not res.stop_reason                              # a refusal is not a stop
    assert "set_position" not in names(arm) and not vacuum_calls(arm)
    assert any("REFUSED code -6" in m for m in lines) and "refused picks 2" in summarize(res)


def test_a_refused_retry_from_an_unverified_pose_stops(arm):
    """A refusal moves nothing; if the arm does not read where it was, its state is unknown: stop, no further candidate."""
    n = []

    def hover(*a, **kw):
        n.append(1)
        arm._start_position[0] += 50.0                      # it moved anyway
        arm._target_position[0] += 50.0
        return CODE_JOINT_LIMIT
    arm.move_joint_space_to_pose_mm = hover
    r = pick(arm)
    assert r.stopped and len(n) == 1 and "unknown state" in r.stop_reason


def test_a_hover_reported_ok_but_not_reached_closes_the_gate(arm):
    arm.move_joint_space_to_pose_mm = lambda *a, **kw: 0     # says ok, never moves
    r = pick(arm)
    assert not r.ok and "set_position" not in names(arm) and not vacuum_calls(arm), r


def test_a_refused_descent_abandons_without_vacuum(arm):
    move = arm.set_position

    def refuse_low(**kw):
        return CODE_JOINT_LIMIT if kw.get("z") is not None and kw["z"] < 100 else move(**kw)
    arm.set_position = refuse_low
    r = pick(arm)
    assert not r.ok and not r.stopped and r.refused_code == CODE_JOINT_LIMIT and "descent refused" in r.note
    assert True not in vacuum_calls(arm)


def test_disconnect_on_the_hover_stops(arm):
    arm.move_joint_space_to_pose_mm = lambda *a, **kw: CODE_NOT_CONNECTED
    res = sort_pile(arm, OnePhone(arm), G.drop_zones(), SortSettings(cleanup=False), log=lambda _: None)
    assert len(res) == 1 and res[0].stopped and res[0].fault_code == CODE_NOT_CONNECTED
    assert "not connected" in res.stop_reason and "stop reason" in summarize(res)


# --- faults and refusals with the phone on the cup -----------------------------------------------------------------

def test_fault_mid_carry_stops_with_the_phone_held(arm):
    orig = arm.move_joint_space_to_pose_mm
    arm.move_joint_space_to_pose_mm = lambda *a, **kw: CODE_EMERGENCY_STOP if arm.vacuum_on else orig(*a, **kw)
    lines = []
    res = sort_pile(arm, OnePhone(arm), G.drop_zones(), SortSettings(cleanup=False, park_mm=None), log=lines.append)
    r = res[0]
    assert len(res) == 1 and r.stopped and r.gripped and r.fault_code == CODE_EMERGENCY_STOP
    assert vacuum_calls(arm) == [True] and arm.vacuum_on   # no release: the phone stays on the cup
    assert "emergency stop" in res.stop_reason and any("RESULT stop reason" in m for m in lines)


def test_refused_carry_tries_the_other_yaw_then_stops_holding(arm):
    orig, n = arm.move_joint_space_to_pose_mm, []

    def transit(*a, **kw):
        if arm.vacuum_on:
            n.append(kw.get("yaw_deg"))
            return CODE_JOINT_LIMIT
        return orig(*a, **kw)
    arm.move_joint_space_to_pose_mm = transit
    r = pick(arm)
    assert len(n) == 2 and abs(((n[1] - n[0]) % 360) - 180) < 1e-6            # the half turn, same placement
    assert r.stopped and r.refused_code == CODE_JOINT_LIMIT and r.gripped and arm.vacuum_on
    assert vacuum_calls(arm) == [True]


def test_refused_carry_first_yaw_then_placed(arm):
    orig, n = arm.move_joint_space_to_pose_mm, []

    def transit(*a, **kw):
        if arm.vacuum_on:
            n.append(1)
            if len(n) == 1:
                return CODE_JOINT_LIMIT
        return orig(*a, **kw)
    arm.move_joint_space_to_pose_mm = transit
    r = pick(arm)
    assert len(n) == 2 and not r.stopped and vacuum_calls(arm) == [True, False]


# --- parking, the pre-scan ------------------------------------------------------------------------------------------

def test_parking_fault_stops_the_run(arm):
    park = (0.0, -330.0, 350.0)
    orig, after = arm.move_joint_space_to_pose_mm, []

    def mv(x, y, z, **kw):
        if (x, y, z) == park:
            return CODE_EMERGENCY_STOP
        if after:
            after.append((x, y, z))
        return orig(x, y, z, **kw)
    arm.move_joint_space_to_pose_mm = mv
    refine = lambda det: Detection(det.path, det.model, det.x, det.y, det.z_top, det.z_centre, det.yaw_deg, True,   # noqa: E731
                                   wrist_seen=False)

    def skip_then_watch(det):
        d = refine(det)
        after.append("skipped")
        return d
    res = sort_pile(arm, OnePhone(arm), G.drop_zones(), SortSettings(park_mm=park, cleanup=False, max_picks=5),
                    refine=skip_then_watch, log=lambda _: None)
    assert len(res) == 1 and res[0].skipped and res[0].stopped and res[0].fault_code == CODE_EMERGENCY_STOP
    assert res.stop_reason.startswith("fault: emergency stop") and "park" in res.stop_reason
    assert after == ["skipped"] * after.count("skipped")   # no move after the park fault
    assert not vacuum_calls(arm)


def test_prescan_fault_stops_before_any_pick(arm):
    orig, n = arm.move_joint_space_to_pose_mm, []

    def mv(*a, **kw):
        n.append(a)
        return CODE_HAS_ERROR if len(n) == 1 else orig(*a, **kw)
    arm.move_joint_space_to_pose_mm = mv
    ps = TP.WristPrescan(arm, capture=lambda: {}, model=None, centre=(0.5, 0.0), tool_length_m=0.2, park_mm=(0.0, -330.0, 350.0))
    lines = []
    res = sort_pile(arm, OnePhone(arm), G.drop_zones(), SortSettings(prescan=ps, cleanup=False), log=lines.append)
    assert len(res) == 0 and len(n) == 1 and ps.poses_failed == 1     # no further pose, no park, no pick
    assert res.stop_reason.startswith("pre-scan fault: controller error") and res.stop_code == CODE_HAS_ERROR
    assert "set_position" not in names(arm)


def test_prescan_refused_pose_is_skipped_and_fault_raises():
    class Arm:
        def __init__(self, codes):
            self.codes, self.n = list(codes), 0

        def move_joint_space_to_pose_mm(self, *a, **kw):
            self.n += 1
            return self.codes.pop(0) if self.codes else 0

        def get_err_warn_code(self):
            return 0, [0, 0]

        def recover(self):
            self.recovered = True
    import numpy as np
    model = Mock()
    model.pixels_to_world.return_value = np.zeros((0, 3))
    cap = lambda: {"distance_to_image_plane": np.zeros((6, 6))}   # noqa: E731
    a = Arm([CODE_JOINT_LIMIT])
    ps = TP.WristPrescan(a, cap, model, (0.5, 0.0), 0.2, n_poses=3)
    ps()
    assert ps.poses_failed == 1 and ps.poses_ok == 2 and a.n == 3
    a = Arm([0, CODE_EMERGENCY_STOP])
    ps = TP.WristPrescan(a, cap, model, (0.5, 0.0), 0.2, n_poses=3, park_mm=(0, -330, 350))
    with pytest.raises(MO.ControllerError):
        ps()
    assert a.n == 2                                         # stopped at the fault: no third pose, no park
    a = Arm([1])
    ps = TP.WristPrescan(a, cap, model, (0.5, 0.0), 0.2, n_poses=3, auto_recover=True)
    ps()
    assert a.recovered and ps.poses_failed == 1 and a.n == 3


# --- reviewer cases from other findings that this policy also settles ----------------------------------------------

def test_failed_release_no_stack_credit(arm):
    """test_grip_routing_v1: a release that returns a fault code (-1) is a fault: no stack record, no 'released'."""
    events, tops = [], {}
    vacuum = arm.set_vacuum_gripper
    arm.set_vacuum_gripper = lambda on, **kw: vacuum(on, **kw) if on else -1
    r = pick(arm, SortSettings(guard_hook=lambda key, info: events.append(key)), stack_tops=tops)
    assert not r.ok and r.stopped and not tops and 'released' not in events


def test_unguarded_rejected_setdown(arm):
    """test_grip_routing_v1: a set-down refused at both yaws keeps the phone on the cup (no release from above)."""
    move = arm.set_position

    def reject(**kw):
        if arm.vacuum_on and kw['z'] < 30:
            return -6
        return move(**kw)
    arm.set_position = reject
    r = pick(arm)
    assert arm.vacuum_on and not r.ok and r.stopped and r.refused_code == -6
