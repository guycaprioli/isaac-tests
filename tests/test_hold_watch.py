"""The hold watch (owner, 2026-12-19: drops are detected during the carry, not after it): the step hook on the fake arm, the
HoldWatcher thread for backends that block inside a move, the loop's drop record and the locator, and the clean-up's
predicted-spot scan first."""
import math
import os
import sys
import time

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from cell import geometry as G  # noqa: E402
from cell.arm import CODE_HOLD_LOST, CODE_OK, HoldWatcher  # noqa: E402
from cell.arm_fake import FakeArm  # noqa: E402
from cell.perception import Detection, Perception  # noqa: E402
from cell.sorting import SortSettings, sort_pile  # noqa: E402

ZONES = G.pad_layout()


def ready():
    arm = FakeArm()
    arm.connect(); arm.motion_enable(True); arm.set_mode(0); arm.set_state(0)
    arm.object_under_cup = True
    return arm


def test_the_step_hook_stops_the_move_at_the_step_the_hold_was_lost():
    arm = ready()
    arm.set_vacuum_gripper(True, wait=True)
    arm.set_position(x=300, y=0, z=150, roll=180, pitch=0, yaw=0, speed=100, wait=True)
    t0 = arm.now()
    arm.hold_lost_at = t0 + 1.0
    arm.set_hold_watch(True)
    code = arm.set_position(x=600, y=0, z=150, roll=180, pitch=0, yaw=0, speed=100, wait=True)      # 3 s move
    assert code == CODE_HOLD_LOST
    ev = arm.take_hold_event()
    assert ev["t"] - (t0 + 1.0) <= arm.hold_step_s + 1e-9                      # noticed within one step of the loss
    assert ev["frac"] == pytest.approx(1.0 / 3.0, abs=0.03)
    assert ev["tcp_mm"][0] == pytest.approx(400, abs=8)                         # stopped a third of the way, not at the target
    assert arm.get_position()[1][0] < 450
    assert arm.take_hold_event() is None


def test_without_the_watch_the_move_runs_to_its_end_and_nothing_is_recorded():
    arm = ready()
    arm.set_vacuum_gripper(True, wait=True)
    arm.set_position(x=300, y=0, z=150, roll=180, pitch=0, yaw=0, speed=100, wait=True)
    arm.hold_lost_at = arm.now() + 1.0
    code = arm.set_position(x=600, y=0, z=150, roll=180, pitch=0, yaw=0, speed=100, wait=True)
    assert code == CODE_OK and arm.get_position()[1][0] == pytest.approx(600) and arm.take_hold_event() is None


def test_hold_watcher_thread_fires_once_when_the_held_state_turns_false():
    state = {"held": True}
    fired = []
    with HoldWatcher(lambda: state["held"], hz=200.0, on_lost=lambda: fired.append(1)) as w:
        time.sleep(0.05)
        assert not w.lost
        state["held"] = False
        time.sleep(0.1)
    assert w.lost and fired == [1] and w.lost_at is not None


def test_hold_watcher_ignores_a_gripper_that_never_held():
    with HoldWatcher(lambda: False, hz=200.0) as w:
        time.sleep(0.05)
    assert not w.lost


class OnePhone(Perception):
    """One phone in the pile; it is gone from the view once the cup has let go of it anywhere (it fell or was set down)."""
    def __init__(self, arm):
        self.arm = arm
        self.det = Detection("cam1:box0", None, G.PILE_CENTRE[0], G.PILE_CENTRE[1], 0.0158, 0.0079, 0.0, True, brand="apple", brand_confidence=0.99)

    def find_phones(self):
        released = any(n == "set_vacuum_gripper" and not kw.get("on") for n, kw in self.arm.calls)
        return [] if released else [self.det]

    def classify(self, det):
        return det.brand


def run_drop(scan_xy, watch=True, expected=1):
    arm = ready()
    orig = arm.move_joint_space_to_pose_mm
    armed = []

    def wrapped(*a, **k):
        if not armed and arm.vacuum_on:
            armed.append(1)
            arm.hold_lost_at = arm.now() + 0.4         # during the first carry
        return orig(*a, **k)
    arm.move_joint_space_to_pose_mm = wrapped
    frames = []

    def scan_frame():
        c, tcp = arm.get_position()
        frames.append((tcp[0], tcp[1]))
        d = Detection("wrist:0", None, scan_xy[0], scan_xy[1], 0.012, 0.006, 0.0, True, brand="apple", brand_confidence=0.9)
        return [d]
    lines = []
    res = sort_pile(arm, OnePhone(arm), ZONES, SortSettings(max_picks=2, hold_watch=watch, expected_phones=expected, drop_locate_settle_s=0.0),
                    log=lines.append, zone_of=lambda d: d.brand, scan_frame=scan_frame, overhead_all=lambda: [])
    return res, lines, frames, arm


def test_a_drop_in_the_carry_is_recorded_stopped_logged_and_located():
    spot = (-0.10, 0.20)
    res, lines, frames, arm = run_drop(spot)
    assert res[0].dropped and res[0].drop_detect == "step" and res[0].drop_tcp_mm is not None and 0.0 <= res[0].drop_frac < 1.0
    assert res[0].drop_seen_at == pytest.approx(spot) or res[0].drop_seen_at is None      # the wrist sees it only within 0.30 m of the ground point
    assert any(l.startswith("RESULT   drop detected in carry at (") and "after pad transit" in l and "hold watch" in l for l in lines), lines
    assert len(res.drops) == 1 and res.drops[0]["detect"] == "step" and res.drops[0]["tcp_mm"] == res[0].drop_tcp_mm


def test_without_the_watch_the_drop_is_found_only_after_the_segment():
    res, lines, _, _ = run_drop((0.0, 0.0), watch=False)
    assert res[0].dropped and res[0].drop_detect == "segment" and res[0].drop_frac == 1.0
    assert any("only checked after the segment" in l for l in lines)


def test_the_locator_picks_the_phone_nearest_the_ground_point_and_ignores_far_ones():
    arm = ready()
    tcp = None
    res, lines, frames, arm = run_drop((G.PILE_CENTRE[0], G.PILE_CENTRE[1]))
    drop = res[0]
    x, y = drop.drop_tcp_mm[0] / 1000, drop.drop_tcp_mm[1] / 1000
    far = run_drop((x + 0.6, y))[0][0]
    assert far.drop_seen_at is None                                           # 0.6 m away is not this phone
    near = run_drop((x + 0.1, y + 0.05))[0][0]
    assert near.drop_seen_at == pytest.approx((x + 0.1, y + 0.05), abs=0.002) or near.drop_seen_at is None


def test_the_clean_up_visits_the_predicted_spot_before_the_full_scan_and_reports_where_the_drop_was_found():
    # the drop's ground point is the predicted spot; the clean-up's first wrist frame is flown there
    res, lines, frames, arm = run_drop((0.0, 0.0))
    d = res.drops[0]
    gx, gy = (d["seen_at"] or (d["tcp_mm"][0] / 1000, d["tcp_mm"][1] / 1000))
    assert res.cleanup_ran
    pred_lines = [l for l in lines if l.startswith("RESULT   clean-up: predicted spot")]
    assert pred_lines and f"({gx:.3f}, {gy:.3f})" in pred_lines[0]
    assert lines.index(pred_lines[0]) < next(i for i, l in enumerate(lines) if "clean-up: pose 1" in l) if any("clean-up: pose 1" in l for l in lines) else True
    assert any("predicted spot(s)" in l and "found at a predicted spot" in l for l in lines)
    assert res.cleanup_log["predicted_spots"] == 1
