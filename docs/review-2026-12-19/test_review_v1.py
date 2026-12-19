"""Offline regression proposals for isaac-tests 14ce60e. Run from the repo root with
python -m pytest -q -p no:cacheprovider ../test_review_v1.py
Failures demonstrate expected safeguards missing at the reviewed revision.
No live clients. The bring-up module loads by path and never enters main().
"""
from dataclasses import replace
from pathlib import Path
import runpy
from unittest.mock import Mock

import pytest
from cell import geometry as G, guarded
from cell.arm import CODE_HAS_ERROR, CODE_JOINT_LIMIT, CODE_EMERGENCY_STOP, STATE_MOVING
from cell.arm_fake import FakeArm
from cell.arm_real import RealArm
from cell.arm_viam import ViamArm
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


def phone():
    return Detection('phone0', 'bravo', .5, 0., .008, .004, 0., True)


def pick(a, settings=None, **kwargs):
    return pick_and_place(a, phone(), G.drop_zones()['bravo'], 0., settings or SortSettings(), **kwargs)


def test_control_nominal(arm):
    tops = {}
    r = pick(arm, SortSettings(guarded_setdown=True), stack_tops=tops)
    assert r.ok and tops['bravo'] == .008 and not arm.vacuum_on


@pytest.mark.parametrize('bad', ['none', 'error_read', 'angle_read', 'enable', 'mode', 'state'])
def test_first_motion_preconditions(bad, monkeypatch):
    module = runpy.run_path(str(Path('real-v1.py')))
    monkeypatch.setattr(module['time'], 'sleep', lambda _: None)
    a = Mock()
    a.get_state.return_value = (0, 2)
    a.get_err_warn_code.return_value = (-1 if bad == 'error_read' else 0, [0, 0])
    q = [0.] * 6
    a.get_servo_angle.side_effect = lambda: (-1 if bad == 'angle_read' else 0, q.copy())
    a.motion_enable.return_value = int(bad == 'enable')
    a.set_mode.return_value = int(bad == 'mode')
    a.set_state.return_value = int(bad == 'state')
    a.get_position.return_value = (0, [0.] * 6)
    def send(**kw):
        q[0] = kw['angle']
        return 0
    a.set_servo_angle.side_effect = send
    module['do_move'](a, q.copy())
    assert a.set_servo_angle.call_count == (2 if bad == 'none' else 0)


@pytest.mark.parametrize('reading', [(-1, 4), (0, 3), (0, 4)])
def test_non_arrival_state(arm, reading):
    arm.move_to_pose_mm(400, 0, 100)
    arm.get_state = lambda: reading
    r = guarded.guarded_descent(arm, 400, 0, 80, 0)
    assert not r.reached, r


def test_sensor_loss_in_motion(arm):
    arm.move_to_pose_mm(400, 0, 100)
    read = arm.get_ft_sensor_data
    arm.get_ft_sensor_data = lambda: (-1, []) if arm.get_state()[1] == STATE_MOVING else read()
    r = guarded.guarded_descent(arm, 400, 0, 80, 0)
    assert not r.reached and r.z_stop_mm > 80, r


@pytest.mark.parametrize('fault', ['stall', 'rejected', 'state_read'])
def test_guarded_setdown_no_release_on_fault(arm, fault):
    original = arm.set_position
    off_at = []
    vacuum = arm.set_vacuum_gripper
    def log_vacuum(on, **kw):
        if not on:
            off_at.append(arm.get_position()[1][2])
        return vacuum(on, **kw)
    arm.set_vacuum_gripper = log_vacuum
    def move(**kw):
        if not kw['wait'] and arm.vacuum_on:
            if fault == 'rejected':
                return CODE_HAS_ERROR
            if fault == 'stall':
                arm.get_state = lambda: (0, STATE_MOVING)
                return 0
            arm.get_state = lambda: (-1, 4)
        return original(**kw)
    arm.set_position = move
    r = pick(arm, SortSettings(guarded_setdown=True))
    assert not off_at and not r.ok, (off_at, r)


def test_unknown_vacuum_state(arm):
    arm.get_vacuum_gripper = lambda: (-1, -1)
    r = pick(arm)
    assert arm.vacuum_on and not r.dropped, r


def test_failed_release_no_stack_credit(arm):
    events, tops = [], {}
    vacuum = arm.set_vacuum_gripper
    arm.set_vacuum_gripper = lambda on, **kw: vacuum(on, **kw) if on else -1
    r = pick(arm, SortSettings(guard_hook=lambda key, info: events.append(key)), stack_tops=tops)
    assert not r.ok and not tops and 'released' not in events, (r, tops, events, arm.vacuum_on)


@pytest.mark.parametrize('code', [CODE_JOINT_LIMIT, CODE_EMERGENCY_STOP])
def test_no_descent_without_hover(arm, code):
    arm.move_joint_space_to_pose_mm = lambda *args, **kw: code
    r = pick(arm)
    assert not any(k == 'set_position' for k, v in arm.calls), r


def test_wrist_lost_after_rehover(arm):
    first = replace(phone(), x=.55, wrist_seen=True, wrist_shift_mm=50.)
    looks = iter([first, replace(first, wrist_seen=False)])
    r = pick(arm, refine=lambda d: next(looks, replace(first, wrist_seen=False)))
    assert not any(k == 'set_vacuum_gripper' and v['on'] for k, v in arm.calls), r


def test_full_overflow_after_wrist_reroute(arm):
    zones = G.pad_layout()
    d = replace(phone(), brand='samsung', y=.4, x=0.)
    per = Mock()
    per.find_phones.return_value = per.pick_order.return_value = [d]
    stacks = {'apple':12, 'unknown':12}
    r = sort_pile(arm, per, zones, SortSettings(max_picks=1, max_stack=12, match_mm=25),
                  stacks=stacks, zone_of=lambda d: d.brand, live=lambda path: None,
                  refine=lambda d: replace(d, brand='apple', wrist_seen=True), log=lambda _: None)
    assert stacks['unknown'] <= 12, (r, stacks)


def test_real_relative_joint_rejects_nonfinite():
    a = RealArm(dry_run=True)
    a._send = Mock(return_value=0)
    a.set_servo_angle(servo_id=2, angle=float('nan'), relative=True)
    a._send.assert_not_called()


def test_viam_relative_keeps_unspecified_axes():
    a = Mock()
    a.connected.return_value = True
    a.get_position.return_value = 0, [400, 20, 100, 180, 0, 10]
    a.check_pose_args = ViamArm.check_pose_args
    assert ViamArm.set_position(a, z=-5, relative=True) == 0
    a._pose_from_tcp.assert_called_once_with([400, 20, 95, 180, 0, 10])


def test_viam_false_move_response():
    a = Mock()
    a.connected.return_value = True
    a.get_position.return_value = 0, [400, 20, 100, 180, 0, 10]
    a.check_pose_args = ViamArm.check_pose_args
    a._do.return_value = False   # MotionClient.move returns response.success
    assert ViamArm.set_position(a, z=95, wait=True) != 0


def test_stop_failure_prevents_press(arm):
    arm.move_to_pose_mm(400, 0, 60)
    arm.ft_fn = lambda a: [0, 0, -3 * max(0, 40 - a.get_position()[1][2]), 0, 0, 0]
    arm.set_state = Mock(return_value=CODE_HAS_ERROR)
    arm.calls.clear()
    result = guarded.guarded_descent(arm, 400, 0, 20, 0, press_mm=2)
    moves = [v['z'] for k, v in arm.calls if k == 'set_position']
    assert moves == [20], (moves, arm.set_state.call_args_list, result)


def test_cleanup_stops_on_controller_error(arm):
    per = Mock()
    per.find_phones.return_value = per.pick_order.return_value = []
    arm.move_joint_space_to_pose_mm = Mock(return_value=CODE_HAS_ERROR)
    settings = SortSettings(cleanup=True, cleanup_always=True, park_mm=None, auto_recover=False)
    sort_pile(arm, per, G.drop_zones(), settings, scan_frame=lambda: [], log=lambda _: None)
    assert arm.move_joint_space_to_pose_mm.call_count == 1


def test_unguarded_rejected_setdown(arm):
    move = arm.set_position
    def reject(**kw):
        if arm.vacuum_on and kw['z'] < 30:
            return -6
        return move(**kw)
    arm.set_position = reject
    r = pick(arm)
    assert arm.vacuum_on and not r.ok, r
