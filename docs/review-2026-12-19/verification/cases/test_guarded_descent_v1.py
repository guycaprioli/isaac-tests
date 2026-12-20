"""Guarded descent, force feedback and stopping for isaac-tests 14ce60e.

From the project root, run python -m pytest -q ../verification/cases/test_guarded_descent_v1.py
Offline review cases use mocks and fake hardware. Failing assertions record
missing safeguards at the reviewed revision.
"""
from unittest.mock import Mock

import pytest

from cell import geometry as G, guarded
from cell.arm import CODE_HAS_ERROR, STATE_MOVING
from cell.arm_fake import FakeArm
from cell.perception import Detection
from cell.sorting import SortSettings, pick_and_place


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


def test_stop_failure_prevents_press(arm):
    arm.move_to_pose_mm(400, 0, 60)
    arm.ft_fn = lambda a: [0, 0, -3 * max(0, 40 - a.get_position()[1][2]), 0, 0, 0]
    arm.set_state = Mock(return_value=CODE_HAS_ERROR)
    arm.calls.clear()
    result = guarded.guarded_descent(arm, 400, 0, 20, 0, press_mm=2)
    moves = [v['z'] for k, v in arm.calls if k == 'set_position']
    assert moves == [20], (moves, arm.set_state.call_args_list, result)
