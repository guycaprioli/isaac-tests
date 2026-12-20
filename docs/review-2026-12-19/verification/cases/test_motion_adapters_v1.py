"""Hover, cleanup and motion adapters for isaac-tests 14ce60e.

From the project root, run python -m pytest -q ../verification/cases/test_motion_adapters_v1.py
Offline review cases use mocks and fake hardware. Failing assertions record
missing safeguards at the reviewed revision.
"""
from unittest.mock import Mock

import pytest

from cell import geometry as G
from cell.arm import CODE_HAS_ERROR, CODE_JOINT_LIMIT, CODE_EMERGENCY_STOP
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


@pytest.mark.parametrize('code', [CODE_JOINT_LIMIT, CODE_EMERGENCY_STOP])
def test_no_descent_without_hover(arm, code):
    arm.move_joint_space_to_pose_mm = lambda *args, **kw: code
    r = pick(arm)
    assert not any(k == 'set_position' for k, v in arm.calls), r


def test_cleanup_stops_on_controller_error(arm):
    per = Mock()
    per.find_phones.return_value = per.pick_order.return_value = []
    arm.move_joint_space_to_pose_mm = Mock(return_value=CODE_HAS_ERROR)
    settings = SortSettings(cleanup=True, cleanup_always=True, park_mm=None, auto_recover=False)
    sort_pile(arm, per, G.drop_zones(), settings, scan_frame=lambda: [], log=lambda _: None)
    assert arm.move_joint_space_to_pose_mm.call_count == 1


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
