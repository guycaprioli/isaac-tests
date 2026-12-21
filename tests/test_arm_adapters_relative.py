"""Adapter contract for relative moves and move results (issue #74, review finding 5 / B2).

The first three cases are the reviewer's (docs/review-2026-12-19/verification/cases/
test_motion_adapters_v1.py), adapted; the rest extend them. All offline: mocked clients, a dry-run
RealArm over FakeArm, no viam-server, no controller, no GPU.

Contract: omitted relative fields are zero deltas; the resolved absolute target is validated
before dispatch; a non-finite value is refused before anything is read or sent; an explicit False
from the motion service is a failure, None from the arm API is success.
"""
import concurrent.futures
import math
from unittest.mock import Mock

import pytest

from cell.arm import (CODE_HAS_ERROR, CODE_JOINT_LIMIT, CODE_NOT_READY, CODE_OK, CODE_PARAM_ERROR, CODE_TCP_LIMIT,
                      resolve_joint_target, resolve_pose_target)
from cell.arm_real import RealArm
from cell.arm_viam import ViamArm

CUR = [400.0, 20.0, 100.0, 180.0, 0.0, 10.0]


# ----- the helpers ----------------------------------------------------------------------------
def test_resolve_pose_relative_and_absolute():
    assert resolve_pose_target(CUR, (None, None, -5, None, None, None), True) == (CODE_OK, [400, 20, 95, 180, 0, 10])
    assert resolve_pose_target(CUR, (None, None, 95, None, None, None), False) == (CODE_OK, [400, 20, 95, 180, 0, 10])
    assert resolve_pose_target(CUR, (1, 2, 3, 4, 5, 6), True) == (CODE_OK, [401, 22, 103, 184, 5, 16])
    assert resolve_pose_target(CUR, (None, None, float("nan"), None, None, None), True)[0] == CODE_PARAM_ERROR
    assert resolve_pose_target(CUR, (None, None, "5", None, None, None), False)[0] == CODE_PARAM_ERROR
    assert resolve_pose_target(CUR, (None, None, True, None, None, None), True)[0] == CODE_PARAM_ERROR
    assert resolve_pose_target([0.0] * 5, (None,) * 6, True)[0] == CODE_NOT_READY
    assert resolve_pose_target([math.nan] * 6, (None,) * 6, True)[0] == CODE_NOT_READY


def test_resolve_joint_target():
    q = [0.0, 10.0, 20.0, 0.0, 30.0, 0.0]
    assert resolve_joint_target(q, 2, 5.0, True) == (CODE_OK, [0, 15, 20, 0, 30, 0])
    assert resolve_joint_target(q, 2, 5.0, False) == (CODE_OK, [0, 5, 20, 0, 30, 0])
    assert resolve_joint_target(q, None, [1] * 6, True) == (CODE_OK, [1, 11, 21, 1, 31, 1])
    assert resolve_joint_target(q, None, [1] * 5, True)[0] == CODE_PARAM_ERROR
    assert resolve_joint_target(q, 7, 1.0, True)[0] == CODE_PARAM_ERROR
    assert resolve_joint_target(q, 2, None, True)[0] == CODE_PARAM_ERROR
    assert resolve_joint_target(q, None, [0, 0, math.inf, 0, 0, 0], True)[0] == CODE_PARAM_ERROR


# ----- RealArm (dry run) ----------------------------------------------------------------------
def test_real_relative_joint_rejects_nonfinite():
    a = RealArm(dry_run=True)
    a._send = Mock(return_value=0)
    assert a.set_servo_angle(servo_id=2, angle=float("nan"), relative=True) == CODE_PARAM_ERROR
    a._send.assert_not_called()


@pytest.mark.parametrize("servo_id, angle", [(2, math.inf), (2, None), (None, [0, 0, math.nan, 0, 0, 0]),
                                             (None, [0, 0, 0]), (None, None), (9, 1.0)])
def test_real_relative_joint_rejects_malformed(servo_id, angle):
    a = RealArm(dry_run=True)
    a._send = Mock(return_value=0)
    assert a.set_servo_angle(servo_id=servo_id, angle=angle, relative=True) == CODE_PARAM_ERROR
    a._send.assert_not_called()


def ready_real():
    a = RealArm("192.0.2.10", dry_run=True)
    a.motion_enable(True); a.set_mode(0); a.set_state(0)
    return a


def test_real_relative_joint_limit_after_resolving():
    a = ready_real()
    assert a.set_servo_angle(angle=[0, 0, 0, 0, 0, 0], wait=True) == CODE_OK
    a.calls.clear()
    # joint 1 of the 850 stops at +-360: a 300 deg delta from 100 deg resolves to 400
    assert a.set_servo_angle(servo_id=1, angle=100.0, relative=True, wait=True) == CODE_OK
    a.calls.clear()
    assert a.set_servo_angle(servo_id=1, angle=300.0, relative=True, wait=True) == CODE_JOINT_LIMIT
    assert [k for k, _ in a.calls] == ["get_servo_angle"]               # read, never sent


def test_real_relative_joint_valid_is_sent_as_asked():
    a = ready_real()
    assert a.set_servo_angle(servo_id=2, angle=5.0, relative=True, wait=True) == CODE_OK
    name, kw = a.calls[-1]
    assert name == "set_servo_angle" and kw["relative"] is True and kw["angle"] == 5.0


def test_real_relative_pose_checks_the_resolved_target():
    a = ready_real()
    a.set_ceiling(None)          # this case is the 850's TCP envelope (-6 above 1300 mm), which lies over the quad ceiling (#66)
    assert a.move_to_pose_mm(400, 0, 1200) == CODE_OK
    a.calls.clear()
    assert a.set_position(z=200, relative=True, wait=True) == CODE_TCP_LIMIT    # 1400 > 1300
    assert [k for k, _ in a.calls] == ["get_position"]
    a._send = Mock(return_value=0)
    assert a.set_position(z=math.inf, relative=True) == CODE_PARAM_ERROR
    assert a.set_position(z=None, roll=math.nan, relative=True) == CODE_PARAM_ERROR
    a._send.assert_not_called()


# ----- ViamArm (mocked self, as the reviewer's cases) ------------------------------------------
def viam_self(move_result=None):
    a = Mock()
    a.connected.return_value = True
    a.get_position.return_value = 0, list(CUR)
    a.check_pose_args = ViamArm.check_pose_args
    a.check_joint_args = ViamArm.check_joint_args
    a.check_ceiling_poses.return_value = CODE_OK          # the ceiling (issue #66) has its own tests in test_arm_ceiling.py
    a.check_ceiling_joints.return_value = CODE_OK
    a._do.return_value = move_result
    return a


def test_viam_relative_keeps_unspecified_axes():
    a = viam_self()
    assert ViamArm.set_position(a, z=-5, relative=True) == 0
    a._pose_from_tcp.assert_called_once_with([400, 20, 95, 180, 0, 10])


def test_viam_relative_all_fields():
    a = viam_self()
    assert ViamArm.set_position(a, x=1, y=-2, z=3, roll=-4, pitch=5, yaw=-6, relative=True) == 0
    a._pose_from_tcp.assert_called_once_with([401, 18, 103, 176, 5, 4])


def test_viam_relative_only_yaw():
    a = viam_self()
    assert ViamArm.set_position(a, yaw=15, relative=True) == 0
    a._pose_from_tcp.assert_called_once_with([400, 20, 100, 180, 0, 25])


def test_viam_absolute_unchanged():
    a = viam_self()
    assert ViamArm.set_position(a, z=95) == 0
    a._pose_from_tcp.assert_called_once_with([400, 20, 95, 180, 0, 10])


def test_viam_false_move_response():
    a = viam_self(move_result=False)          # MotionClient.move returns response.success
    assert ViamArm.set_position(a, z=95, wait=True) == CODE_HAS_ERROR
    assert "success=False" in a.last_error


def test_viam_none_move_response_is_success():
    assert ViamArm.set_position(viam_self(move_result=None), z=95, wait=True) == CODE_OK
    assert ViamArm.set_position(viam_self(move_result=True), z=95, wait=True) == CODE_OK


def test_viam_relative_nonfinite_refused_before_read():
    a = viam_self()
    assert ViamArm.set_position(a, z=math.nan, relative=True) == CODE_PARAM_ERROR
    a.get_position.assert_not_called()
    a._do.assert_not_called()


def test_viam_relative_limit_after_resolving():
    a = viam_self()
    assert ViamArm.set_position(a, x=700, relative=True) == CODE_TCP_LIMIT         # 1100 > 1000
    a._do.assert_not_called()


def test_viam_relative_joint_refusals():
    a = viam_self()
    a.get_servo_angle.return_value = 0, [350.0, 0, 0, 0, 0, 0]
    assert ViamArm.set_servo_angle(a, servo_id=2, angle=math.nan, relative=True) == CODE_PARAM_ERROR
    a.get_servo_angle.assert_not_called()
    assert ViamArm.set_servo_angle(a, servo_id=1, angle=20.0, relative=True) == CODE_JOINT_LIMIT   # 370
    a.get_servo_angle.return_value = 1, []
    assert ViamArm.set_servo_angle(a, servo_id=1, angle=1.0, relative=True) == 1                    # read failed
    a._do.assert_not_called()


# ----- the mirror shim ----------------------------------------------------------------------------
@pytest.fixture
def shim():
    pytest.importorskip("pxr")                # cell.arm_mirror imports pxr
    from cell.arm_mirror_viam import _ViamShim
    s = _ViamShim.__new__(_ViamShim)
    s.varm = Mock()
    s.varm.get_position.return_value = 0, list(CUR)
    s.varm.get_servo_angle.return_value = 0, [0.0, 10.0, -20.0, 0.0, 30.0, 0.0]
    s.varm.is_moving.return_value = False
    s._future, s.error_code, s.last_exception = None, 0, ""
    return s


def test_mirror_relative_keeps_unspecified_axes(shim):
    assert shim.set_position(z=-5, relative=True) == CODE_OK
    assert shim.varm.submit_tcp_move.call_args[0][0] == [400, 20, 95, 180, 0, 10]
    assert shim.set_position(yaw=15, relative=True) == CODE_OK
    assert shim.varm.submit_tcp_move.call_args[0][0] == [400, 20, 100, 180, 0, 25]
    assert shim.set_position(z=95) == CODE_OK
    assert shim.varm.submit_tcp_move.call_args[0][0] == [400, 20, 95, 180, 0, 10]


def test_mirror_refusals_before_submit(shim):
    assert shim.set_position(z=math.nan, relative=True) == CODE_PARAM_ERROR
    assert shim.set_position(x=700, relative=True) == CODE_TCP_LIMIT
    assert shim.set_servo_angle(servo_id=2, angle=math.inf, relative=True) == CODE_PARAM_ERROR
    assert shim.set_servo_angle(servo_id=1, angle=400.0, relative=True) == CODE_JOINT_LIMIT
    shim.varm.submit_tcp_move.assert_not_called()
    shim.varm.submit_joint_move.assert_not_called()


def test_mirror_relative_joint(shim):
    assert shim.set_servo_angle(servo_id=2, angle=5.0, relative=True) == CODE_OK
    assert shim.varm.submit_joint_move.call_args[0][0] == [0, 15, -20, 0, 30, 0]


def done_future(result=None, exc=None):
    f = concurrent.futures.Future()
    f.set_exception(exc) if exc is not None else f.set_result(result)
    return f


def test_mirror_false_move_is_an_error(shim):
    shim.varm.submit_tcp_move.return_value = done_future(False)
    assert shim.set_position(z=95) == CODE_OK                # submitted; the result comes later
    assert shim.get_is_moving() is False
    assert shim.error_code == CODE_HAS_ERROR and "success=False" in shim.last_exception


@pytest.mark.parametrize("result", [None, True])
def test_mirror_none_or_true_move_is_success(shim, result):
    shim.varm.submit_tcp_move.return_value = done_future(result)
    assert shim.set_position(z=95) == CODE_OK
    assert shim.get_is_moving() is False and shim.error_code == 0


def test_mirror_exception_still_an_error(shim):
    shim.varm.submit_tcp_move.return_value = done_future(exc=RuntimeError("no plan"))
    shim.set_position(z=95)
    shim.get_is_moving()
    assert shim.error_code == CODE_HAS_ERROR and "no plan" in shim.last_exception
