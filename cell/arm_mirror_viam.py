"""``ViamMirrorArm``: the Isaac mirror driven through Viam instead of the xArm SDK.

``MirrorArm`` sends every command to UFACTORY's controller and replays the
controller's joint angles in Isaac Sim at simulation pace. It talks to the
controller through an ``XArmAPI`` object held as ``self.api``. This class
swaps that object for ``_ViamShim``, which answers the same handful of calls
through ``ViamArm`` (gRPC to viam-server, which runs the ufactory module):

- angles, pose, state and errors are read through Viam;
- ``set_position`` / ``set_servo_angle`` with ``wait=False`` submit the
  Viam move on the SDK's event loop and return at once, so the mirror keeps
  stepping and polling while the controller moves; ``get_is_moving`` is true
  until the move's future is done and the arm reports still;
- there is no inverse-kinematics call in the Viam arm API, so a joint-space
  transit becomes ``move_to_position``: the module solves its own IK and
  runs a joint-interpolated move, which is what the transit wanted;
- approach, descend, lift, place and retreat go through Viam's motion service
  under a linear constraint (2 mm, 2 deg), which viam-motion-v1 measured as
  straight to the sampling and landing within 0.4 mm.
"""
from __future__ import annotations

import math
import time
from typing import Any, List, Optional, Tuple

import numpy as np

from cell.arm import (Arm, CODE_OK, CODE_HAS_ERROR, CODE_PARAM_ERROR, N_JOINTS_850, STATE_MOVING, STATE_SLEEPING,
                      check_joint_request, resolve_joint_target, resolve_pose_target, tool_down_rpy)
from cell.arm_mirror import MirrorArm
from cell.arm_viam import ViamArm


class _ViamShim:
    """The XArmAPI subset MirrorArm uses, over ViamArm."""

    def __init__(self, address: str, arm_name: str, tool_length_mm: float):
        self.varm = ViamArm(address=address, arm_name=arm_name, tool_length_mm=tool_length_mm)
        self._future = None
        self.error_code = 0
        self.last_exception = ""

    # connection
    def connect(self, ip=None):
        self.varm.connect(None)

    @property
    def connected(self) -> bool:
        return self.varm.connected()

    def disconnect(self):
        self.varm.disconnect()

    def set_tcp_offset(self, offset):        # ViamArm shifts flange <-> TCP itself
        return CODE_OK

    # enable / mode / state / errors
    def motion_enable(self, enable=True, servo_id=None):
        return self.varm.motion_enable(enable, servo_id)

    def set_mode(self, mode=0, detection_param=0):
        return self.varm.set_mode(mode, detection_param)

    def set_state(self, state=0):
        return self.varm.set_state(state)

    def get_state(self) -> Tuple[int, int]:
        return CODE_OK, STATE_MOVING if self.get_is_moving() else STATE_SLEEPING

    def get_is_moving(self) -> bool:
        if self._future is not None:
            if not self._future.done():
                return True
            exc = self._future.exception()
            result = None if exc is not None else self._future.result()
            self._future = None
            if exc is not None:
                self.last_exception = str(exc)
                self.error_code = CODE_HAS_ERROR
            elif result is False:              # MotionClient.move returns response.success; None (arm API moves) is success
                self.last_exception = "motion service move returned success=False"
                self.error_code = CODE_HAS_ERROR
        return self.varm.is_moving()

    def get_err_warn_code(self, show=False, lang="en"):
        code, codes = self.varm.get_err_warn_code()
        if self.error_code and not codes[0]:
            codes = [self.error_code, codes[1]]
        return code, codes

    def clean_error(self):
        if self._future is not None and not self._future.done():
            self._future.cancel()                # a move the module could not finish: drop it
        self._future = None
        self.error_code = 0
        self.last_exception = ""
        return self.varm.clean_error()

    def clean_warn(self):
        return CODE_OK

    def emergency_stop(self):
        self.varm.emergency_stop()

    # reads
    def get_position(self):
        return self.varm.get_position()

    def get_servo_angle(self, servo_id=None, is_real=False):
        return self.varm.get_servo_angle(servo_id)

    # non-blocking moves
    def set_position(self, x=None, y=None, z=None, roll=None, pitch=None, yaw=None, radius=None, speed=None,
                     mvacc=None, mvtime=None, relative=False, wait=False, **kwargs) -> int:
        """Submit a TCP move and return at once. Same contract as ViamArm.set_position: omitted
        relative fields are zero deltas, non-finite fields are refused before the pose is read,
        and the resolved absolute target is checked (Arm.check_pose_args) before it is submitted.
        A move whose future ends with False (the motion service's success flag) or an exception
        sets error_code, which MirrorArm's wait loop returns."""
        fields = (x, y, z, roll, pitch, yaw)
        bad, _ = resolve_pose_target([0.0] * 6, fields, relative)
        if bad == CODE_OK:
            bad = Arm.check_pose_args(None, None, None, None, None, None, speed, mvacc, kwargs.get("is_radian"))
        if bad != CODE_OK:
            self.last_exception = f"set_position refused ({bad}): {fields} relative={relative}"
            return bad
        c, cur = self.varm.get_position()
        if c != CODE_OK:
            return c
        bad, vals = resolve_pose_target(cur, fields, relative)
        if bad == CODE_OK:
            bad = Arm.check_pose_args(*vals, speed, mvacc, None)
        if bad != CODE_OK:
            self.last_exception = f"set_position refused ({bad}): target {vals} from {fields} relative={relative}"
            return bad
        try:
            # approach, descend, lift and retreat are straight lines through the motion service;
            # a transit (move_joint_space_to_pose_mm) passes transit=True and goes joint-interpolated
            self._future = self.varm.submit_tcp_move(vals, speed, mvacc, linear=not kwargs.get("transit", False))
        except Exception as exc:
            self.last_exception = str(exc)
            return CODE_HAS_ERROR
        return CODE_OK

    def set_servo_angle(self, servo_id=None, angle=None, speed=None, mvacc=None, mvtime=None, relative=False,
                        wait=False, **kwargs) -> int:
        """Submit a joint move and return at once: shape and finiteness checked before the angles
        are read, the resolved absolute target limit-checked before it is submitted."""
        bad = check_joint_request(servo_id, angle, N_JOINTS_850)
        if bad != CODE_OK:
            self.last_exception = f"set_servo_angle refused ({bad}): servo_id={servo_id} angle={angle} relative={relative}"
            return bad
        c, cur = self.varm.get_servo_angle()
        if c != CODE_OK:
            return c
        bad, target = resolve_joint_target(cur, servo_id, angle, relative, N_JOINTS_850)
        if bad == CODE_OK:
            bad = Arm.check_joint_args(None, target, speed, mvacc, None)
        if bad != CODE_OK:
            self.last_exception = f"set_servo_angle refused ({bad}): target {target} relative={relative}"
            return bad
        try:
            self._future = self.varm.submit_joint_move(target, speed, mvacc, direct=bool(kwargs.get("direct", False)))
        except Exception as exc:
            self.last_exception = str(exc)
            return CODE_HAS_ERROR
        return CODE_OK

    def set_vacuum_gripper(self, on, wait=False, **kwargs):
        return self.varm.set_vacuum_gripper(on, wait=False)


class ViamMirrorArm(MirrorArm):
    # The module streams servo targets (mode 1) at the joint speed asked for and the controller
    # trusts it; the controller's Cartesian limit in servo mode (error C60) trips at about
    # 1000 mm/s of flange speed, where its own planner (mode 0, the SDK path) would have slowed
    # down. viam-speed-v1 (results/area-4-motion.md): the loop's transits run 11 to 13 mm/s per
    # deg/s, so 60 deg/s peaks at 756 mm/s and never tripped (72 transits), 80 tripped once on
    # the widest planned path; the old 40 deg/s cap (set after 60 deg/s tripped in mirror-v2
    # pass 1, before the transits went through the motion service) was 3.05 s a transit against
    # 2.62 s. With an IK oracle attached (attach_ik_oracle, the controller through the xArm SDK
    # for inverse kinematics only) transits go as the module's direct (mode 0) joint moves at
    # the speed asked, which C60 never touches: 120 deg/s ran clean at 1.67 s a transit.
    MAX_TRANSIT_DEG_S = 60.0

    def __init__(self, app, stage, articulation, link_prim, address: str = "127.0.0.1:8080", arm_name: str = "arm850",
                 tool_length: float = 0.20, settle_tol_mm: float = 3.0, **kwargs):
        # settle_tol_mm 3 rather than the SDK mirror's 1: the module's move_to_position lands 1 to
        # 2 mm from the exact pose (its kinematic model against the controller's), and a 1 mm
        # tolerance turned an arrived move into a wait timeout.
        super().__init__(app, stage, articulation, link_prim, ip=address, tool_length=tool_length,
                         settle_tol_mm=settle_tol_mm, **kwargs)
        self.api = _ViamShim(address, arm_name, tool_length * 1000.0)

    def move_joint_space_to_pose_mm(self, x, y, z, tool_down=True, yaw_deg=0.0, speed_deg_s=None, mvacc_deg_s2=None,
                                    wait=True, timeout=None) -> int:
        """A transit. With an IK oracle attached: the controller's joint solution in the branch
        nearest the current joints (cell.arm.nearest_branch, no wrist half-turn), sent as the
        module's direct mode-0 joint move at the speed asked. Without one: a pose move, which
        the module plans and streams in servo mode, capped at MAX_TRANSIT_DEG_S."""
        if self.oracle is not None:
            from cell.arm import nearest_branch
            roll, pitch, yaw = tool_down_rpy(yaw_deg) if tool_down else self.api.get_position()[1][3:6]
            code = self.check_ceiling_poses([[x, y, z, roll, pitch, yaw]], "joint-space transit")
            if code != CODE_OK:
                return code
            code, angles = self.oracle.get_inverse_kinematics([x, y, z, roll, pitch, yaw], input_is_radian=False, return_is_radian=False)
            if code != CODE_OK:
                return code
            c, cur = self.api.get_servo_angle()
            target = nearest_branch(angles[:6], cur[:6] if c == 0 else None, allow_flip=False)
            return self.set_servo_angle(angle=[float(v) for v in target], speed=speed_deg_s or 90.0, mvacc=mvacc_deg_s2 or 900.0,
                                        wait=True, timeout=timeout, direct=True)
        roll, pitch, yaw = tool_down_rpy(yaw_deg) if tool_down else (None, None, None)
        # the module takes joint speed; the mirror's set_position maps mm/s -> deg/s by 0.15, so undo that
        sp = min(speed_deg_s or 90.0, self.MAX_TRANSIT_DEG_S) / 0.15
        acc = min(mvacc_deg_s2 or 900.0, 600.0) / 0.15
        return self.set_position(x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw, speed=min(sp, 1000.0), mvacc=min(acc, 50000.0),
                                 wait=True, timeout=timeout, transit=True)

    def last_exception(self) -> str:
        return self.api.last_exception
