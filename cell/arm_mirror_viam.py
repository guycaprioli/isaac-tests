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

from cell.arm import CODE_OK, CODE_HAS_ERROR, CODE_PARAM_ERROR, STATE_MOVING, STATE_SLEEPING, tool_down_rpy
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
            self._future = None
            if exc is not None:
                self.last_exception = str(exc)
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
        c, cur = self.varm.get_position()
        if c != CODE_OK:
            return c
        vals = [cur[i] if v is None else float(v) for i, v in enumerate((x, y, z, roll, pitch, yaw))]
        if relative:
            vals = [a + b for a, b in zip(cur, vals)]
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
        c, cur = self.varm.get_servo_angle()
        if c != CODE_OK:
            return c
        if servo_id is not None and servo_id != 8:
            target = list(cur); target[servo_id - 1] = (cur[servo_id - 1] if relative else 0.0) + float(angle)
        else:
            target = [float(a) + (q if relative else 0.0) for a, q in zip(angle, cur)]
        try:
            self._future = self.varm.submit_joint_move(target, speed, mvacc)
        except Exception as exc:
            self.last_exception = str(exc)
            return CODE_HAS_ERROR
        return CODE_OK

    def set_vacuum_gripper(self, on, wait=False, **kwargs):
        return self.varm.set_vacuum_gripper(on, wait=False)


class ViamMirrorArm(MirrorArm):
    # The module streams servo targets (mode 1) at the joint speed asked for and the controller
    # trusts it; a 60 deg/s transit with the arm at 0.7 m reach exceeds the controller's
    # Cartesian limit in servo mode (error C60), where the controller's own planner (mode 0,
    # used by the SDK path) would have slowed down. 30 deg/s passed every zone; 40 is the cap.
    MAX_TRANSIT_DEG_S = 40.0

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
        """Through Viam a pose move is already joint-interpolated to the module's own IK."""
        roll, pitch, yaw = tool_down_rpy(yaw_deg) if tool_down else (None, None, None)
        # the module takes joint speed; the mirror's set_position maps mm/s -> deg/s by 0.15, so undo that
        sp = min(speed_deg_s or 90.0, self.MAX_TRANSIT_DEG_S) / 0.15
        acc = min(mvacc_deg_s2 or 900.0, 600.0) / 0.15
        return self.set_position(x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw, speed=min(sp, 1000.0), mvacc=min(acc, 50000.0),
                                 wait=True, timeout=timeout, transit=True)

    def last_exception(self) -> str:
        return self.api.last_exception
