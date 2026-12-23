"""``RealArm``: the ``Arm`` contract over UFactory's ``XArmAPI`` (xarm-python-sdk).

A thin pass-through. The only logic here is the unit and range checks from
``cell.arm`` (so a bad call is refused before it reaches the controller) and
``dry_run=True``, which logs every call at INFO on the logger
``cell.arm_real`` and runs it against an in-memory ``FakeArm`` instead of the
SDK, so the program can be exercised before the arm arrives. In dry run the
SDK is never imported.

Untested against a real 850 until it is delivered; the SDK calls are the
documented ones (xarm-python-sdk 1.18.16, ``xarm/wrapper/xarm_api.py``).
"""
from __future__ import annotations

import logging
from typing import Any, List, Optional, Tuple

from cell.arm import (Arm, CODE_OK, CODE_NOT_CONNECTED, CODE_NOT_READY, N_JOINTS_850,
                      check_joint_request, resolve_joint_target, resolve_pose_target)
from cell.arm import DEFAULT_CEILING_Z_M  # noqa: F401  (the ceiling's default, issue #66; re-exported for callers)
from cell.arm_fake import FakeArm

log = logging.getLogger("cell.arm_real")


class RealArm(Arm):
    #: Never clear a controller error unattended on hardware (also in dry run, so the dry run
    #: exercises the policy the real arm will get). See cell.arm.Arm.auto_recover_allowed.
    auto_recover_allowed = False

    def __init__(self, port: Optional[str] = None, dry_run: bool = False, is_radian: bool = False,
                 do_not_open: bool = False, tool_length_mm: float = 0.0, **kwargs):
        """``port``: the controller's IP. ``dry_run``: log instead of send. ``tool_length_mm``: the
        flange-to-TCP distance along the tool axis (the controller's TCP offset), so the ceiling check
        (issue #66) also holds the flange under the ceiling; 0 checks the TCP alone.
        Other keyword arguments go to ``XArmAPI``."""
        if is_radian:
            raise ValueError("Arm works in degrees; is_radian must be False")
        self.port = port
        self.dry_run = dry_run
        self.tool_length_mm = float(tool_length_mm)
        # On hardware a joint move whose path height cannot be computed (the controller's FK did not answer) is
        # refused rather than let through; a dry run notes it once instead.
        self.ceiling_fail_closed = not dry_run
        self._resolved_pose = None
        self._resolved_cur_joints = None
        self.calls: List[Tuple[str, dict]] = []
        self._api = None
        self._shadow: Optional[FakeArm] = None
        if dry_run:
            self._shadow = FakeArm(port=port or "dry-run", do_not_open=do_not_open)
            self._shadow.ceiling_z_m = None      # the wrapper checks the ceiling; the stand-in controller does not refuse twice
            self._shadow.floor_z_m = None        # nor the floor (issue #118)
            log.info("RealArm dry run: no commands will be sent (port=%s)", port)
        else:
            from xarm.wrapper import XArmAPI   # imported here so dry runs need no SDK
            self._api = XArmAPI(port, is_radian=False, do_not_open=do_not_open, **kwargs)

    @property
    def api(self):
        """The underlying ``XArmAPI`` (None in dry run), for calls outside the contract."""
        return self._api

    @property
    def shadow(self) -> Optional[FakeArm]:
        """The ``FakeArm`` standing in for the controller in dry run (else None)."""
        return self._shadow

    def _send(self, name: str, *args, **kwargs) -> Any:
        self.calls.append((name, {"args": args, **kwargs}))
        if self.dry_run:
            log.info("dry run %s args=%s kwargs=%s", name, args, kwargs)
            return getattr(self._shadow, name)(*args, **kwargs)
        return getattr(self._api, name)(*args, **kwargs)

    # ----- connection, enable, mode, state ----------------------------------
    def connect(self, port: Optional[str] = None, **kwargs) -> None:
        if port is not None:
            self.port = port
        self._send("connect", port=port, **kwargs)

    def disconnect(self) -> None:
        self._send("disconnect")

    @property
    def connected(self) -> bool:
        return (self._shadow if self.dry_run else self._api).connected

    def motion_enable(self, enable: bool = True, servo_id: Optional[int] = None) -> int:
        return self._send("motion_enable", enable=enable, servo_id=servo_id)

    def set_mode(self, mode: int = 0, detection_param: int = 0) -> int:
        return self._send("set_mode", mode, detection_param)

    def set_state(self, state: int = 0) -> int:
        return self._send("set_state", state)

    def get_state(self) -> Tuple[int, int]:
        return self._send("get_state")

    def get_err_warn_code(self, show: bool = False, lang: str = "en") -> Tuple[int, List[int]]:
        return self._send("get_err_warn_code", show=show, lang=lang)

    def clean_error(self) -> int:
        return self._send("clean_error")

    def emergency_stop(self) -> None:
        self._send("emergency_stop")

    # ----- Cartesian motion --------------------------------------------------
    def set_position(self, x=None, y=None, z=None, roll=None, pitch=None, yaw=None, radius=None, speed=None,
                     mvacc=None, mvtime=None, relative=False, is_radian=None, wait=False, timeout=None, **kwargs) -> int:
        """Absolute: the given fields are range-checked as they are. Relative (issue #74): the
        deltas must be finite numbers (omitted ones are zero), then the current pose is read and the
        resolved absolute target is range-checked; the SDK still gets the relative request as
        asked. Nothing reaches the SDK when a check fails, the ceiling (issue #66) included."""
        self._resolved_pose = None
        if not relative:
            code = self.check_pose_args(x, y, z, roll, pitch, yaw, speed, mvacc, is_radian)
        else:
            code = self._check_relative_pose((x, y, z, roll, pitch, yaw), speed, mvacc, is_radian)
        if code == CODE_OK:
            code = self._ceiling_pose((x, y, z, roll, pitch, yaw), relative)
        if code != CODE_OK:
            log.error("set_position refused with code %d: x=%s y=%s z=%s roll=%s pitch=%s yaw=%s speed=%s mvacc=%s",
                      code, x, y, z, roll, pitch, yaw, speed, mvacc)
            return code
        return self._send("set_position", x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw, radius=radius,
                          speed=speed, mvacc=mvacc, mvtime=mvtime, relative=relative, is_radian=False,
                          wait=wait, timeout=timeout, **kwargs)

    def get_position(self, is_radian: Optional[bool] = None) -> Tuple[int, List[float]]:
        return self._send("get_position", is_radian=False)

    def _check_relative_pose(self, fields, speed, mvacc, is_radian) -> int:
        code = self.check_pose_args(None, None, None, None, None, None, speed, mvacc, is_radian)
        if code == CODE_OK:
            code, _ = resolve_pose_target([0.0] * 6, fields, True)       # finiteness before any read
        if code != CODE_OK:
            return code
        try:
            c, cur = self.get_position()
        except (TypeError, ValueError):
            return CODE_NOT_READY
        if c != CODE_OK:
            return c
        code, target = resolve_pose_target(cur, fields, True)
        self._resolved_pose = target if code == CODE_OK else None
        return code if code != CODE_OK else self.check_pose_args(*target, speed, mvacc, is_radian)

    # ----- the z ceiling (issue #66 layer 1) -----------------------------------
    def _ceiling_pose(self, fields, relative) -> int:
        """The resolved absolute TCP target against the ceiling, before the SDK gets the request. A relative target was
        resolved by _check_relative_pose; an absolute one with every field given needs no read, otherwise the current
        pose fills the omitted fields (the SDK keeps them)."""
        if self.pose_limits_off():                     # neither the ceiling nor the floor (issue #118) is set
            return CODE_OK
        if relative:
            target, self._resolved_pose = self._resolved_pose, None
            if target is None:
                return CODE_NOT_READY
        elif all(v is not None for v in fields):
            target = [float(v) for v in fields]
        else:
            try:
                c, cur = self.get_position()
            except (TypeError, ValueError):
                return CODE_NOT_READY
            if c != CODE_OK:
                return c
            code, target = resolve_pose_target(cur, fields, False)
            if code != CODE_OK:
                return code
        return self.check_ceiling_poses([target], "set_position")

    def _ceiling_joints(self, servo_id, angle, relative) -> int:
        """The joint path from the present angles to the resolved target against the ceiling (the controller's FK)."""
        if self.ceiling_z_m is None:
            return CODE_OK
        if not self.ceiling_can_check_joints() and not self.ceiling_fail_closed:
            return self.check_ceiling_joints(None, [0.0] * N_JOINTS_850, "set_servo_angle")     # notes once, passes
        cur, self._resolved_cur_joints = self._resolved_cur_joints, None
        if cur is None:
            try:
                c, cur = self.get_servo_angle()
            except (TypeError, ValueError):
                return CODE_NOT_READY
            if c != CODE_OK:
                return c
        code, target = resolve_joint_target(cur, servo_id, angle, relative, N_JOINTS_850)
        if code != CODE_OK:
            return code
        return self.check_ceiling_joints(list(cur)[:N_JOINTS_850], target, "set_servo_angle")

    def ceiling_can_check_joints(self) -> bool:
        if self.dry_run:
            return self._shadow is not None and self._shadow.fk_fn is not None
        return self._api is not None and hasattr(self._api, "get_forward_kinematics")

    def _fk_pose(self, q_deg):
        """The controller's forward kinematics (SDK get_forward_kinematics, a read): TCP pose, or None on an error code."""
        if self.dry_run:
            return self._shadow.fk_fn(q_deg)
        code, pose = self._api.get_forward_kinematics(list(q_deg), input_is_radian=False, return_is_radian=False)
        return list(pose)[:6] if code == CODE_OK else None

    def joint_path_top_mm(self, q0_deg, q1_deg):
        """The TCP and flange heights along the straight joint path, from the controller's FK every 5 degrees of the
        largest joint's travel (a round trip each; 2 degrees on a dry run's stub). TCP only: the links in between are
        bounded by the Viam slab (layer 2) and the controller's own boundary (layer 3, bench day #76)."""
        return self.sampled_path_top_mm(self._fk_pose, q0_deg, q1_deg, self.ceiling_tool_length_mm(),
                                        step_deg=2.0 if self.dry_run else 5.0)

    # ----- joint motion ------------------------------------------------------
    def set_servo_angle(self, servo_id=None, angle=None, speed=None, mvacc=None, mvtime=None, relative=False,
                        is_radian=None, wait=False, timeout=None, radius=None, **kwargs) -> int:
        """Absolute: shape, finiteness and limits of the request. Relative (issue #74): shape and
        finiteness of the deltas themselves (a NaN or inf is refused before anything is read or
        sent), then the current angles are read and the resolved absolute target is limit-checked;
        the SDK still gets the relative request as asked. The ceiling (issue #66) is checked on the
        joint path to the resolved target last."""
        self._resolved_cur_joints = None
        if not relative:
            code = self.check_joint_args(servo_id, angle, speed, mvacc, is_radian, N_JOINTS_850)
        else:
            code = self._check_relative_joints(servo_id, angle, speed, mvacc, is_radian)
        if code == CODE_OK:
            code = self._ceiling_joints(servo_id, angle, relative)
        if code != CODE_OK:
            log.error("set_servo_angle refused with code %d: servo_id=%s angle=%s speed=%s mvacc=%s",
                      code, servo_id, angle, speed, mvacc)
            return code
        return self._send("set_servo_angle", servo_id=servo_id, angle=angle, speed=speed, mvacc=mvacc,
                          mvtime=mvtime, relative=relative, is_radian=False, wait=wait, timeout=timeout,
                          radius=radius, **kwargs)

    def get_servo_angle(self, servo_id=None, is_radian=None, is_real=False) -> Tuple[int, Any]:
        return self._send("get_servo_angle", servo_id=servo_id, is_radian=False, is_real=is_real)

    def _check_relative_joints(self, servo_id, angle, speed, mvacc, is_radian) -> int:
        code = check_joint_request(servo_id, angle, N_JOINTS_850)
        if code == CODE_OK:            # speed, mvacc and is_radian, with a placeholder in range
            code = self.check_joint_args(None, [0.0] * N_JOINTS_850, speed, mvacc, is_radian, N_JOINTS_850)
        if code != CODE_OK:
            return code
        try:
            c, cur = self.get_servo_angle()
        except (TypeError, ValueError):
            return CODE_NOT_READY
        if c != CODE_OK:
            return c
        code, target = resolve_joint_target(cur, servo_id, angle, True, N_JOINTS_850)
        self._resolved_cur_joints = list(cur) if code == CODE_OK else None
        return code if code != CODE_OK else self.check_joint_args(None, target, speed, mvacc, is_radian, N_JOINTS_850)

    # ----- end effectors -----------------------------------------------------
    def set_vacuum_gripper(self, on, wait=False, timeout=3, delay_sec=None, sync=True, hardware_version=1) -> int:
        return self._send("set_vacuum_gripper", bool(on), wait=wait, timeout=timeout, delay_sec=delay_sec,
                          sync=sync, hardware_version=hardware_version)

    def get_vacuum_gripper(self, hardware_version=1) -> Tuple[int, int]:
        return self._send("get_vacuum_gripper", hardware_version=hardware_version)

    def set_gripper_enable(self, enable, **kwargs) -> int:
        return self._send("set_gripper_enable", bool(enable), **kwargs)

    def set_gripper_position(self, pos, wait=False, speed=None, auto_enable=False, timeout=None, **kwargs) -> int:
        return self._send("set_gripper_position", pos, wait=wait, speed=speed, auto_enable=auto_enable,
                          timeout=timeout, **kwargs)

    def get_gripper_position(self, **kwargs) -> Tuple[int, float]:
        return self._send("get_gripper_position", **kwargs)

    # ----- F/T sensor: plain pass-through to the SDK --------------------------
    def set_ft_sensor_enable(self, on_off) -> int:
        return self._send("set_ft_sensor_enable", 1 if on_off else 0)

    def set_ft_sensor_zero(self) -> int:
        return self._send("set_ft_sensor_zero")

    def get_ft_sensor_data(self, is_raw: bool = False) -> Tuple[int, List[float]]:
        if is_raw:
            return self._send("get_ft_sensor_data", is_raw=True)
        return self._send("get_ft_sensor_data")

    def get_joints_torque(self) -> Tuple[int, List[float]]:
        return self._send("get_joints_torque")

    def move_joint_space_to_pose_mm(self, x, y, z, tool_down=True, yaw_deg=0.0, speed_deg_s=None, mvacc_deg_s2=None,
                                    wait=True, timeout=None) -> int:
        """Joint-space transit through the controller's inverse kinematics (see cell.arm.Arm)."""
        from cell.arm import tool_down_rpy, CODE_OK
        if self.dry_run or self._api is None:
            return self.move_to_pose_mm(x, y, z, tool_down=tool_down, yaw_deg=yaw_deg, wait=wait, timeout=timeout)
        roll, pitch, yaw = tool_down_rpy(yaw_deg) if tool_down else self._api.get_position()[1][3:6]
        code = self.check_ceiling_poses([[x, y, z, roll, pitch, yaw]], "joint-space transit")
        if code != CODE_OK:
            return code
        code, angles = self._api.get_inverse_kinematics([x, y, z, roll, pitch, yaw], input_is_radian=False, return_is_radian=False)
        if code != CODE_OK:
            return code
        from cell.arm import nearest_branch
        c, cur = self._api.get_servo_angle()
        target = nearest_branch(angles[:6], cur[:6] if c == 0 else None, j1_cut=getattr(self, "j1_cut_deg", None))
        return self.set_servo_angle(angle=list(target), speed=speed_deg_s or 90.0, mvacc=mvacc_deg_s2 or 900.0,
                                    wait=wait, timeout=timeout)

    def inverse_kinematics(self, x, y, z, roll, pitch, yaw):
        """The controller's own IK (SDK get_inverse_kinematics, read only); none on a dry run."""
        from cell.arm import CODE_NOT_READY, CODE_OK
        if self.dry_run or self._api is None:
            return CODE_NOT_READY, None
        code, angles = self._api.get_inverse_kinematics([x, y, z, roll, pitch, yaw], input_is_radian=False, return_is_radian=False)
        return code, (list(angles[:6]) if code == CODE_OK else None)
