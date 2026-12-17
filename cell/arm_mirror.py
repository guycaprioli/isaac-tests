"""MirrorArm: UFACTORY's controller (Docker simulator or the real 850) does the
motion; Isaac Sim follows its reported joint angles and provides physics, the
suction cup and the cameras.

Commands go to the controller through xarm-python-sdk exactly as RealArm sends
them. Every simulation step copies the controller's live joint angles into the
Isaac arm's drive targets, so the model moves as the controller says it does.
A blocking move is sent with wait=False and the simulation is stepped until the
controller reports the move finished. The suction cup is Isaac's surface
gripper (as in SimArm); the vacuum command is also forwarded to the controller.
Times are wall-clock, since the controller runs in real time.
"""
from __future__ import annotations

import math
import time
from typing import Any, List, Optional, Tuple

import numpy as np
from pxr import Gf

from cell.arm import (CODE_NOT_CONNECTED, CODE_OK, CODE_PARAM_ERROR, CODE_WAIT_FINISH_TIMEOUT, STATE_MOVING,
                      STATE_SLEEPING, STATE_STOPPED)
from cell.arm_sim import SimArm
from cell import ik


class MirrorArm(SimArm):
    wall_clock = True

    def __init__(self, app, stage, articulation, link_prim, ip: str = "127.0.0.1", tool_length: float = 0.20,
                 settle_tol_mm: float = 1.0, **sim_kwargs):
        from xarm.wrapper import XArmAPI
        self.api = None                 # before the base constructor, which may read properties
        self.mirroring = False
        self.max_mirror_error_deg = 0.0
        super().__init__(app, stage, articulation, link_prim, tool_length=tool_length, calibrate_zero=False, **sim_kwargs)
        self.ip = ip
        self.settle_tol_mm = settle_tol_mm
        self.api = XArmAPI(ip, is_radian=False, do_not_open=True, baud_checkset=False, check_joint_limit=False)

    # ----- the mirror -------------------------------------------------------------
    def _step(self):
        if self.mirroring:
            q = self.api.angles
            if q is not None and len(q) >= 6:
                target = np.radians(np.asarray(q[:6], dtype=float))
                self.arm.set_dof_position_targets(target[None])
        super()._step()

    def mirror_error_deg(self) -> float:
        q = self.api.angles
        if q is None:
            return float("nan")
        return float(np.max(np.abs(np.degrees(self._q()) - np.asarray(q[:6], dtype=float))))

    def isaac_tcp_mm(self) -> List[float]:
        p, R = self._tcp()
        return [p[0] * 1000, p[1] * 1000, p[2] * 1000]

    # ----- connection and controller state -------------------------------------------
    def connect(self, port: Optional[str] = None, **kwargs) -> None:
        self.api.connect(port or self.ip)
        self._connected = bool(self.api.connected)
        self.api.set_tcp_offset([0, 0, self.tool_length * 1000, 0, 0, 0])   # controller TCP = cup tip
        self.api.set_state(0)
        self.mirroring = True
        q = self.api.angles
        if q is not None and len(q) >= 6:                 # jump the model to the controller's pose
            self._teleport(np.radians(np.asarray(q[:6], dtype=float)))
        for _ in range(10):
            self._step()

    def disconnect(self) -> None:
        self.mirroring = False
        self.api.disconnect()
        self._connected = False

    @property
    def connected(self) -> bool:
        return bool(self.api is not None and self.api.connected)

    def motion_enable(self, enable: bool = True, servo_id: Optional[int] = None) -> int:
        return self.api.motion_enable(enable=enable, servo_id=servo_id)

    def set_mode(self, mode: int = 0, detection_param: int = 0) -> int:
        return self.api.set_mode(mode, detection_param=detection_param)

    def set_state(self, state: int = 0) -> int:
        return self.api.set_state(state)

    def get_state(self) -> Tuple[int, int]:
        return self.api.get_state()

    def get_err_warn_code(self, show: bool = False, lang: str = "en") -> Tuple[int, List[int]]:
        return self.api.get_err_warn_code(show=show, lang=lang)

    def clean_error(self) -> int:
        return self.api.clean_error()

    def emergency_stop(self) -> None:
        self.api.emergency_stop()
        if self.gripper is not None:
            self.gripper.apply_gripper_action([-0.5])
        self._vacuum_on = False

    # ----- motion: send, then step the sim until the controller is done --------------
    def _wait_controller(self, target_mm: Optional[List[float]], timeout_s: float) -> int:
        t0 = time.time()
        for _ in range(6):                                 # let the command take effect
            self._step()
        while True:
            self._step()
            code, state = self.api.get_state()
            err_code = self.api.error_code
            if err_code:
                return err_code
            moving = (state == STATE_MOVING) or bool(self.api.get_is_moving())
            if not moving:
                if target_mm is None:
                    return CODE_OK
                c, pos = self.api.get_position()
                if c == 0 and math.dist(pos[:3], target_mm[:3]) <= self.settle_tol_mm:
                    return CODE_OK
            if time.time() - t0 > timeout_s:
                return CODE_WAIT_FINISH_TIMEOUT

    def set_position(self, x=None, y=None, z=None, roll=None, pitch=None, yaw=None, radius=None, speed=None,
                     mvacc=None, mvtime=None, relative=False, is_radian=None, wait=False, timeout=None, **kwargs) -> int:
        self._record("set_position", x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw, speed=speed, mvacc=mvacc, relative=relative, wait=wait)
        code = self.check_pose_args(x, y, z, roll, pitch, yaw, speed, mvacc, is_radian)
        if code != CODE_OK:
            return code
        t0 = time.time()
        c0, start = self.api.get_position()
        code = self.api.set_position(x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw, radius=radius, speed=speed,
                                     mvacc=mvacc, mvtime=mvtime, relative=relative, wait=False, **kwargs)
        if code != CODE_OK:
            self.moves.append({"kind": "tcp", "target": [x, y, z, roll, pitch, yaw], "sim_s": 0.0, "code": code,
                               "pos_err_mm": float("nan"), "ang_err_deg": float("nan")})
            return code
        target = list(start) if c0 == 0 else [0.0] * 6
        for i, v in enumerate((x, y, z, roll, pitch, yaw)):
            if v is not None:
                target[i] = (target[i] + v) if relative else v
        dist = math.dist(target[:3], start[:3]) if c0 == 0 else 500.0
        sp = speed or self._last_tcp_speed
        budget = timeout if timeout else max(5.0, 3.0 * dist / max(sp, 1.0) + 5.0)
        code = self._wait_controller(target, budget)
        c, pos = self.api.get_position()
        err = math.dist(pos[:3], target[:3]) if c == 0 else float("nan")
        isaac = self.isaac_tcp_mm()
        mirror = math.dist(isaac, pos[:3]) if c == 0 else float("nan")
        self.max_mirror_error_deg = max(self.max_mirror_error_deg, self.mirror_error_deg())
        self.moves.append({"kind": "tcp", "target": target, "sim_s": time.time() - t0, "pos_err_mm": err,
                           "ang_err_deg": 0.0, "code": code, "mirror_mm": mirror})
        return code

    def get_position(self, is_radian=None) -> Tuple[int, List[float]]:
        if is_radian:
            return CODE_PARAM_ERROR, []
        return self.api.get_position()

    def set_servo_angle(self, servo_id=None, angle=None, speed=None, mvacc=None, mvtime=None, relative=False,
                        is_radian=None, wait=False, timeout=None, radius=None, **kwargs) -> int:
        self._record("set_servo_angle", servo_id=servo_id, angle=angle, speed=speed, mvacc=mvacc, relative=relative, wait=wait)
        code = self.check_joint_args(servo_id, angle, speed, mvacc, is_radian)
        if code != CODE_OK:
            return code
        t0 = time.time()
        code = self.api.set_servo_angle(servo_id=servo_id, angle=angle, speed=speed, mvacc=mvacc, mvtime=mvtime,
                                        relative=relative, wait=False, **kwargs)
        if code != CODE_OK:
            return code
        code = self._wait_controller(None, timeout or 20.0)
        self.moves.append({"kind": "joint", "target": angle, "sim_s": time.time() - t0, "code": code})
        return code

    def get_servo_angle(self, servo_id=None, is_radian=None, is_real=False) -> Tuple[int, Any]:
        if is_radian:
            return CODE_PARAM_ERROR, []
        return self.api.get_servo_angle(servo_id=servo_id, is_real=is_real)

    # ----- vacuum: Isaac's cup, and the controller is told too ------------------------
    def set_vacuum_gripper(self, on, wait=False, timeout=3, delay_sec=None, sync=True, hardware_version=1) -> int:
        try:
            self.api.set_vacuum_gripper(on, wait=False)
        except Exception:
            pass
        return super().set_vacuum_gripper(on, wait=wait, timeout=timeout, delay_sec=delay_sec, sync=sync,
                                          hardware_version=hardware_version)

    def run(self, seconds: float) -> None:
        t0 = time.time()
        while time.time() - t0 < seconds:
            self._step()
