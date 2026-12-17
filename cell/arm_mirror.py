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


JOINT_LIMITS_DEG = [(-360, 360), (-132, 132), (-242, 3.5), (-360, 360), (-124, 124), (-360, 360)]


def nearest_branch(q, cur):
    """The IK's joint vector, or its wrist-flipped twin (J4 +-180, J5 negated, J6 +-180,
    the same pose), whichever is nearest the current joints, with J1, J4 and J6 unwrapped
    toward them. Keeps a transit from turning the wrist through a half turn."""
    q = np.asarray(q, dtype=float)
    if cur is None:
        return q
    cur = np.asarray(cur, dtype=float)

    def unwrap(v):
        v = v.copy()
        for j in (0, 3, 5):
            v[j] = cur[j] + (v[j] - cur[j] + 180.0) % 360.0 - 180.0
        return v

    def ok(v):
        return all(lo + 1 <= a <= hi - 1 for a, (lo, hi) in zip(v, JOINT_LIMITS_DEG))

    flip = q.copy()
    flip[3] += 180.0; flip[4] = -flip[4]; flip[5] += 180.0
    cands = [unwrap(q), unwrap(flip), q, flip]      # unwrapped first, raw as fallbacks
    cands = [v for v in cands if ok(v)] or [q]
    return min(cands, key=lambda v: float(np.max(np.abs(v - cur))))


class MirrorArm(SimArm):
    wall_clock = True
    MAX_STEP_DEG = 1.0        # per simulation frame: 60 deg/s of simulated motion, never a jump

    def __init__(self, app, stage, articulation, link_prim, ip: str = "127.0.0.1", tool_length: float = 0.20,
                 settle_tol_mm: float = 1.0, **sim_kwargs):
        from xarm.wrapper import XArmAPI
        self.api = None                 # before the base constructor, which may read properties
        self.mirroring = False
        self.max_mirror_error_deg = 0.0
        self._samples = []
        self._replay_origin = None
        self._last_applied = None
        self.max_backlog_s = 0.0
        self.max_target_step_deg = 0.0
        super().__init__(app, stage, articulation, link_prim, tool_length=tool_length, calibrate_zero=False, **sim_kwargs)
        self.ip = ip
        self.settle_tol_mm = settle_tol_mm
        self.api = XArmAPI(ip, is_radian=False, do_not_open=True, baud_checkset=False, check_joint_limit=False)

    # ----- the mirror -------------------------------------------------------------
    # Isaac steps slower than real time, so the controller's live angles cannot be copied
    # straight in: the model would lag, then slam to catch up and fling whatever the cup
    # holds. Instead every step records (wall time, angles) and applies the sample whose wall
    # time matches the elapsed *simulated* time, a faithful replay at simulation pace.
    def _controller_angles(self):
        """The controller's joint angles right now (degrees), polled synchronously: the SDK's
        background report only refreshes every 80 to 100 ms, a poll costs about 0.1 ms here."""
        c, q = self.api.get_servo_angle()        # is_real=True reads servo feedback the simulator leaves at zero
        if c == 0 and q is not None and len(q) >= 6:
            return np.asarray(q[:6], dtype=float)
        return None

    def _step(self):
        if self.mirroring:
            now = time.time()
            q = self._controller_angles()
            if q is not None:
                ref = self._samples[-1][1] if self._samples else self._last_applied
                if ref is not None:          # unwrap: a report crossing +-180 must not become a 360 deg jump
                    q = ref + (q - ref + 180.0) % 360.0 - 180.0
                # Only motion is recorded: a sample that repeats the last angles is dropped, so idle
                # time costs nothing; when the buffer is empty the replay clock re-anchors to now.
                if not self._samples:
                    if self._last_applied is None or np.max(np.abs(q - self._last_applied)) > 0.02:
                        self._replay_origin = (now, self.sim_time)
                        if self._last_applied is not None:   # ramp from where the model is, no jump
                            self._samples.append((now - 0.05, self._last_applied.copy()))
                        self._samples.append((now, q))
                elif np.max(np.abs(q - self._samples[-1][1])) > 0.02:
                    self._samples.append((now, q))
            if self._samples and self._replay_origin is not None:
                due = self._replay_origin[0] + (self.sim_time - self._replay_origin[1])
                while len(self._samples) > 1 and self._samples[1][0] <= due:
                    self._samples.pop(0)
                # Interpolate between the bracketing samples: the drive then sees a small target
                # change every frame instead of a 4 deg jump every few frames, which would hammer
                # whatever hangs on the cup.
                if len(self._samples) > 1 and self._samples[1][0] > self._samples[0][0]:
                    (t0, q0), (t1, q1) = self._samples[0], self._samples[1]
                    f = min(1.0, max(0.0, (due - t0) / (t1 - t0)))
                    applied = q0 + (q1 - q0) * f
                else:
                    applied = self._samples[0][1]
                if self._last_applied is not None:
                    # Hard rate limit on what the drives are asked to do, in degrees per frame.
                    delta = np.clip(applied - self._last_applied, -self.MAX_STEP_DEG, self.MAX_STEP_DEG)
                    applied = self._last_applied + delta
                    self.max_target_step_deg = max(self.max_target_step_deg, float(np.max(np.abs(delta))))
                self._last_applied = applied
                self.arm.set_dof_position_targets(np.radians(applied)[None])
                if len(self._samples) == 1 and self._samples[0][0] <= due:
                    self._samples.clear()            # drained: the next motion starts fresh
        super()._step()

    def replay_backlog_s(self) -> float:
        """How far the replay is behind the controller, in seconds of wall time."""
        if not self.mirroring or self._replay_origin is None or not self._samples:
            return 0.0
        due = self._replay_origin[0] + (self.sim_time - self._replay_origin[1])
        return max(0.0, self._samples[-1][0] - due)

    def replay_pending(self) -> bool:
        return bool(self._samples)

    def mirror_error_deg(self) -> float:
        q = self._controller_angles()
        if q is None:
            return float("nan")
        model = np.degrees(self._q())
        d = (model - q + 180.0) % 360.0 - 180.0
        return float(np.max(np.abs(d)))

    def isaac_tcp_mm(self) -> List[float]:
        p, R = self._tcp()
        return [p[0] * 1000, p[1] * 1000, p[2] * 1000]

    # ----- connection and controller state -------------------------------------------
    def connect(self, port: Optional[str] = None, **kwargs) -> None:
        if self.api is None:            # FakeArm's constructor auto-connects; the real connect comes later
            return
        self.api.connect(port or self.ip)
        self._connected = bool(self.api.connected)
        self.tune_drives()
        self.api.set_tcp_offset([0, 0, self.tool_length * 1000, 0, 0, 0])   # controller TCP = cup tip
        self.api.set_state(0)
        q = self._controller_angles()
        if q is not None:                                 # jump the model to the controller's pose
            self._teleport(np.radians(q))
            self._last_applied = q
        self._samples = []
        self._replay_origin = None
        self.mirroring = True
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
        code = self.api.clean_error()
        self.api.clean_warn()
        return code

    def emergency_stop(self) -> None:
        self.api.emergency_stop()
        if self.gripper is not None:
            self.gripper.apply_gripper_action([-0.5])
        self._vacuum_on = False

    # ----- motion: send, then step the sim until the controller is done --------------
    def _catch_up(self, tol_deg: float = 0.4, timeout_s: float = 20.0) -> None:
        """Step until the replay has drained and the model's joints are within tol_deg of
        the controller's, or stop improving (drive sag under gravity leaves a small residual)."""
        t0 = time.time()
        self.max_backlog_s = max(self.max_backlog_s, self.replay_backlog_s())
        best, stale = float("inf"), 0
        while time.time() - t0 < timeout_s:
            self._step()
            if self.replay_pending():
                continue
            err = self.mirror_error_deg()
            if err <= tol_deg:
                break
            if err < best - 0.02:
                best, stale = err, 0
            else:
                stale += 1
                if stale > 30:                       # half a second of simulated time without progress
                    break
        for _ in range(3):
            self._step()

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
                    self._catch_up()
                    return CODE_OK
                c, pos = self.api.get_position()
                if c == 0 and math.dist(pos[:3], target_mm[:3]) <= self.settle_tol_mm:
                    self._catch_up()
                    return CODE_OK
            if time.time() - t0 > timeout_s:
                return CODE_WAIT_FINISH_TIMEOUT

    def move_joint_space_to_pose_mm(self, x, y, z, tool_down=True, yaw_deg=0.0, speed_deg_s=None, mvacc_deg_s2=None,
                                    wait=True, timeout=None) -> int:
        from cell.arm import tool_down_rpy
        roll, pitch, yaw = tool_down_rpy(yaw_deg) if tool_down else (None, None, None)
        if roll is None:
            c, cur = self.api.get_position()
            roll, pitch, yaw = cur[3:6]
        code, angles = self.api.get_inverse_kinematics([x, y, z, roll, pitch, yaw], input_is_radian=False, return_is_radian=False)
        if code != CODE_OK:
            return code
        c, cur = self.api.get_servo_angle()
        target = nearest_branch(angles[:6], cur[:6] if c == 0 else None)
        return self.set_servo_angle(angle=list(target), speed=speed_deg_s or 90.0, mvacc=mvacc_deg_s2 or 900.0,
                                    wait=True, timeout=timeout)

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
                           "ang_err_deg": self.max_target_step_deg, "code": code, "mirror_mm": mirror})
        self.max_target_step_deg = 0.0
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
        self.moves.append({"kind": "joint", "target": angle, "sim_s": time.time() - t0, "code": code,
                           "pos_err_mm": 0.0, "ang_err_deg": self.max_target_step_deg})
        self.max_target_step_deg = 0.0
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
