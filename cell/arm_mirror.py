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

import logging
import math
import time
from typing import Any, List, Optional, Tuple

import numpy as np
from pxr import Gf

from cell.arm import (CODE_NOT_CONNECTED, CODE_OK, CODE_PARAM_ERROR, CODE_WAIT_FINISH_TIMEOUT, STATE_MOVING,
                      STATE_SLEEPING, STATE_STOPPED, N_JOINTS_850, resolve_joint_target, resolve_pose_target)
from cell.arm_sim import SimArm
from cell.replay import ReplayBuffer
from cell import ik


from cell.arm import nearest_branch  # shared with SimArm's oracle transits


class MirrorArm(SimArm):
    wall_clock = True
    MAX_STEP_DEG = 1.0        # per simulation frame: 60 deg/s of simulated motion, never a jump

    def __init__(self, app, stage, articulation, link_prim, ip: str = "127.0.0.1", tool_length: float = 0.20,
                 settle_tol_mm: float = 1.0, sim: bool = False, **sim_kwargs):
        from xarm.wrapper import XArmAPI
        # The mirror drives a controller: only a mirror told it is on the Docker simulator
        # (sim=True) lets the sorting loop clear controller errors by itself.
        self.auto_recover_allowed = bool(sim)
        self.api = None                 # before the base constructor, which may read properties
        self.mirroring = False
        self.max_mirror_error_deg = 0.0
        self.replay = ReplayBuffer(self.MAX_STEP_DEG)
        self.max_backlog_s = 0.0
        self.max_target_step_deg = 0.0
        self.last_ctrl_s = float("nan")     # the controller's own time for the last move (see _wait_controller)
        super().__init__(app, stage, articulation, link_prim, tool_length=tool_length, calibrate_zero=False, **sim_kwargs)
        self.ip = ip
        self.settle_tol_mm = settle_tol_mm
        self.api = XArmAPI(ip, is_radian=False, do_not_open=True, baud_checkset=False, check_joint_limit=False)

    # ----- the mirror -------------------------------------------------------------
    # Isaac steps slower than real time, so the controller's live angles cannot be copied
    # straight in: the model would lag, then slam to catch up and fling whatever the cup
    # holds. Instead every step records (wall time, angles) and applies the sample whose wall
    # time matches the elapsed *simulated* time, a faithful replay at simulation pace. The
    # buffer logic lives in cell.replay.ReplayBuffer (self.replay) so it can be tested alone.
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
                self.replay.push(now, self.sim_time, q)
            applied = self.replay.applied(self.sim_time, self.MAX_STEP_DEG)
            if applied is not None:
                self.max_target_step_deg = max(self.max_target_step_deg, self.replay.last_step_deg)
                self.arm.set_dof_position_targets(np.radians(applied)[None])
        super()._step()

    # The buffer's state under the names the latency probe (mirror-latency-v1.py) reads.
    @property
    def _samples(self):
        return self.replay.samples

    @_samples.setter
    def _samples(self, value):
        self.replay.samples = value

    @property
    def _replay_origin(self):
        return self.replay.origin

    @_replay_origin.setter
    def _replay_origin(self, value):
        self.replay.origin = value

    @property
    def _last_applied(self):
        return self.replay.last_applied

    @_last_applied.setter
    def _last_applied(self, value):
        self.replay.last_applied = value

    def replay_backlog_s(self) -> float:
        """How far the replay is behind the controller, in seconds of wall time."""
        if not self.mirroring:
            return 0.0
        return self.replay.backlog_s(self.sim_time)

    def replay_pending(self) -> bool:
        return self.replay.pending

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
        # Paused (state 3) the controller never answers set_tcp_offset and the SDK waits for ever
        # (seen after viam-server's module was stopped mid-connection): the motion state first.
        self.api.set_state(0)
        self.api.set_tcp_offset([0, 0, self.tool_length * 1000, 0, 0, 0])   # controller TCP = cup tip
        self.api.set_state(0)
        q = self._controller_angles()
        if q is not None:                                 # jump the model to the controller's pose
            self._teleport(np.radians(q))
        self.replay.reset(last_applied=q)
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
        """Step the sim until the controller reports the move finished (and, for a pose target,
        the TCP within settle_tol_mm of it), then let the replay catch up. `last_ctrl_s` is the
        wall time from the send to the controller's finish, without the catch-up: the number
        the real arm's cycle is made of (the catch-up is Isaac's, see area-4-motion.md)."""
        t0 = time.time()
        self.last_ctrl_s = float("nan")
        for _ in range(6):                                 # let the command take effect
            self._step()
        while True:
            self._step()
            code, state = self.api.get_state()
            err_code = self.api.error_code
            if err_code:
                self.last_ctrl_s = time.time() - t0
                return err_code
            moving = (state == STATE_MOVING) or bool(self.api.get_is_moving())
            if not moving:
                if target_mm is None:
                    self.last_ctrl_s = time.time() - t0
                    self._catch_up()
                    return CODE_OK
                c, pos = self.api.get_position()
                if c == 0 and math.dist(pos[:3], target_mm[:3]) <= self.settle_tol_mm:
                    self.last_ctrl_s = time.time() - t0
                    self._catch_up()
                    return CODE_OK
            if time.time() - t0 > timeout_s:
                self.last_ctrl_s = time.time() - t0
                return CODE_WAIT_FINISH_TIMEOUT

    def inverse_kinematics(self, x, y, z, roll, pitch, yaw):
        api = self.oracle if self.oracle is not None else self.api
        if api is None or not hasattr(api, "get_inverse_kinematics"):
            return -2, None
        code, angles = api.get_inverse_kinematics([x, y, z, roll, pitch, yaw], input_is_radian=False, return_is_radian=False)
        return code, (list(angles[:6]) if code == CODE_OK else None)

    def move_joint_space_to_pose_mm(self, x, y, z, tool_down=True, yaw_deg=0.0, speed_deg_s=None, mvacc_deg_s2=None,
                                    wait=True, timeout=None) -> int:
        from cell.arm import tool_down_rpy
        roll, pitch, yaw = tool_down_rpy(yaw_deg) if tool_down else (None, None, None)
        if roll is None:
            c, cur = self.api.get_position()
            roll, pitch, yaw = cur[3:6]
        code = self.check_ceiling_poses([[x, y, z, roll, pitch, yaw]], "joint-space transit")
        if code != CODE_OK:
            return code
        code, angles = self.api.get_inverse_kinematics([x, y, z, roll, pitch, yaw], input_is_radian=False, return_is_radian=False)
        if code != CODE_OK:
            return code
        c, cur = self.api.get_servo_angle()
        target = nearest_branch(angles[:6], cur[:6] if c == 0 else None, j1_cut=getattr(self, "j1_cut_deg", None))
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
        if not self.pose_limits_off():
            # issue #66: the resolved target against the ceiling (and the floor, issue #118) before the controller gets it
            code, ctarget = resolve_pose_target(start, (x, y, z, roll, pitch, yaw), relative) if c0 == 0 else (c0, None)
            if code != CODE_OK:
                return code
            code = self.check_ceiling_poses([ctarget], "set_position")
            if code != CODE_OK:
                return code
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
        if radius is not None and radius >= 0 and not wait:
            # The SDK's blended line (MoveArcLine): the controller runs it into the next command
            # it receives, so return at once; the next blocking move's wait covers both.
            for _ in range(2):
                self._step()
            self.moves.append({"kind": "tcp", "target": target, "sim_s": time.time() - t0, "pos_err_mm": float("nan"),
                               "ang_err_deg": 0.0, "code": code, "blend": True, "ctrl_s": float("nan")})
            return code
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
                           "ang_err_deg": self.max_target_step_deg, "code": code, "mirror_mm": mirror,
                           "ctrl_s": self.last_ctrl_s})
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
        if self.ceiling_z_m is not None:
            # issue #66: the planned joint path (the Isaac twin's links and tool) against the ceiling before sending
            c, cur = self.api.get_servo_angle()
            if c != CODE_OK:
                return c
            code, target = resolve_joint_target(cur, servo_id, angle, relative, N_JOINTS_850)
            if code != CODE_OK:
                return code
            code = self.check_ceiling_joints(cur[:N_JOINTS_850], target, "set_servo_angle")
            if code != CODE_OK:
                return code
        t0 = time.time()
        code = self.api.set_servo_angle(servo_id=servo_id, angle=angle, speed=speed, mvacc=mvacc, mvtime=mvtime,
                                        relative=relative, wait=False, **kwargs)
        if code != CODE_OK:
            return code
        code = self._wait_controller(None, timeout or 20.0)
        self.moves.append({"kind": "joint", "target": angle, "sim_s": time.time() - t0, "code": code,
                           "pos_err_mm": 0.0, "ang_err_deg": self.max_target_step_deg, "ctrl_s": self.last_ctrl_s})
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
        except Exception as exc:
            logging.getLogger(__name__).warning("MirrorArm.set_vacuum_gripper: the controller call failed (%s: %s); "
                                                "Isaac's cup is switched anyway", type(exc).__name__, exc)
        return super().set_vacuum_gripper(on, wait=wait, timeout=timeout, delay_sec=delay_sec, sync=sync,
                                          hardware_version=hardware_version)

    def run(self, seconds: float) -> None:
        t0 = time.time()
        while time.time() - t0 < seconds:
            self._step()
