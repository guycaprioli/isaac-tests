"""``FakeArm``: the ``Arm`` contract with its state in memory and no physics.

For unit tests and for running the sorting program without hardware or Isaac.
Joint angles and the TCP pose are stored independently (there is no
kinematics here); a Cartesian move changes the pose, a joint move changes
the angles. Motion takes time from a simple model, distance over speed, on a
clock that is virtual by default (``realtime=False``: ``wait=True`` returns at
once and the clock jumps) or real (``realtime=True``: ``wait=True`` sleeps).
Readiness, error and stop semantics follow the SDK:

* not connected: setters return ``CODE_NOT_CONNECTED``, getters ``(-1, ...)``;
* motors off, mode not 0 or state not 0: motion returns ``CODE_STATE_NOT_READY``;
* an error present (``inject_error``): motion returns ``CODE_HAS_ERROR`` until
  ``clean_error``, then ``motion_enable(True)`` and ``set_state(0)`` are needed;
* ``emergency_stop`` ends the move where it is and leaves state 4.

Test hooks: ``ft_fn`` / ``ft_reading`` (the F/T sensor stub: a callable of the arm, or a
fixed raw [Fx, Fy, Fz, Tx, Ty, Tz]; zero and enable as on the SDK), ``inject_error(code)``, ``object_under_cup`` (suction holds only
when True), ``jaw_stop_pulses`` (a finger close stops there, as on an object between
the pads; None closes fully), ``calls`` (every call with its arguments),
``clock``/``advance``.
"""
from __future__ import annotations

import math
import time
from typing import Any, List, Optional, Tuple

from cell.arm import (
    Arm, CODE_OK, CODE_HAS_ERROR, CODE_STATE_NOT_READY, CODE_PARAM_ERROR, CODE_SUCTION_CUP_TOUT,
    CODE_WAIT_FINISH_TIMEOUT, CODE_HOLD_LOST, CODE_NOT_CONNECTED, CODE_NOT_READY, CODE_EMERGENCY_STOP, STATE_MOTION, STATE_MOVING,
    STATE_SLEEPING, STATE_PAUSED, STATE_STOPPED, MODE_POSITION, VACUUM_OFF, VACUUM_ON_EMPTY,
    VACUUM_ON_HOLDING, DEFAULT_TCP_SPEED_MM_S, DEFAULT_TCP_ACC_MM_S2, DEFAULT_JOINT_SPEED_DEG_S,
    DEFAULT_JOINT_ACC_DEG_S2, N_JOINTS_850, TOOL_DOWN_ROLL, TOOL_DOWN_PITCH,
)

# The SDK's own initial pose: all joints zero, flange down (x3/base.py).
HOME_POSITION_MM_DEG = [201.5, 0.0, 140.5, TOOL_DOWN_ROLL, TOOL_DOWN_PITCH, 0.0]
GRIPPER_OPEN_PULSES = 850.0


class FakeArm(Arm):
    def __init__(self, port: Optional[str] = "fake", is_radian: bool = False, do_not_open: bool = False,
                 realtime: bool = False, n_joints: int = N_JOINTS_850, **kwargs):
        if is_radian:
            raise ValueError("Arm works in degrees; is_radian must be False")
        self.port = port
        self.realtime = realtime
        self.n_joints = n_joints
        self._clock = 0.0
        self._connected = False
        self._enabled = False
        self._mode = MODE_POSITION
        self._state = STATE_STOPPED      # the controller starts stopped; set_state(0) arms it
        self._error_code = 0
        self._warn_code = 0
        self._stopped_by_estop = False
        self._position = list(HOME_POSITION_MM_DEG)
        self._angles = [0.0] * n_joints
        self._target_position = list(self._position)
        self._target_angles = list(self._angles)
        self._move_start = 0.0
        self._move_end = 0.0
        self._start_position = list(self._position)
        self._start_angles = list(self._angles)
        self._last_tcp_speed = DEFAULT_TCP_SPEED_MM_S
        self._last_tcp_acc = DEFAULT_TCP_ACC_MM_S2
        self._last_joint_speed = DEFAULT_JOINT_SPEED_DEG_S
        self._last_joint_acc = DEFAULT_JOINT_ACC_DEG_S2
        self._vacuum_on = False
        self.object_under_cup = False
        self.hold_lost_at: Optional[float] = None     # test hook: the clock time at which the object comes off the cup
        self.hold_step_s = 0.05                       # the hold watch looks this often during a move
        self._gripper_enabled = False
        self._gripper_pos = GRIPPER_OPEN_PULSES
        self.jaw_stop_pulses = None
        # F/T sensor stub (tests): ft_fn(arm) -> [Fx..Tz] raw, or ft_reading, a fixed raw value.
        # Both None: no sensor (get_ft_sensor_data answers CODE_NOT_READY, as on an arm without one).
        self.ft_fn = None
        self.ft_reading = None
        self._ft_on = False
        self._ft_zero = [0.0] * 6
        # IK stub (tests): ik_fn(x, y, z, roll, pitch, yaw) -> (code, [j1..j6]); None: no IK (CODE_NOT_READY).
        self.ik_fn = None
        # FK stub (tests, issue #66): fk_fn([j1..j6]) -> TCP pose [x, y, z, roll, pitch, yaw]; with it the ceiling check
        # follows a joint move's path (joint_path_top_mm). None: no forward kinematics, joint paths are not checked.
        self.fk_fn = None
        self.calls: List[Tuple[str, dict]] = []
        if not do_not_open:
            self.connect()

    # ----- clock -------------------------------------------------------------
    def now(self) -> float:
        return time.monotonic() if self.realtime else self._clock

    def advance(self, seconds: float) -> None:
        """Move the virtual clock (or sleep, in realtime)."""
        if self.realtime:
            time.sleep(seconds)
        else:
            self._clock += seconds
        if self.hold_lost_at is not None and self.now() >= self.hold_lost_at:
            self.object_under_cup, self.hold_lost_at = False, None
        self._settle()

    def _settle(self) -> None:
        """Bring the stored pose/angles up to the clock."""
        t = self.now()
        if t >= self._move_end:
            frac = 1.0
        elif self._move_end > self._move_start:
            frac = (t - self._move_start) / (self._move_end - self._move_start)
        else:
            frac = 1.0
        self._position = [a + (b - a) * frac for a, b in zip(self._start_position, self._target_position)]
        self._angles = [a + (b - a) * frac for a, b in zip(self._start_angles, self._target_angles)]
        if frac >= 1.0 and self._state == STATE_MOVING:
            self._state = STATE_SLEEPING

    def _record(self, name: str, **kw) -> None:
        self.calls.append((name, kw))

    # ----- connection, enable, mode, state ----------------------------------
    def connect(self, port: Optional[str] = None, **kwargs) -> None:
        self._record("connect", port=port)
        if port is not None:
            self.port = port
        self._connected = True

    def disconnect(self) -> None:
        self._record("disconnect")
        self._connected = False

    @property
    def connected(self) -> bool:
        return self._connected

    @property
    def state(self) -> int:
        self._settle()
        return self._state

    @property
    def error_code(self) -> int:
        return self._error_code

    @property
    def has_error(self) -> bool:
        return self._error_code != 0

    def motion_enable(self, enable: bool = True, servo_id: Optional[int] = None) -> int:
        self._record("motion_enable", enable=enable, servo_id=servo_id)
        if not self._connected:
            return CODE_NOT_CONNECTED
        if self._error_code != 0:
            return CODE_HAS_ERROR
        self._enabled = bool(enable)
        return CODE_OK

    def set_mode(self, mode: int = 0, detection_param: int = 0) -> int:
        self._record("set_mode", mode=mode)
        if not self._connected:
            return CODE_NOT_CONNECTED
        if not isinstance(mode, int) or not 0 <= mode <= 7:
            return CODE_PARAM_ERROR
        self._mode = mode
        return CODE_OK

    def set_state(self, state: int = 0) -> int:
        self._record("set_state", state=state)
        if not self._connected:
            return CODE_NOT_CONNECTED
        if state not in (0, 3, 4, 6):
            return CODE_PARAM_ERROR
        self._settle()
        if state == STATE_MOTION:
            if self._error_code != 0:
                return CODE_HAS_ERROR
            self._stopped_by_estop = False
            self._state = STATE_MOVING if self.now() < self._move_end else STATE_SLEEPING
        elif state == 3:
            self._state = STATE_PAUSED
        else:
            self._abort_move()
            self._state = STATE_STOPPED
        return CODE_OK

    def get_state(self) -> Tuple[int, int]:
        if not self._connected:
            return CODE_NOT_CONNECTED, STATE_STOPPED
        return CODE_OK, self.state

    def get_err_warn_code(self, show: bool = False, lang: str = "en") -> Tuple[int, List[int]]:
        if not self._connected:
            return CODE_NOT_CONNECTED, [0, 0]
        return CODE_OK, [self._error_code, self._warn_code]

    def clean_error(self) -> int:
        self._record("clean_error")
        if not self._connected:
            return CODE_NOT_CONNECTED
        self._error_code = 0
        self._enabled = False          # as on the controller: re-enable after clearing
        self._state = STATE_STOPPED
        return CODE_OK

    def emergency_stop(self) -> None:
        self._record("emergency_stop")
        self._abort_move()
        self._state = STATE_STOPPED
        self._stopped_by_estop = True
        self._vacuum_on = False

    def inject_error(self, error_code: int, warn_code: int = 0) -> None:
        """Test hook: the controller reports an error (e.g. 22 collision)."""
        self._error_code = int(error_code)
        self._warn_code = int(warn_code)
        self._abort_move()
        self._state = STATE_STOPPED

    def _abort_move(self) -> None:
        self._settle()
        self._target_position = list(self._position)
        self._target_angles = list(self._angles)
        self._move_end = self.now()

    def _ready_code(self) -> int:
        if not self._connected:
            return CODE_NOT_CONNECTED
        if self._error_code != 0:
            return CODE_HAS_ERROR
        if not self._enabled or self._mode != MODE_POSITION or self.state not in (STATE_MOVING, STATE_SLEEPING):
            return CODE_STATE_NOT_READY
        return CODE_OK

    def _wait(self, timeout: Optional[float]) -> int:
        """Run the clock to the end of the move (or to the timeout)."""
        remaining = self._move_end - self.now()
        if self.hold_watch and self._vacuum_on and self.object_under_cup and remaining > 0:
            t_start, dur = self._move_start, max(self._move_end - self._move_start, 1e-9)
            while self.now() < self._move_end - 1e-9:
                self.advance(min(self.hold_step_s, self._move_end - self.now()))
                if not self.object_under_cup:                 # the hold watch: stop here, at the step the loss showed
                    self._settle()
                    self.hold_event = {"tcp_mm": list(self._position[:3]), "t": self.now(),
                                       "frac": min(1.0, (self.now() - t_start) / dur), "move": "move"}
                    self._abort_move()
                    return CODE_HOLD_LOST
            return CODE_OK
        if timeout is not None and timeout > 0 and remaining > timeout:
            self.advance(timeout)
            return CODE_WAIT_FINISH_TIMEOUT
        if remaining > 0:
            self.advance(remaining)
        if self._stopped_by_estop:
            return CODE_EMERGENCY_STOP
        return CODE_OK

    def _start_move(self, target_position, target_angles, duration: float) -> None:
        self._settle()                      # settle the old move before the targets change
        self._start_position = list(self._position)
        self._start_angles = list(self._angles)
        self._target_position = list(target_position)
        self._target_angles = list(target_angles)
        self._move_start = self.now()
        self._move_end = self._move_start + max(duration, 0.0)
        self._state = STATE_MOVING if duration > 0 else STATE_SLEEPING

    # ----- Cartesian motion --------------------------------------------------
    def set_position(self, x=None, y=None, z=None, roll=None, pitch=None, yaw=None, radius=None, speed=None,
                     mvacc=None, mvtime=None, relative=False, is_radian=None, wait=False, timeout=None, **kwargs) -> int:
        self._record("set_position", x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw, speed=speed, mvacc=mvacc,
                     relative=relative, wait=wait, radius=radius)
        code = self._ready_code()
        if code != CODE_OK:
            return code
        if self.state == STATE_MOVING and wait is False:
            # the SDK queues; the fake finishes the running move first
            self._wait(None)
        else:
            self._settle()
        code = self.check_pose_args(x, y, z, roll, pitch, yaw, speed, mvacc, is_radian)
        if code != CODE_OK:
            return code
        base = self._position if relative else [0.0] * 6
        target = list(self._target_position)
        for i, v in enumerate((x, y, z, roll, pitch, yaw)):
            if v is not None:
                target[i] = base[i] + float(v) if relative else float(v)
        # relative keeps the untouched fields where they are
        if relative:
            for i, v in enumerate((x, y, z, roll, pitch, yaw)):
                if v is None:
                    target[i] = self._position[i]
        if speed is not None:
            self._last_tcp_speed = float(speed)
        if mvacc is not None:
            self._last_tcp_acc = float(mvacc)
        code = self.check_ceiling_poses([target], "set_position")
        if code != CODE_OK:
            return code
        dist = math.dist(self._position[:3], target[:3])
        ang = max(abs((a - b + 180) % 360 - 180) for a, b in zip(self._position[3:], target[3:]))
        duration = max(dist / self._last_tcp_speed, ang / 90.0)   # orientation at a nominal 90 deg/s
        self._start_move(target, self._angles, duration)   # no kinematics: joints unchanged
        return self._wait(timeout) if wait else CODE_OK

    def get_position(self, is_radian=None) -> Tuple[int, List[float]]:
        if is_radian:
            return CODE_PARAM_ERROR, []
        if not self._connected:
            return CODE_NOT_CONNECTED, []
        self._settle()
        return CODE_OK, [round(v, 6) for v in self._position]

    # ----- joint motion ------------------------------------------------------
    def set_servo_angle(self, servo_id=None, angle=None, speed=None, mvacc=None, mvtime=None, relative=False,
                        is_radian=None, wait=False, timeout=None, radius=None, **kwargs) -> int:
        self._record("set_servo_angle", servo_id=servo_id, angle=angle, speed=speed, mvacc=mvacc,
                     relative=relative, wait=wait)
        code = self._ready_code()
        if code != CODE_OK:
            return code
        if self.state == STATE_MOVING and wait is False:
            self._wait(None)
        else:
            self._settle()
        if relative:
            # check the resulting absolute angles
            if servo_id is None or servo_id == 8:
                absolute = [a + float(d) for a, d in zip(self._angles, angle)] if isinstance(angle, (list, tuple)) else angle
            else:
                absolute = self._angles[servo_id - 1] + angle if isinstance(servo_id, int) and 1 <= servo_id <= self.n_joints and isinstance(angle, (int, float)) else angle
            code = self.check_joint_args(servo_id, absolute, speed, mvacc, is_radian, self.n_joints)
        else:
            absolute = angle
            code = self.check_joint_args(servo_id, angle, speed, mvacc, is_radian, self.n_joints)
        if code != CODE_OK:
            return code
        target = list(self._angles)
        if servo_id is None or servo_id == 8:
            target = [float(a) for a in absolute[:self.n_joints]]
        else:
            target[servo_id - 1] = float(absolute)
        code = self.check_ceiling_joints(self._angles, target, "set_servo_angle")
        if code != CODE_OK:
            return code
        if speed is not None:
            self._last_joint_speed = float(speed)
        if mvacc is not None:
            self._last_joint_acc = float(mvacc)
        duration = max(abs(a - b) for a, b in zip(self._angles, target)) / self._last_joint_speed
        self._start_move(self._position, target, duration)   # no kinematics: pose unchanged
        return self._wait(timeout) if wait else CODE_OK

    def get_servo_angle(self, servo_id=None, is_radian=None, is_real=False) -> Tuple[int, Any]:
        if is_radian:
            return CODE_PARAM_ERROR, []
        if not self._connected:
            return CODE_NOT_CONNECTED, []
        self._settle()
        angles = [round(a, 6) for a in self._angles]
        if servo_id is None or servo_id == 8:
            return CODE_OK, angles
        if not isinstance(servo_id, int) or not 1 <= servo_id <= self.n_joints:
            return CODE_PARAM_ERROR, 0.0
        return CODE_OK, angles[servo_id - 1]

    # ----- end effectors -----------------------------------------------------
    def set_vacuum_gripper(self, on, wait=False, timeout=3, delay_sec=None, sync=True, hardware_version=1) -> int:
        self._record("set_vacuum_gripper", on=on, wait=wait, timeout=timeout)
        if not self._connected:
            return CODE_NOT_CONNECTED
        self._vacuum_on = bool(on)
        if on and wait:
            if not self.object_under_cup:
                if timeout is not None and timeout > 0:
                    self.advance(timeout)
                return CODE_SUCTION_CUP_TOUT
        return CODE_OK

    def get_vacuum_gripper(self, hardware_version=1) -> Tuple[int, int]:
        if not self._connected:
            return CODE_NOT_CONNECTED, VACUUM_OFF
        if not self._vacuum_on:
            return CODE_OK, VACUUM_OFF
        return CODE_OK, VACUUM_ON_HOLDING if self.object_under_cup else VACUUM_ON_EMPTY

    @property
    def vacuum_on(self) -> bool:
        return self._vacuum_on

    def set_gripper_enable(self, enable, **kwargs) -> int:
        self._record("set_gripper_enable", enable=enable)
        if not self._connected:
            return CODE_NOT_CONNECTED
        self._gripper_enabled = bool(enable)
        return CODE_OK

    def set_gripper_position(self, pos, wait=False, speed=None, auto_enable=False, timeout=None, **kwargs) -> int:
        self._record("set_gripper_position", pos=pos, wait=wait, speed=speed)
        if not self._connected:
            return CODE_NOT_CONNECTED
        if auto_enable:
            self._gripper_enabled = True
        if not self._gripper_enabled:
            return CODE_STATE_NOT_READY
        if not isinstance(pos, (int, float)) or not math.isfinite(pos) or not 0 <= pos <= GRIPPER_OPEN_PULSES:
            return CODE_PARAM_ERROR
        if self.jaw_stop_pulses is not None and pos < self.jaw_stop_pulses:
            pos = self.jaw_stop_pulses          # something between the pads stops the close there
        self._gripper_pos = float(pos)
        return CODE_OK

    def get_gripper_position(self, **kwargs) -> Tuple[int, float]:
        if not self._connected:
            return CODE_NOT_CONNECTED, 0.0
        return CODE_OK, self._gripper_pos

    # ----- ceiling: forward kinematics from the stub ------------------------------
    def ceiling_can_check_joints(self) -> bool:
        return self.fk_fn is not None

    def joint_path_top_mm(self, q0_deg, q1_deg):
        if self.fk_fn is None:
            return None
        return self.sampled_path_top_mm(self.fk_fn, q0_deg, q1_deg, self.ceiling_tool_length_mm())

    # ----- IK stub and the full-pose joint move ---------------------------------
    def inverse_kinematics(self, x, y, z, roll, pitch, yaw):
        if self.ik_fn is None:
            return CODE_NOT_READY, None
        return self.ik_fn(x, y, z, roll, pitch, yaw)

    def move_joint_space_to_pose_rpy_mm(self, x, y, z, roll, pitch, yaw, speed_deg_s=None, mvacc_deg_s2=None, wait=True, timeout=None) -> int:
        """Recorded, then the pose is set as a line (no kinematics here); refused when the IK stub refuses the pose."""
        self._record("move_joint_space_to_pose_rpy_mm", x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw, speed=speed_deg_s)
        if self.ik_fn is not None:
            code, q = self.ik_fn(x, y, z, roll, pitch, yaw)
            if code != CODE_OK:
                return code
        return self.set_position(x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw, wait=wait, timeout=timeout)

    # ----- F/T sensor stub ------------------------------------------------------
    def _ft_raw(self):
        if self.ft_fn is not None:
            return [float(v) for v in self.ft_fn(self)]
        if self.ft_reading is not None:
            return [float(v) for v in self.ft_reading]
        return None

    def set_ft_sensor_enable(self, on_off) -> int:
        self._record("set_ft_sensor_enable", on_off=on_off)
        if self._ft_raw() is None:
            return CODE_NOT_READY
        self._ft_on = bool(on_off)
        return CODE_OK

    def set_ft_sensor_zero(self) -> int:
        self._record("set_ft_sensor_zero")
        raw = self._ft_raw()
        if raw is None:
            return CODE_NOT_READY
        self._settle()
        self._ft_zero = list(raw)
        return CODE_OK

    def get_ft_sensor_data(self, is_raw: bool = False):
        raw = self._ft_raw()
        if raw is None:
            return CODE_NOT_READY, [0.0] * 6
        self._settle()
        raw = self._ft_raw()
        return CODE_OK, (list(raw) if is_raw else [a - b for a, b in zip(raw, self._ft_zero)])
