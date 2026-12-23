"""The arm interface: the subset of UFactory's xArm Python SDK the sorting
program uses, as an abstract class every backend satisfies.

Contract
--------
A program written against ``xarm.wrapper.XArmAPI`` (xarm-python-sdk 1.18.16)
runs against any ``Arm`` with no edits: same method names, same argument
names and order, same units, same return conventions. The backends are

* ``cell.arm_real.RealArm``: a thin wrapper over ``XArmAPI`` for the 850
  (``dry_run=True`` logs instead of sending while the arm is not here),
* ``cell.arm_fake.FakeArm``: state in memory, no physics, for unit tests and
  for running the sorting program without hardware,
* ``SimArm`` (Isaac Sim, written later against this file).

Units, as in the SDK with ``is_radian=False`` (its default):

* positions in millimetres, angles in degrees,
* speeds in mm/s (Cartesian) and deg/s (joint), accelerations in mm/s^2 and
  deg/s^2,
* the ``is_radian`` argument is accepted for signature compatibility only
  and must be left at ``None``/``False``; a backend returns
  ``CODE_PARAM_ERROR`` otherwise.

Return conventions, as in the SDK:

* setters return an ``int`` code, 0 on success (``CODE_OK``); negative codes
  are raised client-side (not connected, limits), positive ones come from the
  controller (error present, timeout). The exact non-zero number differs
  between firmware versions, so programs test ``code == 0``.
* getters return a tuple ``(code, value)`` and the value is only valid when
  ``code == 0``.
* ``connect``, ``disconnect`` and ``emergency_stop`` return ``None``.

Frame: the SDK's base frame, which is the sim's world frame (``cell.geometry``):
origin at the arm base on the table seam, x along the seam, y across it, z
up, tabletop at z = 0.

Pose convention (tool pointing straight down)
---------------------------------------------
The SDK's roll/pitch/yaw are fixed-axis rotations about the base X, Y and Z
(``R = Rz(yaw) Ry(pitch) Rx(roll)``). With roll = 180 and pitch = 0 the
tool's z axis is ``Rz(yaw) Rx(180) [0 0 1] = [0 0 -1]`` for every yaw, so the
tool points straight down and yaw turns it about the vertical. Sources, in
xarm-python-sdk 1.18.16: ``x3/base.py`` initialises the last-used position to
``[201.5, 0, 140.5, pi, 0, 0]``, the pose of the arm at all joints zero, where
the flange faces down; ``wrapper/xarm_api.py`` ``set_position`` note 1 says
the xArm 5, whose tool can only point down, must use roll 180 and pitch 0,
and its worked example is ``set_position(x=300, y=0, z=200, roll=180,
pitch=0, yaw=0)``. roll = -180 is the same orientation. ``move_to_pose_mm``
fills these values in. To be confirmed on the 850 itself when it arrives
(read ``get_position()`` at the zero pose).

850 limits (``core/config/x_config.py``, device type 12) are given below for
backends and range checks: joints ±360, ±132, -242..3.5, ±360, ±124, ±360
degrees; TCP x, y within ±1000 mm, z within -400..1300 mm; the SDK caps TCP
speed at 1000 mm/s and joint speed at 4 rad/s (229 deg/s); the 850's rated
joint speed is 180 deg/s (UFactory 850 datasheet, nominal).
"""
from __future__ import annotations

import math
import numbers
from abc import ABC, abstractmethod
from typing import Any, List, Optional, Sequence, Tuple

# --- Return codes (xarm.x3.code.APIState, copied so this module needs no SDK)
CODE_OK = 0
CODE_HAS_ERROR = 1              # controller has an error; clean_error first
CODE_HAS_WARN = 2
CODE_STATE_NOT_READY = 9        # not enabled / wrong mode / not in motion state
CODE_PARAM_ERROR = 12
CODE_SUCTION_CUP_TOUT = 41      # set_vacuum_gripper(wait=True) timed out
CODE_WAIT_FINISH_TIMEOUT = 100  # wait=True timed out
CODE_HOLD_LOST = 101            # not an SDK code: a carry was stopped because the gripper stopped holding (the hold watch)
CODE_NOT_CONNECTED = -1
CODE_NOT_READY = -2
CODE_TCP_LIMIT = -6
CODE_JOINT_LIMIT = -7
CODE_OUT_OF_RANGE = -8
CODE_EMERGENCY_STOP = -9
# Not an SDK code: a target or planned path above the z ceiling, refused before anything is sent (issue #66 layer 1).
# Negative, so the sorting loop's auto-recovery never clears it (cell.motion_outcome: a fault, the run stops). Next to
# cell.guarded's -901..-907 and cell.sorting's -911..-914.
CODE_CEILING = -920
# Not an SDK code: a target below the software z floor (issue #118, FMEA E8), refused before anything is sent. Negative
# like the ceiling's, so cell.motion_outcome classes it a fault and the run stops.
CODE_FLOOR = -921

# --- The z ceiling (issue #66, owner decision 2026-12-20 15:00 UTC; results/area-4-arm-ceiling.md)
# The overhead cameras' underside in world z (= the SDK base frame's z: the arm base sits on the tabletop, z = 0): lens
# reference 1.20 m minus the 30 mm camera body (cell.link_watch.CAMERA_BODY_M). Since the owner's decision of 2026-12-21
# (issue #162) the 1.17 m comes from the D455 pair at 1.2 m (cell.geometry.OVERHEAD_CAMERA_HEIGHTS; a D455 housing is
# 124 x 26 x 29 mm), not from the quad of D435s it was first worked out for (results/area-3-quad-ceiling.md); the value, and
# so the 1.12 m ceiling below, does not change. The constant keeps its name for the callers and the results files.
QUAD_UNDERSIDE_Z_M = 1.17
# Clearance under the underside: 20 mm for the quad's as-built height (not yet measured on the frame), 20 mm for the
# vacuum hose and cable dress over the wrist (in no model), 10 mm for kinematic model error (results file, "Clearance").
CEILING_CLEARANCE_M = 0.05
DEFAULT_CEILING_Z_M = round(QUAD_UNDERSIDE_Z_M - CEILING_CLEARANCE_M, 3)      # 1.12 m: no part of the arm or tool above it

# --- The z floor (issue #118, FMEA E8, owner decision 2026-12-22; results/area-4-z-floor.md)
# No TCP target below the surface under it minus a margin. The tabletop is world z 0 (cell.geometry: the arm base sits
# on it, so it is also the SDK base frame's z 0). Pads and the reject area are painted on the table today, so their
# surface is the tabletop too; a region carries its own surface so a raised pad or a measured offset (#184) changes one
# number. The margin is below the lowest legitimate TCP target found in code and logs (results file): cup grip 8.4 mm,
# its in-pick retry 6.9 mm, jaw set-down 5.0 mm, a jaw grip on a phone flat on the table 1 mm and its retry -0.5 mm.
TABLE_TOP_Z_M = 0.0
FLOOR_MARGIN_M = 0.005
DEFAULT_FLOOR_Z_M = round(TABLE_TOP_Z_M - FLOOR_MARGIN_M, 6)     # -5 mm: the floor anywhere outside a region

# --- Controller states (get_state / set_state)
STATE_MOTION = 0        # set_state(0): accept motion commands
STATE_MOVING = 1        # get_state: a move is running
STATE_SLEEPING = 2      # get_state: idle, ready
STATE_PAUSED = 3
STATE_STOPPED = 4       # after emergency_stop / set_state(4)

# --- Modes (set_mode)
MODE_POSITION = 0

# --- Vacuum gripper states (get_vacuum_gripper)
VACUUM_OFF = -1
VACUUM_ON_EMPTY = 0
VACUUM_ON_HOLDING = 1

# --- Tool-down pose
TOOL_DOWN_ROLL = 180.0
TOOL_DOWN_PITCH = 0.0

# --- UFactory 850 limits (degrees, mm) from the SDK's x_config for device 12
JOINT_LIMITS_850_DEG: List[Tuple[float, float]] = [
    (-360.0, 360.0),
    (-132.0, 132.0),
    (-242.0, 3.5),
    (-360.0, 360.0),
    (-124.0, 124.0),
    (-360.0, 360.0),
]
TCP_LIMITS_850_MM: List[Tuple[float, float]] = [(-1000.0, 1000.0), (-1000.0, 1000.0), (-400.0, 1300.0)]
MAX_TCP_SPEED_MM_S = 1000.0
MAX_TCP_ACC_MM_S2 = 50000.0
MAX_JOINT_SPEED_DEG_S = math.degrees(4.0)      # SDK cap
MAX_JOINT_ACC_DEG_S2 = math.degrees(20.0)
RATED_JOINT_SPEED_850_DEG_S = 180.0            # datasheet nominal
DEFAULT_TCP_SPEED_MM_S = 100.0                 # SDK default last_used_tcp_speed
DEFAULT_TCP_ACC_MM_S2 = 2000.0
DEFAULT_JOINT_SPEED_DEG_S = math.degrees(0.3490658504)   # SDK default, 20 deg/s
DEFAULT_JOINT_ACC_DEG_S2 = math.degrees(8.7266462600)    # SDK default, 500 deg/s^2
N_JOINTS_850 = 6


def j1_crosses(a: float, b: float, cut: float, tol: float = 1.0) -> bool:
    """Whether a joint-1 move from a to b (degrees) passes an angle congruent to `cut` (mod 360) more than `tol` inside
    the move (a move that starts or ends on it, within tol, does not cross it)."""
    lo, hi = (a, b) if a <= b else (b, a)
    v = cut + 360.0 * (math.floor((lo + tol - cut) / 360.0) + 1)    # the first angle above lo + tol congruent to cut
    return lo + tol < v < hi - tol


def nearest_branch(q, cur, allow_flip=True, j1_cut=None):
    """An IK joint vector (degrees) or its wrist-flipped twin (J4 +-180, J5 negated, J6 +-180:
    the same pose), whichever is nearest the current joints `cur`, with J1, J4 and J6 unwrapped
    toward them and kept inside the 850's limits. Stops a transit from turning the wrist through
    a half turn. With allow_flip False the twin is only taken when it is the arm's present wrist
    family (J4 within a quarter turn of the current J4 after unwrapping), never as a change of
    family: a straight line (the set-down's last 150 mm) must not turn joints 4 and 6 half round."""
    import numpy as _np
    q = _np.asarray(q, dtype=float)
    if cur is None:
        return q
    cur = _np.asarray(cur, dtype=float)

    def unwrap(v):
        v = v.copy()
        for j in (0, 3, 5):
            v[j] = cur[j] + (v[j] - cur[j] + 180.0) % 360.0 - 180.0
        return v

    def ok(v):
        return all(lo + 1 <= a <= hi - 1 for a, (lo, hi) in zip(v, JOINT_LIMITS_850_DEG))

    flip = q.copy()
    flip[3] += 180.0; flip[4] = -flip[4]; flip[5] += 180.0
    cands = [unwrap(q), unwrap(flip), q, flip]
    if not allow_flip:
        # keep the family the arm is in: the candidate whose J4 stays within 90 deg of the current
        cands = [v for v in cands if abs((v[3] - cur[3] + 180.0) % 360.0 - 180.0) <= 90.0] or [unwrap(q), q]
    if j1_cut is not None:
        # issue #158 (FMEA S3): no joint-1 sweep across the fixture side (the station's azimuth): among the candidates and
        # their joint-1 turns by whole revolutions inside the limits, the nearest whose sweep does not cross `j1_cut`;
        # none: the old rule below
        turns = [v + _np.array([360.0 * k, 0, 0, 0, 0, 0]) for v in cands for k in (-2, -1, 0, 1, 2)]
        clear = [v for v in turns if ok(v) and not j1_crosses(float(cur[0]), float(v[0]), float(j1_cut))]
        if clear:
            return min(clear, key=lambda v: float(_np.max(_np.abs(v - cur))))
    cands = [v for v in cands if ok(v)] or [q]
    return min(cands, key=lambda v: float(_np.max(_np.abs(v - cur))))


def wrist_half_turn(q_from, q_to) -> bool:
    """True when going from q_from to q_to (degrees) turns joint 4 or joint 6 by more than a
    quarter turn: the wrist-family change a straight line must never contain."""
    return any(abs(float(q_to[j]) - float(q_from[j])) > 90.0 for j in (3, 5))


def tool_down_rpy(yaw_deg: float = 0.0) -> Tuple[float, float, float]:
    """(roll, pitch, yaw) in degrees for a tool pointing straight down, turned
    ``yaw_deg`` about the vertical. See the module docstring for the source."""
    return (TOOL_DOWN_ROLL, TOOL_DOWN_PITCH, float(yaw_deg))


def tool_axis(roll_deg: float, pitch_deg: float, yaw_deg: float) -> Tuple[float, float, float]:
    """The tool's z axis in the base frame for an SDK roll/pitch/yaw: the third column of Rz(yaw) Ry(pitch) Rx(roll)."""
    r, p, w = (math.radians(float(v)) for v in (roll_deg, pitch_deg, yaw_deg))
    return (math.cos(w) * math.sin(p) * math.cos(r) + math.sin(w) * math.sin(r),
            math.sin(w) * math.sin(p) * math.cos(r) - math.cos(w) * math.sin(r),
            math.cos(p) * math.cos(r))


def pose_heights_mm(pose: Sequence[float], tool_length_mm: float = 0.0) -> List[Tuple[str, float]]:
    """The heights (mm) a TCP pose puts under the ceiling check: the TCP's z, and with a known tool length the flange's
    (the tool runs from the flange to the TCP along the tool axis, so the flange is tool_length above a tool-down TCP)."""
    z = float(pose[2])
    out = [("TCP", z)]
    if tool_length_mm > 0 and len(pose) >= 6:
        out.append(("flange", z - tool_length_mm * tool_axis(pose[3], pose[4], pose[5])[2]))
    return out


def is_finite_number(v: Any) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _real(v: Any) -> bool:
    """A finite real number, numpy scalars included (bool is not a number here)."""
    return isinstance(v, numbers.Real) and not isinstance(v, bool) and math.isfinite(float(v))


def resolve_pose_target(cur: Any, fields: Sequence[Any], relative: bool) -> Tuple[int, Optional[List[float]]]:
    """The absolute TCP target a ``set_position`` call asks for, before anything is dispatched.

    ``fields`` is (x, y, z, roll, pitch, yaw) with None for an omitted field. Absolute: an omitted
    field keeps its current value. Relative: an omitted field is a zero delta, a given one is
    added to the current value (once). Returns ``(CODE_OK, target)``, ``(CODE_PARAM_ERROR, None)``
    when a given field is not a finite number, or ``(CODE_NOT_READY, None)`` when the current pose
    is not six finite numbers. Validate the target (``Arm.check_pose_args``) before sending it."""
    fields = list(fields)
    if len(fields) != 6 or any(v is not None and not _real(v) for v in fields):
        return CODE_PARAM_ERROR, None
    try:
        cur = [float(c) for c in list(cur)[:6]]
    except (TypeError, ValueError):
        return CODE_NOT_READY, None
    if len(cur) != 6 or not all(math.isfinite(c) for c in cur):
        return CODE_NOT_READY, None
    if relative:
        return CODE_OK, [c + (0.0 if v is None else float(v)) for c, v in zip(cur, fields)]
    return CODE_OK, [c if v is None else float(v) for c, v in zip(cur, fields)]


def check_joint_request(servo_id: Any, angle: Any, n_joints: int = N_JOINTS_850) -> int:
    """Shape and finiteness of a ``set_servo_angle`` request, absolute or relative, with no limit
    check (a relative value is a delta): ``CODE_OK`` or ``CODE_PARAM_ERROR``. ``servo_id`` None
    or 8 wants a sequence of at least ``n_joints`` numbers, otherwise a joint 1..n_joints and one
    number."""
    if servo_id is None or servo_id == 8:
        if not isinstance(angle, Sequence) or isinstance(angle, str) or len(angle) < n_joints:
            return CODE_PARAM_ERROR
        return CODE_OK if all(_real(a) for a in angle[:n_joints]) else CODE_PARAM_ERROR
    if not isinstance(servo_id, int) or isinstance(servo_id, bool) or not 1 <= servo_id <= n_joints:
        return CODE_PARAM_ERROR
    return CODE_OK if _real(angle) else CODE_PARAM_ERROR


def resolve_joint_target(cur: Any, servo_id: Any, angle: Any, relative: bool,
                         n_joints: int = N_JOINTS_850) -> Tuple[int, Optional[List[float]]]:
    """The absolute joint target (all ``n_joints`` joints, degrees) a ``set_servo_angle`` call asks
    for: a single joint replaces (or, relative, adds to) its current angle and the others stay;
    a full list replaces (or adds to) all of them. Returns ``(CODE_OK, target)``,
    ``(CODE_PARAM_ERROR, None)`` for a malformed or non-finite request (``check_joint_request``),
    or ``(CODE_NOT_READY, None)`` when the current angles are not ``n_joints`` finite numbers.
    Check the target's limits (``Arm.check_joint_args(None, target, ...)``) before sending it."""
    code = check_joint_request(servo_id, angle, n_joints)
    if code != CODE_OK:
        return code, None
    try:
        cur = [float(c) for c in list(cur)[:n_joints]]
    except (TypeError, ValueError):
        return CODE_NOT_READY, None
    if len(cur) != n_joints or not all(math.isfinite(c) for c in cur):
        return CODE_NOT_READY, None
    if servo_id is None or servo_id == 8:
        req = [float(a) for a in angle[:n_joints]]
        return CODE_OK, [c + a for c, a in zip(cur, req)] if relative else req
    target = list(cur)
    target[servo_id - 1] = (cur[servo_id - 1] if relative else 0.0) + float(angle)
    return CODE_OK, target


class FloorRegion:
    """A rectangle on the table (centre x, y in metres, long side along yaw_deg, size long x short in metres) with its
    own TCP z floor z_m (metres): a pad or the reject area at its surface minus the margin (issue #118)."""

    __slots__ = ("name", "x", "y", "yaw_deg", "long", "short", "z_m")

    def __init__(self, name: str, x: float, y: float, yaw_deg: float, long: float, short: float, z_m: float):
        vals = (x, y, yaw_deg, long, short, z_m)
        if not all(_real(v) for v in vals) or long <= 0 or short <= 0:
            raise ValueError(f"floor region {name!r}: finite numbers and a positive size, not {vals!r}")
        self.name = str(name)
        self.x, self.y, self.yaw_deg, self.long, self.short, self.z_m = (float(v) for v in vals)

    def contains_mm(self, x_mm: float, y_mm: float) -> bool:
        """Whether the point (mm, base frame) lies in the rectangle, edges included."""
        dx, dy = float(x_mm) / 1000.0 - self.x, float(y_mm) / 1000.0 - self.y
        c, s = math.cos(math.radians(self.yaw_deg)), math.sin(math.radians(self.yaw_deg))
        u, v = dx * c + dy * s, -dx * s + dy * c
        return abs(u) <= self.long / 2 + 1e-9 and abs(v) <= self.short / 2 + 1e-9

    def __repr__(self) -> str:
        return (f"FloorRegion({self.name!r}, x={self.x:.3f}, y={self.y:.3f}, yaw={self.yaw_deg:.1f}, "
                f"{self.long:.3f} x {self.short:.3f} m, floor {self.z_m * 1000:.1f} mm)")


def floor_regions_for_zones(zones: Optional[dict] = None, surfaces_m: Optional[dict] = None,
                            margin_m: float = FLOOR_MARGIN_M, table_z_m: float = TABLE_TOP_Z_M) -> Tuple[FloorRegion, ...]:
    """One FloorRegion per zone (name -> (x, y, yaw_deg), metres; default cell.geometry.pad_layout(): the 18 pads and
    the reject area), sized by cell.geometry.zone_size, its floor the zone's surface (surfaces_m[name], default the
    tabletop) minus the margin. The yaw is the zone's long side, as pad_layout and reject_zone give it."""
    from cell import geometry as G           # here, so importing cell.arm stays light
    zones = G.pad_layout() if zones is None else zones
    surfaces_m = surfaces_m or {}
    out = []
    for name, z in zones.items():
        x, y, yaw = (float(v) for v in tuple(z)[:3])
        long, short = G.zone_size(name)
        out.append(FloorRegion(name, x, y, yaw, long, short, float(surfaces_m.get(name, table_z_m)) - margin_m))
    return tuple(out)


class Arm(ABC):
    """Abstract arm with the ``XArmAPI`` subset. Backends implement every
    abstract method; ``move_to_pose_mm`` is shared."""

    #: May a program clear a controller error on its own (``recover()``) and carry on? True
    #: for backends with nothing to break (FakeArm, SimArm); False for any backend that drives
    #: a controller that may be a real arm (RealArm, ViamArm, MirrorArm unless told it is on
    #: the simulator). ``cell.sorting`` reads it: with it False the loop stops on the first
    #: controller error and leaves it standing for a person (docs/arm-day.md, section D).
    auto_recover_allowed: bool = True

    # ----- hold watch (a drop is noticed during the carry, not after it) ------------------------
    #: While `hold_watch` is on and the gripper holds something at the start of a move, a backend that can
    #: look at the gripper during the move checks the held state at every step (SimArm: each physics step;
    #: FakeArm: each 50 ms of its clock). When the hold is lost it stops the move at once, returns
    #: ``CODE_HOLD_LOST`` and leaves the loss in `hold_event` ({"tcp_mm", "t", "frac", "move"}).
    #: MirrorArm and ViamArm block inside a move call: poll `get_vacuum_gripper` from a thread at 10 to 20 Hz
    #: with `HoldWatcher` below and stop the move when it fires (a hook, not wired yet: docs/arm-day.md).
    hold_watch: bool = False
    hold_event: Optional[dict] = None
    #: Issue #158 (FMEA S3): the joint-1 angle (degrees, the base azimuth of the fixture side: the station) that no
    #: joint-space transit sweeps across when a branch that does not cross it is inside the limits (`nearest_branch`).
    #: None: the old rule (the nearest branch). The loop sets it from `SortSettings.j1_cut_deg`.
    j1_cut_deg: Optional[float] = None

    def set_hold_watch(self, on: bool) -> None:
        """Switch the hold watch on or off; switching it on clears any earlier loss."""
        self.hold_watch = bool(on)
        if on:
            self.hold_event = None

    def take_hold_event(self) -> Optional[dict]:
        """The loss the hold watch recorded in the last move, once (None when the hold never failed)."""
        ev, self.hold_event = self.hold_event, None
        return ev

    # ----- connection, enable, mode, state ----------------------------------
    @abstractmethod
    def connect(self, port: Optional[str] = None, **kwargs) -> None:
        """Open the connection (SDK: ``connect(port=None, ...)``)."""

    @abstractmethod
    def disconnect(self) -> None:
        """Close the connection."""

    @property
    @abstractmethod
    def connected(self) -> bool:
        """True while connected (SDK property)."""

    @abstractmethod
    def motion_enable(self, enable: bool = True, servo_id: Optional[int] = None) -> int:
        """Enable or disable the motors. Returns a code."""

    @abstractmethod
    def set_mode(self, mode: int = 0, detection_param: int = 0) -> int:
        """0 position control (the only mode the program uses). Returns a code."""

    @abstractmethod
    def set_state(self, state: int = 0) -> int:
        """0 motion, 3 pause, 4 stop. Returns a code."""

    @abstractmethod
    def get_state(self) -> Tuple[int, int]:
        """``(code, state)``: 1 in motion, 2 sleeping (idle), 3 suspended, 4 stopping."""

    @abstractmethod
    def get_err_warn_code(self, show: bool = False, lang: str = "en") -> Tuple[int, List[int]]:
        """``(code, [error_code, warn_code])``; both 0 when clear."""

    @abstractmethod
    def clean_error(self) -> int:
        """Clear the controller error. The SDK then needs ``motion_enable(True)``
        and ``set_state(0)`` before the arm moves again. Returns a code."""

    @abstractmethod
    def emergency_stop(self) -> None:
        """Stop now (SDK: ``set_state(4)`` and drop queued motion). Returns
        None. Does not clear errors; resume with ``motion_enable(True)`` and
        ``set_state(0)``."""

    # ----- Cartesian motion --------------------------------------------------
    @abstractmethod
    def set_position(self, x: Optional[float] = None, y: Optional[float] = None, z: Optional[float] = None,
                     roll: Optional[float] = None, pitch: Optional[float] = None, yaw: Optional[float] = None,
                     radius: Optional[float] = None, speed: Optional[float] = None, mvacc: Optional[float] = None,
                     mvtime: Optional[float] = None, relative: bool = False, is_radian: Optional[bool] = None,
                     wait: bool = False, timeout: Optional[float] = None, **kwargs) -> int:
        """Linear move of the TCP in the base frame. mm and degrees; speed
        mm/s, mvacc mm/s^2. A ``None`` field keeps its last commanded value.
        ``wait=True`` returns when the move ends. Returns a code."""

    @abstractmethod
    def get_position(self, is_radian: Optional[bool] = None) -> Tuple[int, List[float]]:
        """``(code, [x, y, z, roll, pitch, yaw])`` in mm and degrees."""

    # ----- joint motion ------------------------------------------------------
    @abstractmethod
    def set_servo_angle(self, servo_id: Optional[int] = None, angle: Optional[Any] = None,
                        speed: Optional[float] = None, mvacc: Optional[float] = None, mvtime: Optional[float] = None,
                        relative: bool = False, is_radian: Optional[bool] = None, wait: bool = False,
                        timeout: Optional[float] = None, radius: Optional[float] = None, **kwargs) -> int:
        """Joint move. ``servo_id=None`` (or 8): ``angle`` is a list of all
        joints in degrees; ``servo_id=1..6``: ``angle`` is one number. speed
        deg/s, mvacc deg/s^2. Returns a code."""

    @abstractmethod
    def get_servo_angle(self, servo_id: Optional[int] = None, is_radian: Optional[bool] = None,
                        is_real: bool = False) -> Tuple[int, Any]:
        """``(code, [j1..j6])`` in degrees, or ``(code, angle)`` for one servo."""

    # ----- end effectors -----------------------------------------------------
    @abstractmethod
    def set_vacuum_gripper(self, on: bool, wait: bool = False, timeout: float = 3, delay_sec: Optional[float] = None,
                           sync: bool = True, hardware_version: int = 1) -> int:
        """Suction on or off. ``wait=True`` with ``on=True`` waits up to
        ``timeout`` s for an object to be held and returns
        ``CODE_SUCTION_CUP_TOUT`` otherwise. Returns a code."""

    @abstractmethod
    def get_vacuum_gripper(self, hardware_version: int = 1) -> Tuple[int, int]:
        """``(code, state)``: -1 off, 0 on without an object, 1 holding."""

    @abstractmethod
    def set_gripper_enable(self, enable: bool, **kwargs) -> int:
        """Enable the finger gripper. Returns a code."""

    @abstractmethod
    def set_gripper_position(self, pos: float, wait: bool = False, speed: Optional[float] = None,
                             auto_enable: bool = False, timeout: Optional[float] = None, **kwargs) -> int:
        """Finger gripper opening in pulses (0 closed .. 850 open on the xArm
        gripper); speed in r/min. Returns a code."""

    @abstractmethod
    def get_gripper_position(self, **kwargs) -> Tuple[int, float]:
        """``(code, pos)`` in pulses."""

    # ----- six-axis force-torque sensor (UFACTORY F/T sensor option) ---------
    # SDK-shaped (xarm-python-sdk: set_ft_sensor_enable, set_ft_sensor_zero, get_ft_sensor_data,
    # get_joints_torque). Not abstract: a backend without a sensor answers CODE_NOT_READY, so
    # callers can tell "no sensor" from a reading. Readings are [Fx, Fy, Fz, Tx, Ty, Tz] in N and
    # N.m in the sensor (tool) frame, after the zero offset. docs/force-sensor-2026-12-19.md.
    def set_ft_sensor_enable(self, on_off) -> int:
        """Start (1/True) or stop F/T sampling. Returns a code."""
        return CODE_NOT_READY

    def set_ft_sensor_zero(self) -> int:
        """Take the present reading as the zero (the tool's and any held load's weight). Returns a code."""
        return CODE_NOT_READY

    def get_ft_sensor_data(self, is_raw: bool = False) -> Tuple[int, List[float]]:
        """``(code, [Fx, Fy, Fz, Tx, Ty, Tz])`` in the sensor frame, N and N.m, zero subtracted."""
        return CODE_NOT_READY, [0.0] * 6

    def get_joints_torque(self) -> Tuple[int, List[float]]:
        """``(code, [t1..t7])`` N.m from the joint currents (no sensor needed on the real arm)."""
        return CODE_NOT_READY, [0.0] * 7

    # The names the 2026-12-19 brief used (older SDK spelling); same calls.
    def ft_sensor_enable(self, on: bool) -> int:
        return self.set_ft_sensor_enable(1 if on else 0)

    def ft_sensor_set_zero(self) -> int:
        return self.set_ft_sensor_zero()

    def has_ft_sensor(self) -> bool:
        """Whether a reading comes back (code 0) from get_ft_sensor_data."""
        try:
            return self.get_ft_sensor_data()[0] == CODE_OK
        except Exception:
            return False

    # ----- convenience the SDK lacks ----------------------------------------
    def move_to_pose_mm(self, x: float, y: float, z: float, tool_down: bool = True, yaw_deg: float = 0.0,
                        speed: Optional[float] = None, mvacc: Optional[float] = None, wait: bool = True,
                        timeout: Optional[float] = None, **kwargs) -> int:
        """Move the TCP to (x, y, z) mm in the base frame. With ``tool_down``
        the orientation is roll 180, pitch 0, yaw ``yaw_deg`` (tool straight
        down, turned about the vertical, see the module docstring); without it
        only x, y, z are sent and the orientation stays as last commanded.
        Returns the ``set_position`` code."""
        for name, v in (("x", x), ("y", y), ("z", z), ("yaw_deg", yaw_deg)):
            if not is_finite_number(v):
                return CODE_PARAM_ERROR
        if tool_down:
            roll, pitch, yaw = tool_down_rpy(yaw_deg)
            return self.set_position(x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw,
                                     speed=speed, mvacc=mvacc, wait=wait, timeout=timeout, **kwargs)
        return self.set_position(x=x, y=y, z=z, speed=speed, mvacc=mvacc, wait=wait, timeout=timeout, **kwargs)

    def move_joint_space_to_pose_mm(self, x: float, y: float, z: float, tool_down: bool = True, yaw_deg: float = 0.0,
                                    speed_deg_s: Optional[float] = None, mvacc_deg_s2: Optional[float] = None,
                                    wait: bool = True, timeout: Optional[float] = None) -> int:
        """Reach the pose by a joint-space move (the controller's inverse kinematics plus
        ``set_servo_angle``), which arcs around the base instead of drawing a straight line
        through it. Use it for transits; ``move_to_pose_mm`` stays the straight-line move for
        approaches. Backends without their own IK fall back to the straight-line move."""
        return self.move_to_pose_mm(x, y, z, tool_down=tool_down, yaw_deg=yaw_deg, wait=wait, timeout=timeout)

    def move_to_pose_rpy_mm(self, x: float, y: float, z: float, roll: float, pitch: float, yaw: float,
                            speed: Optional[float] = None, mvacc: Optional[float] = None, wait: bool = True,
                            timeout: Optional[float] = None, **kwargs) -> int:
        """A straight TCP line to a full pose (mm, SDK roll/pitch/yaw in degrees): ``set_position`` with every
        field given. The tilted pick (issue #21) comes in and goes back along the tool axis with it."""
        for v in (x, y, z, roll, pitch, yaw):
            if not is_finite_number(v):
                return CODE_PARAM_ERROR
        return self.set_position(x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw, speed=speed, mvacc=mvacc,
                                 wait=wait, timeout=timeout, **kwargs)

    def move_joint_space_to_pose_rpy_mm(self, x: float, y: float, z: float, roll: float, pitch: float, yaw: float,
                                        speed_deg_s: Optional[float] = None, mvacc_deg_s2: Optional[float] = None,
                                        wait: bool = True, timeout: Optional[float] = None) -> int:
        """A joint-space move to a full pose: the backend's inverse kinematics (``inverse_kinematics``), the branch
        nearest the present joints (``nearest_branch``), then ``set_servo_angle``. The tilted pick reorients at the
        hover with it, so the wrist turn near its singularity is a joint move, not a line. A backend with no IK falls
        back to the straight line (``move_to_pose_rpy_mm``)."""
        for v in (x, y, z, roll, pitch, yaw):
            if not is_finite_number(v):
                return CODE_PARAM_ERROR
        code = self.check_ceiling_poses([[x, y, z, roll, pitch, yaw]], "joint-space move to pose")
        if code != CODE_OK:
            return code
        code, q = self.inverse_kinematics(x, y, z, roll, pitch, yaw)
        if code == CODE_NOT_READY and q is None:
            return self.move_to_pose_rpy_mm(x, y, z, roll, pitch, yaw, wait=wait, timeout=timeout)
        if code != CODE_OK or q is None:
            return code if code != CODE_OK else CODE_PARAM_ERROR
        c, cur = self.get_servo_angle()
        target = nearest_branch(q[:6], cur[:6] if c == CODE_OK and cur else None, j1_cut=self.j1_cut_deg)
        return self.set_servo_angle(angle=[float(v) for v in target], speed=speed_deg_s or 60.0, mvacc=mvacc_deg_s2 or 600.0,
                                    wait=wait, timeout=timeout)

    def inverse_kinematics(self, x: float, y: float, z: float, roll: float, pitch: float, yaw: float):
        """``(code, [j1..j6])`` in degrees for a TCP pose in mm and degrees, from the controller
        (SDK ``get_inverse_kinematics``) when the backend has one; ``(CODE_NOT_READY, None)`` when
        it has none (the fake arm, a Viam arm with no oracle), so callers fall back."""
        return CODE_NOT_READY, None

    def recover(self) -> int:
        """After a controller error: clear it, re-enable motion, back to the motion state.
        Returns the state code; programs call this once and then retry or skip."""
        self.clean_error()
        self.motion_enable(True)
        self.set_mode(0)
        return self.set_state(0)

    # ----- the z ceiling (issue #66 layer 1) ----------------------------------------------------------------------------
    #: World z (m) above which no target, waypoint or planned path may take the TCP, the flange or (with forward
    #: kinematics) any part of the arm; None switches the check off. One setting per arm: set_ceiling(). Refusals return
    #: CODE_CEILING before anything is sent, print one RESULT line (ceiling_log) and are kept in ceiling_refusals.
    #: What each backend checks: every TCP target (set_position, the pose moves, the joint-space transit helpers' target
    #: pose), the flange point when the tool length is known, and a joint move's whole straight joint path when the
    #: backend has forward kinematics (joint_path_top_mm: SimArm and MirrorArm every link and the tool from the stage,
    #: RealArm the controller's TCP by SDK get_forward_kinematics, FakeArm a test stub). A straight TCP line's highest
    #: TCP point is one of its ends, and the start is where the arm already is, so checking the target covers the line.
    ceiling_z_m: Optional[float] = DEFAULT_CEILING_Z_M
    #: Refuse a joint move whose path height cannot be computed (no forward kinematics, or it failed) instead of letting
    #: it through with a once-only RESULT note. True on a RealArm that drives hardware.
    ceiling_fail_closed: bool = False

    def set_ceiling(self, ceiling_z_m: Optional[float]) -> None:
        """Set (metres, world z) or clear (None) the ceiling."""
        if ceiling_z_m is not None and not _real(ceiling_z_m):
            raise ValueError(f"ceiling_z_m must be a finite number of metres or None, not {ceiling_z_m!r}")
        self.ceiling_z_m = None if ceiling_z_m is None else float(ceiling_z_m)

    def ceiling_tool_length_mm(self) -> float:
        """The flange-to-TCP distance along the tool axis (mm) when the backend knows it (tool_length_mm, or tool_length
        in metres), else 0: then only the TCP is checked for a pose."""
        for name, scale in (("tool_length_mm", 1.0), ("tool_length", 1000.0)):
            v = getattr(self, name, None)
            if _real(v) and float(v) > 0:
                return float(v) * scale
        return 0.0

    def _ceiling_limit_mm(self) -> Optional[float]:
        c = self.ceiling_z_m
        return None if c is None else round(float(c) * 1000.0, 6)

    def _ceiling_log(self, msg: str) -> None:
        log = getattr(self, "ceiling_log", None)
        if log is None:
            print(msg, flush=True)
        else:
            log(msg)

    def _ceiling_refuse(self, what: str, part: str, z_mm: float, target: Any, where: str = "") -> int:
        lim = self._ceiling_limit_mm()
        tgt = [round(float(v), 1) for v in target] if isinstance(target, (list, tuple)) else target
        rec = {"what": what, "part": part, "z_mm": round(float(z_mm), 1), "ceiling_mm": lim, "target": tgt, "where": where}
        if "ceiling_refusals" not in self.__dict__:
            self.ceiling_refusals = []
        self.ceiling_refusals.append(rec)
        if math.isfinite(float(z_mm)):
            how = f"would take the {part} to z {z_mm:.1f} mm, {z_mm - lim:.1f} mm above the {lim:.1f} mm ceiling"
        else:
            how = f"has a path height that cannot be computed ({part}) under the {lim:.1f} mm ceiling"
        self._ceiling_log(f"RESULT ceiling refused: {what} {how}{where}; target {tgt}; code {CODE_CEILING}, nothing sent")
        return CODE_CEILING

    def check_ceiling_poses(self, poses: Sequence[Sequence[float]], what: str = "set_position") -> int:
        """CODE_OK, or CODE_CEILING (logged, recorded) when a TCP pose [x, y, z, roll, pitch, yaw] (mm, degrees) in
        `poses` (the target and any waypoints) puts the TCP or the flange above the ceiling. At the ceiling passes.
        Then the same poses against the z floor (check_floor_poses, issue #118): every wrapper calls this on every
        Cartesian target, so the floor rides on the ceiling's call sites."""
        lim = self._ceiling_limit_mm()
        if lim is not None:
            L = self.ceiling_tool_length_mm()
            for pose in poses:
                for part, z in pose_heights_mm(pose, L):
                    if z > lim:
                        return self._ceiling_refuse(what, part, z, list(pose))
        return self.check_floor_poses(poses, what)

    def pose_limits_off(self) -> bool:
        """True when neither the ceiling nor the floor is set: a wrapper may skip resolving the target for them."""
        return self.ceiling_z_m is None and self.floor_z_m is None

    # ----- the z floor (issue #118, FMEA E8) ----------------------------------------------------------------------------
    #: World z (m) below which no TCP target may go outside every region; None switches the floor off (regions too).
    #: Regions (floor_regions, FloorRegion) carry their own floor: a pad or the reject area at its surface minus the
    #: margin. Where a target lies in several regions the highest floor holds. Refusals return CODE_FLOOR before anything
    #: is sent, print one RESULT line (ceiling_log) and are kept in floor_refusals. Checked on every Cartesian target
    #: (through check_ceiling_poses): set_position, the pose moves, the target pose of a joint-space transit. A straight
    #: line's lowest TCP point is one of its ends and the start is where the arm already is, so checking the target covers
    #: the line while the floors along it are equal; a raw joint move's path is not checked.
    floor_z_m: Optional[float] = DEFAULT_FLOOR_Z_M
    floor_regions: Tuple["FloorRegion", ...] = ()

    def set_floor(self, floor_z_m: Optional[float], regions: Optional[Sequence["FloorRegion"]] = None) -> None:
        """Set the floor (metres, world z) outside the regions, and the regions (None keeps the present ones, () clears
        them); set_floor(None) switches the floor off altogether, regions included, for a script that must go lower."""
        if floor_z_m is not None and not _real(floor_z_m):
            raise ValueError(f"floor_z_m must be a finite number of metres or None, not {floor_z_m!r}")
        if floor_z_m is None:
            self.floor_z_m, self.floor_regions = None, ()
            return
        self.floor_z_m = float(floor_z_m)
        if regions is not None:
            regs = tuple(regions)
            for r in regs:
                if not isinstance(r, FloorRegion):
                    raise ValueError(f"a floor region must be a FloorRegion, not {r!r}")
            self.floor_regions = regs

    def set_floor_for_layout(self, zones: Optional[dict] = None, surfaces_m: Optional[dict] = None,
                             margin_m: float = FLOOR_MARGIN_M, table_z_m: float = TABLE_TOP_Z_M, log=None) -> None:
        """The floor for a sort: the tabletop minus the margin everywhere, each zone (pad, reject area) at its surface
        (surfaces_m[name], default the tabletop) minus the margin, sized by cell.geometry.zone_size. zones: name ->
        (x, y, yaw_deg) in metres, default cell.geometry.pad_layout(). One RESULT line through `log` (default print)."""
        regs = floor_regions_for_zones(zones, surfaces_m=surfaces_m, margin_m=margin_m, table_z_m=table_z_m)
        self.set_floor(table_z_m - margin_m, regs)
        hi = max([r.z_m for r in regs], default=table_z_m - margin_m)
        msg = (f"RESULT floor: TCP z floor {(table_z_m - margin_m) * 1000:.1f} mm (table top {table_z_m * 1000:.1f} minus "
               f"{margin_m * 1000:.1f}), {len(regs)} regions (highest {hi * 1000:.1f} mm); below it a move is refused, code {CODE_FLOOR}")
        (log or self._ceiling_log)(msg)

    def floor_at_mm(self, x_mm: float, y_mm: float) -> Tuple[Optional[float], str]:
        """(floor mm, region name) at the point (mm, base frame): the highest floor of the regions it lies in, else the
        floor outside them ("table"); (None, "") when the floor is off."""
        if self.floor_z_m is None:
            return None, ""
        best, name = round(float(self.floor_z_m) * 1000.0, 6), "table"
        for r in self.floor_regions:
            if r.contains_mm(x_mm, y_mm) and r.z_m * 1000.0 > best:
                best, name = round(r.z_m * 1000.0, 6), r.name
        return best, name

    def _floor_refuse(self, what: str, z_mm: float, floor_mm: float, region: str, target: Any) -> int:
        tgt = [round(float(v), 1) for v in target]
        rec = {"what": what, "z_mm": round(float(z_mm), 1), "floor_mm": floor_mm, "region": region, "target": tgt}
        if "floor_refusals" not in self.__dict__:
            self.floor_refusals = []
        self.floor_refusals.append(rec)
        self._ceiling_log(f"RESULT floor refused: {what} would take the TCP to z {z_mm:.1f} mm, {floor_mm - z_mm:.1f} mm below "
                          f"the {floor_mm:.1f} mm floor ({region}); target {tgt}; code {CODE_FLOOR}, nothing sent")
        return CODE_FLOOR

    def check_floor_poses(self, poses: Sequence[Sequence[float]], what: str = "set_position") -> int:
        """CODE_OK, or CODE_FLOOR (logged, recorded) when a TCP pose [x, y, z, ...] (mm) in `poses` lies below the floor
        at its x, y. At the floor passes."""
        if self.floor_z_m is None:
            return CODE_OK
        for pose in poses:
            x, y, z = (float(v) for v in list(pose)[:3])
            lim, region = self.floor_at_mm(x, y)
            if lim is not None and z < lim:
                return self._floor_refuse(what, z, lim, region, list(pose))
        return CODE_OK

    def ceiling_can_check_joints(self) -> bool:
        """Whether joint_path_top_mm can answer on this backend (forward kinematics available)."""
        return False

    def joint_path_top_mm(self, q0_deg: Sequence[float], q1_deg: Sequence[float]) -> Optional[Tuple[float, str, float]]:
        """(z mm, part, fraction of the path) of the highest point over the straight joint path q0 -> q1 (degrees),
        or None when this backend has no forward kinematics."""
        return None

    @staticmethod
    def sampled_path_top_mm(fk_pose, q0_deg, q1_deg, tool_length_mm: float = 0.0, step_deg: float = 2.0):
        """joint_path_top_mm from a TCP forward kinematics fk_pose(q_deg) -> SDK pose (or None): the TCP and flange
        heights at samples every step_deg of the largest joint's travel, both ends included."""
        q0 = [float(v) for v in q0_deg]
        q1 = [float(v) for v in q1_deg]
        span = max(abs(b - a) for a, b in zip(q0, q1)) if q0 else 0.0
        n = max(2, int(math.ceil(span / step_deg)) + 1)
        best = None
        for i in range(n):
            s = i / (n - 1)
            pose = fk_pose([a + (b - a) * s for a, b in zip(q0, q1)])
            if pose is None:
                return None
            for part, z in pose_heights_mm(pose, tool_length_mm):
                if best is None or z > best[0]:
                    best = (z, part, s)
        return best

    def check_ceiling_joints(self, q0_deg: Optional[Sequence[float]], q1_deg: Sequence[float],
                             what: str = "set_servo_angle") -> int:
        """CODE_OK, or CODE_CEILING when the joint path from q0 (None: the target alone) to q1 (degrees) takes any part
        the backend can compute above the ceiling. A backend with no forward kinematics passes (one RESULT note per arm)
        unless ceiling_fail_closed."""
        lim = self._ceiling_limit_mm()
        if lim is None:
            return CODE_OK
        q1 = [float(v) for v in q1_deg]
        q0 = q1 if q0_deg is None else [float(v) for v in q0_deg]
        top, err = None, ""
        try:
            top = self.joint_path_top_mm(q0, q1) if self.ceiling_can_check_joints() else None
        except Exception as exc:
            err = f"{type(exc).__name__}: {exc}"
        if top is None:
            if self.ceiling_fail_closed:
                return self._ceiling_refuse(what, err or "no forward kinematics", float("nan"), q1)
            if not self.__dict__.get("_ceiling_unchecked_noted"):
                self._ceiling_unchecked_noted = True
                self._ceiling_log(f"RESULT ceiling: {type(self).__name__} cannot compute joint-path heights ({err or 'no forward kinematics'}); "
                                  f"joint moves are not checked against the {lim:.1f} mm ceiling here, pose targets are")
            return CODE_OK
        z, part, frac = top
        if z <= lim:
            return CODE_OK
        # Over the ceiling somewhere on the path. Refuse unless the arm is already up there and the move only takes it
        # down: the target under the ceiling and the path never higher than the start (the line rule: a line's top is
        # its start or its end), so an arm a person jogged over the ceiling can still be brought down.
        end = self.joint_path_top_mm(q1, q1)
        start = self.joint_path_top_mm(q0, q0)
        if end is not None and end[0] > lim:
            return self._ceiling_refuse(what, end[1], end[0], q1, where=" at the target")
        if start is None or z > start[0] + 1.0:
            return self._ceiling_refuse(what, part, z, q1, where=f" at {frac:.0%} of the joint path")
        self._ceiling_log(f"RESULT ceiling: {what} starts over the {lim:.1f} mm ceiling ({start[1]} at {start[0]:.1f} mm) and only "
                          f"comes down (path top {z:.1f} mm, target {end[0] if end else float('nan'):.1f} mm): allowed")
        return CODE_OK

    # ----- shared checks for backends ---------------------------------------
    @staticmethod
    def check_pose_args(x, y, z, roll, pitch, yaw, speed, mvacc, is_radian) -> int:
        """``CODE_OK`` or the code a malformed ``set_position`` call gets:
        ``CODE_PARAM_ERROR`` for non-numbers or ``is_radian``, ``CODE_TCP_LIMIT``
        for x, y, z outside the 850's envelope, ``CODE_OUT_OF_RANGE`` for a
        speed or acceleration outside the SDK's range."""
        if is_radian:
            return CODE_PARAM_ERROR
        for v in (x, y, z, roll, pitch, yaw, speed, mvacc):
            if v is not None and not is_finite_number(v):
                return CODE_PARAM_ERROR
        for v, (lo, hi) in zip((x, y, z), TCP_LIMITS_850_MM):
            if v is not None and not lo <= v <= hi:
                return CODE_TCP_LIMIT
        if speed is not None and not 0 < speed <= MAX_TCP_SPEED_MM_S:
            return CODE_OUT_OF_RANGE
        if mvacc is not None and not 0 < mvacc <= MAX_TCP_ACC_MM_S2:
            return CODE_OUT_OF_RANGE
        return CODE_OK

    @staticmethod
    def check_joint_args(servo_id, angle, speed, mvacc, is_radian, n_joints: int = N_JOINTS_850) -> int:
        """``CODE_OK`` or the code a malformed ``set_servo_angle`` call gets."""
        if is_radian:
            return CODE_PARAM_ERROR
        if speed is not None and (not is_finite_number(speed) or not 0 < speed <= MAX_JOINT_SPEED_DEG_S):
            return CODE_OUT_OF_RANGE if is_finite_number(speed) else CODE_PARAM_ERROR
        if mvacc is not None and (not is_finite_number(mvacc) or not 0 < mvacc <= MAX_JOINT_ACC_DEG_S2):
            return CODE_OUT_OF_RANGE if is_finite_number(mvacc) else CODE_PARAM_ERROR
        if servo_id is None or servo_id == 8:
            if not isinstance(angle, Sequence) or isinstance(angle, str) or len(angle) < n_joints:
                return CODE_PARAM_ERROR
            pairs = list(zip(angle[:n_joints], JOINT_LIMITS_850_DEG))
        else:
            if not isinstance(servo_id, int) or not 1 <= servo_id <= n_joints or not is_finite_number(angle):
                return CODE_PARAM_ERROR
            pairs = [(angle, JOINT_LIMITS_850_DEG[servo_id - 1])]
        for a, (lo, hi) in pairs:
            if not is_finite_number(a):
                return CODE_PARAM_ERROR
            if not lo <= a <= hi:
                return CODE_JOINT_LIMIT
        return CODE_OK


class HoldWatcher:
    """Polls `held_fn()` (True while the gripper holds, e.g. ``lambda: arm.get_vacuum_gripper()[1] == VACUUM_ON_HOLDING``)
    from a thread at `hz` while a blocking move runs. `lost` is set on the first False after a True; `on_lost` (for instance
    a call that stops the move) runs once, from the thread. For backends that cannot look during a move call:

        with HoldWatcher(lambda: held(arm), on_lost=arm.emergency_stop_move) as w:
            code = arm.set_servo_angle(..., wait=True)
        if w.lost: ...
    """

    def __init__(self, held_fn, hz: float = 15.0, on_lost=None):
        import threading
        import time
        self._held, self._period, self._on_lost = held_fn, 1.0 / hz, on_lost
        self.lost = False
        self.lost_at: Optional[float] = None
        self._seen_holding = False
        self._stop = threading.Event()
        self._time = time.monotonic
        self._thread = threading.Thread(target=self._run, daemon=True)

    def _run(self):
        while not self._stop.is_set():
            try:
                holding = bool(self._held())
            except Exception:
                holding = self._seen_holding
            if holding:
                self._seen_holding = True
            elif self._seen_holding and not self.lost:
                self.lost, self.lost_at = True, self._time()
                if self._on_lost is not None:
                    self._on_lost()
                return
            self._stop.wait(self._period)

    def __enter__(self):
        self._thread.start()
        return self

    def __exit__(self, *exc):
        self._stop.set()
        self._thread.join(timeout=1.0)
        return False
