"""``ViamArm``: the ``Arm`` contract over a Viam arm component (viam-sdk).

The arm is served by viam-server with the ``viam:ufactory`` module (see
``viam/README.md``); this backend talks gRPC to it and never imports the
xArm SDK. Units stay the contract's: mm and degrees, xArm roll-pitch-yaw.

Mapping onto the Viam arm API:
- ``get_servo_angle`` / ``set_servo_angle``: get_joint_positions /
  move_to_joint_positions (speed and acceleration through do_command
  set_speed / set_acceleration, which the module keeps until changed).
- ``get_position``: get_end_position, orientation vector converted to roll,
  pitch, yaw; ``set_position``: move_to_position, which the module runs as a
  joint-interpolated move to its own inverse kinematics (not a straight
  line: Viam's motion service plans lines, and is the next step).
- Viam reports and commands the *flange*; ``tool_length_mm`` shifts along the
  tool axis so the contract's TCP numbers hold.
- ``motion_enable``, ``set_mode``, ``set_state``: the module owns the
  controller's mode and state, so these return 0 and do nothing;
  ``clean_error`` is do_command clear_error; ``get_state`` and
  ``get_err_warn_code`` read do_command get_state / get_error.
- Vacuum: do_command grab_vacuum / open_vacuum / get_vacuum_state (the
  module's UFACTORY vacuum gripper commands); finger gripper not wired.

The SDK is async; every call here runs on a private event loop in a
background thread, so the sorting loop stays synchronous.

Verification status (issue #74): motion through this class has run only
against UFACTORY's Docker controller simulator, never a real 850, so it is
opt-in: nothing in ``cell`` selects it, only scripts that construct it by
name, and the camera/data role of Viam does not need it. Live obstacles
(``live_obstacles``) stay off by default. Relative moves follow the adapter
contract in docs/sdk-vs-viam.md (omitted relative fields are zero, an explicit
False from the motion service is a failure, non-finite input is refused before
dispatch) and are covered with mocked clients only.
"""
from __future__ import annotations

import asyncio
import logging
import math
import threading
import time
from typing import Any, List, Optional, Tuple

from cell.arm import (Arm, CODE_OK, CODE_NOT_CONNECTED, CODE_HAS_ERROR, CODE_WAIT_FINISH_TIMEOUT,
                      CODE_SUCTION_CUP_TOUT, STATE_SLEEPING, STATE_MOVING, N_JOINTS_850,
                      VACUUM_OFF, VACUUM_ON_EMPTY, VACUUM_ON_HOLDING,
                      resolve_pose_target, resolve_joint_target, check_joint_request)


def rpy_to_orientation_vector(roll_deg: float, pitch_deg: float, yaw_deg: float):
    """xArm roll, pitch, yaw (R = Rz(yaw) Ry(pitch) Rx(roll)) -> Viam OrientationVector."""
    from viam.spatialmath import Quaternion
    r, p, y = (math.radians(v) for v in (roll_deg, pitch_deg, yaw_deg))
    cr, sr, cp, sp, cy, sy = math.cos(r / 2), math.sin(r / 2), math.cos(p / 2), math.sin(p / 2), math.cos(y / 2), math.sin(y / 2)
    # quaternion of Rz(y) Ry(p) Rx(r)
    q = Quaternion(w=cr * cp * cy + sr * sp * sy, i=sr * cp * cy - cr * sp * sy,
                   j=cr * sp * cy + sr * cp * sy, k=cr * cp * sy - sr * sp * cy)
    return q.to_orientation_vector()


def orientation_vector_to_rpy(o_x: float, o_y: float, o_z: float, theta_deg: float) -> Tuple[float, float, float]:
    """Viam OrientationVector -> xArm roll, pitch, yaw in degrees."""
    from viam.spatialmath import OrientationVector
    q = OrientationVector(o_x=o_x, o_y=o_y, o_z=o_z, theta=math.radians(theta_deg)).to_quaternion()
    w, x, y, z = q.w, q.i, q.j, q.k
    # R = Rz(yaw) Ry(pitch) Rx(roll) from the quaternion
    sinp = 2 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2, sinp) if abs(sinp) >= 1 else math.asin(sinp)
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


_WARNED: set = set()      # methods whose swallowed exception has been logged (once per process)


class ViamArm(Arm):
    def __init__(self, address: str = "127.0.0.1:8080", arm_name: str = "arm850", tool_length_mm: float = 0.0,
                 insecure: bool = True, api_key: Optional[str] = None, api_key_id: Optional[str] = None,
                 default_speed_deg_s: float = 60.0, default_acc_deg_s2: float = 600.0, sim: bool = False):
        """``sim=True`` says the arm behind viam-server is the Docker controller simulator, so the
        sorting loop may clear controller errors on its own (cell.arm.Arm.auto_recover_allowed);
        the default, a real arm, never does."""
        self.address, self.arm_name, self.tool_length_mm = address, arm_name, float(tool_length_mm)
        self.sim = bool(sim)
        self.auto_recover_allowed = self.sim
        self.insecure, self.api_key, self.api_key_id = insecure, api_key, api_key_id
        self._speed, self._acc = default_speed_deg_s, default_acc_deg_s2
        self._robot = None
        self._arm = None
        self._motion = None
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._loop.run_forever, name="viam-arm", daemon=True)
        self._thread.start()
        self.calls: List[Tuple[str, float]] = []      # (method, seconds) for latency accounting
        # Live obstacles (PLAN-v2 Area 5 step 6, cell.obstacles): off by default. When on, every
        # transit (a non-linear planned move) first fetches live_camera's point cloud through Viam,
        # clusters what stands on the table outside the pile, the pads and the arm into boxes, and
        # plans against them as well as the declared cell; the linear moves that follow (approach,
        # descend, lift, retreat) reuse the same boxes. A fetch that fails keeps the previous boxes.
        self.live_obstacles = False
        self.n_unrefreshed = 0                        # planned moves made while live_obstacles was on but the last refresh had failed or never ran
        self.n_planned = 0
        self.n_module = 0
        self.live_camera = "cam1"
        self.live_camera_world = None                 # USD camera-to-world (16 floats or 4x4); None: the sim camera's meta
        self.live_settings = None                     # cell.obstacles.ObstacleSettings; None: defaults with the pile excluded
        self.live_zones = None                        # name -> (x, y, yaw) drop pads to exclude (cell.geometry.drop_zones)
        self.live_budget_s = 0.3
        self.live_log: List[dict] = []                # one entry per refresh: ms by stage, points, boxes, error
        self.live_boxes = []
        self._live_geoms = []
        self._cam = None

    # ----- plumbing ---------------------------------------------------------
    def _run(self, coro, timeout: Optional[float] = None):
        fut = asyncio.run_coroutine_threadsafe(coro, self._loop)
        return fut.result(timeout)

    def _do(self, name: str, coro, timeout: Optional[float] = None):
        t0 = time.perf_counter()
        try:
            return self._run(coro, timeout)
        finally:
            self.calls.append((name, time.perf_counter() - t0))

    async def _connect(self):
        from viam.robot.client import RobotClient
        from viam.rpc.dial import DialOptions, Credentials
        from viam.components.arm import Arm as VArm
        # The SDK registers a subtype's client class when its package is imported, and the robot
        # client builds clients only for registered subtypes (and silently skips the rest), so
        # every subtype used later must be imported before at_address: without these two lines
        # MotionClient.from_robot and Camera.from_robot raise ResourceNotFoundError.
        import viam.components.camera  # noqa: F401
        import viam.services.motion  # noqa: F401
        if self.api_key:
            dial = DialOptions.with_api_key(self.api_key, self.api_key_id)
        else:
            dial = DialOptions(insecure=self.insecure, disable_webrtc=True)
        opts = RobotClient.Options(dial_options=dial, refresh_interval=0)
        self._robot = await RobotClient.at_address(self.address, opts)
        self._arm = VArm.from_robot(self._robot, self.arm_name)
        try:
            from viam.services.motion import MotionClient
            self._motion = MotionClient.from_robot(self._robot, "builtin")
        except Exception as exc:                      # no motion service in the config: moves go through the module's IK
            self.last_error = f"motion service: {exc}"
            self._motion = None
            import logging
            logging.getLogger("cell.arm_viam").warning("ViamArm: no motion service client (%s); every move goes through the module's own IK, nothing is planned", exc)
        self.n_planned = 0            # moves that went through the motion service
        self.n_module = 0             # moves that went through the module's own move_to_position

    async def _close(self):
        if self._robot is not None:
            await self._robot.close()
        self._robot = self._arm = None

    def _cmd(self, command: dict, timeout: Optional[float] = 10.0):
        return self._do("do_command", self._arm.do_command(command), timeout)

    def _tool_shift(self, x: float, y: float, z: float, roll: float, pitch: float, yaw: float, sign: float):
        """Move (x, y, z) along the tool's z axis by sign * tool_length (mm). The tool axis in
        the base frame is the third column of R = Rz(yaw) Ry(pitch) Rx(roll)."""
        if self.tool_length_mm == 0.0:
            return x, y, z
        r, p, w = (math.radians(v) for v in (roll, pitch, yaw))
        ax = math.cos(w) * math.sin(p) * math.cos(r) + math.sin(w) * math.sin(r)
        ay = math.sin(w) * math.sin(p) * math.cos(r) - math.cos(w) * math.sin(r)
        az = math.cos(p) * math.cos(r)
        d = sign * self.tool_length_mm
        return x + ax * d, y + ay * d, z + az * d

    def _pose_from_tcp(self, vals):
        """A Viam flange Pose from a TCP [x, y, z, roll, pitch, yaw] in mm and degrees."""
        from viam.components.arm import Pose
        fx, fy, fz = self._tool_shift(*vals, sign=-1.0)
        ov = rpy_to_orientation_vector(vals[3], vals[4], vals[5])
        return Pose(x=fx, y=fy, z=fz, o_x=ov.o_x, o_y=ov.o_y, o_z=ov.o_z, theta=math.degrees(ov.theta))

    LINE_TOLERANCE_MM = 2.0
    LINE_ORIENTATION_TOLERANCE_DEG = 2.0
    plan_transits = True            # transits through the motion service (obstacles, tool) rather than the module's IK
    # The module runs pose moves and plain joint moves in the controller's servo mode (mode 1):
    # it streams joint targets at 100 Hz at the joint speed asked for and the controller trusts
    # them, so the controller's Cartesian limit in servo mode (error C60, "linear speed exceeds
    # limit in ServoJ mode") trips when the flange passes about 1000 mm/s. viam-speed-v1
    # (results/area-4-motion.md) measured the loop's transits at 0.68 m: 11 to 13 mm/s of flange
    # speed per deg/s of joint speed, 60 deg/s peaks at 756 mm/s and never trips, 80 trips on the
    # widest planned path (1304 mm/s), 120 trips on most. Servo-mode moves are capped here; a
    # joint move with direct=True goes as the module's mode-0 point-to-point command (the
    # controller's own planner, which has no C60) and may use the full joint speed: 120 deg/s
    # ran every transit clean at 1.67 s against 3.05 s at the old 40 deg/s cap.
    MAX_SERVO_DEG_S = 60.0
    TABLE_TOP_MARGIN_MM = 15.0      # the declared table top sits this far below the real one: the cup works down to 10 mm
    # The ceiling as an obstacle (issue #66 layer 2): a slab whose underside is the arm's ceiling_z_m, over the whole
    # cell, in every WorldState the motion service plans against, so a planned path that would take any link (the
    # module's 850 kinematics boxes) or the cup (the config's capsule) above the ceiling has no solution. None: no slab.
    CEILING_SLAB_MM = (4000.0, 4000.0, 100.0)

    def set_ceiling(self, ceiling_z_m) -> None:
        """Set or clear the ceiling (cell.arm.Arm.set_ceiling); the planner's slab follows it."""
        super().set_ceiling(ceiling_z_m)
        self._static_geoms = None
        self._world_state = None

    def ceiling_geometry(self):
        """The ceiling slab as a Viam Geometry in the world frame (None with the ceiling off)."""
        if self.ceiling_z_m is None:
            return None
        from viam.proto.common import Geometry, RectangularPrism, Pose, Vector3
        sx, sy, sz = self.CEILING_SLAB_MM
        return Geometry(center=Pose(x=0, y=0, z=self.ceiling_z_m * 1000.0 + sz / 2, o_z=1),
                        box=RectangularPrism(dims_mm=Vector3(x=sx, y=sy, z=sz)), label="ceiling")

    def world_state(self):
        """The cell as obstacles for the motion service: the two table tops (their top face lowered by
        TABLE_TOP_MARGIN_MM so a pick at 10 mm is not a collision) and every pipe of the frame as a
        capsule, built once from cell.geometry, plus the live boxes of the last refresh_live_obstacles
        (none unless live_obstacles is on)."""
        from viam.proto.common import WorldState, GeometriesInFrame
        static = self._static_geometries()
        if not self._live_geoms:
            if getattr(self, "_world_state", None) is None:
                self._world_state = WorldState(obstacles=[GeometriesInFrame(reference_frame="world", geometries=static)])
            return self._world_state
        return WorldState(obstacles=[GeometriesInFrame(reference_frame="world", geometries=list(static) + list(self._live_geoms))])

    def _static_geometries(self):
        if getattr(self, "_static_geoms", None) is not None:
            return self._static_geoms
        from viam.proto.common import Geometry, RectangularPrism, Capsule, Pose, Vector3
        from cell import geometry as G
        geoms = []
        thick = 60.0
        for i, sy in ((1, 1), (2, -1)):
            yc = sy * G.TABLE_CENTRE_Y * 1000
            geoms.append(Geometry(center=Pose(x=0, y=yc, z=-self.TABLE_TOP_MARGIN_MM - thick / 2, o_z=1),
                                  box=RectangularPrism(dims_mm=Vector3(x=G.TABLE_LENGTH * 1000, y=G.TABLE_WIDTH * 1000, z=thick)),
                                  label=f"table{i}"))
        for name, p0, p1 in G.frame_parts():
            a = [v * 1000 for v in p0]; b = [v * 1000 for v in p1]
            d = [b[k] - a[k] for k in range(3)]; L = math.sqrt(sum(v * v for v in d))
            if L < 1e-6:
                continue
            u = [v / L for v in d]
            # a capsule's axis is its local z: orient z along the pipe (orientation vector = the axis)
            geoms.append(Geometry(center=Pose(x=(a[0] + b[0]) / 2, y=(a[1] + b[1]) / 2, z=(a[2] + b[2]) / 2,
                                              o_x=u[0], o_y=u[1], o_z=u[2], theta=0),
                                  capsule=Capsule(radius_mm=G.PIPE_R * 1000, length_mm=L + 2 * G.PIPE_R * 1000), label=name))
        slab = self.ceiling_geometry()
        if slab is not None:
            geoms.append(slab)
        self._static_geoms = geoms
        self.n_obstacles = len(geoms)
        return geoms

    # ----- live obstacles -----------------------------------------------------
    async def _fetch_cloud(self):
        """The overhead camera's point cloud in the world frame and the TCP's xy (m), on the loop."""
        from viam.components.camera import Camera
        from cell import obstacles as O
        if self._cam is None:
            try:
                self._cam = Camera.from_robot(self._robot, self.live_camera)
            except Exception:                                   # a client connected before the camera subtype was imported
                await self._robot.refresh()
                self._cam = Camera.from_robot(self._robot, self.live_camera)
        if self.live_camera_world is None:                      # the sim module publishes its pose; a real camera is calibrated
            meta = await self._cam.do_command({"meta": True})
            self.live_camera_world = [float(v) for v in meta["camera_world_usd_rowvector"]]
        p = await self._arm.get_end_position()
        roll, pitch, yaw = orientation_vector_to_rpy(p.o_x, p.o_y, p.o_z, p.theta)
        tx, ty, _ = self._tool_shift(p.x, p.y, p.z, roll, pitch, yaw, sign=+1.0)
        t0 = time.perf_counter()
        pcd, _mime = await self._cam.get_point_cloud()
        t_fetch = time.perf_counter() - t0
        pts = O.camera_to_world(O.parse_pcd(pcd), self.live_camera_world)
        return pts, (tx / 1000.0, ty / 1000.0), t_fetch

    def _warn_once(self, key: str, exc) -> None:
        """Log the swallowed exception text at WARNING, once per method per process."""
        if key in _WARNED:
            return
        _WARNED.add(key)
        logging.getLogger(__name__).warning("ViamArm.%s failed (%s: %s); returning the fallback value", key, type(exc).__name__, exc)

    def motion_present(self) -> bool:
        """True when the motion service client was attached (False: every move is the module's own)."""
        return self._motion is not None

    def refresh_live_obstacles(self) -> List:
        """Fetch the cloud, cluster it (cell.obstacles) and replace the live boxes; on any error keep
        the previous boxes. Appends a timing entry to live_log and returns the boxes."""
        from cell import obstacles as O
        t0 = time.perf_counter()
        entry = {"fetch_ms": 0.0, "cluster_ms": 0.0, "total_ms": 0.0, "n_points": 0, "n_boxes": len(self.live_boxes), "error": None}
        try:
            pts, tcp_xy, t_fetch = self._run(self._fetch_cloud(), 10.0)
            t1 = time.perf_counter()
            s = self.live_settings
            if s is None:
                s = O.ObstacleSettings(exclude_rects=O.static_exclusions(self.live_zones))
                self.live_settings = s
            boxes = O.cluster_boxes(pts, s, extra_circles=O.arm_exclusions(tcp_xy))
            self.live_boxes = boxes
            self._live_geoms = O.viam_geometries(boxes)
            entry.update(fetch_ms=t_fetch * 1000, cluster_ms=(time.perf_counter() - t1) * 1000, n_points=int(len(pts)), n_boxes=len(boxes))
        except Exception as exc:
            self.last_error = str(exc)
            entry["error"] = str(exc)[:200]
            if not getattr(self, "_warned_live", False):
                self._warned_live = True
                logging.getLogger(__name__).warning("ViamArm: live obstacle refresh failed (%s: %s); keeping the previous boxes "
                                                    "(further failures are in live_log)", type(exc).__name__, exc)
        entry["total_ms"] = (time.perf_counter() - t0) * 1000
        entry["over_budget"] = entry["total_ms"] > self.live_budget_s * 1000
        self.live_log.append(entry)
        return self.live_boxes

    def live_summary(self) -> str:
        """One line on the refreshes so far: count, failures, median and worst cost, boxes seen."""
        ok = [e for e in self.live_log if e["error"] is None]
        if not self.live_log:
            return f"live obstacles: no refresh; {self.n_unrefreshed} planned moves ran with no successful refresh"
        tot = sorted(e["total_ms"] for e in ok) or [0.0]
        fetch = sorted(e["fetch_ms"] for e in ok) or [0.0]
        clus = sorted(e["cluster_ms"] for e in ok) or [0.0]
        return (f"live obstacles: {len(self.live_log)} refreshes, {len(self.live_log) - len(ok)} failed, "
                f"{sum(e['over_budget'] for e in ok)} over {self.live_budget_s * 1000:.0f} ms; total median {tot[len(tot) // 2]:.0f} ms "
                f"max {tot[-1]:.0f} (fetch median {fetch[len(fetch) // 2]:.0f}, cluster median {clus[len(clus) // 2]:.0f}); "
                f"points median {sorted(e['n_points'] for e in ok)[len(ok) // 2] if ok else 0}; boxes per refresh "
                f"{min(e['n_boxes'] for e in ok) if ok else 0}..{max(e['n_boxes'] for e in ok) if ok else 0}; "
                f"{self.n_unrefreshed} planned moves ran with no successful refresh")

    def _move_coro(self, pose, linear: bool):
        """A plain move_to_position (the module's IK, joint-interpolated), or a straight line
        through the motion service under a linear constraint (viam-motion-v1: 0 mm off the line).
        With live_obstacles on, a transit refreshes the live boxes first (the linear moves that
        follow it reuse them)."""
        if self.live_obstacles and not linear and self._motion is not None and self.plan_transits:
            self.refresh_live_obstacles()
        if self._motion is not None and (linear or self.plan_transits):
            from viam.proto.common import PoseInFrame
            from viam.proto.service.motion import Constraints, LinearConstraint
            c = None
            if linear:
                c = Constraints(linear_constraint=[LinearConstraint(line_tolerance_mm=self.LINE_TOLERANCE_MM,
                                                                    orientation_tolerance_degs=self.LINE_ORIENTATION_TOLERANCE_DEG)])
            self.n_planned += 1
            if self.live_obstacles and (not self.live_log or self.live_log[-1]["error"] is not None):
                self.n_unrefreshed += 1
            return self._motion.move(self.arm_name, PoseInFrame(reference_frame="world", pose=pose),
                                     world_state=self.world_state(), constraints=c)
        self.n_module += 1
        if (linear or self.plan_transits) and self._motion is None and not getattr(self, "_warned_degrade", False):
            import logging
            logging.getLogger("cell.arm_viam").warning("ViamArm: a %s move was asked for but no motion service is attached; "
                                                      "falling back to the module's move_to_position (this run is NOT planned)",
                                                      "linear" if linear else "planned")
            self._warned_degrade = True
            self.last_error = "no motion service: moves are the module's own"
        return self._arm.move_to_position(pose)

    def motion_summary(self) -> str:
        """One line for the RESULT log: whether the motion service was attached and how many moves
        went each way. A run that claims planning must show n_planned > 0 here."""
        return (f"motion service {'attached' if self._motion is not None else 'ABSENT'}: "
                f"{getattr(self, 'n_planned', 0)} planned moves, {getattr(self, 'n_module', 0)} module moves")

    def submit_tcp_move(self, vals, speed=None, mvacc=None, linear=False):
        """Non-blocking TCP move; returns a concurrent.futures.Future (for a mirror that must keep
        stepping while the controller moves). linear=True plans a straight line."""
        if speed is not None:
            self._apply_speed(self._servo_speed(max(3.0, min(180.0, speed * 0.15))), None if mvacc is None else max(1.0, min(1145.0, mvacc * 0.15)))
        return asyncio.run_coroutine_threadsafe(self._move_coro(self._pose_from_tcp(vals), linear), self._loop)

    def submit_joint_move(self, target, speed=None, mvacc=None, direct=False):
        """Non-blocking move_to_joint_positions; returns a Future. direct=True asks the module for
        its mode-0 point-to-point move (extra {"direct": true}) at the full speed; otherwise the
        servo-streamed move, capped at MAX_SERVO_DEG_S."""
        from viam.components.arm import JointPositions
        self._apply_speed(self._servo_speed(speed, direct), mvacc)
        extra = {"direct": True} if direct else None
        return asyncio.run_coroutine_threadsafe(self._arm.move_to_joint_positions(JointPositions(values=list(target)), extra=extra), self._loop)

    @classmethod
    def _servo_speed(cls, speed_deg_s, direct=False):
        """The joint speed to send: as asked for a direct (mode 0) move, else within the servo cap."""
        if speed_deg_s is None:
            return None
        return float(speed_deg_s) if direct else min(float(speed_deg_s), cls.MAX_SERVO_DEG_S)

    def is_moving(self) -> bool:
        return bool(self._do("is_moving", self._arm.is_moving(), 5.0))

    # ----- connection, enable, mode, state ----------------------------------
    def connect(self, port: Optional[str] = None, **kwargs) -> None:
        if port:
            self.address = port
        self._do("connect", self._connect(), 30.0)

    def disconnect(self) -> None:
        if self._robot is not None:
            self._do("disconnect", self._close(), 10.0)

    def connected(self) -> bool:
        return self._arm is not None

    def motion_enable(self, enable: bool = True, servo_id: Optional[int] = None) -> int:
        return CODE_OK if self.connected() else CODE_NOT_CONNECTED

    def set_mode(self, mode: int = 0, detection_param: int = 0) -> int:
        return CODE_OK if self.connected() else CODE_NOT_CONNECTED

    def set_state(self, state: int = 0) -> int:
        return CODE_OK if self.connected() else CODE_NOT_CONNECTED

    def get_state(self) -> Tuple[int, int]:
        if not self.connected():
            return CODE_NOT_CONNECTED, 0
        try:
            r = self._cmd({"get_state": True})
            st = r.get("state")
            if isinstance(st, (list, tuple)) and len(st) >= 2:
                return int(st[0]), int(st[1])
            return CODE_OK, int(st) if st is not None else STATE_SLEEPING
        except Exception as exc:
            self._warn_once("get_state", exc)
            moving = self._do("is_moving", self._arm.is_moving(), 5.0)
            return CODE_OK, STATE_MOVING if moving else STATE_SLEEPING

    def get_err_warn_code(self, show: bool = False, lang: str = "en") -> Tuple[int, List[int]]:
        if not self.connected():
            return CODE_NOT_CONNECTED, [0, 0]
        try:
            r = self._cmd({"get_error": True})
            err = r.get("error", r.get("error_code", 0))
            code = int(err[0]) if isinstance(err, (list, tuple)) else int(err or 0)
            return CODE_OK, [code, 0]
        except Exception as exc:
            self._warn_once("get_err_warn_code", exc)
            return CODE_HAS_ERROR, [0, 0]

    def clean_error(self) -> int:
        if not self.connected():
            return CODE_NOT_CONNECTED
        try:
            self._cmd({"clear_error": True})
            return CODE_OK
        except Exception as exc:
            self._warn_once("clean_error", exc)
            return CODE_HAS_ERROR

    def emergency_stop(self) -> None:
        if self.connected():
            self._do("stop", self._arm.stop(), 5.0)

    # ----- motion -------------------------------------------------------------
    def _apply_speed(self, speed_deg_s: Optional[float], acc_deg_s2: Optional[float]):
        if speed_deg_s is not None and speed_deg_s != self._speed:
            self._cmd({"set_speed": float(speed_deg_s)}); self._speed = float(speed_deg_s)
        if acc_deg_s2 is not None and acc_deg_s2 != self._acc:
            self._cmd({"set_acceleration": float(acc_deg_s2)}); self._acc = float(acc_deg_s2)

    def set_position(self, x=None, y=None, z=None, roll=None, pitch=None, yaw=None, radius=None, speed=None,
                     mvacc=None, mvtime=None, relative=False, is_radian=None, wait=False, timeout=None, **kwargs) -> int:
        """TCP pose in mm and degrees. ``speed`` is the contract's mm/s; the module moves in joint
        space, so it is turned into a joint speed by a rough 1 mm/s ~ 0.15 deg/s rule (an 850 mm
        arm) and clipped to the module's range.

        Adapter contract (issue #74, docs/sdk-vs-viam.md): absolute, an omitted field keeps its
        current value; relative, an omitted field is a zero delta and a given one is added to the
        current value once. A non-finite field is refused (``CODE_PARAM_ERROR``) before the pose
        is read, and the resolved absolute target goes through ``check_pose_args`` before anything
        is sent. An explicit ``False`` from the motion service (``MotionClient.move`` returns
        ``response.success``) is a failure (``CODE_HAS_ERROR``, ``last_error`` says so); ``None``
        (the arm API's move_to_position) is success. Relative moves are covered by unit tests with
        mocked clients only, not yet against a controller; no caller in the repo uses them."""
        if not self.connected():
            return CODE_NOT_CONNECTED
        fields = (x, y, z, roll, pitch, yaw)
        bad = self.check_pose_args(None, None, None, None, None, None, speed, mvacc, is_radian)
        if bad == CODE_OK:
            bad, _ = resolve_pose_target([0.0] * 6, fields, relative)        # finiteness before any read
        if bad != CODE_OK:
            self.last_error = f"set_position refused ({bad}): {fields} relative={relative}"
            return bad
        code, cur = self.get_position()
        if code != CODE_OK:
            return code
        bad, vals = resolve_pose_target(cur, fields, relative)
        if bad == CODE_OK:
            bad = self.check_pose_args(*vals, speed, mvacc, is_radian)
        if bad == CODE_OK:
            bad = self.check_ceiling_poses([vals], "set_position")          # issue #66 layer 1
        if bad != CODE_OK:
            self.last_error = f"set_position refused ({bad}): target {vals} from {fields} relative={relative}"
            return bad
        pose = self._pose_from_tcp(vals)
        if speed is not None:
            self._apply_speed(self._servo_speed(max(3.0, min(180.0, speed * 0.15))), None if mvacc is None else max(1.0, min(1145.0, mvacc * 0.15)))
        try:
            result = self._do("move_to_position", self._move_coro(pose, linear=kwargs.get("linear", True)), timeout)
        except Exception as exc:
            self.last_error = str(exc)
            return CODE_WAIT_FINISH_TIMEOUT if "timeout" in str(exc).lower() else CODE_HAS_ERROR
        if result is False:                       # the motion service said it did not reach the goal
            self.last_error = "motion service move returned success=False"
            return CODE_HAS_ERROR
        return CODE_OK

    def get_position(self, is_radian: Optional[bool] = None) -> Tuple[int, List[float]]:
        if not self.connected():
            return CODE_NOT_CONNECTED, []
        try:
            p = self._do("get_end_position", self._arm.get_end_position(), 5.0)
        except Exception as exc:                 # a module busy recovering answers late: a code, not a crash
            self.last_error = str(exc)
            return CODE_HAS_ERROR, []
        roll, pitch, yaw = orientation_vector_to_rpy(p.o_x, p.o_y, p.o_z, p.theta)
        x, y, z = self._tool_shift(p.x, p.y, p.z, roll, pitch, yaw, sign=+1.0)
        return CODE_OK, [x, y, z, roll, pitch, yaw]

    def set_servo_angle(self, servo_id=None, angle=None, speed=None, mvacc=None, mvtime=None, relative=False,
                        is_radian=None, wait=False, timeout=None, radius=None, **kwargs) -> int:
        """Joint move in degrees. Shape and finiteness are checked on the request itself (absolute
        or relative) before the angles are read; the resolved absolute target (a single joint
        changes, the others stay) is limit-checked before move_to_joint_positions is sent."""
        if not self.connected():
            return CODE_NOT_CONNECTED
        bad = check_joint_request(servo_id, angle, N_JOINTS_850)
        if bad == CODE_OK and not relative:
            bad = self.check_joint_args(servo_id, angle, speed, mvacc, is_radian)
        elif bad == CODE_OK:
            bad = self.check_joint_args(None, [0.0] * N_JOINTS_850, speed, mvacc, is_radian)   # speed, mvacc, is_radian
        if bad != CODE_OK:
            self.last_error = f"set_servo_angle refused ({bad}): servo_id={servo_id} angle={angle} relative={relative}"
            return bad
        code, cur = self.get_servo_angle()
        if code != CODE_OK:
            return code
        bad, target = resolve_joint_target(cur, servo_id, angle, relative, N_JOINTS_850)
        if bad == CODE_OK:
            bad = self.check_joint_args(None, target, speed, mvacc, is_radian)
        if bad == CODE_OK:
            bad = self.check_ceiling_joints(cur[:N_JOINTS_850], target, "set_servo_angle")   # no FK here: noted once, passes
        if bad != CODE_OK:
            self.last_error = f"set_servo_angle refused ({bad}): target {target} relative={relative}"
            return bad
        from viam.components.arm import JointPositions
        direct = bool(kwargs.get("direct", False))
        self._apply_speed(self._servo_speed(speed, direct), mvacc)
        try:
            self._do("move_to_joint_positions", self._arm.move_to_joint_positions(JointPositions(values=target), extra={"direct": True} if direct else None), timeout)
        except Exception as exc:
            self.last_error = str(exc)
            return CODE_WAIT_FINISH_TIMEOUT if "timeout" in str(exc).lower() else CODE_HAS_ERROR
        return CODE_OK

    def get_servo_angle(self, servo_id=None, is_radian=None, is_real=False) -> Tuple[int, Any]:
        if not self.connected():
            return CODE_NOT_CONNECTED, []
        try:
            jp = self._do("get_joint_positions", self._arm.get_joint_positions(), 5.0)
        except Exception as exc:
            self.last_error = str(exc)
            return CODE_HAS_ERROR, []
        q = [float(v) for v in jp.values][:N_JOINTS_850]
        if servo_id is not None and servo_id != 8:
            return CODE_OK, q[servo_id - 1]
        return CODE_OK, q

    # ----- vacuum and gripper -------------------------------------------------
    def set_vacuum_gripper(self, on, wait=False, timeout=3, delay_sec=None, sync=True, hardware_version=1) -> int:
        if not self.connected():
            return CODE_NOT_CONNECTED
        try:
            self._cmd({"grab_vacuum": True} if on else {"open_vacuum": True})
        except Exception as exc:
            self.last_error = str(exc)
            return CODE_HAS_ERROR
        if on and wait:
            t_end = time.time() + timeout
            while time.time() < t_end:
                code, st = self.get_vacuum_gripper()
                if st == VACUUM_ON_HOLDING:
                    return CODE_OK
                time.sleep(0.1)
            return CODE_SUCTION_CUP_TOUT
        return CODE_OK

    def get_vacuum_gripper(self, hardware_version=1) -> Tuple[int, int]:
        if not self.connected():
            return CODE_NOT_CONNECTED, VACUUM_OFF
        try:
            r = self._cmd({"get_vacuum_state": True})
        except Exception as exc:
            self._warn_once("get_vacuum_gripper", exc)
            return CODE_HAS_ERROR, VACUUM_OFF
        st = r.get("vacuum_state", r.get("state", r))
        if isinstance(st, dict):
            on = bool(st.get("on", st.get("enabled", False))); holding = bool(st.get("holding", st.get("gripped", False)))
            return CODE_OK, VACUUM_ON_HOLDING if holding else (VACUUM_ON_EMPTY if on else VACUUM_OFF)
        try:
            return CODE_OK, int(st)
        except (TypeError, ValueError):
            return CODE_OK, VACUUM_OFF

    def set_gripper_enable(self, enable, **kwargs) -> int:
        return CODE_OK if self.connected() else CODE_NOT_CONNECTED

    def set_gripper_position(self, pos, wait=False, speed=None, auto_enable=False, timeout=None, **kwargs) -> int:
        if not self.connected():
            return CODE_NOT_CONNECTED
        try:
            self._cmd({"setup_gripper": True, "move_gripper": float(pos)})
            return CODE_OK
        except Exception as exc:
            self.last_error = str(exc)
            return CODE_HAS_ERROR

    def get_gripper_position(self, **kwargs) -> Tuple[int, float]:
        if not self.connected():
            return CODE_NOT_CONNECTED, 0.0
        try:
            r = self._cmd({"get_gripper": True})
            return CODE_OK, float(r.get("gripper", r.get("position", 0.0)))
        except Exception as exc:
            self._warn_once("get_gripper_position", exc)
            return CODE_HAS_ERROR, 0.0
