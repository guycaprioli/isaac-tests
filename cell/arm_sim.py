"""SimArm: the Arm contract (cell/arm.py) on the Isaac Sim model of the 850.

Builds on FakeArm for the controller bookkeeping (connect, enable, mode,
state, error codes) and replaces the motion and the vacuum gripper with the
simulation: Cartesian moves are straight lines in TCP space tracked by the
closed-loop Jacobian IK of cell/ik.py, joint moves are interpolated joint
targets, and the suction cup is an Isaac surface gripper on the flange.

Frames: the SDK's base frame is the sim world frame. The TCP sits
`tool_length` along the flange's z axis. The TCP orientation follows the SDK
convention (roll 180, pitch 0 = tool straight down) by a constant correction
measured once on the asset (constants in the class) and re-measurable with
`calibrate_zero()`, which teleports the arm to all joints zero, where the SDK
reports roll 180, pitch 0, yaw 0. Build the SimArm before the timeline plays
(the surface gripper's attachment joint must exist at simulation start) and
call `calibrate_zero()` afterwards only with nothing near the arm.

Every move blocks until done (the `wait` flag is accepted; wait=False still
runs the move to completion, which the SDK would do asynchronously).
"""
from __future__ import annotations

import math
from typing import Any, List, Optional, Tuple

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

from cell.arm import (
    CODE_EMERGENCY_STOP, CODE_NOT_CONNECTED, CODE_OK, CODE_PARAM_ERROR, CODE_SUCTION_CUP_TOUT,
    CODE_WAIT_FINISH_TIMEOUT, DEFAULT_JOINT_ACC_DEG_S2, DEFAULT_JOINT_SPEED_DEG_S, DEFAULT_TCP_ACC_MM_S2,
    DEFAULT_TCP_SPEED_MM_S, N_JOINTS_850, STATE_MOVING, STATE_SLEEPING, STATE_STOPPED, VACUUM_OFF,
    VACUUM_ON_EMPTY, VACUUM_ON_HOLDING,
)
from cell.arm_fake import FakeArm
from cell import ik

DT = 1.0 / 60.0


def rpy_to_gf(roll_deg, pitch_deg, yaw_deg) -> Gf.Matrix3d:
    """SDK roll/pitch/yaw (fixed axes, R = Rz(yaw) Ry(pitch) Rx(roll)) as a Gf row-vector matrix."""
    rx = Gf.Matrix3d(Gf.Rotation(Gf.Vec3d(1, 0, 0), roll_deg))
    ry = Gf.Matrix3d(Gf.Rotation(Gf.Vec3d(0, 1, 0), pitch_deg))
    rz = Gf.Matrix3d(Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw_deg))
    return rx * ry * rz        # row vectors: apply roll first, then pitch, then yaw


def gf_to_rpy(R: Gf.Matrix3d) -> Tuple[float, float, float]:
    """Inverse of rpy_to_gf, degrees. Column-form M = R^T, M = Rz Ry Rx."""
    m20, m21, m22 = R[0][2], R[1][2], R[2][2]
    m10, m00 = R[0][1], R[0][0]
    pitch = -math.asin(max(-1.0, min(1.0, m20)))
    if abs(math.cos(pitch)) > 1e-6:
        roll = math.atan2(m21, m22)
        yaw = math.atan2(m10, m00)
    else:                                   # gimbal lock: put everything in yaw
        roll = 0.0
        yaw = math.atan2(-R[1][0], R[1][1])
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def _trapezoid(total, vmax, acc):
    """Duration and a progress function s(t) in [0, 1] for a distance `total`."""
    if total <= 1e-9:
        return 0.0, (lambda t: 1.0)
    t_acc = vmax / acc
    d_acc = 0.5 * acc * t_acc ** 2
    if 2 * d_acc >= total:                 # triangular
        t_acc = math.sqrt(total / acc)
        T = 2 * t_acc
        def s(t):
            t = max(0.0, min(T, t))
            if t < t_acc:
                return 0.5 * acc * t * t / total
            return (total - 0.5 * acc * (T - t) ** 2) / total
        return T, s
    t_flat = (total - 2 * d_acc) / vmax
    T = 2 * t_acc + t_flat
    def s(t):
        t = max(0.0, min(T, t))
        if t < t_acc:
            return 0.5 * acc * t * t / total
        if t < t_acc + t_flat:
            return (d_acc + vmax * (t - t_acc)) / total
        return (total - 0.5 * acc * (T - t) ** 2) / total
    return T, s


class SimArm(FakeArm):
    def __init__(self, app, stage, articulation, link_prim, tool_length: float = 0.20, cup_radius: float = 0.015,
                 coaxial_force_limit: float = 40.0, shear_force_limit: float = 20.0, max_grip_distance: float = 0.02,
                 lead_rad: float = 0.15, settle_timeout_s: float = 3.0, calibrate_zero: bool = False,
                 gripper: bool = True, tool_visual: bool = True, retry_interval: float = 1.0,
                 joint_enabled_at_start: bool = True, forward_sign: int = 1):
        super().__init__(port="sim")
        self.app, self.stage, self.arm, self.link = app, stage, articulation, link_prim
        self.tool_length = float(tool_length)
        self.lead_rad, self.settle_timeout_s = lead_rad, settle_timeout_s
        self.jac_row = articulation.link_names.index(link_prim.GetName()) - 1
        self._zero_joint_friction()
        self.lo, self.hi = (a.numpy()[0].astype(float) for a in articulation.get_dof_limits())
        self.sim_time = 0.0
        self.moves: List[dict] = []
        self.gripper = None
        # Measured on the Isaac uf850 asset at all joints zero and checked against UFACTORY's 850
        # controller simulator (firmware v2.4.0, see RESULTS.md): at that pose the controller reports
        # the flange at (150.0, 0, 238.0) mm, roll 180, pitch 0, yaw 0, which is exactly the model's
        # link6 origin with its axes. So the correction is identity and the flange offset is zero.
        # (The SDK source's [201.5, 0, 140.5] is another model's pose.) calibrate_zero re-measures
        # against SDK_ZERO_FLANGE_M by teleporting to the zero pose; only with nothing near the arm.
        self.C = Gf.Matrix3d(1.0)
        self.flange_offset_local = Gf.Vec3d(0.0, 0.0, 0.0)
        self.zero_pose_check = None
        if calibrate_zero:
            self.calibrate_zero()         # only with the simulation already running
        if tool_visual:
            self._build_tool(cup_radius)
        if gripper:
            self._build_gripper(coaxial_force_limit, shear_force_limit, max_grip_distance,
                                retry_interval, joint_enabled_at_start, forward_sign)

    # ----- construction -------------------------------------------------------
    def wrist_camera_path(self):
        """A D405 on the flange, 60 mm along the tool's x, looking along the tool; created on first use."""
        path = str(self.link.GetPath()) + "/wrist_cam"
        if not self.stage.GetPrimAtPath(path):
            from cell import build as B, geometry as G
            from pxr import Gf as _Gf
            # Camera looks down its -Z. Tool axis is link +Z, so turn the camera to look along +Z.
            R = _Gf.Matrix3d(_Gf.Rotation(_Gf.Vec3d(1, 0, 0), 180.0))
            m = _Gf.Matrix4d(R, self.flange_offset_local + _Gf.Vec3d(G.WRIST_CAMERA_OFFSET[0], G.WRIST_CAMERA_OFFSET[1], 0.0))
            B.camera(self.stage, path, G.D405_HFOV_DEG, m)
        return path

    def _build_tool(self, cup_radius):
        base = str(self.link.GetPath()) + "/tool"
        UsdGeom.Xform.Define(self.stage, base)
        stalk = UsdGeom.Cylinder.Define(self.stage, base + "/stalk")
        f = self.flange_offset_local
        stalk.CreateRadiusAttr(0.012); stalk.CreateHeightAttr(self.tool_length - 0.012); stalk.CreateAxisAttr("Z")
        UsdGeom.Xformable(stalk.GetPrim()).AddTranslateOp().Set(f + Gf.Vec3d(0, 0, (self.tool_length - 0.012) / 2))
        stalk.CreateDisplayColorAttr([Gf.Vec3f(0.2, 0.2, 0.22)])
        cup = UsdGeom.Cylinder.Define(self.stage, base + "/cup")
        cup.CreateRadiusAttr(cup_radius); cup.CreateHeightAttr(0.012); cup.CreateAxisAttr("Z")
        UsdGeom.Xformable(cup.GetPrim()).AddTranslateOp().Set(f + Gf.Vec3d(0, 0, self.tool_length - 0.006))
        cup.CreateDisplayColorAttr([Gf.Vec3f(0.1, 0.1, 0.1)])

    def _build_gripper(self, coaxial, shear, max_dist, retry_interval=1.0, joint_enabled=True, forward_sign=1):
        from isaacsim.robot.surface_gripper import GripperView, create_surface_gripper
        from usd.schema.isaac import robot_schema
        link_path = str(self.link.GetPath())
        gprim = create_surface_gripper(self.stage, link_path)
        gprim.GetAttribute(robot_schema.Attributes.COAXIAL_FORCE_LIMIT.name).Set(float(coaxial))
        gprim.GetAttribute(robot_schema.Attributes.SHEAR_FORCE_LIMIT.name).Set(float(shear))
        gprim.GetAttribute(robot_schema.Attributes.MAX_GRIP_DISTANCE.name).Set(float(max_dist))
        try:
            gprim.GetAttribute(robot_schema.Attributes.RETRY_INTERVAL.name).Set(float(retry_interval))
        except Exception:
            pass
        joint = UsdPhysics.Joint.Define(self.stage, Sdf.Path(link_path + "/cup_joint"))
        # The gripper plugin drives this joint (sets its second body when it grips). It must not be
        # folded into the arm's articulation, or it pins the flange to the world.
        joint.CreateJointEnabledAttr().Set(bool(joint_enabled))
        joint.CreateExcludeFromArticulationAttr().Set(True)
        robot_schema.ApplyAttachmentPointAPI(joint.GetPrim())
        joint.GetPrim().GetAttribute(robot_schema.Attributes.FORWARD_AXIS.name).Set(UsdPhysics.Tokens.x)
        for limit in ("rotX", "rotY", "rotZ", "transX", "transY", "transZ"):
            lim = UsdPhysics.LimitAPI.Apply(joint.GetPrim(), limit)
            lim.CreateHighAttr().Set(-1); lim.CreateLowAttr().Set(1)
        joint.CreateBody0Rel().SetTargets([link_path])
        tip = self.flange_offset_local + Gf.Vec3d(0, 0, self.tool_length)
        joint.CreateLocalPos0Attr().Set(Gf.Vec3f(tip[0], tip[1], tip[2]))
        # x -> +z (forward along the tool, out of the cup); forward_sign=-1 flips it for tests.
        joint.CreateLocalRot0Attr().Set(Gf.Quatf(0.70710678, 0, -0.70710678 * forward_sign, 0))
        joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))
        joint.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
        gprim.GetRelationship(robot_schema.Relations.ATTACHMENT_POINTS.name).SetTargets([joint.GetPath()])
        self.gripper_path = str(gprim.GetPath())
        self.gripper = GripperView(paths=self.gripper_path)

    def calibrate_zero(self):
        """Re-measure the frame correction and flange offset at the all-zero pose. Needs the
        simulation playing and nothing near the arm (the pose folds the forearm down)."""
        q_now = self.arm.get_dof_position_targets().numpy()[0].astype(float)
        self._teleport(np.zeros(len(q_now)))
        M = ik.link_world(self.link)
        R6 = M.ExtractRotationMatrix()
        p6 = M.ExtractTranslation()
        self.C = Gf.Matrix3d(Gf.Rotation(Gf.Vec3d(1, 0, 0), 180.0)) * R6.GetInverse()
        # What the controller reports for the flange at this pose, in metres.
        sdk_zero = Gf.Vec3d(*self.SDK_ZERO_FLANGE_M)
        self.flange_offset_local = (sdk_zero - p6) * R6.GetInverse()
        flange = p6 + self.flange_offset_local * R6          # equals sdk_zero by construction
        self.zero_pose_check = {"link6_mm": (p6[0] * 1000, p6[1] * 1000, p6[2] * 1000),
                                "flange_mm": (flange[0] * 1000, flange[1] * 1000, flange[2] * 1000),
                                "offset_mm": tuple(v * 1000 for v in self.flange_offset_local),
                                "axes_ok": abs((Gf.Vec3d(0, 0, 1) * R6)[2] + 1.0) < 0.02 and abs((Gf.Vec3d(1, 0, 0) * R6)[0] - 1.0) < 0.02}
        self._teleport(q_now)

    def _teleport(self, q):
        q = np.asarray(q, dtype=float)[None]
        self.arm.set_dof_positions(q); self.arm.set_dof_velocities(np.zeros_like(q)); self.arm.set_dof_position_targets(q)
        for _ in range(3):
            self._step()

    # ----- simulation plumbing -----------------------------------------------
    def _step(self):
        self.app.update()
        self.sim_time += DT

    def _q(self):
        return self.arm.get_dof_positions().numpy()[0].astype(float)

    def _flange(self):
        M = ik.link_world(self.link)
        return M.ExtractTranslation(), M.ExtractRotationMatrix()

    def _tcp(self):
        p6, R6 = self._flange()
        return p6 + (self.flange_offset_local + Gf.Vec3d(0, 0, self.tool_length)) * R6, self.C * R6

    def _tcp_pose_sdk(self) -> List[float]:
        p, R = self._tcp()
        roll, pitch, yaw = gf_to_rpy(R)
        return [p[0] * 1000, p[1] * 1000, p[2] * 1000, roll, pitch, yaw]

    def _flange_goal(self, p_tcp_m: Gf.Vec3d, R_tcp: Gf.Matrix3d):
        R6 = self.C.GetInverse() * R_tcp
        return p_tcp_m - (self.flange_offset_local + Gf.Vec3d(0, 0, self.tool_length)) * R6, R6

    def _track(self, p_goal, R_goal, targets):
        """One IK update toward a flange goal; returns new targets and the errors."""
        now = ik.link_world(self.link)
        p = now.ExtractTranslation()
        dp = np.array([p_goal[i] - p[i] for i in range(3)])
        dw = ik.rot_error(now.ExtractRotationMatrix(), R_goal)
        q = self._q()
        J = self.arm.get_jacobian_matrices().numpy()[0][self.jac_row]
        e = np.concatenate([dp, dw])
        dq = J.T @ np.linalg.solve(J @ J.T + 0.05 ** 2 * np.eye(6), e)
        scale = float(np.max(np.abs(dq)))
        if scale > 0.12:
            dq *= 0.12 / scale
        targets = q + np.clip(targets + dq - q, -self.lead_rad, self.lead_rad)
        targets = np.clip(targets, self.lo + 0.01, self.hi - 0.01)
        self.arm.set_dof_position_targets(targets[None])
        return targets, float(np.linalg.norm(dp)), math.degrees(float(np.linalg.norm(dw))), float(np.max(np.abs(targets - q)))

    def _settle_to(self, p_goal, R_goal, targets, timeout_s):
        t0 = self.sim_time
        while True:
            targets, pe, ae, lead = self._track(p_goal, R_goal, targets)
            self._step()
            if pe < 0.001 and ae < 0.3 and lead < 0.01:
                return CODE_OK, pe, ae
            if self.sim_time - t0 > timeout_s:
                return CODE_WAIT_FINISH_TIMEOUT, pe, ae
            if self._stopped_by_estop:
                return CODE_EMERGENCY_STOP, pe, ae

    # ----- Cartesian motion --------------------------------------------------
    def set_position(self, x=None, y=None, z=None, roll=None, pitch=None, yaw=None, radius=None, speed=None,
                     mvacc=None, mvtime=None, relative=False, is_radian=None, wait=False, timeout=None, **kwargs) -> int:
        self._record("set_position", x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw, speed=speed, mvacc=mvacc, relative=relative, wait=wait)
        code = self._ready_code()
        if code != CODE_OK:
            return code
        code = self.check_pose_args(x, y, z, roll, pitch, yaw, speed, mvacc, is_radian)
        if code != CODE_OK:
            return code
        cur = self._tcp_pose_sdk()
        target = list(cur)
        for i, v in enumerate((x, y, z, roll, pitch, yaw)):
            if v is not None:
                target[i] = cur[i] + float(v) if relative else float(v)
        if speed is not None:
            self._last_tcp_speed = float(speed)
        if mvacc is not None:
            self._last_tcp_acc = float(mvacc)
        p0, R0 = self._tcp()
        p1 = Gf.Vec3d(target[0] / 1000, target[1] / 1000, target[2] / 1000)
        R1 = rpy_to_gf(target[3], target[4], target[5])
        dist_mm = (p1 - p0).GetLength() * 1000
        D = (R0.GetInverse() * R1).ExtractRotation()
        axis, ang = D.GetAxis(), D.GetAngle()
        if self.oracle is not None:
            code = self._oracle_line(cur, target, dist_mm, abs(ang), timeout)
            if code is not None:
                self._position = self._tcp_pose_sdk()
                self._angles = list(np.degrees(self._q()))
                return code
        T_lin, s_lin = _trapezoid(dist_mm, self._last_tcp_speed, self._last_tcp_acc)
        T_rot, s_rot = _trapezoid(abs(ang), 90.0, 360.0)            # orientation at up to 90 deg/s
        T = max(T_lin, T_rot)
        self._state = STATE_MOVING
        targets = self.arm.get_dof_position_targets().numpy()[0].astype(float)
        t, t0 = 0.0, self.sim_time
        while t < T:
            t += DT
            s = max(s_lin(t * T_lin / T) if T > 0 else 1.0, 0.0) if T_lin >= T_rot else s_rot(t * T_rot / T)
            p = p0 + (p1 - p0) * s
            R = R0 * Gf.Matrix3d(Gf.Rotation(axis, ang * s))
            pg, Rg = self._flange_goal(p, R)
            targets, *_ = self._track(pg, Rg, targets)
            self._step()
            if self._stopped_by_estop:
                self._state = STATE_STOPPED
                return CODE_EMERGENCY_STOP
        pg, Rg = self._flange_goal(p1, R1)
        code, pe, ae = self._settle_to(pg, Rg, targets, self.settle_timeout_s if timeout is None else timeout)
        self._state = STATE_SLEEPING if code != CODE_EMERGENCY_STOP else STATE_STOPPED
        self._position = self._tcp_pose_sdk()
        self._angles = list(np.degrees(self._q()))
        self.moves.append({"kind": "tcp", "target": target, "sim_s": self.sim_time - t0, "pos_err_mm": pe * 1000, "ang_err_deg": ae, "code": code})
        return code

    def _oracle_line(self, start, target, dist_mm, ang_deg, timeout):
        """Straight TCP line executed as joint interpolation between oracle-solved waypoints
        (every 20 mm or 5 deg), each in the branch nearest the previous one, timed by the
        Cartesian trapezoid. Returns None if the oracle cannot solve the line (caller falls
        back to the Jacobian tracker)."""
        from cell.arm import nearest_branch
        n = max(1, int(math.ceil(max(dist_mm / 20.0, ang_deg / 5.0))))
        q_prev = np.degrees(self._q())
        knots = [q_prev.copy()]
        for i in range(1, n + 1):
            f = i / n
            pose = [start[k] + (target[k] - start[k]) * f for k in range(3)]
            rpy = [start[k] + ((target[k] - start[k] + 180.0) % 360.0 - 180.0) * f for k in range(3, 6)]
            code, angles = self.oracle.get_inverse_kinematics(pose + rpy, input_is_radian=False, return_is_radian=False)
            if code != CODE_OK:
                return None
            q_prev = nearest_branch(angles[:6], q_prev)
            knots.append(q_prev.copy())
        if float(np.max(np.abs(knots[-1] - knots[0]))) > 200.0:      # a branch flip hides in the line
            return None
        T_lin, s_lin = _trapezoid(dist_mm, self._last_tcp_speed, self._last_tcp_acc)
        T_rot, s_rot = _trapezoid(ang_deg, 90.0, 360.0)
        T = max(T_lin, T_rot, 0.05)
        prof = s_lin if T_lin >= T_rot else s_rot
        self._state = STATE_MOVING
        t0, t = self.sim_time, 0.0
        while t < T:
            t += DT
            f = prof(t * (T_lin if T_lin >= T_rot else T_rot) / T) * n
            i = min(int(f), n - 1)
            q = knots[i] + (knots[i + 1] - knots[i]) * (f - i)
            self.arm.set_dof_position_targets(np.radians(q)[None])
            self._step()
            if self._stopped_by_estop:
                self._state = STATE_STOPPED
                return CODE_EMERGENCY_STOP
        # The controller's kinematic model and the USD asset differ by 2 to 3 mm at the TCP, so an
        # open-loop joint target lands that far off. Finish closed-loop on Isaac's own TCP with
        # the Jacobian tracker (a few millimetres, no branch questions) to 1 mm and 0.3 deg.
        self.arm.set_dof_position_targets(np.radians(knots[-1])[None])
        for _ in range(3):
            self._step()
        p1 = Gf.Vec3d(target[0] / 1000, target[1] / 1000, target[2] / 1000)
        R1 = rpy_to_gf(target[3], target[4], target[5])
        pg, Rg = self._flange_goal(p1, R1)
        code, pe, ae = self._settle_to(pg, Rg, self.arm.get_dof_position_targets().numpy()[0].astype(float),
                                       self.settle_timeout_s if timeout is None else timeout)
        p, R = self._tcp()
        err = math.dist([p[0] * 1000, p[1] * 1000, p[2] * 1000], target[:3])
        self._state = STATE_SLEEPING
        self.moves.append({"kind": "tcp", "target": target, "sim_s": self.sim_time - t0, "pos_err_mm": err,
                           "ang_err_deg": 0.0, "code": code, "oracle_knots": n})
        return code

    def get_position(self, is_radian=None) -> Tuple[int, List[float]]:
        if is_radian:
            return CODE_PARAM_ERROR, []
        if not self._connected:
            return CODE_NOT_CONNECTED, []
        return CODE_OK, [round(v, 3) for v in self._tcp_pose_sdk()]

    # ----- joint motion ------------------------------------------------------
    def set_servo_angle(self, servo_id=None, angle=None, speed=None, mvacc=None, mvtime=None, relative=False,
                        is_radian=None, wait=False, timeout=None, radius=None, **kwargs) -> int:
        self._record("set_servo_angle", servo_id=servo_id, angle=angle, speed=speed, mvacc=mvacc, relative=relative, wait=wait)
        code = self._ready_code()
        if code != CODE_OK:
            return code
        code = self.check_joint_args(servo_id, angle, speed, mvacc, is_radian)
        if code != CODE_OK:
            return code
        q0 = np.degrees(self._q())
        q1 = q0.copy()
        if servo_id is None or servo_id == 8:
            for i in range(N_JOINTS_850):
                q1[i] = (q0[i] + angle[i]) if relative else angle[i]
        else:
            q1[servo_id - 1] = (q0[servo_id - 1] + angle) if relative else angle
        if speed is not None:
            self._last_joint_speed = float(speed)
        if mvacc is not None:
            self._last_joint_acc = float(mvacc)
        span = float(np.max(np.abs(q1 - q0)))
        T, s_of = _trapezoid(span, self._last_joint_speed, self._last_joint_acc)
        self._state = STATE_MOVING
        t, t0 = 0.0, self.sim_time
        while t < T:
            t += DT
            q = np.radians(q0 + (q1 - q0) * s_of(t))
            self.arm.set_dof_position_targets(q[None])
            self._step()
            if self._stopped_by_estop:
                self._state = STATE_STOPPED
                return CODE_EMERGENCY_STOP
        self.arm.set_dof_position_targets(np.radians(q1)[None])
        t1 = self.sim_time
        code = CODE_OK
        best, stale = float("inf"), 0
        while True:
            err = float(np.max(np.abs(np.degrees(self._q()) - q1)))
            if err <= 0.3:
                break
            if err < best - 0.01:
                best, stale = err, 0
            else:
                stale += 1
                if stale > 20 and err <= 1.0:
                    break
            self._step()
            if self.sim_time - t1 > (self.settle_timeout_s if timeout is None else timeout):
                code = CODE_WAIT_FINISH_TIMEOUT
                break
        self._state = STATE_SLEEPING
        self._position = self._tcp_pose_sdk()
        self._angles = list(np.degrees(self._q()))
        self.moves.append({"kind": "joint", "target": list(q1), "sim_s": self.sim_time - t0, "code": code})
        return code

    def get_servo_angle(self, servo_id=None, is_radian=None, is_real=False) -> Tuple[int, Any]:
        if is_radian:
            return CODE_PARAM_ERROR, []
        if not self._connected:
            return CODE_NOT_CONNECTED, []
        q = [round(float(v), 3) for v in np.degrees(self._q())]
        if servo_id is None or servo_id == 8:
            return CODE_OK, q
        return CODE_OK, q[servo_id - 1]

    # ----- vacuum gripper (Isaac surface gripper) ----------------------------
    GRIPPER_CLOSED = 2        # isaacsim.robot.surface_gripper GripperStatus: Open 0, Closing 1, Closed 2
    MIN_STIFFNESS = 2000.0    # N.m/rad floor for the wrist joints (see tune_drives)
    DRIVE_DAMPING_OVER_STIFFNESS = 0.02   # swept with joint friction zeroed: 0.005 overshoots 1.5 deg, 0.1 crawls; 0.02 settles a 60 deg step in 0.33 s with 0.08 deg overshoot

    def _zero_joint_friction(self):
        """The uf850 asset gives joint 1 a PhysX joint friction of 9.6 (the others 0), which caps
        small moves at about 15 deg/s whatever the drive does. The real arm's friction is the
        controller's business, so the model gets none. Must run before the timeline plays."""
        root = self.link.GetParent()
        while root and root.GetName() not in ("uf850", "lite6", "World") and root.GetParent():
            root = root.GetParent()
        for prim in Usd.PrimRange(root):
            attr = prim.GetAttribute("physxJoint:jointFriction")
            if attr and attr.Get():
                attr.Set(0.0)

    def tune_drives(self, max_effort: float = 1000.0):
        """Lift the effort caps so the 180 deg/s velocity limit binds (see RESULTS.md, cell-v3) and
        give the drives real damping: as shipped they are underdamped by a factor of hundreds and ring
        after every target change, which shakes anything on the cup loose. Needs physics running."""
        n = self.arm.num_dofs
        self.arm.set_dof_max_efforts(np.full((1, n), float(max_effort)))
        k, d = (a.numpy()[0].astype(float) for a in self.arm.get_dof_gains())
        # Joints 5 and 6 ship with stiffness 189 and 75 N.m/rad against thousands elsewhere and sag
        # about 0.3 deg under the tool; a real position-controlled joint does not. Floor them.
        k = np.maximum(k, self.MIN_STIFFNESS)
        self.arm.set_dof_gains(stiffnesses=k[None], dampings=(k * self.DRIVE_DAMPING_OVER_STIFFNESS)[None])
        return k, k * self.DRIVE_DAMPING_OVER_STIFFNESS

    def connect(self, port=None, **kwargs) -> None:
        super().connect(port, **kwargs)
        try:
            self.tune_drives()
        except Exception:
            pass                      # physics not running yet (FakeArm's constructor connects early)

    # ----- the controller as IK oracle ----------------------------------------
    oracle = None

    def attach_ik_oracle(self, ip: str = "127.0.0.1") -> bool:
        """Use a UFACTORY controller (the Docker simulator or the real arm) only for inverse
        kinematics: joint-space transits then take the controller's own joint solutions and
        branch choices while Isaac executes the motion on its own clock. Returns False if no
        controller answers."""
        try:
            from xarm.wrapper import XArmAPI
            api = XArmAPI(ip, is_radian=False, baud_checkset=False, check_joint_limit=False)
            if not api.connected:
                return False
            api.clean_error(); api.motion_enable(True); api.set_mode(0); api.set_state(0)
            api.set_tcp_offset([0, 0, self.tool_length * 1000, 0, 0, 0]); api.set_state(0)
            self.oracle = api
            return True
        except Exception:
            self.oracle = None
            return False

    def move_joint_space_to_pose_mm(self, x, y, z, tool_down=True, yaw_deg=0.0, speed_deg_s=None, mvacc_deg_s2=None,
                                    wait=True, timeout=None) -> int:
        if self.oracle is None:
            return super().move_joint_space_to_pose_mm(x, y, z, tool_down=tool_down, yaw_deg=yaw_deg, wait=wait, timeout=timeout)
        from cell.arm import nearest_branch, tool_down_rpy
        roll, pitch, yaw = tool_down_rpy(yaw_deg) if tool_down else self._tcp_pose_sdk()[3:6]
        code, angles = self.oracle.get_inverse_kinematics([x, y, z, roll, pitch, yaw], input_is_radian=False, return_is_radian=False)
        if code != CODE_OK:
            return code
        target = nearest_branch(angles[:6], np.degrees(self._q()))
        return self.set_servo_angle(angle=[float(v) for v in target], speed=speed_deg_s or 60.0,
                                    mvacc=mvacc_deg_s2 or 600.0, wait=True, timeout=timeout)
    SDK_ZERO_FLANGE_M = (0.150, 0.0, 0.238)   # UFACTORY 850 controller v2.4.0, get_position at all joints zero

    def _gripper_closed(self) -> bool:
        if self.gripper is None:
            return False
        st = self.gripper.get_surface_gripper_status()[0]
        try:
            return int(st) == self.GRIPPER_CLOSED
        except (TypeError, ValueError):
            return "closed" in str(st).lower()

    def gripped_object(self) -> Optional[str]:
        if self.gripper is None:
            return None
        objs = self.gripper.get_gripped_objects()
        flat = []
        for o in objs:
            flat.extend(o if isinstance(o, (list, tuple)) else [o])
        flat = [str(o) for o in flat if str(o)]
        return flat[0] if flat else None

    def set_vacuum_gripper(self, on, wait=False, timeout=3, delay_sec=None, sync=True, hardware_version=1) -> int:
        self._record("set_vacuum_gripper", on=on, wait=wait, timeout=timeout)
        if not self._connected:
            return CODE_NOT_CONNECTED
        self._vacuum_on = bool(on)
        if self.gripper is not None:
            self.gripper.apply_gripper_action([0.5 if on else -0.5])
        for _ in range(3):
            self._step()
        if on and wait:
            t0 = self.sim_time
            while not self._gripper_closed():
                self._step()
                if timeout is not None and timeout > 0 and self.sim_time - t0 > timeout:
                    return CODE_SUCTION_CUP_TOUT
        return CODE_OK

    def get_vacuum_gripper(self, hardware_version=1) -> Tuple[int, int]:
        if not self._connected:
            return CODE_NOT_CONNECTED, VACUUM_OFF
        if not self._vacuum_on:
            return CODE_OK, VACUUM_OFF
        return CODE_OK, VACUUM_ON_HOLDING if self._gripper_closed() else VACUUM_ON_EMPTY

    def emergency_stop(self) -> None:
        self._record("emergency_stop")
        q = self._q()
        self.arm.set_dof_position_targets(q[None])
        if self.gripper is not None:
            self.gripper.apply_gripper_action([-0.5])
        self._state = STATE_STOPPED
        self._stopped_by_estop = True
        self._vacuum_on = False

    def run(self, seconds: float) -> None:
        """Let the simulation run with the arm holding its targets."""
        for _ in range(int(seconds / DT)):
            self._step()
