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

Every move blocks until done, except a straight line sent with wait=False and no
radius (area 4, force set-down): it runs asynchronously as on the controller, each
physics step advancing it, until it ends or set_state(4) stops it (cell/guarded.py
polls the F/T sensor model during it). A blended line (radius, wait=False) is held
back and run with the next line, as before.

Tools (cell/tools.py, PLAN-v2 area 8 step 5): `tool=` takes a ToolSpec. The default
is the single 30 mm cup every earlier run used (`cup30`, built from the legacy
`tool_length`, `cup_radius`, `coaxial_force_limit` and `shear_force_limit` arguments,
unchanged). A multi-cup spec builds one surface gripper per cup on the pad's spacing
and a pad body that collides; `set_vacuum_gripper` drives them all and, with
`seal_check`, lets go of any cup whose disc is not wholly on the held phone's face. A
jaw spec builds two rigid pads on prismatic joints with the real stroke and a drive
capped at the grip force; `set_gripper_position` closes until the jaws stall and
`get_gripper_position` reports the measured opening, so the loop tells a phone (60 to
80 mm) from nothing by the width. `grip_events` keeps one record per grip and release
for the benchmarks.
"""
from __future__ import annotations

import logging
import math
import os
import random
from typing import Any, List, Optional, Tuple

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

from cell.arm import (
    CODE_EMERGENCY_STOP, CODE_NOT_CONNECTED, CODE_NOT_READY, CODE_OK, CODE_PARAM_ERROR, CODE_STATE_NOT_READY, CODE_SUCTION_CUP_TOUT,
    CODE_WAIT_FINISH_TIMEOUT, CODE_HOLD_LOST, DEFAULT_JOINT_ACC_DEG_S2, DEFAULT_JOINT_SPEED_DEG_S, DEFAULT_TCP_ACC_MM_S2,
    DEFAULT_TCP_SPEED_MM_S, N_JOINTS_850, STATE_MOVING, STATE_SLEEPING, STATE_STOPPED, VACUUM_OFF,
    VACUUM_ON_EMPTY, VACUUM_ON_HOLDING,
)
from cell.arm_fake import FakeArm
from cell import ik
from cell import tools as T
from cell.profile import multi_trapezoid, trapezoid as _trapezoid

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


class SimArm(FakeArm):
    _hold = None              # after set_state(4) stopped a line: keep the TCP where it stopped (closed loop), as the controller holds position
    _async = None             # an asynchronous line in progress (set before __init__ runs: FakeArm's constructor reads state)
    _ft_mon = None
    step_hook = None      # callable(sim) after every physics step (cell/audit_sim.py, issue #52); None: one attribute test per step

    def __init__(self, app, stage, articulation, link_prim, tool_length: float = 0.20, cup_radius: float = 0.015,
                 coaxial_force_limit: float = 40.0, shear_force_limit: float = 20.0, max_grip_distance: float = 0.02,
                 lead_rad: float = 0.15, settle_timeout_s: float = 3.0, calibrate_zero: bool = False,
                 gripper: bool = True, tool_visual: bool = True, retry_interval: float = 1.0,
                 joint_enabled_at_start: bool = True, forward_sign: int = 1, tool: Optional[T.ToolSpec] = None,
                 cup_contact: bool = False, ft_sensor: bool = False, stack: Optional[T.ToolStack] = None,
                 wrist_camera_offset: Optional[Tuple[float, float]] = None, tool_body_visible: bool = True):
        super().__init__(port="sim")
        # cup_contact: the cup (bellows) gets a collider with a compliant contact (CUP_CONTACT_STIFFNESS),
        # so a cup pressed on a phone pushes it and the F/T sensor feels it. Off: the cup passes through
        # phones as in every earlier run. ft_sensor: the six-axis sensor model is on from the start.
        self.cup_contact = bool(cup_contact)
        self._async = None
        self._ft_mon = None
        self._ft_row = None
        self._ft_Rj = None
        self._ft_hold = None
        self._ft_t = -1.0
        self.app, self.stage, self.arm, self.link = app, stage, articulation, link_prim
        self.tool = tool if tool is not None else T.cup_spec(tool_length, cup_radius, coaxial_force_limit, shear_force_limit, max_grip_distance)
        # The tool stack (issue #168, cell.tools.ToolStack): None reads STACK (default "legacy", every earlier run). On
        # "stand" the tool sits on the camera stand plate (and the F/T sensor once its height is known): tool_length,
        # the TCP and the cup joints move out by stack.mount_m, the wrist camera sits on the plate.
        self.stack = stack if stack is not None else T.get_stack()
        self.tool = T.on_stack(self.tool, self.stack)
        self.tool_length = float(self.tool.tool_length)
        # Where the wrist D405 sits on the flange, (x, y) m in the levelled camera's frame; None: G.WRIST_CAMERA_OFFSET
        # (60 mm along the tool x). Issue #167: on a jaw tool the tool x is the jaw axis, so the default puts the camera
        # over one long edge, behind the near pad and the palm; (0, 0.06) is the mount across the jaw axis (sim study only).
        self.wrist_camera_offset = None if wrist_camera_offset is None else (float(wrist_camera_offset[0]), float(wrist_camera_offset[1]))
        # Issue #167: False hides a jaw tool's palm box from the renderer (the cameras), a bound for a wrist camera mounted
        # where the gripper body cannot shade the face (the pads stay visible; the palm never collides either way).
        self.tool_body_visible = bool(tool_body_visible)
        self.grip_events: List[dict] = []
        # Drop injection (PLAN.md decisions of 2026-12-18): with drop_rate > 0, a carry move (a
        # joint-space move while the gripper holds a phone; the lift, the station frame's pause
        # and the straight set-down descend are not carries) is decided per carry with that
        # probability, and the grip is let go at a uniformly random fraction of the move's
        # path. drop_log gets the RESULT lines; drop_events keeps truth for the log and the
        # tests only, the sorting loop never reads it.
        self.drop_rate = 0.0
        self.drop_rng = random.Random(0)
        self.drop_log = lambda m: print(m, flush=True)
        self.drop_events: List[dict] = []
        self._drop_plan: Optional[dict] = None
        self.jaws = None
        self._jaw_cmd_mm = None
        self.lead_rad, self.settle_timeout_s = lead_rad, settle_timeout_s
        self.jac_row = articulation.link_names.index(link_prim.GetName()) - 1
        self._zero_joint_friction()
        self.lo, self.hi = (a.numpy()[0].astype(float) for a in articulation.get_dof_limits())
        self.sim_time = 0.0
        self.moves: List[dict] = []
        self.gripper = None
        # Checks run on every planned joint move before it starts (cell.link_watch.CeilingCheck via
        # SortSettings.ceiling_z_m): each is called with (current joints, target joints) in degrees and
        # may log or raise; the motion itself is not changed.
        self.transit_checks: List[Any] = []
        self.ceiling_check = None
        self._link_fk = None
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
            self._build_stand()
            self._build_tool(self.tool)
        if self.tool.kind == "jaws":
            if gripper:
                self._build_jaws(self.tool)
        elif gripper:
            self._build_gripper(self.tool.coaxial_force, self.tool.shear_force, self.tool.max_grip_distance,
                                retry_interval, joint_enabled_at_start, forward_sign, cups=self.tool.cups)

    # ----- construction -------------------------------------------------------
    def wrist_camera_path(self):
        """The wrist D405, looking along the tool, at the stack's camera pose (legacy: 60 mm along flange x in the
        flange plane; stand: the depth origin on the camera stand, cell.geometry.WRIST_CAMERA_OFFSET, image x along
        flange +y); created on first use."""
        path = str(self.link.GetPath()) + "/wrist_cam"
        if not self.stage.GetPrimAtPath(path):
            from cell import build as B, geometry as G
            B.camera(self.stage, path, G.D405_HFOV_DEG, self.wrist_camera_local())
        return path

    def wrist_camera_local(self):
        """The wrist camera prim's transform in the flange link's frame (Gf, row vectors). A USD camera looks down its
        -Z with +Y up the image: its rows are the OpenCV camera's x, -y, -z (cell.tools.ToolStack.camera_rotation)."""
        R = self.stack.camera_rotation()
        x, y, z = R[:, 0], -R[:, 1], -R[:, 2]
        cx, cy, cz = self.stack.camera_offset
        if getattr(self, "wrist_camera_offset", None) is not None:   # issue #167 study mounts: (x, y) moved, the stack's height kept
            cx, cy = self.wrist_camera_offset
        t = self.flange_offset_local + Gf.Vec3d(cx, cy, cz)
        return Gf.Matrix4d(float(x[0]), float(x[1]), float(x[2]), 0.0,
                           float(y[0]), float(y[1]), float(y[2]), 0.0,
                           float(z[0]), float(z[1]), float(z[2]), 0.0,
                           float(t[0]), float(t[1]), float(t[2]), 1.0)

    def _build_stand(self):
        """The F/T sensor (a 77.6 mm cylinder, FT_SENSOR_HEIGHT_M long), the camera stand plate and the camera body
        under the flange (stack "stand" only), colliding like the vacuum pad's body. The camera prim sits at the
        depth origin, 3.7 mm behind the body's front face and looking out through it: inside the 10 mm near clip,
        so the body never shows in its own image."""
        if not self.stack.stand:
            return
        # STAND_PHYSICS (a test switch for the -913 analysis in results/area-3-tool-stack.md, default unchanged):
        # "collide" (default) colliders with PhysX's density-derived mass; "massless" colliders with 1 g each, so
        # they still touch things but add no load; "visual" no colliders at all.
        physics = os.environ.get("STAND_PHYSICS", "collide")
        if physics not in ("collide", "massless", "visual"):
            raise ValueError(f"STAND_PHYSICS={physics!r}: use collide, massless or visual")

        def collide(prim):
            if physics == "visual":
                return
            UsdPhysics.CollisionAPI.Apply(prim)
            if physics == "massless":
                UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(0.001)

        # Under link6/tool, so the ceiling check's hull (link_fk, the "tool" part) carries the plate's tab and the body.
        UsdGeom.Xform.Define(self.stage, str(self.link.GetPath()) + "/tool")
        base = str(self.link.GetPath()) + "/tool/stand"
        UsdGeom.Xform.Define(self.stage, base)
        for name, (centre, size), colour in (("plate", self.stack.plate_box(), (0.75, 0.76, 0.78)),
                                             ("camera_body", self.stack.camera_body_box(), (0.15, 0.15, 0.16))):
            cube = UsdGeom.Cube.Define(self.stage, f"{base}/{name}")
            cube.CreateSizeAttr(1.0)
            xf = UsdGeom.Xformable(cube.GetPrim())
            xf.AddTranslateOp().Set(self.flange_offset_local + Gf.Vec3d(*centre))
            xf.AddScaleOp().Set(Gf.Vec3f(*size))
            cube.CreateDisplayColorAttr([Gf.Vec3f(*colour)])
            collide(cube.GetPrim())
        zc, r, h = self.stack.ft_cylinder()
        if h > 0.0:
            ft = UsdGeom.Cylinder.Define(self.stage, f"{base}/ft_sensor")
            ft.CreateRadiusAttr(r); ft.CreateHeightAttr(h); ft.CreateAxisAttr("Z")
            UsdGeom.Xformable(ft.GetPrim()).AddTranslateOp().Set(self.flange_offset_local + Gf.Vec3d(0.0, 0.0, zc))
            ft.CreateDisplayColorAttr([Gf.Vec3f(0.35, 0.36, 0.38)])
            collide(ft.GetPrim())

    def _build_tool(self, spec):
        """The tool's visible (and, for a pad body, colliding) geometry under the flange."""
        base = str(self.link.GetPath()) + "/tool"
        if not self.stage.GetPrimAtPath(base):
            UsdGeom.Xform.Define(self.stage, base)
        # The tool's own mounting face: the flange, or the stand plate's tool face (stack.mount_m out). Lengths below
        # are the tool's own (bare) length from that face; spec.tool_length (on the stack) stays flange to TCP.
        f = self.flange_offset_local + Gf.Vec3d(0.0, 0.0, self.stack.mount_m)
        L = self.tool_length - self.stack.mount_m
        if spec.kind == "jaws" and spec.body_box:
            # Issue #167, the real BIO: the body as measured (the spec's body_box in the TCP frame, from its lower face up
            # to the tool's mounting face), colliding: part of link6's rigid body, so it shoves what it meets (the fouling
            # counts). spec.tcp_xyz is from the flange (on_stack adds the stack); the body hangs from the mounting face f.
            x0, x1, y0, y1, z0 = (float(v) for v in spec.body_box)
            tx, ty, tz = spec.tcp_xyz
            h = tz - z0 - self.stack.mount_m
            body = UsdGeom.Cube.Define(self.stage, base + "/body")
            body.CreateSizeAttr(1.0)
            xf = UsdGeom.Xformable(body.GetPrim())
            xf.AddTranslateOp().Set(f + Gf.Vec3d(tx + (x0 + x1) / 2, ty + (y0 + y1) / 2, h / 2))
            xf.AddScaleOp().Set(Gf.Vec3f(x1 - x0, y1 - y0, h))
            body.CreateDisplayColorAttr([Gf.Vec3f(0.85, 0.85, 0.86)])
            UsdPhysics.CollisionAPI.Apply(body.GetPrim())
            if not getattr(self, "tool_body_visible", True):
                UsdGeom.Imageable(body.GetPrim()).MakeInvisible()
            return
        if spec.kind == "jaws":
            # The gripper body: a palm box from the flange down to just above the pads (visual only;
            # it sits 0.13 m above the fingertips and never reaches a pile).
            palm_h = max(0.02, L - spec.pad_height - 0.01)
            palm = UsdGeom.Cube.Define(self.stage, base + "/palm")
            palm.CreateSizeAttr(1.0)
            xf = UsdGeom.Xformable(palm.GetPrim())
            xf.AddTranslateOp().Set(f + Gf.Vec3d(0, 0, palm_h / 2))
            xf.AddScaleOp().Set(Gf.Vec3f(0.07, 0.045, palm_h))
            palm.CreateDisplayColorAttr([Gf.Vec3f(0.85, 0.85, 0.86)])
            if not getattr(self, "tool_body_visible", True):
                UsdGeom.Imageable(palm.GetPrim()).MakeInvisible()
            return
        if spec.body_size:
            # A pad body hanging from the flange, the cups below it.
            bx, by, bz = spec.body_size
            for i, (px, py, z0, z1) in enumerate(spec.body_parts or ((bx, by, 0.0, bz),)):
                path = base + ("/body" if i == 0 else f"/body_{i}")
                if py > 0.0:
                    body = UsdGeom.Cube.Define(self.stage, path)
                    body.CreateSizeAttr(1.0)
                else:                                     # a disc of diameter px
                    body = UsdGeom.Cylinder.Define(self.stage, path)
                    body.CreateRadiusAttr(px / 2); body.CreateHeightAttr(z1 - z0); body.CreateAxisAttr("Z")
                xf = UsdGeom.Xformable(body.GetPrim())
                xf.AddTranslateOp().Set(f + Gf.Vec3d(0, 0, (z0 + z1) / 2))
                if py > 0.0:
                    xf.AddScaleOp().Set(Gf.Vec3f(px, py, z1 - z0))
                body.CreateDisplayColorAttr([Gf.Vec3f(0.9, 0.9, 0.9)])
                if spec.body_collides:
                    UsdPhysics.CollisionAPI.Apply(body.GetPrim())
        else:
            stalk = UsdGeom.Cylinder.Define(self.stage, base + "/stalk")
            stalk.CreateRadiusAttr(0.012); stalk.CreateHeightAttr(L - spec.cup_height); stalk.CreateAxisAttr("Z")
            UsdGeom.Xformable(stalk.GetPrim()).AddTranslateOp().Set(f + Gf.Vec3d(0, 0, (L - spec.cup_height) / 2))
            stalk.CreateDisplayColorAttr([Gf.Vec3f(0.2, 0.2, 0.22)])
        for i, (cx, cy) in enumerate(spec.cups):
            cup = UsdGeom.Cylinder.Define(self.stage, base + ("/cup" if i == 0 else f"/cup_{i}"))
            cup.CreateRadiusAttr(spec.cup_radius); cup.CreateHeightAttr(spec.cup_height); cup.CreateAxisAttr("Z")
            UsdGeom.Xformable(cup.GetPrim()).AddTranslateOp().Set(f + Gf.Vec3d(cx, cy, L - spec.cup_height / 2))
            cup.CreateDisplayColorAttr([Gf.Vec3f(0.1, 0.1, 0.1)])
            if self.cup_contact:
                self._cup_collider(cup.GetPrim())

    # The cup's bellows as a compliant contact: 3 N/mm (a 30 mm bellows cup gives a few millimetres
    # under a few newtons; ESTIMATED, no UFACTORY figure), damped. Only with cup_contact.
    CUP_CONTACT_STIFFNESS = 3000.0     # N/m
    CUP_CONTACT_DAMPING = 30.0         # N.s/m

    def _cup_collider(self, prim):
        from pxr import PhysxSchema
        UsdPhysics.CollisionAPI.Apply(prim)
        mpath = str(self.link.GetPath()) + "/tool/cup_material"
        if not self.stage.GetPrimAtPath(mpath):
            mat = UsdShade.Material.Define(self.stage, mpath)
            pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
            pm.CreateStaticFrictionAttr().Set(0.8); pm.CreateDynamicFrictionAttr().Set(0.6); pm.CreateRestitutionAttr().Set(0.0)
            px = PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim())
            px.CreateCompliantContactStiffnessAttr().Set(self.CUP_CONTACT_STIFFNESS)
            px.CreateCompliantContactDampingAttr().Set(self.CUP_CONTACT_DAMPING)
        mat = UsdShade.Material(self.stage.GetPrimAtPath(mpath))
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.weakerThanDescendants, "physics")

    def _build_gripper(self, coaxial, shear, max_dist, retry_interval=1.0, joint_enabled=True, forward_sign=1, cups=((0.0, 0.0),)):
        """One Isaac surface gripper per cup, its attachment joint at the cup tip pointing out
        of the cup. A single cup is the original build (joint `cup_joint`); more cups get
        `cup_joint_<i>` and one GripperView over all of them, driven together."""
        from isaacsim.robot.surface_gripper import GripperView, create_surface_gripper
        from usd.schema.isaac import robot_schema
        link_path = str(self.link.GetPath())
        self.gripper_paths = []
        for i, (cx, cy) in enumerate(cups):
            gprim = create_surface_gripper(self.stage, link_path)
            gprim.GetAttribute(robot_schema.Attributes.COAXIAL_FORCE_LIMIT.name).Set(float(coaxial))
            gprim.GetAttribute(robot_schema.Attributes.SHEAR_FORCE_LIMIT.name).Set(float(shear))
            gprim.GetAttribute(robot_schema.Attributes.MAX_GRIP_DISTANCE.name).Set(float(max_dist))
            try:
                gprim.GetAttribute(robot_schema.Attributes.RETRY_INTERVAL.name).Set(float(retry_interval))
            except Exception:
                pass
            joint = UsdPhysics.Joint.Define(self.stage, Sdf.Path(link_path + ("/cup_joint" if len(cups) == 1 else f"/cup_joint_{i}")))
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
            tip = self.flange_offset_local + Gf.Vec3d(cx, cy, self.tool_length)
            joint.CreateLocalPos0Attr().Set(Gf.Vec3f(tip[0], tip[1], tip[2]))
            # x -> +z (forward along the tool, out of the cup); forward_sign=-1 flips it for tests.
            joint.CreateLocalRot0Attr().Set(Gf.Quatf(0.70710678, 0, -0.70710678 * forward_sign, 0))
            joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))
            joint.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
            gprim.GetRelationship(robot_schema.Relations.ATTACHMENT_POINTS.name).SetTargets([joint.GetPath()])
            self.gripper_paths.append(str(gprim.GetPath()))
        self.gripper_path = self.gripper_paths[0]
        self.gripper = GripperView(paths=self.gripper_paths)

    JAW_ROOT = "/World/tool_jaws"

    def _build_jaws(self, spec):
        """Two fingertip pads as rigid bodies on prismatic joints along the flange's x axis.
        Each jaw's origin is the centre of its pad's inner face; the joint position is that
        x in the flange frame, so the opening is x_right - x_left. The joints are kept out
        of the articulation (the arm's DOF count and Jacobian rows stay as they are) and a
        linear drive on each, capped at the grip force, closes them: stiffness
        grip_force / compliance (1e5 N/m when rigid), critically damped for the pad mass.
        Must run before the timeline plays."""
        link_path = str(self.link.GetPath())
        UsdGeom.Xform.Define(self.stage, self.JAW_ROOT)
        M = ik.link_world(self.link)
        R, p0 = M.ExtractRotationMatrix(), M.ExtractTranslation()
        f = self.flange_offset_local
        tx, ty, tz = spec.tcp_xyz
        zc = tz - spec.pad_height / 2
        open_half = spec.stroke_mm / 2000.0
        mat = UsdShade.Material.Define(self.stage, self.JAW_ROOT + "/pad_material")
        pm = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        pm.CreateStaticFrictionAttr(float(spec.pad_friction)); pm.CreateDynamicFrictionAttr(float(spec.pad_friction) * 0.9)
        pm.CreateRestitutionAttr(0.0)
        k = spec.jaw_stiffness
        mass = 0.05
        damping = 2.0 * math.sqrt(k * mass)
        self.jaws = {}
        for side, sign in (("left", -1), ("right", 1)):
            jpath = f"{self.JAW_ROOT}/{side}"
            jaw = UsdGeom.Xform.Define(self.stage, jpath)
            local = f + Gf.Vec3d(tx + sign * open_half, ty, zc)
            world = p0 + local * R
            UsdGeom.Xformable(jaw.GetPrim()).AddTransformOp().Set(Gf.Matrix4d(R, world))
            UsdPhysics.RigidBodyAPI.Apply(jaw.GetPrim())
            UsdPhysics.MassAPI.Apply(jaw.GetPrim()).CreateMassAttr(mass)
            pad = UsdGeom.Cube.Define(self.stage, jpath + "/pad")
            pad.CreateSizeAttr(1.0)
            xf = UsdGeom.Xformable(pad.GetPrim())
            xf.AddTranslateOp().Set(Gf.Vec3d(sign * spec.pad_thickness / 2, 0, 0))
            xf.AddScaleOp().Set(Gf.Vec3f(spec.pad_thickness, spec.pad_width, spec.pad_height))
            pad.CreateDisplayColorAttr([Gf.Vec3f(0.15, 0.15, 0.16) if spec.compliance_mm <= 0 else Gf.Vec3f(0.3, 0.5, 0.6)])
            UsdPhysics.CollisionAPI.Apply(pad.GetPrim())
            try:
                from pxr import PhysxSchema
                pc = PhysxSchema.PhysxCollisionAPI.Apply(pad.GetPrim())
                pc.CreateContactOffsetAttr(0.002); pc.CreateRestOffsetAttr(0.0)
            except ImportError:                      # outside Kit: author the attributes by name
                pad.GetPrim().CreateAttribute("physxCollision:contactOffset", Sdf.ValueTypeNames.Float).Set(0.002)
                pad.GetPrim().CreateAttribute("physxCollision:restOffset", Sdf.ValueTypeNames.Float).Set(0.0)
            UsdShade.MaterialBindingAPI.Apply(pad.GetPrim()).Bind(mat, materialPurpose="physics")
            if spec.finger_bar:          # issue #167: the BIO's finger bar from the pad back to the body, moving with the pad
                by0, by1, bz0 = (float(v) for v in spec.finger_bar)
                bz1 = bz0 + 0.019
                bar = UsdGeom.Cube.Define(self.stage, jpath + "/bar")
                bar.CreateSizeAttr(1.0)
                bxf = UsdGeom.Xformable(bar.GetPrim())
                bxf.AddTranslateOp().Set(Gf.Vec3d(sign * spec.pad_thickness / 2, (by0 + by1) / 2, spec.pad_height / 2 - (bz0 + bz1) / 2))
                bxf.AddScaleOp().Set(Gf.Vec3f(spec.pad_thickness, by1 - by0, bz1 - bz0))
                bar.CreateDisplayColorAttr([Gf.Vec3f(0.3, 0.5, 0.6)])
                UsdPhysics.CollisionAPI.Apply(bar.GetPrim())
            joint = UsdPhysics.PrismaticJoint.Define(self.stage, f"{self.JAW_ROOT}/joint_{side}")
            joint.CreateAxisAttr("X")
            joint.CreateExcludeFromArticulationAttr().Set(True)
            joint.CreateBody0Rel().SetTargets([link_path])
            joint.CreateBody1Rel().SetTargets([jpath])
            joint.CreateLocalPos0Attr().Set(Gf.Vec3f(f[0] + tx, f[1] + ty, f[2] + zc))
            joint.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
            joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))
            joint.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
            lo, hi = (-open_half, -spec.min_opening_mm / 2000.0) if sign < 0 else (spec.min_opening_mm / 2000.0, open_half)
            joint.CreateLowerLimitAttr(float(lo)); joint.CreateUpperLimitAttr(float(hi))
            drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "linear")
            drive.CreateTypeAttr("force")
            drive.CreateStiffnessAttr(float(k)); drive.CreateDampingAttr(float(damping))
            drive.CreateMaxForceAttr(float(spec.grip_force_n))
            drive.CreateTargetPositionAttr(float(sign * open_half))
            self.jaws[side] = {"prim": jaw.GetPrim(), "drive": drive, "sign": sign}
        self._jaw_cmd_mm = spec.stroke_mm
        self._gripper_pos = spec.open_pulses
        self._jaw_last_close = False      # the last gripper command was a close (the pads squeeze what is between them)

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
        if self._async is not None:
            self._async_tick()
        elif self._hold is not None:
            self._hold["targets"], *_ = self._track(self._hold["pg"], self._hold["Rg"], self._hold["targets"])
        self.app.update()
        self.sim_time += DT
        if self._ft_mon is not None:
            f = self._ft_tool_raw()
            if f is not None:
                rel = abs(f[2] - self._ft_mon["ref"])
                self._ft_mon["peak"] = max(self._ft_mon["peak"], rel)
                self._ft_mon["n"] += 1
        if self.step_hook is not None:
            self.step_hook(self)

    def step_once(self):
        """One physics step (cell.guarded.tick): an asynchronous line advances by one step."""
        self._step()

    # ----- asynchronous line (set_position with wait=False and no radius) -----------------------
    # As on the controller: the call returns at once, the line runs while the caller polls (each
    # physics step advances it, cell.guarded.tick), get_state says 1 while it runs, set_state(4)
    # stops it where it is. Tracked by the Jacobian tracker (no oracle knots). Any blocking move
    # first runs an unfinished one to its end, as the controller's queue would.
    @property
    def state(self) -> int:
        if self._async is not None:
            return STATE_MOVING
        return super().state

    def _start_async(self, cur, target, speed, acc):
        legs = self._legs([cur, target])
        total_mm = sum(leg["d_mm"] for leg in legs)
        T_lin, arc_of_t, _ = multi_trapezoid([(leg["d_mm"], speed, acc) for leg in legs])
        T_rot, s_rot = _trapezoid(sum(abs(leg["ang"]) for leg in legs), 90.0, 360.0)
        if total_mm <= 1e-9 or T_rot > T_lin:
            T, u_of_t = T_rot, s_rot
        else:
            T, u_of_t = T_lin, (lambda t: arc_of_t(t) / total_mm)
        self._async = {"legs": legs, "total": total_mm, "T": max(T, DT), "u": u_of_t, "t": 0.0, "t0": self.sim_time,
                       "targets": self.arm.get_dof_position_targets().numpy()[0].astype(float), "target": list(target)}
        self._state = STATE_MOVING
        return CODE_OK

    def _async_tick(self):
        a = self._async
        a["t"] += DT
        p, R = self._pose_at(a["legs"], max(0.0, min(1.0, a["u"](a["t"]))), a["total"])
        pg, Rg = self._flange_goal(p, R)
        a["targets"], pe, ae, lead = self._track(pg, Rg, a["targets"])
        if a["t"] >= a["T"] and ((pe < 0.001 and ae < 0.3 and lead < 0.01) or a["t"] > a["T"] + self.settle_timeout_s):
            code = CODE_OK if pe < 0.001 else CODE_WAIT_FINISH_TIMEOUT
            self._async = None
            self._state = STATE_SLEEPING
            self.moves.append({"kind": "tcp", "target": a["target"], "sim_s": self.sim_time - a["t0"], "pos_err_mm": pe * 1000,
                               "ang_err_deg": ae, "code": code, "legs": 1, "async": True})

    def _finish_async(self):
        self._hold = None
        n = 0
        while self._async is not None and n < int(60.0 / DT):
            self._step()
            n += 1

    def _stop_async(self):
        if self._async is not None:
            a, self._async = self._async, None
            # Hold where it stopped, closed loop on the TCP: a plain joint target at the measured angles would
            # drop the drives' gravity lead and let the arm sag ~1 mm onto whatever it touched (12.8 N in the
            # first force-sensor-v1 run).
            p, R = self._tcp()
            pg, Rg = self._flange_goal(p, R)
            self._hold = {"pg": pg, "Rg": Rg, "targets": a["targets"]}
            self.moves.append({"kind": "tcp", "target": a["target"], "sim_s": self.sim_time - a["t0"], "pos_err_mm": None,
                               "ang_err_deg": None, "code": CODE_OK, "legs": 1, "async": True, "stopped": True})

    def set_state(self, state: int = 0) -> int:
        if state == 4:
            self._stop_async()
        return super().set_state(state)

    # ----- six-axis F/T sensor model (UFACTORY sensor, docs/force-sensor-2026-12-19.md) ---------
    # The reading is Isaac's incoming-joint force of the flange link (get_link_incoming_joint_force on the
    # experimental Articulation the scripts use; get_measured_joint_forces, row joint_index + 1, on the deprecated one) (joint 6's reaction:
    # everything that loads the flange, i.e. the link's own weight, the tool, a held phone through
    # the surface-gripper joint, contacts on the cup), rotated from the joint's child frame into the
    # tool frame (the flange frame here: C is identity), zeroed by set_ft_sensor_zero, quantised to
    # the sensor's 0.4 N / 0.01 N.m and sampled-and-held at 200 Hz of sim time. Torques are about the
    # joint-6 origin, not the (unknown) sensor origin. No noise beyond quantisation, no crosstalk,
    # no hysteresis, no filter. The sensor's own height (FT_SENSOR_HEIGHT_M) is not in the tool.
    FT_RES_N = 0.4
    FT_RES_NM = 0.01
    FT_PERIOD_S = 1.0 / 200.0

    def _ft_setup(self):
        if self._ft_row is not None:
            return
        self._ft_row = list(self.arm.link_names).index(self.link.GetName())
        link_path = self.link.GetPath()
        Rj = Gf.Matrix3d(1.0)
        root = self.link.GetParent()
        while root and root.GetParent() and root.GetName() not in ("uf850", "lite6", "World"):
            root = root.GetParent()
        for prim in Usd.PrimRange(root):
            if not prim.IsA(UsdPhysics.Joint):
                continue
            j = UsdPhysics.Joint(prim)
            if j.GetExcludeFromArticulationAttr().Get():
                continue
            if list(j.GetBody1Rel().GetTargets()) == [link_path]:
                q = j.GetLocalRot1Attr().Get()
                if q is not None:
                    Rj = Gf.Matrix3d(Gf.Rotation(Gf.Quatd(q.GetReal(), Gf.Vec3d(q.GetImaginary()))))
                break
        self._ft_Rj = Rj

    def _ft_tool_raw(self):
        """[Fx, Fy, Fz, Tx, Ty, Tz] in the tool frame, unzeroed and unquantised."""
        if self._ft_row is None:
            return None
        if hasattr(self.arm, "get_link_incoming_joint_force"):     # isaacsim.core.experimental.prims.Articulation (the scripts')
            f3, t3 = self.arm.get_link_incoming_joint_force(link_indices=[self._ft_row])
            F = np.concatenate([np.asarray(f3.numpy() if hasattr(f3, "numpy") else f3)[0][0],
                                np.asarray(t3.numpy() if hasattr(t3, "numpy") else t3)[0][0]]).astype(float)
        else:                                                         # isaacsim.core.prims.Articulation (deprecated)
            F = self.arm.get_measured_joint_forces()
            F = (F.numpy() if hasattr(F, "numpy") else np.asarray(F))[0][self._ft_row].astype(float)
        f = Gf.Vec3d(*F[:3]) * self._ft_Rj
        t = Gf.Vec3d(*F[3:6]) * self._ft_Rj
        return [f[0], f[1], f[2], t[0], t[1], t[2]]

    def set_ft_sensor_enable(self, on_off) -> int:
        self._record("set_ft_sensor_enable", on_off=on_off)
        if on_off:
            self._ft_setup()
        self._ft_on = bool(on_off)
        return CODE_OK

    def set_ft_sensor_zero(self) -> int:
        self._record("set_ft_sensor_zero")
        if not self._ft_on:
            return CODE_NOT_READY
        self._ft_zero = list(self._ft_tool_raw())
        self._ft_hold = None
        return CODE_OK

    def get_ft_sensor_data(self, is_raw: bool = False):
        if not self._ft_on:
            return CODE_NOT_READY, [0.0] * 6
        if self._ft_hold is None or self.sim_time - self._ft_t >= self.FT_PERIOD_S - 1e-9:
            self._ft_hold, self._ft_t = self._ft_tool_raw(), self.sim_time
        v = list(self._ft_hold) if is_raw else [a - b for a, b in zip(self._ft_hold, self._ft_zero)]
        return CODE_OK, [round(x / self.FT_RES_N) * self.FT_RES_N for x in v[:3]] + [round(x / self.FT_RES_NM) * self.FT_RES_NM for x in v[3:]]

    def ft_peak_begin(self):
        """Instrument (sim only, not an SDK call): from now, track the largest |Fz - Fz now| every physics
        step, also inside blocking moves the program cannot poll during."""
        if not self._ft_on:
            self._ft_mon = None
            return
        f = self._ft_tool_raw()
        self._ft_mon = {"ref": f[2], "peak": 0.0, "n": 0}

    def ft_peak_end(self):
        m, self._ft_mon = self._ft_mon, None
        return None if m is None else m["peak"]

    def _q(self):
        return self.arm.get_dof_positions().numpy()[0].astype(float)

    def _flange(self):
        M = ik.link_world(self.link)
        return M.ExtractTranslation(), M.ExtractRotationMatrix()

    def _tcp_local(self):
        """The TCP in the flange frame: on the axis at tool_length, or the spec's off-axis offset (issue #167, the BIO)."""
        return Gf.Vec3d(*self.tool.tcp_xyz)

    def _tcp(self):
        p6, R6 = self._flange()
        return p6 + (self.flange_offset_local + self._tcp_local()) * R6, self.C * R6

    def _tcp_pose_sdk(self) -> List[float]:
        p, R = self._tcp()
        roll, pitch, yaw = gf_to_rpy(R)
        return [p[0] * 1000, p[1] * 1000, p[2] * 1000, roll, pitch, yaw]

    def _flange_goal(self, p_tcp_m: Gf.Vec3d, R_tcp: Gf.Matrix3d):
        R6 = self.C.GetInverse() * R_tcp
        return p_tcp_m - (self.flange_offset_local + self._tcp_local()) * R6, R6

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
            self.last_settle = {"pos_err_mm": pe * 1000, "ang_err_deg": ae, "lead_deg": math.degrees(lead), "s": self.sim_time - t0}
            if pe < 0.001 and ae < 0.3 and lead < 0.01:
                return CODE_OK, pe, ae
            if self.sim_time - t0 > timeout_s:
                return CODE_WAIT_FINISH_TIMEOUT, pe, ae
            if self._stopped_by_estop:
                return CODE_EMERGENCY_STOP, pe, ae

    # ----- Cartesian motion --------------------------------------------------
    # A `set_position(..., radius=r, wait=False)` is the SDK's blended line: the controller runs
    # it into the next line without stopping at the corner. The sim holds that segment back
    # (`_pending_blend`) and runs it with the next set_position as one path under one speed
    # profile (cell.profile.multi_trapezoid: continuous speed at the junction, one stop at the
    # end). Anything else that needs the arm in place first flushes it as a plain line.
    _pending_blend = None

    def _flush_blend(self):
        if self._pending_blend is not None:
            pb, self._pending_blend = self._pending_blend, None
            self._run_path([self._tcp_pose_sdk(), pb["target"]], [(pb["speed"], pb["acc"])], None)

    def set_position(self, x=None, y=None, z=None, roll=None, pitch=None, yaw=None, radius=None, speed=None,
                     mvacc=None, mvtime=None, relative=False, is_radian=None, wait=False, timeout=None, **kwargs) -> int:
        self._record("set_position", x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw, speed=speed, mvacc=mvacc, relative=relative,
                     wait=wait, radius=radius)
        code = self._ready_code()
        if code != CODE_OK:
            return code
        code = self.check_pose_args(x, y, z, roll, pitch, yaw, speed, mvacc, is_radian)
        if code != CODE_OK:
            return code
        self._finish_async()
        cur = self._tcp_pose_sdk()
        start = list(self._pending_blend["target"]) if self._pending_blend is not None else cur
        target = list(start)
        for i, v in enumerate((x, y, z, roll, pitch, yaw)):
            if v is not None:
                target[i] = start[i] + float(v) if relative else float(v)
        code = self.check_ceiling_poses([target], "set_position")
        if code != CODE_OK:
            return code
        if speed is not None:
            self._last_tcp_speed = float(speed)
        if mvacc is not None:
            self._last_tcp_acc = float(mvacc)
        if not wait and (radius is None or radius < 0) and self._pending_blend is None:
            return self._start_async(cur, target, self._last_tcp_speed, self._last_tcp_acc)
        if radius is not None and radius >= 0 and not wait:
            self._pending_blend = {"target": target, "speed": self._last_tcp_speed, "acc": self._last_tcp_acc, "radius": float(radius)}
            return CODE_OK
        waypoints, segs = [cur], []
        if self._pending_blend is not None:
            pb, self._pending_blend = self._pending_blend, None
            waypoints.append(pb["target"])
            segs.append((pb["speed"], pb["acc"]))
        waypoints.append(target)
        segs.append((self._last_tcp_speed, self._last_tcp_acc))
        return self._run_path(waypoints, segs, timeout)

    def _legs(self, waypoints):
        """The path as legs: start point and rotation, end point, the turn (axis, signed angle)
        and the length. The first leg starts from the model's own TCP pose."""
        legs = []
        p_prev, R_prev = self._tcp()
        for w in waypoints[1:]:
            p1 = Gf.Vec3d(w[0] / 1000, w[1] / 1000, w[2] / 1000)
            R1 = rpy_to_gf(w[3], w[4], w[5])
            D = (R_prev.GetInverse() * R1).ExtractRotation()
            legs.append({"p0": p_prev, "p1": p1, "R0": R_prev, "axis": D.GetAxis(), "ang": D.GetAngle(),
                         "d_mm": (p1 - p_prev).GetLength() * 1000, "pose": list(w)})
            p_prev, R_prev = p1, R1
        return legs

    @staticmethod
    def _pose_at(legs, u, total_mm):
        """(p, R) at fraction u in [0, 1] of the path's length (of its turn when it has no length)."""
        arc = u * total_mm
        done = 0.0
        for leg in legs:
            if arc <= done + leg["d_mm"] + 1e-9 or leg is legs[-1]:
                f = (arc - done) / leg["d_mm"] if leg["d_mm"] > 1e-9 else u
                f = min(1.0, max(0.0, f))
                return leg["p0"] + (leg["p1"] - leg["p0"]) * f, leg["R0"] * Gf.Matrix3d(Gf.Rotation(leg["axis"], leg["ang"] * f))
            done += leg["d_mm"]
        leg = legs[-1]
        return leg["p1"], leg["R0"] * Gf.Matrix3d(Gf.Rotation(leg["axis"], leg["ang"]))

    def _run_path(self, waypoints, segs, timeout):
        """Straight lines through `waypoints` (SDK poses, the first the current one) with the
        (speed, acc) of `segs` per leg, as one motion: the oracle's joint knots when a controller
        is attached and can solve the whole path, else the Jacobian tracker. Returns the code."""
        legs = self._legs(waypoints)
        total_mm = sum(leg["d_mm"] for leg in legs)
        if total_mm <= 1e-9 and len(legs) > 1:            # a turn in place: one leg start to end
            legs = self._legs([waypoints[0], waypoints[-1]])
            segs = [segs[-1]]
        total_ang = sum(abs(leg["ang"]) for leg in legs)
        T_lin, arc_of_t, _ = multi_trapezoid([(leg["d_mm"], v, a) for leg, (v, a) in zip(legs, segs)])
        T_rot, s_rot = _trapezoid(total_ang, 90.0, 360.0)            # orientation at up to 90 deg/s
        if total_mm <= 1e-9 or T_rot > T_lin:
            T, u_of_t = T_rot, s_rot
        else:
            T, u_of_t = T_lin, (lambda t: arc_of_t(t) / total_mm)
        target = legs[-1]["pose"]
        t0 = self.sim_time
        if self.oracle is not None:
            code = self._oracle_path(legs, total_mm, max(T, 0.05), u_of_t, timeout)
            if code is not None:
                self._position = self._tcp_pose_sdk()
                self._angles = list(np.degrees(self._q()))
                return code
        self._state = STATE_MOVING
        targets = self.arm.get_dof_position_targets().numpy()[0].astype(float)
        t = 0.0
        while t < T:
            t += DT
            p, R = self._pose_at(legs, max(0.0, min(1.0, u_of_t(t))), total_mm)
            pg, Rg = self._flange_goal(p, R)
            targets, *_ = self._track(pg, Rg, targets)
            self._step()
            if self._stopped_by_estop:
                self._state = STATE_STOPPED
                return CODE_EMERGENCY_STOP
        p1, R1 = self._pose_at(legs, 1.0, total_mm)
        pg, Rg = self._flange_goal(p1, R1)
        code, pe, ae = self._settle_to(pg, Rg, targets, self.settle_timeout_s if timeout is None else timeout)
        self._state = STATE_SLEEPING if code != CODE_EMERGENCY_STOP else STATE_STOPPED
        self._position = self._tcp_pose_sdk()
        self._angles = list(np.degrees(self._q()))
        self.moves.append({"kind": "tcp", "target": target, "sim_s": self.sim_time - t0, "pos_err_mm": pe * 1000, "ang_err_deg": ae,
                           "code": code, "legs": len(legs)})
        return code

    def _oracle_path(self, legs, total_mm, T, u_of_t, timeout):
        """The path executed as joint interpolation between oracle-solved knots (every 20 mm or
        5 deg of each leg), each in the branch nearest the previous one, timed by the path's
        profile. Returns None if the oracle cannot solve the path (caller falls back to the
        Jacobian tracker)."""
        from cell.arm import nearest_branch, wrist_half_turn
        knots_u = [0.0]
        done = 0.0
        for leg in legs:
            n = max(1, int(math.ceil(max(leg["d_mm"] / 20.0, abs(leg["ang"]) / 5.0))))
            for i in range(1, n + 1):
                knots_u.append((done + leg["d_mm"] * i / n) / total_mm if total_mm > 1e-9 else i / n)
            done += leg["d_mm"]
        n = len(knots_u) - 1
        q_prev = np.degrees(self._q())
        knots = [q_prev.copy()]
        self.last_oracle = {"n": n, "knots": knots, "fallback": None}      # diagnostics (setdown-v1.py)
        for i, u in enumerate(knots_u[1:], 1):
            p, R = self._pose_at(legs, u, total_mm)
            pose = [p[0] * 1000, p[1] * 1000, p[2] * 1000, *gf_to_rpy(R)]
            code, angles = self.oracle.get_inverse_kinematics(pose, input_is_radian=False, return_is_radian=False)
            if code != CODE_OK:
                self.last_oracle["fallback"] = f"ik code {code} at knot {i}"
                return None
            # the same wrist family all along the line: a straight TCP line never turns joints 4
            # and 6 half round, whatever twin the controller's solver happens to answer with
            q_prev = nearest_branch(angles[:6], q_prev, allow_flip=False)
            if wrist_half_turn(knots[-1], q_prev):
                self.last_oracle["fallback"] = f"wrist half-turn at knot {i}"
                return None
            knots.append(q_prev.copy())
        if float(np.max(np.abs(knots[-1] - knots[0]))) > 200.0:      # a branch flip hides in the line
            self.last_oracle["fallback"] = "branch flip"
            return None
        self._state = STATE_MOVING
        t0, t = self.sim_time, 0.0
        j = 0
        while t < T:
            t += DT
            u = max(0.0, min(1.0, u_of_t(t)))
            while j + 1 < n and u > knots_u[j + 1]:
                j += 1
            while j > 0 and u < knots_u[j]:
                j -= 1
            span = knots_u[j + 1] - knots_u[j]
            f = (u - knots_u[j]) / span if span > 1e-12 else 1.0
            q = knots[j] + (knots[j + 1] - knots[j]) * min(1.0, max(0.0, f))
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
        target = legs[-1]["pose"]
        p1, R1 = self._pose_at(legs, 1.0, total_mm)
        pg, Rg = self._flange_goal(p1, R1)
        code, pe, ae = self._settle_to(pg, Rg, self.arm.get_dof_position_targets().numpy()[0].astype(float),
                                       self.settle_timeout_s if timeout is None else timeout)
        p, R = self._tcp()
        err = math.dist([p[0] * 1000, p[1] * 1000, p[2] * 1000], target[:3])
        self._state = STATE_SLEEPING
        self.moves.append({"kind": "tcp", "target": target, "sim_s": self.sim_time - t0, "pos_err_mm": err,
                           "ang_err_deg": 0.0, "code": code, "oracle_knots": n, "legs": len(legs)})
        return code

    def get_position(self, is_radian=None) -> Tuple[int, List[float]]:
        if is_radian:
            return CODE_PARAM_ERROR, []
        if not self._connected:
            return CODE_NOT_CONNECTED, []
        self._flush_blend()
        return CODE_OK, [round(v, 3) for v in self._tcp_pose_sdk()]

    # ----- joint motion ------------------------------------------------------
    # ----- drop injection ------------------------------------------------------
    def set_drops(self, rate: float, seed: int = 0, log=None) -> None:
        """Drop a held phone on `rate` of the carries, drawn from random.Random(seed)."""
        self.drop_rate = float(rate)
        self.drop_rng = random.Random(int(seed))
        if log is not None:
            self.drop_log = log

    def _phone_xyz(self, path: Optional[str]):
        prim = self._phone_prim_of(path) if path else None
        if prim is None:
            return None
        t = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
        return float(t[0]) * 1000, float(t[1]) * 1000, float(t[2]) * 1000

    def _drop_begin(self, duration_s: float) -> None:
        """At the start of a carry move: decide whether this carry drops its phone and when."""
        self._drop_plan = None
        if self.drop_rate <= 0.0 or self.gripper is None or self.tool.kind == "jaws":
            return
        held = self.gripped_object()
        if held is None or self._phone_prim_of(held) is None:
            return
        if self.drop_rng.random() < self.drop_rate:
            frac = self.drop_rng.random()
            self._drop_plan = {"at_s": frac * duration_s, "frac": frac, "path": held, "done": False, "segment_s": duration_s}

    def _drop_tick(self, t: float) -> None:
        """Called each step of a carry move with the time into the move: let go when due."""
        plan = self._drop_plan
        if plan is None or plan["done"] or t < plan["at_s"]:
            return
        plan["done"] = True
        plan["t_lost"] = self.sim_time
        plan["at"] = self._phone_xyz(plan["path"])
        self.gripper.apply_gripper_action([-0.5] * len(self.gripper_paths))   # the cup opens, the pump stays on
        self._step()

    def _drop_end(self, move_name: str) -> None:
        """After the carry move: let the phone come to rest and log truth (for the log only)."""
        plan, self._drop_plan = self._drop_plan, None
        if plan is None or not plan["done"]:
            return
        for _ in range(int(1.0 / DT)):          # fall and settle
            self._step()
        rest = self._phone_xyz(plan["path"])
        name = plan["path"].rsplit("/", 1)[-1] if plan["path"] else "?"
        at = plan.get("at") or (float("nan"),) * 3
        self.drop_events.append({"phone": plan["path"], "move": move_name, "at": at, "rest": rest, "frac": plan["frac"],
                                 "t_lost": plan.get("t_lost"), "t_move_end": self.sim_time - 1.0, "segment_s": plan.get("segment_s")})
        self.drop_log(f"RESULT   drop injected: {name} at ({at[0]:.0f}, {at[1]:.0f}, {at[2]:.0f}) mm during {move_name}"
                      + (f"; came to rest at ({rest[0]:.0f}, {rest[1]:.0f}, {rest[2]:.0f}) mm" if rest else ""))

    def set_servo_angle(self, servo_id=None, angle=None, speed=None, mvacc=None, mvtime=None, relative=False,
                        is_radian=None, wait=False, timeout=None, radius=None, **kwargs) -> int:
        self._record("set_servo_angle", servo_id=servo_id, angle=angle, speed=speed, mvacc=mvacc, relative=relative, wait=wait)
        code = self._ready_code()
        if code != CODE_OK:
            return code
        code = self.check_joint_args(servo_id, angle, speed, mvacc, is_radian)
        if code != CODE_OK:
            return code
        self._finish_async()
        self._flush_blend()
        q0 = np.degrees(self._q())
        q1 = q0.copy()
        if servo_id is None or servo_id == 8:
            for i in range(N_JOINTS_850):
                q1[i] = (q0[i] + angle[i]) if relative else angle[i]
        else:
            q1[servo_id - 1] = (q0[servo_id - 1] + angle) if relative else angle
        for check in self.transit_checks:
            check(q0.copy(), q1.copy())
        code = self.check_ceiling_joints(q0, q1, "set_servo_angle")      # issue #66: the detection above, as a refusal
        if code != CODE_OK:
            return code
        if speed is not None:
            self._last_joint_speed = float(speed)
        if mvacc is not None:
            self._last_joint_acc = float(mvacc)
        span = float(np.max(np.abs(q1 - q0)))
        T, s_of = _trapezoid(span, self._last_joint_speed, self._last_joint_acc)
        self._state = STATE_MOVING
        t, t0 = 0.0, self.sim_time
        self._drop_begin(T)
        watching = self.hold_watch and self.tool.kind != "jaws" and self.gripper is not None and self._vacuum_on and self._gripper_closed()
        while t < T:
            t += DT
            q = np.radians(q0 + (q1 - q0) * s_of(t))
            self.arm.set_dof_position_targets(q[None])
            self._step()
            self._drop_tick(t)
            if self._stopped_by_estop:
                self._state = STATE_STOPPED
                return CODE_EMERGENCY_STOP
            if watching and not self._gripper_closed():
                # The hold watch: the gripper stopped holding at this physics step. Record where and when, stop the
                # carry here (the targets are the joints as they are), and give the phone time to fall.
                self.hold_event = {"tcp_mm": [round(v, 1) for v in self._tcp_pose_sdk()[:3]], "t": self.sim_time, "frac": t / T,
                                   "move": "joint carry", "steps": 1}
                self.arm.set_dof_position_targets(self._q()[None])
                for _ in range(int(0.25 / DT)):
                    self._step()
                self._state = STATE_SLEEPING
                self._position = self._tcp_pose_sdk()
                self._angles = list(np.degrees(self._q()))
                self.moves.append({"kind": "joint", "target": list(q1), "sim_s": self.sim_time - t0, "code": CODE_HOLD_LOST})
                if self._drop_plan is not None:
                    tcp = self._tcp_pose_sdk()
                    self._drop_end(f"joint-space carry to ({tcp[0]:.0f}, {tcp[1]:.0f}, {tcp[2]:.0f})")
                return CODE_HOLD_LOST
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
        if self._drop_plan is not None:
            tcp = self._tcp_pose_sdk()
            self._drop_end(f"joint-space carry to ({tcp[0]:.0f}, {tcp[1]:.0f}, {tcp[2]:.0f})")
        return code

    def get_servo_angle(self, servo_id=None, is_radian=None, is_real=False) -> Tuple[int, Any]:
        if is_radian:
            return CODE_PARAM_ERROR, []
        if not self._connected:
            return CODE_NOT_CONNECTED, []
        self._flush_blend()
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

    drives_tuned = False          # True once tune_drives has run on this arm (connect() sets it)

    def connect(self, port=None, **kwargs) -> None:
        super().connect(port, **kwargs)
        if not hasattr(self, "arm"):
            # FakeArm's constructor connects before SimArm.__init__ has set the articulation: there is nothing
            # to tune yet. The caller's explicit connect() (every script makes one) tunes. Not a failure.
            return
        try:
            self.tune_drives()
            self.drives_tuned = True
        except Exception as exc:      # physics not running yet
            logging.getLogger(__name__).warning("tune_drives skipped (%s: %s); joint drives stay at the asset's defaults",
                                                type(exc).__name__, exc)

    # ----- the controller as IK oracle ----------------------------------------
    oracle = None
    ik_oracle_error = None        # why attach_ik_oracle returned False (None: not tried or it worked)

    def attach_ik_oracle(self, ip: str = "127.0.0.1") -> bool:
        """Use a UFACTORY controller (the Docker simulator or the real arm) only for inverse
        kinematics: joint-space transits then take the controller's own joint solutions and
        branch choices while Isaac executes the motion on its own clock. Returns False if no
        controller answers."""
        try:
            from xarm.wrapper import XArmAPI
            api = XArmAPI(ip, is_radian=False, baud_checkset=False, check_joint_limit=False)
            if not api.connected:
                self.ik_oracle_error = f"no controller answered at {ip}"
                logging.getLogger(__name__).warning("attach_ik_oracle: %s", self.ik_oracle_error)
                return False
            api.clean_error(); api.motion_enable(True); api.set_mode(0); api.set_state(0)
            tx, ty, tz = self.tool.tcp_xyz
            api.set_tcp_offset([tx * 1000, ty * 1000, tz * 1000, 0, 0, 0]); api.set_state(0)
            self.oracle = api
            self.ik_oracle_error = None
            return True
        except Exception as exc:
            self.oracle = None
            self.ik_oracle_error = f"{type(exc).__name__}: {exc}"
            logging.getLogger(__name__).warning("attach_ik_oracle(%s) failed: %s", ip, self.ik_oracle_error)
            return False

    def inverse_kinematics(self, x, y, z, roll, pitch, yaw):
        if self.oracle is None:
            return CODE_NOT_READY, None
        code, angles = self.oracle.get_inverse_kinematics([x, y, z, roll, pitch, yaw], input_is_radian=False, return_is_radian=False)
        return code, (list(angles[:6]) if code == CODE_OK else None)

    def move_joint_space_to_pose_mm(self, x, y, z, tool_down=True, yaw_deg=0.0, speed_deg_s=None, mvacc_deg_s2=None,
                                    wait=True, timeout=None) -> int:
        if self.oracle is None:
            return super().move_joint_space_to_pose_mm(x, y, z, tool_down=tool_down, yaw_deg=yaw_deg, wait=wait, timeout=timeout)
        from cell.arm import nearest_branch, tool_down_rpy
        roll, pitch, yaw = tool_down_rpy(yaw_deg) if tool_down else self._tcp_pose_sdk()[3:6]
        code = self.check_ceiling_poses([[x, y, z, roll, pitch, yaw]], "joint-space transit")
        if code != CODE_OK:
            return code
        code, angles = self.oracle.get_inverse_kinematics([x, y, z, roll, pitch, yaw], input_is_radian=False, return_is_radian=False)
        if code != CODE_OK:
            return code
        target = nearest_branch(angles[:6], np.degrees(self._q()), j1_cut=self.j1_cut_deg)
        return self.set_servo_angle(angle=[float(v) for v in target], speed=speed_deg_s or 60.0,
                                    mvacc=mvacc_deg_s2 or 600.0, wait=True, timeout=timeout)
    def move_joint_space_to_pose_rpy_mm(self, x, y, z, roll, pitch, yaw, speed_deg_s=None, mvacc_deg_s2=None, wait=True, timeout=None) -> int:
        """Full-pose joint move (issue #21): the oracle's IK and set_servo_angle (cell.arm.Arm's version); a line without one."""
        if self.oracle is None:
            return self.move_to_pose_rpy_mm(x, y, z, roll, pitch, yaw, wait=wait, timeout=timeout)
        from cell.arm import Arm as _Arm
        return _Arm.move_joint_space_to_pose_rpy_mm(self, x, y, z, roll, pitch, yaw, speed_deg_s=speed_deg_s or 60.0,
                                                    mvacc_deg_s2=mvacc_deg_s2 or 600.0, wait=wait, timeout=timeout)
    SDK_ZERO_FLANGE_M = (0.150, 0.0, 0.238)   # UFACTORY 850 controller v2.4.0, get_position at all joints zero

    def link_fk(self):
        """Forward kinematics of this arm from the stage (cell.link_watch.ChainFK): the revolute joints of the
        articulation, and the hull points of each link's visible geometry and of the tool (link6/tool) as parts."""
        if self._link_fk is None:
            from cell import link_watch as LW
            robot = str(self.link.GetPath().GetParentPath())
            names = list(self.arm.dof_names)
            parts = {}
            tool = str(self.link.GetPath()) + "/tool"
            for ln in self.arm.link_names:
                lp = f"{robot}/{ln}"
                if not self.stage.GetPrimAtPath(lp):
                    continue
                parts[ln] = (lp, lp, [tool, self.JAW_ROOT] if ln == self.link.GetName() else [])
            if self.stage.GetPrimAtPath(tool):
                parts["tool"] = (str(self.link.GetPath()), tool, [])
            self._link_fk = LW.fk_from_usd(self.stage, robot, names, parts)
        return self._link_fk

    def ceiling_can_check_joints(self) -> bool:
        return True

    def joint_path_top_mm(self, q0_deg, q1_deg):
        """Every link's and the tool's highest point over the straight joint path, by forward kinematics on the stage's
        joints and hull points (cell.link_watch.ChainFK.path_max, every 2 degrees of the largest joint's travel)."""
        z, part, frac, _ = self.link_fk().path_max(np.radians(np.asarray(q0_deg, dtype=float)), np.radians(np.asarray(q1_deg, dtype=float)))
        return None if part is None else (1000.0 * z, part, frac)

    def _statuses(self) -> List[int]:
        if self.gripper is None:
            return []
        out = []
        for st in self.gripper.get_surface_gripper_status():
            try:
                out.append(int(st))
            except (TypeError, ValueError):
                out.append(self.GRIPPER_CLOSED if "closed" in str(st).lower() else 0)
        return out

    def _gripper_closed(self) -> bool:
        return any(st == self.GRIPPER_CLOSED for st in self._statuses())

    def cups_sealed(self) -> int:
        """How many of the tool's cups hold something now (0 for a jaw tool)."""
        return sum(1 for st in self._statuses() if st == self.GRIPPER_CLOSED)

    def _cup_objects(self) -> List[Optional[str]]:
        """The object each cup holds (None for an open cup)."""
        if self.gripper is None:
            return []
        out = []
        for o in self.gripper.get_gripped_objects():
            flat = list(o) if isinstance(o, (list, tuple)) else [o]
            flat = [str(v) for v in flat if str(v)]
            out.append(flat[0] if flat else None)
        return out

    def gripped_object(self) -> Optional[str]:
        if self.tool.kind == "jaws":
            # Issue #167: only squeezing jaws hold. After an open command the phone may still lie between the opened pads
            # (the set-down puts it there), and the opening alone reads above the hold threshold: that is a release, not a
            # hold. Before this the #73 release check read HOLDING after every jaw release (high40 fingers, 2026-12-21).
            return self._jaw_object() if getattr(self, "_jaw_last_close", False) else None
        for o in self._cup_objects():
            if o is not None:
                return o
        return None

    def _phone_prim_of(self, path: str):
        """The phone root prim a gripped-object path belongs to (the mesh or a child may be named)."""
        prim = self.stage.GetPrimAtPath(path)
        while prim and prim.IsValid():
            if prim.GetAttribute("phone:model"):
                return prim
            if prim.GetPath() == Sdf.Path.absoluteRootPath:
                break
            prim = prim.GetParent()
        return None

    def _check_cup_seals(self) -> dict:
        """Apply the pad's seal rule (cell.tools.disc_on_face) to the cups the plugin reports
        attached: a cup whose disc hangs over the phone's edge cannot seal, so it is opened.
        Returns the counts; a cup on something that is not a phone is left to the loop."""
        objs = self._cup_objects()
        if not objs:
            return {"sealed": 0, "overhang": 0, "on_other": 0, "tilt_unsealed": 0, "residual_deg": None}
        p6, R6 = self._flange()
        overhang, on_other, sealed, tilt_unsealed = 0, 0, 0, 0
        residual_max = None
        release = []
        cup_axis = (self.C * R6)[2]               # the TCP z axis in world (row-vector matrix: row 2), the way the cups point
        for i, obj in enumerate(objs):
            if obj is None:
                continue
            phone = self._phone_prim_of(obj)
            if phone is None:
                on_other += 1
                sealed += 1
                continue
            cx, cy = self.tool.cups[i]
            tip = p6 + (self.flange_offset_local + Gf.Vec3d(cx, cy, self.tool_length)) * R6
            Mp = UsdGeom.Xformable(phone).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            local = Mp.GetInverse().Transform(tip)
            size = phone.GetAttribute("phone:size").Get() if phone.GetAttribute("phone:size") else (0.15, 0.075, 0.008)
            if self.tool.seal_check and not T.disc_on_face(local[0], local[1], self.tool.cup_radius, float(size[0]), float(size[1])):
                overhang += 1
                release.append(i)
                continue
            if self.tilt_seal and T.has_tilt_limit(self.tool):
                # The stiff cup (issue #21, cell.tilt_pick): the angle between the cup axis and the phone's face
                # normal (its z axis, either side) decides the seal: full up to seal_full_deg, none from
                # seal_none_deg, between them the cup lets go with probability 1 - seal fraction (seeded).
                zp = Gf.Vec3d(Mp[2][0], Mp[2][1], Mp[2][2]).GetNormalized()
                cosr = abs(float(zp * Gf.Vec3d(cup_axis).GetNormalized()))
                r = math.degrees(math.acos(max(-1.0, min(1.0, cosr))))
                residual_max = r if residual_max is None else max(residual_max, r)
                f = T.seal_fraction(self.tool, r)
                if f <= 0.0 or (f < 1.0 and self._tilt_rng_get().random() >= f):
                    tilt_unsealed += 1
                    release.append(i)
                    continue
            sealed += 1
        if release:
            vals = [0.0] * len(objs)
            for i in release:
                vals[i] = -0.5
            self.gripper.apply_gripper_action(vals)
            for _ in range(2):
                self._step()
        self.tilt_unsealed += tilt_unsealed
        self.last_seal_residual_deg = residual_max
        return {"sealed": sealed, "overhang": overhang, "on_other": on_other, "tilt_unsealed": tilt_unsealed,
                "residual_deg": None if residual_max is None else round(residual_max, 2)}

    # The tilt-limited seal (issue #21): on by default for a tool whose spec carries seal_full_deg / seal_none_deg
    # (cell.tools); `tilt_seal = False` on the instance turns it off (the old any-tilt seal). Seed with set_tilt_seal.
    tilt_seal = True
    tilt_unsealed = 0
    last_seal_residual_deg = None
    _tilt_rng = None

    def set_tilt_seal(self, on: bool = True, seed: int = 0) -> None:
        self.tilt_seal = bool(on)
        self._tilt_rng = random.Random(int(seed))

    def _tilt_rng_get(self):
        if self._tilt_rng is None:
            self._tilt_rng = random.Random(0)
        return self._tilt_rng

    # Seal-failure injection (results/area-11-edge-cases.md, scenario suction_leak): with seal_fail_rate > 0 a grip
    # that attached to something is opened again with that probability, as if the seal leaked; the call returns the
    # suction-timeout code and the loop's retry draws again. Class defaults, so no constructor change.
    seal_fail_rate = 0.0
    _seal_rng = None
    seal_leaks = 0

    def set_seal_failures(self, rate: float, seed: int = 0) -> None:
        import random
        self.seal_fail_rate = float(rate)
        self._seal_rng = random.Random(int(seed))
        self.seal_leaks = 0

    def _maybe_leak(self) -> bool:
        """Open every cup when this grip draws a leak; True when it did. Draws only for a grip that holds something."""
        if self.seal_fail_rate <= 0.0 or self._seal_rng is None or self.gripped_object() is None:
            return False
        if self._seal_rng.random() >= self.seal_fail_rate:
            return False
        self.gripper.apply_gripper_action([-0.5] * len(self.gripper_paths))
        for _ in range(3):
            self._step()
        self.seal_leaks += 1
        return True

    def set_vacuum_gripper(self, on, wait=False, timeout=3, delay_sec=None, sync=True, hardware_version=1) -> int:
        self._record("set_vacuum_gripper", on=on, wait=wait, timeout=timeout)
        if not self._connected:
            return CODE_NOT_CONNECTED
        self._flush_blend()
        if self.tool.kind == "jaws":           # the pump call on a finger tool: nothing to switch
            self._vacuum_on = bool(on)
            return CODE_OK
        if not on and self.gripper is not None:
            self.grip_events.append({"kind": "release", "t": self.sim_time, "cups_at_release": self.cups_sealed(),
                                     "object": self.gripped_object()})
        self._vacuum_on = bool(on)
        if self.gripper is not None:
            self.gripper.apply_gripper_action([0.5 if on else -0.5] * len(self.gripper_paths))
        for _ in range(3):
            self._step()
        code = CODE_OK
        if on and wait:
            t0 = self.sim_time
            while not self._gripper_closed():
                self._step()
                if timeout is not None and timeout > 0 and self.sim_time - t0 > timeout:
                    code = CODE_SUCTION_CUP_TOUT
                    break
        if on and self.gripper is not None:
            for _ in range(2):
                self._step()
            seals = self._check_cup_seals()
            leak = self._maybe_leak()
            if code == CODE_OK and (leak or not self._gripper_closed()):
                code = CODE_SUCTION_CUP_TOUT      # every attached cup overhung the phone, or the seal leaked
            self.grip_events.append({"kind": "grip", "t": self.sim_time, "code": code, "object": self.gripped_object(), "leak": leak, **seals})
        return code

    def get_vacuum_gripper(self, hardware_version=1) -> Tuple[int, int]:
        if not self._connected:
            return CODE_NOT_CONNECTED, VACUUM_OFF
        if not self._vacuum_on:
            return CODE_OK, VACUUM_OFF
        return CODE_OK, VACUUM_ON_HOLDING if self._gripper_closed() else VACUUM_ON_EMPTY

    # ----- finger gripper (two pads on prismatic joints) -------------------------
    def _jaw_x(self) -> Tuple[float, float]:
        """The two pads' inner-face x in the flange frame (m): opening = right - left."""
        p6, R6 = self._flange()
        Ri = R6.GetInverse()
        out = []
        for side in ("left", "right"):
            M = UsdGeom.Xformable(self.jaws[side]["prim"]).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            d = (M.ExtractTranslation() - p6) * Ri
            out.append(d[0] - self.flange_offset_local[0])
        return out[0], out[1]

    def jaw_opening_mm(self) -> float:
        if self.jaws is None:
            return float(self._gripper_pos) / self.tool.pulses_per_mm
        xl, xr = self._jaw_x()
        return (xr - xl) * 1000.0

    def _set_jaw_targets(self, opening_mm: float) -> None:
        half = max(0.0, opening_mm) / 2000.0
        for side, j in self.jaws.items():
            j["drive"].GetTargetPositionAttr().Set(float(j["sign"] * half))

    def _jaw_object(self) -> Optional[str]:
        """The phone between the pads, if the jaws stopped on something: the phone whose centre
        lies nearest the pads' mid-point, within the opening across and a pad height up."""
        if self.jaws is None or not T.jaw_holding(self.jaw_opening_mm(), self.tool):
            return None
        p6, R6 = self._flange()
        Ri = R6.GetInverse()
        mid = p6 + (self.flange_offset_local + self._tcp_local() - Gf.Vec3d(0, 0, self.tool.pad_height / 2)) * R6
        half_open = self.jaw_opening_mm() / 2000.0
        best, best_d = None, None
        # phones, and (issue #167) the scenarios' non-phone objects under /World/clutter, which the cup's surface gripper
        # reports when it holds one: a jaw close on a cable coil is a hold on a non-phone, not a hold on nothing
        prims = []
        for root_path in ("/World/phones", "/World/clutter"):
            root = self.stage.GetPrimAtPath(root_path)
            if root:
                prims.extend(root.GetChildren())
        bbox = None
        for prim in prims:
            phone = bool(prim.GetAttribute("phone:model"))
            if not phone and not str(prim.GetPath()).startswith("/World/clutter/"):
                continue
            c = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
            d = (c - mid) * Ri
            if phone:
                size = prim.GetAttribute("phone:size").Get() if prim.GetAttribute("phone:size") else (0.15, 0.075, 0.008)
            else:
                if bbox is None:
                    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
                rng = bbox.ComputeWorldBound(prim).ComputeAlignedRange()
                ext = rng.GetMax() - rng.GetMin()
                size = (max(ext[0], ext[1], 0.02), min(ext[0], ext[1]), max(ext[2], 0.005))
            if abs(d[0]) > half_open + 0.01 or abs(d[1]) > float(size[0]) / 2 or abs(d[2]) > self.tool.pad_height / 2 + float(size[2]):
                continue
            dist = math.hypot(d[0], d[1])
            if best_d is None or dist < best_d:
                best, best_d = str(prim.GetPath()), dist
        return best

    def set_gripper_enable(self, enable, **kwargs) -> int:
        return super().set_gripper_enable(enable, **kwargs)

    def set_gripper_position(self, pos, wait=False, speed=None, auto_enable=False, timeout=None, **kwargs) -> int:
        """Drive the pads toward `pos` (pulses) at the close speed; stop when they arrive or
        stall on something. The reported position is then the measured opening, as the real
        gripper's position feedback would give it. Returns 0; the loop reads the width."""
        if self.jaws is None:
            return super().set_gripper_position(pos, wait=wait, speed=speed, auto_enable=auto_enable, timeout=timeout, **kwargs)
        self._record("set_gripper_position", pos=pos, wait=wait, speed=speed)
        if not self._connected:
            return CODE_NOT_CONNECTED
        if auto_enable:
            self._gripper_enabled = True
        if not self._gripper_enabled:
            return CODE_STATE_NOT_READY
        if not isinstance(pos, (int, float)) or not math.isfinite(pos) or pos < 0:
            return CODE_PARAM_ERROR
        self._flush_blend()
        spec = self.tool
        target = max(spec.min_opening_mm, min(spec.stroke_mm, float(pos) / spec.pulses_per_mm))
        rate = (spec.close_speed_mm_s if speed is None else max(1.0, float(speed))) * DT
        cmd = self.jaw_opening_mm()
        direction = 1.0 if target > cmd else -1.0
        t0, last, stall, blocked = self.sim_time, cmd, 0, False
        limit = 3.0 if timeout is None else float(timeout)
        while True:
            cmd = target if abs(target - cmd) <= rate else cmd + direction * rate
            self._set_jaw_targets(cmd)
            self._step()
            now = self.jaw_opening_mm()
            moved = abs(now - last)
            last = now
            if abs(now - target) < 0.5 and moved < 0.05:
                break
            stall = stall + 1 if moved < 0.1 else 0
            if stall > 8 and abs(cmd - now) > 2.0:
                blocked = True
                break
            if self.sim_time - t0 > limit:
                blocked = abs(now - target) > 2.0
                break
        if blocked and direction < 0:
            # Hold the squeeze at the grip force: the drive's spring compressed by force / stiffness
            # (the compliance, for the soft fingers; half a millimetre for the rigid ones).
            self._set_jaw_targets(now - spec.grip_force_n / spec.jaw_stiffness * 1000.0)
            for _ in range(3):
                self._step()
            now = self.jaw_opening_mm()
        self._jaw_cmd_mm = cmd
        self._gripper_pos = now * spec.pulses_per_mm
        closing = target <= spec.hold_threshold_mm          # a close aims below the hold threshold; anything else sets the opening
        self._jaw_last_close = closing
        self.grip_events.append({"kind": "close" if closing else "open", "t": self.sim_time, "target_mm": target,
                                 "opening_mm": now, "blocked": blocked, "holding": T.jaw_holding(now, spec) if closing else False,
                                 "object": self._jaw_object() if closing else None})
        return CODE_OK

    def get_gripper_position(self, **kwargs) -> Tuple[int, float]:
        if not self._connected:
            return CODE_NOT_CONNECTED, 0.0
        if self.jaws is None:
            return CODE_OK, self._gripper_pos
        return CODE_OK, self.jaw_opening_mm() * self.tool.pulses_per_mm

    def emergency_stop(self) -> None:
        self._record("emergency_stop")
        self._pending_blend = None
        self._async = None
        self._hold = None
        q = self._q()
        self.arm.set_dof_position_targets(q[None])
        if self.gripper is not None:
            self.gripper.apply_gripper_action([-0.5] * len(self.gripper_paths))
        self._state = STATE_STOPPED
        self._stopped_by_estop = True
        self._vacuum_on = False

    def run(self, seconds: float) -> None:
        """Let the simulation run with the arm holding its targets."""
        for _ in range(int(seconds / DT)):
            self._step()
