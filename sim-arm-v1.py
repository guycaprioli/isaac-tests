"""Phase 2 steps 2 and 4a: a pick and place through the SDK-shaped interface, in the sim.

Builds the cell with the 850 and a SimArm (cell/arm_sim.py), drops a pile of
phone stand-ins, then runs a pick-and-place written only against cell.arm.Arm:
hover over the top phone, descend, suction on, lift, carry to a drop zone,
release. Ground-truth phone poses come from the stage for now (the perception
stub comes next). Saves sim-arm-v1-<view>-<stage>.png. HEADLESS=1 as usual.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
app = SimulationApp({"headless": HEADLESS, "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import math
import numpy as np
import omni.timeline, omni.usd
import omni.replicator.core as rep
from pxr import Usd, UsdGeom, Gf
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.prims import Articulation
from isaacsim.storage.native import get_assets_root_path
from cell import geometry as G
from cell import build as B
from cell import phones as P
from cell.arm_sim import SimArm
from cell.perception import GroundTruthPerception

OUT = os.path.dirname(os.path.abspath(__file__))
TAG = "v1"
PILE_CENTRE = (0.55, 0.0)
DROP = (0.35, -0.65)
HOVER_MM = 150.0

stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
# Order matters: the SimArm (with the suction cup's attachment joint) must exist
# before the timeline plays; the zero-pose check teleports the arm through where
# the table will be, so the table and frame are built after it.
B.ensure_physics_scene(stage)
root = get_assets_root_path()
stage_utils.add_reference_to_stage(usd_path=root + "/Isaac/Robots/Ufactory/uf850/uf850.usd", path="/World/uf850")
arm = Articulation("/World/uf850")
link6 = stage.GetPrimAtPath("/World/uf850/link6")
sim = SimArm(app, stage, arm, link6, tool_length=0.20)
omni.timeline.get_timeline_interface().play()
app.update(); app.update()
arm.set_dof_max_efforts(np.full((1, arm.num_dofs), 1000.0))
for _ in range(60):
    app.update()
sim.calibrate_zero()
zc = sim.zero_pose_check
print(f"RESULT zero pose: model link6 origin at ({zc['link6_mm'][0]:.1f}, {zc['link6_mm'][1]:.1f}, {zc['link6_mm'][2]:.1f}) mm, "
      f"flange face offset ({zc['offset_mm'][0]:.1f}, {zc['offset_mm'][1]:.1f}, {zc['offset_mm'][2]:.1f}) mm in link6's frame, "
      f"tool axis down and x forward: {'yes' if zc['axes_ok'] else 'NO'}; the 850 controller reports (150, 0, 238) there", flush=True)
B.build_cell(stage)

cams = {}
for name, pos in G.OVERHEAD_CAMERAS.items():
    cams[name] = B.camera(stage, f"/World/{name}", G.OVERHEAD_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(*pos)))
cams["oblique"] = B.camera(stage, "/World/view_oblique", 55.0, B.look_at((1.7, -1.6, 1.1), (0.45, -0.3, 0.05)))
views = {}
for name, (cam, op) in cams.items():
    rp = rep.create.render_product(str(cam.GetPath()), G.CAMERA_RES)
    rgb = rep.AnnotatorRegistry.get_annotator("rgb"); rgb.attach([rp])
    views[name] = rgb

sim.run(1.0)
rng = np.random.default_rng(11)
prims = P.random_pile(stage, 10, 0.40, rng, centre=PILE_CENTRE)
sim.run(4.0)


def snapshot(stage_name):
    sim.run(0.5)                      # let the renderer catch up with the physics before saving
    for name, rgb in views.items():
        B.save_rgb(rgb, os.path.join(OUT, f"sim-arm-{TAG}-{name}-{stage_name}.png"))


def phone_pose(prim):
    m = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    t = m.ExtractTranslation()
    xaxis = Gf.Vec3d(1, 0, 0) * m.ExtractRotationMatrix()
    yaw = math.degrees(math.atan2(xaxis[1], xaxis[0]))
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    top = cache.ComputeWorldBound(prim).ComputeAlignedRange().GetMax()[2]
    return t, yaw, top


snapshot("before")
sim.connect(); sim.motion_enable(True); sim.set_mode(0); sim.set_state(0)
code, pose = sim.get_position()
print(f"RESULT ready: get_position -> code {code}, [{', '.join(f'{v:.1f}' for v in pose)}] (mm, deg)", flush=True)

# Target from the perception stub (ground truth from the stage for now).
perception = GroundTruthPerception(stage)
order = perception.pick_order()
det = order[0]
target = stage.GetPrimAtPath(det.path)
t, yaw, top = Gf.Vec3d(det.x, det.y, det.z_centre), det.yaw_deg, det.z_top
model = perception.classify(det)
print(f"RESULT perception: {len(perception.find_phones())} phones, {len(order)} uncovered; first pick {det.path} ({model}) "
      f"centre ({det.x:.3f}, {det.y:.3f}, {det.z_centre:.3f}) m, top {top * 1000:.1f} mm, yaw {yaw:.0f} deg, "
      f"{'face up' if det.face_up else 'face down'}, tilt {det.tilt_deg:.0f} deg", flush=True)


def step(label, code):
    mv = sim.moves[-1] if sim.moves else {}
    extra = f", {mv.get('sim_s', 0):.2f} s sim, {mv.get('pos_err_mm', float('nan')):.1f} mm, {mv.get('ang_err_deg', float('nan')):.2f} deg" if mv.get("kind") == "tcp" else ""
    print(f"RESULT {label}: code {code}{extra}", flush=True)
    return code


step("hover over phone", sim.move_to_pose_mm(t[0] * 1000, t[1] * 1000, HOVER_MM, yaw_deg=yaw, speed=200, mvacc=2000))
step("descend", sim.move_to_pose_mm(t[0] * 1000, t[1] * 1000, top * 1000 + 2.0, yaw_deg=yaw, speed=60, mvacc=1000))
code = step("suction on", sim.set_vacuum_gripper(True, wait=True, timeout=2.0))
print(f"RESULT suction: state {sim.get_vacuum_gripper()[1]} (1 = holding), gripped {sim.gripped_object()}", flush=True)
step("lift", sim.move_to_pose_mm(t[0] * 1000, t[1] * 1000, HOVER_MM, yaw_deg=yaw, speed=100, mvacc=1000))
t2, _, _ = phone_pose(target)
print(f"RESULT after lift: phone centre z {t2[2] * 1000:.1f} mm ({'came along' if t2[2] > 0.08 else 'LEFT BEHIND'}), suction state {sim.get_vacuum_gripper()[1]}", flush=True)
snapshot("lifted")
step("carry to drop zone", sim.move_to_pose_mm(DROP[0] * 1000, DROP[1] * 1000, HOVER_MM, yaw_deg=0, speed=250, mvacc=2000))
step("lower", sim.move_to_pose_mm(DROP[0] * 1000, DROP[1] * 1000, 30.0, yaw_deg=0, speed=100, mvacc=1000))
step("release", sim.set_vacuum_gripper(False))
sim.run(1.0)
step("retreat", sim.move_to_pose_mm(DROP[0] * 1000, DROP[1] * 1000, HOVER_MM, yaw_deg=0, speed=200, mvacc=2000))
sim.run(1.0)
t3, yaw3, top3 = phone_pose(target)
err = math.hypot(t3[0] - DROP[0], t3[1] - DROP[1]) * 1000
print(f"RESULT placed: phone centre ({t3[0]:.3f}, {t3[1]:.3f}, {t3[2]:.3f}) m, {err:.0f} mm from the drop zone, yaw {yaw3:.0f} deg; "
      f"{'OK' if err < 30 and t3[2] < 0.02 else 'NOT where expected'}", flush=True)
snapshot("after")
total = sum(m["sim_s"] for m in sim.moves)
print(f"RESULT cycle: {len(sim.moves)} moves, {total:.1f} s of simulated time for one phone; moves: "
      + "; ".join(f"{m['kind']} {m['sim_s']:.2f}s code {m['code']}" for m in sim.moves), flush=True)
print("RESULT done.", flush=True)
app.close()
