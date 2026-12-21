"""Phase 1 step 4: the UFactory 850 in the cell, drives retuned, wrist camera over a phone.

ARM=lite6 falls back to the Lite6. HEADLESS=1 as usual. Saves cell-v3-<view>.png.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
ARM = os.environ.get("ARM", "uf850")
app = SimulationApp({"headless": HEADLESS,
    "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import math, time
import numpy as np
import omni.timeline, omni.usd
import omni.replicator.core as rep
from pxr import Usd, UsdGeom, Gf
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.prims import Articulation
from isaacsim.storage.native import get_assets_root_path
from cell import geometry as G
from cell import build as B
from cell import ik

OUT = os.path.dirname(os.path.abspath(__file__))
TAG = "v3"
TARGET_XY = (0.60, 0.0)            # put the wrist camera over this point
CAMERA_HEIGHT_M = 0.25
MAX_EFFORT = 1000.0                # N.m, generous: the drives only have to track a profile
STEP_DEG = 57.3                    # step-response test size (1 rad)

stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.build_cell(stage)
root = get_assets_root_path()
arm_path = f"/World/{ARM}"
stage_utils.add_reference_to_stage(usd_path=root + f"/Isaac/Robots/Ufactory/{ARM}/{ARM}.usd", path=arm_path)
PHONES = {
    "p_target": (TARGET_XY, (0.60, 0.60, 0.62), 0),
    "p_a": ((0.45, 0.30), (0.9, 0.2, 0.2), 20),
    "p_b": ((0.50, -0.25), (0.2, 0.2, 0.9), 0),
    "p_c": ((-0.55, 0.40), (0.2, 0.7, 0.2), 60),
}
for name, (xy, colour, yaw) in PHONES.items():
    B.phone(stage, f"/World/{name}", xy, colour, yaw=yaw)

arm = Articulation(arm_path)
link6 = stage.GetPrimAtPath(f"{arm_path}/link6")
eef = stage.GetPrimAtPath(f"{arm_path}/link6/link_eef") or link6

cams = {}
cams["top"] = B.camera(stage, "/World/view_top", 70.0, B.look_at((0, 0, 3.4), (0, 0, 0), up=(0, 1, 0)))
cams["side"] = B.camera(stage, "/World/view_side", 70.0, B.look_at((-4.0, -1.5, 1.2), (0.3, 0, 0.4)))
for name, pos in G.OVERHEAD_CAMERAS.items():
    cams[name] = B.camera(stage, f"/World/{name}", G.OVERHEAD_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(*pos)))
cams["wrist"] = B.camera(stage, str(eef.GetPath()) + "/wrist_cam", G.D405_HFOV_DEG, Gf.Matrix4d(1.0))
views = {}
for name, (cam, op) in cams.items():
    rp = rep.create.render_product(str(cam.GetPath()), G.CAMERA_RES)
    rgb = rep.AnnotatorRegistry.get_annotator("rgb"); rgb.attach([rp])
    depth = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane"); depth.attach([rp])
    pose = rep.AnnotatorRegistry.get_annotator("camera_params"); pose.attach([rp])
    views[name] = (rgb, depth, pose)

omni.timeline.get_timeline_interface().play()
app.update(); app.update()
print(f"RESULT {ARM}: dofs {arm.dof_names}", flush=True)
lo, hi = (np.degrees(a.numpy()[0]) for a in arm.get_dof_limits())
print(f"RESULT {ARM}: joint limits (deg) lo {np.round(lo, 1).tolist()} hi {np.round(hi, 1).tolist()}", flush=True)
k, d = (a.numpy()[0] for a in arm.get_dof_gains())
eff0 = arm.get_dof_max_efforts().numpy()[0]
print(f"RESULT {ARM}: shipped drive stiffness {np.round(k).tolist()} N.m/rad, damping {np.round(d, 2).tolist()}, "
      f"max effort {eff0.tolist()} N.m, max speed {np.round(np.degrees(arm.get_dof_max_velocities().numpy()[0])).tolist()} deg/s", flush=True)
# Retune: keep the shipped gains, lift the effort caps so the velocity limit (180 deg/s) is what binds.
arm.set_dof_max_efforts(np.full((1, arm.num_dofs), MAX_EFFORT))
print(f"RESULT {ARM}: max effort set to {MAX_EFFORT:.0f} N.m on every joint", flush=True)

for _ in range(200):
    app.update()
q_ready = arm.get_dof_positions().numpy()[0].astype(float)
m = ik.link_world(link6)
t = m.ExtractTranslation(); zax = Gf.Vec3d(0, 0, 1) * m.ExtractRotationMatrix()
print(f"RESULT {ARM}: ready pose joints (deg) {np.round(np.degrees(q_ready), 1).tolist()}; link6 at "
      f"({t[0]:.3f}, {t[1]:.3f}, {t[2]:.3f}) m, tool axis ({zax[0]:.2f}, {zax[1]:.2f}, {zax[2]:.2f}), "
      f"{math.degrees(math.acos(-zax[2])):.1f} deg from straight down", flush=True)

# Step response of joints 1, 4 and 6 with the retuned effort caps.
t0 = arm.get_dof_position_targets().numpy()[0].astype(float)
for j in (0, 3, 5):
    tt = t0.copy(); tt[j] += math.radians(STEP_DEG)
    arm.set_dof_position_targets(tt[None])
    qa = arm.get_dof_positions().numpy()[0][j]
    peak = 0.0; settled_at = None; prev = qa
    for f in range(180):
        app.update()
        qn = arm.get_dof_positions().numpy()[0][j]
        peak = max(peak, abs(qn - prev) * 60.0)
        prev = qn
        if settled_at is None and abs(math.degrees(tt[j] - qn)) < 0.5:
            settled_at = (f + 1) / 60.0
    print(f"RESULT {ARM}: joint{j + 1} step of {STEP_DEG:.0f} deg: peak speed {math.degrees(peak):.0f} deg/s, "
          f"settled within 0.5 deg after {settled_at if settled_at is not None else '>3.0'} s", flush=True)
    arm.set_dof_position_targets(t0[None])
    for _ in range(180):
        app.update()

# Tool straight down with the least rotation from the ready pose; wrist camera levelled for that pose.
R_now = ik.link_world(link6).ExtractRotationMatrix()
R_down = ik.tool_down_rotation(R_now)
off = Gf.Vec3d(*G.WRIST_CAMERA_OFFSET_LEGACY)
cam_local = Gf.Matrix4d(1.0).SetTranslate(off) * Gf.Matrix4d(R_down, Gf.Vec3d(0, 0, 0)).GetInverse()
# link_eef shares link6's pose in this asset; if it did not, the camera would need link_eef's rotation here.
cams["wrist"][1].Set(cam_local)
jac_row = arm.link_names.index("link6") - 1
link_target = Gf.Vec3d(TARGET_XY[0], TARGET_XY[1], CAMERA_HEIGHT_M) - off
print(f"RESULT move: camera goal ({TARGET_XY[0]:.3f}, {TARGET_XY[1]:.3f}, {CAMERA_HEIGHT_M:.3f}) m, "
      f"link6 goal ({link_target[0]:.3f}, {link_target[1]:.3f}, {link_target[2]:.3f}) m, tool straight down", flush=True)
t_start = time.time()
res = ik.move_link(app, arm, link6, jac_row, link_target, R_down, lead=0.15,
                   log=lambda s: print("RESULT " + s, flush=True))
print(f"RESULT move: {'converged' if res['converged'] else 'NOT converged'} after {res['iterations']} updates "
      f"({time.time() - t_start:.0f} s wall): {res['pos_err_m'] * 1000:.1f} mm, {res['ang_err_deg']:.2f} deg; "
      f"joints (deg) {np.round(np.degrees(res['joints']), 1).tolist()}", flush=True)
for _ in range(60):
    app.update()

for name, (rgb, depth, pose) in views.items():
    target = os.path.join(OUT, f"cell-{TAG}-{name}.png")
    ok = B.save_rgb(rgb, target)
    span = B.depth_span(depth)
    span_s = f"{span[0]:.3f} to {span[1]:.3f} m" if span else "none"
    print(f"RESULT {name}: {'saved ' + target if ok else 'no image'}, depth {span_s}; camera {B.describe(B.camera_world(pose))}", flush=True)
w = B.camera_world(views["wrist"][2]); at = w.ExtractTranslation()
print(f"RESULT wrist: camera is ({(at[0] - TARGET_XY[0]) * 1000:+.1f}, {(at[1] - TARGET_XY[1]) * 1000:+.1f}) mm from the goal, "
      f"{at[2]:.3f} m above the table", flush=True)

if HEADLESS:
    print("RESULT done.", flush=True)
else:
    print("RESULT done. Close the window to exit.", flush=True)
    while app.is_running():
        app.update()
app.close()
