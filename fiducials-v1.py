"""Issue #142: the AprilTag fiducials on the sim table, seen by cam1, cam2 and the wrist, and what cell.fiducials makes of them.

    scripts/with-gpu-lock.sh --wait-max 7200 issue-142 python fiducials-v1.py 2>&1 | tee logs/fiducials-v1.log | grep -E "RESULT|Error|Traceback"

Builds the cell as scenario-v1.py does (uf850, tables, frame, pads, station, the D455 overhead pair at the nominal
poses at F.OVERHEAD_Z = 1.2 m, the D405 on the flange), puts the 19 tags of cell.fiducials.LAYOUT on the table as textured quads
(cell.build.fiducial_tags), then:
  1. renders cam1 and cam2 with the arm at rest, detects the tags, solves each camera's pose in the table frame and
     compares it with the renderer's camera pose (the solver's accuracy on a real render) and with the nominal pose
     (the check), for both principal-point conventions;
  2. nudges cam1 by 5 mm and 0.5 deg in the stage and renders again (the check must flag it);
  3. parks the arm at the pile hover, at four tool yaws, and at the google-3 and motorola-2 pad hovers radially, renders
     the wrist, detects the wrist tags and solves the wrist pose against the renderer's;
  4. saves annotated frames to figures/fiducials-v1-*.png.
HEADLESS=1 for no window. TAGS=0 builds the table without tags (the control: nothing may be detected).
Prints RESULT lines. Never moves anything but the arm to its hovers and cam1 for the nudge.
"""
import math
import os
import sys

from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
TAGS = os.environ.get("TAGS", "1") == "1"
OUT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, OUT)
FIG = os.path.join(OUT, "figures")
os.makedirs(FIG, exist_ok=True)
app = SimulationApp({"headless": HEADLESS, "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import cv2
import numpy as np
import omni.timeline, omni.usd
from pxr import Gf, UsdGeom
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.prims import Articulation
from isaacsim.storage.native import get_assets_root_path
from cell import build as B
from cell import calibration as C
from cell import fiducials as F
from cell import geometry as G
from cell.arm_sim import SimArm
from cell.perception_vision import CameraModel

D455_HFOV = 87.0                         # the overhead pair; PR #156 (issue #152) names it G.OVERHEAD_HFOV_DEG
W, H = G.CAMERA_RES


def res(msg):
    print(f"RESULT {msg}", flush=True)


res(f"overhead camera height h = {F.OVERHEAD_Z:.2f} m (F.OVERHEAD_Z; cell.geometry.OVERHEAD_CAMERA_Z = {G.OVERHEAD_CAMERA_Z} is not used here)")


stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.ensure_physics_scene(stage)
stage_utils.add_reference_to_stage(usd_path=get_assets_root_path() + "/Isaac/Robots/Ufactory/uf850/uf850.usd", path="/World/uf850")
arm = Articulation("/World/uf850")
link6 = stage.GetPrimAtPath("/World/uf850/link6")
sim = SimArm(app, stage, arm, link6, tool_length=0.20)
omni.timeline.get_timeline_interface().play()
app.update(); app.update()
arm.set_dof_max_efforts(np.full((1, arm.num_dofs), 1000.0))
for _ in range(60):
    app.update()
B.build_cell(stage)
for name, (zx, zy, zyaw) in G.pad_layout().items():
    B.box(stage, B.zone_path(name), (G.zone_size(name)[0], G.zone_size(name)[1], 0.001), (zx, zy, 0.0005), (0.55, 0.65, 0.75), yaw=zyaw)
st = B.station(stage)
cam_ops = {}
for name in G.OVERHEAD_CAMERAS:                       # the pair at F.OVERHEAD_Z = 1.2 m (issue #162), not cell.geometry's 1.64 m
    cx, cy, cz = F.overhead_xyz(name)
    _, op = B.camera(stage, f"/World/{name}", D455_HFOV, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(cx, cy, cz)))
    cam_ops[name] = op
tags = {}
if TAGS:
    tags = B.fiducial_tags(stage, os.path.join(OUT, "logs", "fiducial-textures"))
res(f"{len(tags)} tags on the table (TAGS={int(TAGS)}), plates written to logs/fiducial-textures")
cams = {"cam1": "/World/cam1", "cam2": "/World/cam2", "wrist": sim.wrist_camera_path()}
rig = B.CameraRig(cams, annotators=("rgb",))
sim.connect(); sim.motion_enable(True); sim.set_mode(0); sim.set_state(0)
res(f"IK oracle: {'attached' if sim.attach_ik_oracle() else 'not available'}")
sim.tune_drives()

# both principal-point conventions: "pixel" ((W - 1) / 2, the default of F.overhead_K) and "isaac" (W / 2, calibration.camera_matrix_from_fov)
K = {"pixel": F.overhead_K(D455_HFOV), "isaac": F.overhead_K(D455_HFOV, principal=(W / 2, H / 2))}
K_W = {"pixel": F.overhead_K(G.D405_HFOV_DEG), "isaac": F.overhead_K(G.D405_HFOV_DEG, principal=(W / 2, H / 2))}
import omni.replicator.core as rep_core
params = {}
for _n in cams:                                   # the renderer's own camera pose: the stage's prim pose can differ from it for a camera on a moving link (two_cams-v3.py)
    params[_n] = rep_core.AnnotatorRegistry.get_annotator("camera_params")
    params[_n].attach([rig.rps[_n]])


def rgb_of(name):
    data = rig.capture(sim._step, [name])[name]
    return np.asarray(data["rgb"])[:, :, :3].copy()


def stage_pose(name, hfov):
    return F.pose_from_usd(CameraModel(stage, cams[name], hfov).matrix())


def render_pose(name):
    """Camera-to-table pose as the renderer used it for its last frame (camera_params annotator)."""
    view = np.array(params[name].get_data()["cameraViewTransform"], dtype=float).reshape(4, 4)
    world = np.linalg.inv(view)
    if np.allclose(world[3, :3], 0) and not np.allclose(world[:3, 3], 0):
        world = world.T
    return F.pose_from_usd(world)


def annotate(img, det, path, label):
    vis = np.ascontiguousarray(img.copy())
    for i, c in det.items():
        pts = np.round(c).astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(vis, [pts], True, (0, 255, 0), 2)
        cv2.putText(vis, str(i), tuple(int(v) for v in c.mean(axis=0) + [-8, 6]), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 0, 0), 2)
    cv2.putText(vis, label, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 0), 2)
    cv2.imwrite(path, cv2.cvtColor(vis, cv2.COLOR_RGB2BGR))


def report(cam, img, T_nominal, K_set, ids, hfov, tag_png=None, label="", min_tags=F.MIN_TAGS, probe=(0.8, 0.35)):
    """Detect, check against the nominal pose, and score the solve against the renderer's pose of the camera."""
    T_stage = render_pose(cam)                      # truth: the pose the renderer used for this frame
    T_usd = stage_pose(cam, hfov)
    det = F.detect_tags(img, ids)
    expected = F.expected_ids(T_stage, K_set["pixel"], G.CAMERA_RES, ids)
    res(f"{label or cam}: the stage prim's pose is {np.linalg.norm(T_usd[:3, 3] - T_stage[:3, 3]) * 1000:.2f} mm and "
        f"{C.rotation_angle_deg(T_usd[:3, :3].T @ T_stage[:3, :3]):.3f} deg from the renderer's pose")
    out = {}
    for conv, Kc in K_set.items():
        rep = F.check_frame(img, Kc, T_nominal, cam, ids=ids, min_tags=min_tags, probe=probe)
        err = None
        if rep.T_table_cam is not None:
            err = (float(np.linalg.norm(rep.T_table_cam[:3, 3] - T_stage[:3, 3]) * 1000), C.rotation_angle_deg(T_stage[:3, :3].T @ rep.T_table_cam[:3, :3]),
                   F.table_deviation_mm(rep.T_table_cam, T_stage, Kc, G.CAMERA_RES, *probe)[0])
        out[conv] = (rep, err)
    res(f"{('h=%.2f m ' % F.OVERHEAD_Z) if cam.startswith('cam') else ''}{label or cam}: detected {sorted(det)}; expected from the stage pose {expected}; missing {[i for i in expected if i not in det]}; "
        f"unexpected {[i for i in det if i not in expected]}")
    for conv, (rep, err) in out.items():
        res(f"  {('h=%.2f m ' % F.OVERHEAD_Z) if cam.startswith('cam') else ''}principal point {conv}: {rep.line()}" + ("" if err is None else f"; against the renderer's camera pose: {err[0]:.2f} mm, {err[1]:.3f} deg, {err[2]:.2f} mm at the table"))
    if tag_png:
        annotate(img, det, tag_png, f"{label or cam}: tags {sorted(det)}")
    return det, out, T_stage


# --- 1. the overhead pair at rest -------------------------------------------------------------------------------------
for _ in range(30):
    app.update()
over = {}
for cam in ("cam1", "cam2"):
    img = rgb_of(cam)
    cv2.imwrite(os.path.join(FIG, f"fiducials-v1-{cam}-raw.png"), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
    det, out, T_stage = report(cam, img, F.nominal_pose(cam), K, F.OVERHEAD_IDS, D455_HFOV, os.path.join(FIG, f"fiducials-v1-{cam}.png"))
    over[cam] = (det, out)
    # the pose the stage holds is the nominal one, to a micron
    res(f"{cam}: renderer pose differs from cell.calibration.nominal_overhead_camera by {np.linalg.norm(T_stage[:3, 3] - F.nominal_pose(cam)[:3, 3]) * 1000:.3f} mm, "
        f"{C.rotation_angle_deg(T_stage[:3, :3].T @ F.nominal_pose(cam)[:3, :3]):.3f} deg")
both = sorted(set(over["cam1"][0]) & set(over["cam2"][0]))
res(f"h={F.OVERHEAD_Z:.2f} m tags seen by both cameras: {both}")

# --- 2. cam1 nudged 5 mm in x and tilted 0.5 deg about its y axis in the stage ---------------------------------------
cx, cy, cz = F.overhead_xyz("cam1")
tilt = Gf.Matrix4d(Gf.Rotation(Gf.Vec3d(0, 1, 0), 0.5), Gf.Vec3d(0, 0, 0))
nudged = tilt * Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(cx + 0.005, cy, cz))
cam_ops["cam1"].Set(nudged)
for _ in range(10):
    app.update()
img = rgb_of("cam1")
det, out, T_stage = report("cam1", img, F.nominal_pose("cam1"), K, F.OVERHEAD_IDS, D455_HFOV, os.path.join(FIG, "fiducials-v1-cam1-nudged.png"), label="cam1 nudged 5 mm and 0.5 deg")
rep = out["pixel"][0]
res(f"h={F.OVERHEAD_Z:.2f} m cam1 nudged 5 mm in x and 0.5 deg about y: status {rep.status}, {rep.table_mm:.1f} mm at the table, flagged {rep.flagged}")
cam_ops["cam1"].Set(Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(cx, cy, cz)))
for _ in range(10):
    app.update()

# --- 3. the wrist -----------------------------------------------------------------------------------------------------
px, py = G.PILE_CENTRE
pad = {n: G.pad_layout()[n] for n in ("google-3", "motorola-2")}
hovers = [(f"pile hover, tool yaw {y} deg", (px, py), y) for y in (0, 90, 180, 270)]
hovers += [(f"{n} hover, tool yaw radial", (x, yy), math.degrees(math.atan2(yy, x))) for n, (x, yy, _) in pad.items()]
wrist_rows = {}
for label, (hx, hy), yaw in hovers:
    code = sim.move_joint_space_to_pose_mm(hx * 1000, hy * 1000, 150.0, yaw_deg=yaw, speed_deg_s=60.0, mvacc_deg_s2=600.0)
    for _ in range(20):
        app.update()
    img = rgb_of("wrist")
    T_w = render_pose("wrist")
    zc = T_w[2, 3]
    tilt_deg = math.degrees(math.acos(max(-1.0, min(1.0, float(-T_w[2, 2])))))      # optical axis against straight down
    res(f"{label}: move code {code}; wrist camera at ({T_w[0, 3]:+.3f}, {T_w[1, 3]:+.3f}, {zc:.3f}) m, {tilt_deg:.1f} deg off vertical")
    slug = label.split(",")[0].replace(" ", "-") + (f"-{int(yaw) % 360}" if label.startswith("pile") else "")
    det, out, _ = report("wrist", img, T_w, K_W, F.WRIST_IDS, G.D405_HFOV_DEG, os.path.join(FIG, f"fiducials-v1-wrist-{slug}.png"), label=label, min_tags=1, probe=(0.3, 0.15))
    wrist_rows[label] = sorted(det)
res("wrist detections per hover: " + "; ".join(f"{k}: {v}" for k, v in wrist_rows.items()))
sim.move_joint_space_to_pose_mm(*(0.30 * 1000, 0.0, 300.0), yaw_deg=0.0, speed_deg_s=60.0, mvacc_deg_s2=600.0)
app.close()
