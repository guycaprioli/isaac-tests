"""Issue #168 step 4: what the wrist D405 sees at the pile hover, legacy stack against the camera stand.

Spawns a scenario's pile (SCENARIO, default clutter; SEED, default 100) as scenario-v1.py does, lets it settle, then
hovers the TCP tool-down at the loop's hover height (SortSettings.hover_mm, 150 mm) over the N highest phones (truth,
N_TARGETS default 4) and the pile centre, and takes one wrist frame at each. Per frame: the share of the image the arm
and tool cover (pixels whose world point lies above OCCLUDER_Z_M, 0.13 m: the pile is under 0.10 m), the same share
in the 120 px patch the wrist refiner reads round the target (cell.perception_vision.WristDepthRefiner), and whether
the target's centre projects into the image. STACK=legacy|stand picks the stack (cell.tools), TOOL the tool
(cup30, the scenarios' 0.20 m cup, by default; vacuum5, fingers, bio). HEADLESS=1 as usual.

Output: RESULT lines, logs/wrist-view-v1-<stack>-<tool>.json, figures/wrist-view-v1-<stack>-<tool>-<i>.png (the RGB
with the occluded pixels tinted red, the refiner's patch boxed).
"""
import os
import sys
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
app = SimulationApp({"headless": HEADLESS, "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import json, math
import numpy as np
import omni.timeline, omni.usd
from pxr import UsdGeom, Gf
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.prims import Articulation
from isaacsim.storage.native import get_assets_root_path
OUT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, OUT)
from cell import geometry as G
from cell import build as B
from cell import tools as T
from cell import scenarios as S
from cell.arm_sim import SimArm
from cell.perception import GroundTruthPerception
from cell.perception_vision import CameraModel

SCENARIO = os.environ.get("SCENARIO", "clutter")
SEED = int(os.environ.get("SEED", "100"))
N_TARGETS = int(os.environ.get("N_TARGETS", "4"))
HOVER_MM = float(os.environ.get("HOVER_MM", "150"))
OCCLUDER_Z_M = 0.13
PATCH_PX = 120
stack = T.get_stack()
tool_name = os.environ.get("TOOL", "cup30")
tag = f"{stack.name}-{tool_name}"
os.makedirs(os.path.join(OUT, "logs"), exist_ok=True)
os.makedirs(os.path.join(OUT, "figures"), exist_ok=True)

stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.ensure_physics_scene(stage)
stage_utils.add_reference_to_stage(usd_path=get_assets_root_path() + "/Isaac/Robots/Ufactory/uf850/uf850.usd", path="/World/uf850")
arm = Articulation("/World/uf850")
link6 = stage.GetPrimAtPath("/World/uf850/link6")
if tool_name == "cup30":
    sim = SimArm(app, stage, arm, link6, tool_length=0.20, stack=stack)
else:
    sim = SimArm(app, stage, arm, link6, tool=T.TOOLS[tool_name], stack=stack)
print(f"RESULT stack: {stack.name}, mount {stack.mount_m * 1000:.1f} mm (F/T {'unknown, left out' if stack.ft_sensor_m is None else f'{stack.ft_m * 1000:.1f} mm'}), "
      f"tool {tool_name} {sim.tool_length * 1000:.1f} mm flange to TCP, wrist camera at "
      f"({', '.join(f'{v * 1000:.1f}' for v in stack.camera_offset)}) mm yaw {stack.camera_yaw_deg:.0f} deg", flush=True)
scn = S.SCENARIOS[SCENARIO]
omni.timeline.get_timeline_interface().play()
app.update(); app.update()
arm.set_dof_max_efforts(np.full((1, arm.num_dofs), 1000.0))
for _ in range(60):
    app.update()
B.build_cell(stage, even_light=scn.even_light, dome_intensity=scn.dome_intensity)
wrist = sim.wrist_camera_path()
rig = B.CameraRig({"wrist": wrist}, annotators=("rgb", "distance_to_image_plane"))
sim.connect(); sim.motion_enable(True); sim.set_mode(0); sim.set_state(0)
print(f"RESULT IK oracle: {'attached' if sim.attach_ik_oracle() else 'not available'}", flush=True)
sim.tune_drives()
model_list = S.models_for(scn)
layout = scn.layout(scn.default_n, SEED, model_list)
S.spawn_layout(stage, layout, asset_root=os.path.join(OUT, "assets", "scenario-dark"), seed=SEED, models=model_list)
sim.run(scn.settle_s)
truth = GroundTruthPerception(stage)
phones = [d for d in truth.find_phones() if math.hypot(d.x - G.PILE_CENTRE[0], d.y - G.PILE_CENTRE[1]) < 0.3]
phones.sort(key=lambda d: -d.z_top)
targets = [(f"phone {d.path.rsplit('/', 1)[-1]}", d.x, d.y, d.z_top) for d in phones[:N_TARGETS]]
targets.append(("pile centre", G.PILE_CENTRE[0], G.PILE_CENTRE[1], max((d.z_top for d in phones), default=0.0)))
print(f"RESULT pile: {SCENARIO} seed {SEED}, {len(phones)} phones near the centre, top {targets[-1][3] * 1000:.0f} mm", flush=True)

rows = []
for i, (name, x, y, ztop) in enumerate(targets):
    code = sim.move_joint_space_to_pose_mm(x * 1000, y * 1000, HOVER_MM, yaw_deg=0.0)
    sim.run(0.5)
    cam = CameraModel(stage, wrist, G.D405_HFOV_DEG)
    data = rig.capture(sim._step, ["wrist"])["wrist"]
    depth = np.asarray(data["distance_to_image_plane"], dtype=float)
    rgb = np.asarray(data["rgb"])[:, :, :3].copy()
    H, W = depth.shape
    vv, uu = np.mgrid[0:H, 0:W]
    ok = np.isfinite(depth) & (depth > 0)
    world = np.full((H, W, 3), np.nan)
    world[ok] = cam.pixels_to_world(uu[ok], vv[ok], depth[ok])
    occ = ok & (world[:, :, 2] > OCCLUDER_Z_M)
    proj = cam.world_to_pixel((x, y, ztop))
    in_image = proj is not None and 0 <= proj[0] < W and 0 <= proj[1] < H
    patch_occ = None
    if in_image:
        pu, pv = int(round(proj[0])), int(round(proj[1]))
        r = PATCH_PX // 2
        sl = (slice(max(0, pv - r), min(H, pv + r)), slice(max(0, pu - r), min(W, pu + r)))
        patch_occ = float(occ[sl].mean())
    cam_at = cam.position()
    tcp = sim._tcp_pose_sdk()
    row = {"target": name, "x": x, "y": y, "z_top": ztop, "move_code": code, "tcp_mm": [round(float(v), 1) for v in tcp[:3]],
           "camera_world_m": None if cam_at is None else [round(float(v), 4) for v in cam_at],
           "occluded_image": round(float(occ.mean()), 4), "occluded_patch": None if patch_occ is None else round(patch_occ, 4),
           "target_px": None if proj is None else [round(float(proj[0]), 1), round(float(proj[1]), 1)], "target_in_image": bool(in_image)}
    rows.append(row)
    print(f"RESULT view {i} {name}: move {code}, TCP {row['tcp_mm']} mm, camera {row['camera_world_m']} m; arm and tool cover "
          f"{100 * row['occluded_image']:.1f} % of the image, {'-' if patch_occ is None else f'{100 * patch_occ:.1f} %'} of the "
          f"refiner's {PATCH_PX} px patch; target at pixel {row['target_px']} ({'in' if in_image else 'OUT OF'} the image)", flush=True)
    img = rgb.astype(float)
    img[occ] = 0.5 * img[occ] + 0.5 * np.array([255.0, 0.0, 0.0])
    if in_image:
        pu, pv = int(round(proj[0])), int(round(proj[1]))
        r = PATCH_PX // 2
        for (a, b) in ((max(0, pv - r), min(H - 1, pv + r)),):
            img[a, max(0, pu - r):min(W, pu + r)] = (255, 255, 0); img[b, max(0, pu - r):min(W, pu + r)] = (255, 255, 0)
        img[max(0, pv - r):min(H, pv + r), max(0, pu - r)] = (255, 255, 0); img[max(0, pv - r):min(H, pv + r), min(W - 1, pu + r)] = (255, 255, 0)
    from PIL import Image
    Image.fromarray(img.clip(0, 255).astype(np.uint8)).save(os.path.join(OUT, "figures", f"wrist-view-v1-{tag}-{i}.png"))

mean_img = float(np.mean([r["occluded_image"] for r in rows]))
patches = [r["occluded_patch"] for r in rows if r["occluded_patch"] is not None]
print(f"RESULT summary {tag}: mean image share covered by arm and tool {100 * mean_img:.1f} %, mean patch share "
      f"{100 * float(np.mean(patches)) if patches else float('nan'):.1f} %, targets in the image {sum(r['target_in_image'] for r in rows)}/{len(rows)}", flush=True)
with open(os.path.join(OUT, "logs", f"wrist-view-v1-{tag}.json"), "w") as fh:
    json.dump({"stack": stack.name, "tool": tool_name, "tool_length_m": sim.tool_length, "camera_offset_m": stack.camera_offset,
               "camera_yaw_deg": stack.camera_yaw_deg, "scenario": SCENARIO, "seed": SEED, "hover_mm": HOVER_MM, "rows": rows}, fh, indent=1)
print("RESULT done.", flush=True)
app.close()
