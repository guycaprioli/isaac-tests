"""Phase 2 step 2a: the textured phone stand-ins in the cell, under physics and RTX.

Spawns a pile of phones over the table, lets them fall and settle, then renders
both overhead cameras, the wrist camera parked over the pile, and an oblique
view. Checks that textures show, that phones rest on the table or on each
other, and reads the labels back through the segmentation. HEADLESS=1 as usual.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
N_PHONES = int(os.environ.get("N_PHONES", "16"))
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
from cell import ik
from cell import phones as P

OUT = os.path.dirname(os.path.abspath(__file__))
TAG = "v2"
PILE_CENTRE = (0.55, 0.0)
PILE_SIZE = 0.45

stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.build_cell(stage)
root = get_assets_root_path()
stage_utils.add_reference_to_stage(usd_path=root + "/Isaac/Robots/Ufactory/uf850/uf850.usd", path="/World/uf850")
arm = Articulation("/World/uf850")
link6 = stage.GetPrimAtPath("/World/uf850/link6")
eef = stage.GetPrimAtPath("/World/uf850/link6/link_eef")

rng = np.random.default_rng(3)
prims = P.random_pile(stage, N_PHONES, PILE_SIZE, rng, centre=PILE_CENTRE)
print(f"RESULT spawned {len(prims)} phones over ({PILE_CENTRE[0]:.2f}, {PILE_CENTRE[1]:.2f}) in a {PILE_SIZE:.2f} m patch", flush=True)

cams = {}
for name, pos in G.OVERHEAD_CAMERAS.items():
    cams[name] = B.camera(stage, f"/World/{name}", G.OVERHEAD_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(*pos)))
cams["wrist"] = B.camera(stage, str(eef.GetPath()) + "/wrist_cam", G.D405_HFOV_DEG, Gf.Matrix4d(1.0))
cams["oblique"] = B.camera(stage, "/World/view_oblique", 50.0, B.look_at((1.6, -1.2, 1.0), (PILE_CENTRE[0], PILE_CENTRE[1], 0.0)))
views = {}
for name, (cam, op) in cams.items():
    rp = rep.create.render_product(str(cam.GetPath()), G.CAMERA_RES)
    rgb = rep.AnnotatorRegistry.get_annotator("rgb"); rgb.attach([rp])
    seg = rep.AnnotatorRegistry.get_annotator("instance_segmentation", init_params={"colorize": False}); seg.attach([rp])
    views[name] = (rgb, seg)

omni.timeline.get_timeline_interface().play()
app.update(); app.update()
arm.set_dof_max_efforts(np.full((1, arm.num_dofs), 1000.0))
for _ in range(240):      # let the phones fall and settle
    app.update()

# Where did the phones end up?
heights, tilts, names = [], [], []
for prim in prims:
    m = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    t = m.ExtractTranslation()
    up = Gf.Vec3d(0, 0, 1) * m.ExtractRotationMatrix()
    heights.append(t[2]); tilts.append(math.degrees(math.acos(min(1.0, abs(up[2])))))
    names.append(prim.GetAttribute("phone:model").Get() if prim.GetAttribute("phone:model") else "?")
heights, tilts = np.array(heights), np.array(tilts)
on_table = (heights < 0.012).sum()
print(f"RESULT settled: centre heights {heights.min() * 1000:.0f} to {heights.max() * 1000:.0f} mm; {on_table} on the table, "
      f"{len(prims) - on_table} on other phones; tilts up to {tilts.max():.0f} deg (median {np.median(tilts):.0f}); "
      f"models {sorted(set(names))}", flush=True)
flew = [(n, h) for n, h in zip(names, heights) if h > 0.1 or h < -0.05]
if flew:
    print(f"RESULT WARNING phones not resting: {flew}", flush=True)

# Park the wrist camera 0.25 m over the pile centre.
R_down = ik.tool_down_rotation(ik.link_world(link6).ExtractRotationMatrix())
off = Gf.Vec3d(*G.WRIST_CAMERA_OFFSET_LEGACY)
cams["wrist"][1].Set(Gf.Matrix4d(1.0).SetTranslate(off) * Gf.Matrix4d(R_down, Gf.Vec3d(0, 0, 0)).GetInverse())
res = ik.move_link(app, arm, link6, arm.link_names.index("link6") - 1,
                   Gf.Vec3d(PILE_CENTRE[0], PILE_CENTRE[1], 0.25) - off, R_down, lead=0.15)
print(f"RESULT wrist camera over the pile: {res['pos_err_m'] * 1000:.1f} mm, {res['ang_err_deg']:.2f} deg", flush=True)
for _ in range(30):
    app.update()

for name, (rgb, seg) in views.items():
    target = os.path.join(OUT, f"phones-{TAG}-{name}.png")
    B.save_rgb(rgb, target)
    data = seg.get_data()
    ids = np.asarray(data["data"])
    labels = data["info"].get("idToLabels", {})
    seen = sorted({str(v).split("/")[-1] for k, v in labels.items() if "phones" in str(v) and (ids == int(k)).any()})
    img = np.asarray(rgb.get_data())[:, :, :3].astype(float)
    print(f"RESULT {name}: saved {os.path.basename(target)}; {len(seen)} phones visible; image mean {img.mean():.0f}", flush=True)
# Label readback: taxonomy "model" via the semantic segmentation of cam1
try:
    sem = rep.AnnotatorRegistry.get_annotator("semantic_segmentation", init_params={"colorize": False})
    sem.attach([rep.create.render_product("/World/cam1", G.CAMERA_RES)])
    for _ in range(5):
        app.update()
    info = sem.get_data()["info"].get("idToLabels", {})
    print(f"RESULT semantic labels seen by cam1: {sorted({str(v) for v in info.values()})[:12]}", flush=True)
except Exception as exc:
    print(f"RESULT semantic label readback failed: {exc}", flush=True)

print("RESULT done.", flush=True)
app.close()
