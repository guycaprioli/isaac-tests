"""Phase 1 step 7c: flat white cover against a pitched one, lit by the bars from below.

Path traced, so light really bounces off the cover. The four LED bars on the
lower ring point up; three covers are compared: none, flat at the top of the
frame, pitched (ridge along the seam, 0.6 m above the eaves). Dark glossy
phones at several radii measure highlights; the tabletop brightness measures
evenness. Saves light-v3-<cover>-<camera>.png. HEADLESS=1 as usual.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
SPP = int(os.environ.get("SPP", "32"))
FRAMES = int(os.environ.get("FRAMES", "24"))
app = SimulationApp({"headless": HEADLESS, "renderer": "PathTracing", "samples_per_pixel_per_frame": SPP,
                     "max_bounces": 6, "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import math
import numpy as np
import omni.timeline, omni.usd
import omni.replicator.core as rep
from pxr import Usd, UsdGeom, UsdLux, Gf
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.prims import Articulation
from isaacsim.core.experimental.utils.semantics import add_labels
from isaacsim.storage.native import get_assets_root_path
from cell import geometry as G
from cell import build as B
from cell import ik

OUT = os.path.dirname(os.path.abspath(__file__))
TAG = "v3"
BAR_INTENSITY = float(os.environ.get("BAR_INTENSITY", "300000"))

stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
built = B.build_cell(stage, even_light=False, bar_lights=True, bar_intensity=BAR_INTENSITY, bars_up=True)
covers = {
    "flat": B.white_cover(stage, built["root"], shape="flat"),
    "pitched": B.white_cover(stage, built["root"], shape="pitched"),
}
# A matte table so the table's own gloss does not confuse the comparison (bare maple).
table_mat = B.matte_material(stage, "/World/Looks/table_matte", B.MAPLE, roughness=0.7)
from pxr import UsdShade
for i in (1, 2):
    UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(f"{built['root']}/table{i}_top")).Bind(table_mat)
    add_labels(stage.GetPrimAtPath(f"{built['root']}/table{i}_top"), labels=["table"], taxonomy="class")
root = get_assets_root_path()
stage_utils.add_reference_to_stage(usd_path=root + "/Isaac/Robots/Ufactory/uf850/uf850.usd", path="/World/uf850")
arm = Articulation("/World/uf850")

DARK = (0.03, 0.03, 0.035)
PHONES = {   # dark glossy phones at increasing offsets, plus one light glossy and one matte
    "g_030": ((0.30, 0.0), DARK, 0, True), "g_060": ((0.60, 0.0), DARK, 0, True), "g_090": ((0.90, 0.0), DARK, 0, True),
    "g_y060": ((0.0, 0.60), DARK, 90, True), "g_ym060": ((0.0, -0.60), DARK, 90, True),
    "g_d060": ((0.60, 0.60), DARK, 45, True), "g_dm060": ((-0.60, -0.60), DARK, 45, True),
    "light": ((-0.45, 0.30), (0.85, 0.85, 0.87), 20, True), "matte": ((-0.60, 0.0), DARK, 0, False),
}
for name, (xy, colour, yaw, glossy) in PHONES.items():
    prim = B.phone(stage, f"/World/{name}", xy, colour, yaw=yaw, glossy=glossy).GetPrim()
    add_labels(prim, labels=["phone"], taxonomy="class")

cams = {}
for name, pos in G.OVERHEAD_CAMERAS.items():
    cams[name] = B.camera(stage, f"/World/{name}", G.OVERHEAD_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(*pos)))
cams["oblique"] = B.camera(stage, "/World/view_oblique", 70.0, B.look_at((-3.6, -3.0, 2.8), (0, 0, 0.5)))
cams["side"] = B.camera(stage, "/World/view_side", 70.0, B.look_at((-5.0, 0.0, 0.9), (0, 0, 0.6)))
views = {}
for name, (cam, op) in cams.items():
    rp = rep.create.render_product(str(cam.GetPath()), G.CAMERA_RES)
    rgb = rep.AnnotatorRegistry.get_annotator("rgb"); rgb.attach([rp])
    seg = rep.AnnotatorRegistry.get_annotator("instance_segmentation", init_params={"colorize": False}); seg.attach([rp])
    views[name] = (rgb, seg)

omni.timeline.get_timeline_interface().play()
app.update(); app.update()
arm.set_dof_max_efforts(np.full((1, arm.num_dofs), 1000.0))
for _ in range(60):
    app.update()
print(f"RESULT path tracing {SPP} spp x {FRAMES} frames per shot; bars {BAR_INTENSITY:.0f} pointing up; covers flat at "
      f"{G.CAMERA_PIPE_Z + G.PIPE_R + 0.06:.2f} m, pitched eaves same, ridge +0.60 m", flush=True)


def show_cover(which):
    for name, prims in covers.items():
        for p in prims:
            (UsdGeom.Imageable(p).MakeVisible() if name == which else UsdGeom.Imageable(p).MakeInvisible())
    for _ in range(FRAMES):
        app.update()


def stats(rgb, seg):
    img = np.asarray(rgb.get_data())[:, :, :3].astype(float)
    lum = img.mean(axis=2)
    data = seg.get_data()
    ids = np.asarray(data["data"])
    out = {}
    for sid, label in data["info"].get("idToLabels", {}).items():
        m = ids == int(sid)
        if not m.any():
            continue
        name = str(label).split("/")[-1]
        out[name] = (lum[m].mean(), lum[m].max(), 100 * (lum[m] > 250).mean(), lum[m].std())
    return out


for cover in ("none", "flat", "pitched"):
    show_cover(cover)
    for name, (rgb, seg) in views.items():
        target = os.path.join(OUT, f"light-{TAG}-{cover}-{name}.png")
        B.save_rgb(rgb, target)
        st = stats(rgb, seg)
        if name in ("cam1", "cam2"):
            phones = [f"{k}: mean {v[0]:.0f} max {v[1]:.0f} sat {v[2]:.1f}%" for k, v in sorted(st.items()) if k.startswith(("g_", "light", "matte"))]
            tables = [v for k, v in st.items() if k.startswith("table")]
            tbl = ""
            if tables:
                means = [v[0] for v in tables]; stds = [v[3] for v in tables]
                tbl = f"; table mean {np.mean(means):.0f}, std {np.mean(stds):.0f}"
            print(f"RESULT {cover} / {name}: " + "; ".join(phones) + tbl, flush=True)
        else:
            print(f"RESULT {cover} / {name}: saved {os.path.basename(target)}", flush=True)

print("RESULT done.", flush=True)
app.close()
