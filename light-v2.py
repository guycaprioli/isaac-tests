"""Phase 1 step 7b: as light-v1 plus a lit white canopy over the top ring.

Glossy phones under each lighting; the bright-spot question from two_cams v1.
Saves light-v1-<lighting>-<camera>.png and prints how bright the glossy dark
phone gets in each. HEADLESS=1 as usual.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
app = SimulationApp({"headless": HEADLESS,
    "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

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
TAG = "v2"
BAR_INTENSITY = float(os.environ.get("BAR_INTENSITY", "300000"))
# Same total power as the four bars (4 x 0.6 x 0.04 m2 x BAR_INTENSITY) spread over the canopy, times 0.85 for the cover.
CANOPY_INTENSITY = float(os.environ.get("CANOPY_INTENSITY", str(0.85 * BAR_INTENSITY * 4 * G.LIGHT_BAR_LENGTH * G.LIGHT_BAR_WIDTH / (2 * G.COLUMN_X * 2 * G.COLUMN_Y))))
TARGET_XY = (0.60, 0.0)

stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
built = B.build_cell(stage, even_light=True, bar_lights=True, dome_intensity=1000.0, bar_intensity=BAR_INTENSITY)
canopy = B.canopy_light(stage, built["root"], intensity=CANOPY_INTENSITY)
print(f"RESULT canopy: {2 * G.COLUMN_X:.2f} x {2 * G.COLUMN_Y:.2f} m at {CANOPY_INTENSITY:.0f}, bars at {BAR_INTENSITY:.0f}: luminance ratio {BAR_INTENSITY / CANOPY_INTENSITY:.0f} to 1", flush=True)
root = get_assets_root_path()
stage_utils.add_reference_to_stage(usd_path=root + "/Isaac/Robots/Ufactory/uf850/uf850.usd", path="/World/uf850")
arm = Articulation("/World/uf850")
link6 = stage.GetPrimAtPath("/World/uf850/link6")
eef = stage.GetPrimAtPath("/World/uf850/link6/link_eef")

PHONES = {   # name: (xy, colour, yaw, glossy)
    "p_dark_glossy": (TARGET_XY, (0.03, 0.03, 0.035), 0, True),
    "p_light_glossy": ((0.45, 0.30), (0.85, 0.85, 0.87), 20, True),
    "p_dark_matte": ((0.50, -0.25), (0.03, 0.03, 0.035), 0, False),
    "p_blue_glossy": ((-0.45, 0.35), (0.10, 0.15, 0.45), 60, True),
    "p_dark_glossy_far": ((-0.70, -0.55), (0.03, 0.03, 0.035), 30, True),
}
for name, (xy, colour, yaw, glossy) in PHONES.items():
    prim = B.phone(stage, f"/World/{name}", xy, colour, yaw=yaw, glossy=glossy).GetPrim()
    add_labels(prim, labels=["phone"], taxonomy="class")

cams = {}
for name, pos in G.OVERHEAD_CAMERAS.items():
    cams[name] = B.camera(stage, f"/World/{name}", G.D435_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(*pos)))
cams["wrist"] = B.camera(stage, str(eef.GetPath()) + "/wrist_cam", G.D405_HFOV_DEG, Gf.Matrix4d(1.0))
cams["oblique"] = B.camera(stage, "/World/view_oblique", 70.0, B.look_at((-3.6, -3.0, 2.8), (0, 0, 0.5)))
views = {}
for name, (cam, op) in cams.items():
    rp = rep.create.render_product(str(cam.GetPath()), G.CAMERA_RES)
    rgb = rep.AnnotatorRegistry.get_annotator("rgb"); rgb.attach([rp])
    seg = rep.AnnotatorRegistry.get_annotator("instance_segmentation", init_params={"colorize": False}); seg.attach([rp])
    views[name] = (rgb, seg)

omni.timeline.get_timeline_interface().play()
app.update(); app.update()
arm.set_dof_max_efforts(np.full((1, arm.num_dofs), 1000.0))
for _ in range(120):
    app.update()
R_down = ik.tool_down_rotation(ik.link_world(link6).ExtractRotationMatrix())
off = Gf.Vec3d(*G.WRIST_CAMERA_OFFSET)
cams["wrist"][1].Set(Gf.Matrix4d(1.0).SetTranslate(off) * Gf.Matrix4d(R_down, Gf.Vec3d(0, 0, 0)).GetInverse())
res = ik.move_link(app, arm, link6, arm.link_names.index("link6") - 1,
                   Gf.Vec3d(TARGET_XY[0], TARGET_XY[1], 0.25) - off, R_down, lead=0.15)
print(f"RESULT arm over the dark glossy phone: {res['pos_err_m'] * 1000:.1f} mm, {res['ang_err_deg']:.2f} deg", flush=True)
for _ in range(30):
    app.update()

dome = stage.GetPrimAtPath(f"{built['root']}/dome_light")
bars = [stage.GetPrimAtPath(f"{built['root']}/{n}") for n in built["lights"] if n != "dome"]


def set_lights(dome_on, bars_on, canopy_on=False):
    (UsdGeom.Imageable(dome).MakeVisible() if dome_on else UsdGeom.Imageable(dome).MakeInvisible())
    for b in bars:
        (UsdGeom.Imageable(b).MakeVisible() if bars_on else UsdGeom.Imageable(b).MakeInvisible())
    (UsdGeom.Imageable(canopy.GetPrim()).MakeVisible() if canopy_on else UsdGeom.Imageable(canopy.GetPrim()).MakeInvisible())
    for _ in range(20):
        app.update()


def phone_stats(rgb, seg, name):
    img = np.asarray(rgb.get_data())[:, :, :3].astype(float)
    data = seg.get_data()
    ids = np.asarray(data["data"])
    for sid, label in data["info"].get("idToLabels", {}).items():
        if str(label).endswith("/" + name):
            m = ids == int(sid)
            if m.any():
                lum = img[m].mean(axis=1)
                return m.sum(), lum.mean(), lum.max(), 100 * (lum > 250).mean()
    return None


for label, dome_on, bars_on, canopy_on in (("even", True, False, False), ("bars", False, True, False),
                                           ("canopy", False, False, True), ("canopy-half-bars", False, True, True)):
    if label == "canopy-half-bars":
        for b in bars:
            UsdLux.RectLight(b).GetIntensityAttr().Set(BAR_INTENSITY / 2)
    set_lights(dome_on, bars_on, canopy_on)
    for name, (rgb, seg) in views.items():
        target = os.path.join(OUT, f"light-{TAG}-{label}-{name}.png")
        B.save_rgb(rgb, target)
        parts = []
        for pn in ("p_dark_glossy", "p_dark_matte", "p_light_glossy"):
            st = phone_stats(rgb, seg, pn)
            if st:
                parts.append(f"{pn[2:]}: mean {st[1]:.0f}, max {st[2]:.0f}, {st[3]:.1f} % saturated")
        print(f"RESULT {label} / {name}: saved {os.path.basename(target)}; " + ("; ".join(parts) if parts else "no phone in view"), flush=True)

print("RESULT done.", flush=True)
app.close()
