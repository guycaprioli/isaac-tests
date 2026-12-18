"""Phase 1 step 2: the platform and pipe frame from the build instructions.

HEADLESS=1 runs without a window. BAR_LIGHTS=1 adds the four LED bars on the
lower ring (even dome light stays on, dimmer). Saves cell-v1-<view>.png for
the top, side and oblique views, both overhead cameras and the wrist camera.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
BAR_LIGHTS = os.environ.get("BAR_LIGHTS") == "1"
app = SimulationApp({"headless": HEADLESS,
    "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import math
import omni.timeline, omni.usd
import omni.replicator.core as rep
from pxr import Usd, UsdGeom, Gf
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.storage.native import get_assets_root_path
from cell import geometry as G
from cell import build as B

OUT = os.path.dirname(os.path.abspath(__file__))
TAG = "v1"

stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)

built = B.build_cell(stage, even_light=True, bar_lights=BAR_LIGHTS,
                     dome_intensity=300.0 if BAR_LIGHTS else 1000.0)
for line in G.summary():
    print(f"RESULT geometry: {line}", flush=True)
print(f"RESULT built {len(built['parts'])} pipes, lights: {built['lights']}", flush=True)

# The arm (Lite6 stand-in until cell-v3) at the arm centre mark.
root = get_assets_root_path()
stage_utils.add_reference_to_stage(usd_path=root + "/Isaac/Robots/Ufactory/lite6/lite6.usd",
                                   path="/World/lite6")

# A few phones to give the cameras something to see, within reach.
PHONES = {
    "phone1": ((0.35, 0.00), (0.05, 0.05, 0.06), 0),
    "phone2": ((0.50, -0.25), (0.10, 0.10, 0.35), 15),
    "phone3": ((0.45, 0.30), (0.60, 0.60, 0.62), 0),
    "phone4": ((-0.40, 0.45), (0.35, 0.05, 0.05), 40),
    "phone5": ((-0.55, -0.35), (0.05, 0.30, 0.10), 70),
    "phone6": ((0.80, 0.05), (0.9, 0.9, 0.9), 90),
}
for name, (xy, colour, yaw) in PHONES.items():
    B.phone(stage, f"/World/{name}", xy, colour, yaw=yaw)

# Cameras. Views for us: top, side, oblique. Cell cameras: two D435, one D405.
cams = {}
cams["top"] = B.camera(stage, "/World/view_top", 70.0, B.look_at((0, 0, 3.4), (0, 0, 0), up=(0, 1, 0)))
cams["side"] = B.camera(stage, "/World/view_side", 70.0, B.look_at((-5.0, 0.0, 0.9), (0, 0, 0.6)))
cams["oblique"] = B.camera(stage, "/World/view_oblique", 70.0, B.look_at((-3.6, -3.0, 2.8), (0, 0, 0.5)))
for name, pos in G.OVERHEAD_CAMERAS.items():
    cams[name] = B.camera(stage, f"/World/{name}", G.D435_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(*pos)))

eef = stage.GetPrimAtPath("/World/lite6/link6/link_eef")
link_world = UsdGeom.Xformable(eef).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
cams["wrist"] = B.camera(stage, str(eef.GetPath()) + "/wrist_cam", G.D405_HFOV_DEG, B.level_local(link_world))

views = {}
for name, (cam, op) in cams.items():
    rp = rep.create.render_product(str(cam.GetPath()), G.CAMERA_RES)
    rgb = rep.AnnotatorRegistry.get_annotator("rgb"); rgb.attach([rp])
    depth = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane"); depth.attach([rp])
    pose = rep.AnnotatorRegistry.get_annotator("camera_params"); pose.attach([rp])
    views[name] = (rgb, depth, pose)

omni.timeline.get_timeline_interface().play()
for _ in range(200):
    app.update()
# Level the wrist camera from where the renderer says it is (as in two_cams-v3).
wrist_op = cams["wrist"][1]
wrist_op.Set(B.level_local(wrist_op.Get().GetInverse() * B.camera_world(views["wrist"][2])))
for _ in range(10):
    app.update()

for name, (rgb, depth, pose) in views.items():
    target = os.path.join(OUT, f"cell-{TAG}-{name}.png")
    ok = B.save_rgb(rgb, target)
    span = B.depth_span(depth)
    span_s = f"{span[0]:.3f} to {span[1]:.3f} m" if span else "none"
    print(f"RESULT {name}: {'saved ' + target if ok else 'no image'}, depth {span_s}; "
          f"camera {B.describe(B.camera_world(pose))}", flush=True)

for name, (x, y, z) in G.OVERHEAD_CAMERAS.items():
    w, h = G.footprint(G.D435_HFOV_DEG, z)
    print(f"RESULT {name}: footprint on the tabletop {w:.2f} x {h:.2f} m, "
          f"{G.CAMERA_RES[0] / (w * 1000):.2f} px/mm, phone {G.PHONE_SIZE[0] * G.CAMERA_RES[0] / w:.0f} x "
          f"{G.PHONE_SIZE[1] * G.CAMERA_RES[0] / w:.0f} px; underside at {z - 0.0125:.3f} m "
          f"({'ok' if z - 0.0125 >= G.CAMERA_MIN_UNDERSIDE_Z else 'BELOW the 1.50 m minimum'})", flush=True)

if HEADLESS:
    print("RESULT done.", flush=True)
else:
    print("RESULT done. Close the window to exit.", flush=True)
    while app.is_running():
        app.update()
app.close()
