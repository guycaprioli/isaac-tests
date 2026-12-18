from isaacsim import SimulationApp
app = SimulationApp({"headless": False,
    "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import os
import numpy as np
import omni.timeline, omni.usd
import omni.replicator.core as rep
from pxr import Usd, UsdGeom, Gf
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.storage.native import get_assets_root_path

OUT = os.path.dirname(os.path.abspath(__file__))
RES = (1280, 720)
OVERVIEW_HEIGHT_M = 1.6   # about 64 in above the tabletop; set to your frame's camera height

root = get_assets_root_path()
stage_utils.add_reference_to_stage(
    usd_path=root + "/Isaac/Environments/Grid/default_environment.usd",
    path="/World/ground")
stage_utils.add_reference_to_stage(
    usd_path=root + "/Isaac/Robots/Ufactory/lite6/lite6.usd",
    path="/World/lite6")
stage = omni.usd.get_context().get_stage()


def box(path, size, pos, color, yaw=0.0):
    """Plain coloured box: size and pos in metres, yaw in degrees."""
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(cube.GetPrim())
    xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
    xf.AddRotateZOp().Set(float(yaw))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])


def camera(path, pos, rot_x=0.0):
    """Camera with a ~70 degree view, close to a RealSense colour sensor."""
    cam = UsdGeom.Camera.Define(stage, path)
    cam.CreateFocalLengthAttr(15.0)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100.0))
    xf = UsdGeom.Xformable(cam.GetPrim())
    xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
    if rot_x:
        xf.AddRotateXOp().Set(float(rot_x))
    return path


# Table surface: 1.2 m square, top at z = 0.005 m.
box("/World/table", (1.2, 1.2, 0.01), (0, 0, 0), (0.76, 0.60, 0.42))

# Phone-sized boxes: 150 x 75 x 8 mm. The last one lies on top of another.
PHONE = (0.15, 0.075, 0.008)
z = 0.009
box("/World/phone1", PHONE, (0.15, 0.00, z), (0.05, 0.05, 0.06))
box("/World/phone2", PHONE, (0.30, -0.12, z), (0.10, 0.10, 0.35))
box("/World/phone3", PHONE, (0.30, 0.12, z), (0.60, 0.60, 0.62))
box("/World/phone4", PHONE, (0.22, 0.20, z), (0.35, 0.05, 0.05), yaw=40)
box("/World/phone5", PHONE, (0.30, -0.12, z + 0.008), (0.05, 0.30, 0.10), yaw=25)

# Overview camera: at frame height above the table, looking straight down.
overview = camera("/World/overview_cam", (0.25, 0.0, OVERVIEW_HEIGHT_M))

# Wrist camera: attached to the arm's last link so it moves with the arm.
robot = stage.GetPrimAtPath("/World/lite6")
links = {}
for p in Usd.PrimRange(robot):
    if p.GetName().startswith("link") and p.GetName() not in links:
        links[p.GetName()] = p
eef = links.get("link_eef") or links.get("link6")
if eef:
    wrist = camera(str(eef.GetPath()) + "/wrist_cam", (0.06, 0.0, 0.0), rot_x=180)
    print(f"RESULT wrist camera attached to {eef.GetPath()}", flush=True)
else:
    wrist = camera("/World/wrist_cam", (0.15, 0.0, 0.15))
    print(f"RESULT no end link found, fixed wrist camera used. "
          f"Links seen: {sorted(links)}", flush=True)

views = {}
for name, path in (("overview", overview), ("wrist", wrist)):
    rp = rep.create.render_product(path, RES)
    rgb = rep.AnnotatorRegistry.get_annotator("rgb")
    depth = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
    rgb.attach([rp])
    depth.attach([rp])
    views[name] = (rgb, depth)

omni.timeline.get_timeline_interface().play()
for _ in range(200):
    app.update()

for name, (rgb, depth) in views.items():
    img = np.asarray(rgb.get_data())
    d = np.asarray(depth.get_data())
    if img.size == 0:
        print(f"RESULT {name}: no image data yet", flush=True)
        continue
    try:
        from PIL import Image
        target = os.path.join(OUT, f"{name}.png")
        Image.fromarray(img[:, :, :3]).save(target)
    except Exception as exc:
        target = os.path.join(OUT, f"{name}.npy")
        np.save(target, img)
        print(f"RESULT PNG save failed ({exc}), raw array saved", flush=True)
    near = d[np.isfinite(d)]
    span = f"{near.min():.3f} to {near.max():.3f} m" if near.size else "none"
    print(f"RESULT {name}: saved {target}, depth range {span}", flush=True)

print("RESULT done. Close the window to exit.", flush=True)
while app.is_running():
    app.update()
app.close()
