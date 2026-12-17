import os
from isaacsim import SimulationApp

# HEADLESS=1 runs with no window and exits when done (for unattended runs).
HEADLESS = os.environ.get("HEADLESS") == "1"
app = SimulationApp({"headless": HEADLESS,
    "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import numpy as np
import omni.timeline, omni.usd
import omni.replicator.core as rep
from pxr import Usd, UsdGeom, UsdLux, Gf
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.storage.native import get_assets_root_path

OUT = os.path.dirname(os.path.abspath(__file__))
TAG = "v2"
RES = (1280, 720)
OVERVIEW_HEIGHT_M = 1.6            # overview camera height above the tabletop
WRIST_OFFSET_M = (0.06, 0.0, 0.0)  # wrist camera position relative to the arm's end link
EVEN_LIGHT = True                  # True: soft light from all sides. False: the scene's own lamp.

root = get_assets_root_path()
stage_utils.add_reference_to_stage(
    usd_path=root + "/Isaac/Environments/Grid/default_environment.usd",
    path="/World/ground")
stage_utils.add_reference_to_stage(
    usd_path=root + "/Isaac/Robots/Ufactory/lite6/lite6.usd",
    path="/World/lite6")
stage = omni.usd.get_context().get_stage()

# Lighting: hide the scene's own lamps and use one soft light from all directions.
if EVEN_LIGHT:
    lamps = [p for p in stage.Traverse() if str(p.GetTypeName()).endswith("Light")]
    for p in lamps:
        UsdGeom.Imageable(p).MakeInvisible()
    UsdLux.DomeLight.Define(stage, "/World/even_light").CreateIntensityAttr(1000.0)
    print(f"RESULT even light on, lamps hidden: {[str(p.GetPath()) for p in lamps]}",
          flush=True)


def box(path, size, pos, color, yaw=0.0):
    """Plain coloured box: size and pos in metres, yaw in degrees."""
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(cube.GetPrim())
    xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
    xf.AddRotateZOp().Set(float(yaw))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])


def lens(cam):
    """About a 70 degree view, close to a RealSense colour sensor."""
    cam.CreateFocalLengthAttr(15.0)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100.0))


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

# Overview camera: fixed above the table, looking straight down.
overview = "/World/overview_cam"
cam = UsdGeom.Camera.Define(stage, overview)
lens(cam)
UsdGeom.Xformable(cam.GetPrim()).AddTranslateOp().Set(
    Gf.Vec3d(0.25, 0.0, OVERVIEW_HEIGHT_M))

# Wrist camera: fixed to the arm's end link. Its direction is worked out from the
# link's real position, so it looks straight down in the start pose with the same
# "up" as the overview camera, whatever way the link's own axes point.
robot = stage.GetPrimAtPath("/World/lite6")
links = {}
for p in Usd.PrimRange(robot):
    if p.GetName().startswith("link") and p.GetName() not in links:
        links[p.GetName()] = p
eef = links.get("link_eef") or links.get("link6")
if eef:
    link_world = UsdGeom.Xformable(eef).ComputeLocalToWorldTransform(
        Usd.TimeCode.Default())
    link_pos = link_world.ExtractTranslation()
    want_world = Gf.Matrix4d(1.0).SetTranslate(link_pos + Gf.Vec3d(*WRIST_OFFSET_M))
    wrist = str(eef.GetPath()) + "/wrist_cam"
    cam = UsdGeom.Camera.Define(stage, wrist)
    lens(cam)
    UsdGeom.Xformable(cam.GetPrim()).AddTransformOp().Set(
        want_world * link_world.GetInverse())
    print(f"RESULT wrist camera on {eef.GetPath()}, link at "
          f"({link_pos[0]:.3f}, {link_pos[1]:.3f}, {link_pos[2]:.3f}) m", flush=True)
else:
    wrist = "/World/wrist_cam"
    cam = UsdGeom.Camera.Define(stage, wrist)
    lens(cam)
    UsdGeom.Xformable(cam.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(0.15, 0.0, 0.15))
    print(f"RESULT no end link found, fixed wrist camera used. "
          f"Links seen: {sorted(links)}", flush=True)

views = {}
for name, path in (("overview", overview), ("wrist", wrist)):
    rp = rep.create.render_product(path, RES)
    rgb = rep.AnnotatorRegistry.get_annotator("rgb")
    depth = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
    rgb.attach([rp])
    depth.attach([rp])
    try:
        pose = rep.AnnotatorRegistry.get_annotator("camera_params")
        pose.attach([rp])
    except Exception as exc:
        pose = None
        print(f"RESULT {name}: camera pose readout unavailable ({exc})", flush=True)
    views[name] = (rgb, depth, pose)

omni.timeline.get_timeline_interface().play()
for _ in range(200):
    app.update()

for name, (rgb, depth, pose) in views.items():
    img = np.asarray(rgb.get_data())
    d = np.asarray(depth.get_data())
    if img.size == 0:
        print(f"RESULT {name}: no image data yet", flush=True)
        continue
    try:
        from PIL import Image
        target = os.path.join(OUT, f"{name}-{TAG}.png")
        Image.fromarray(img[:, :, :3]).save(target)
    except Exception as exc:
        target = os.path.join(OUT, f"{name}-{TAG}.npy")
        np.save(target, img)
        print(f"RESULT PNG save failed ({exc}), raw array saved", flush=True)
    near = d[np.isfinite(d)]
    span = f"{near.min():.3f} to {near.max():.3f} m" if near.size else "none"
    print(f"RESULT {name}: saved {target}, depth range {span}", flush=True)
    # Where the camera really was when the picture was taken, and which way it looked.
    try:
        view = np.array(pose.get_data()["cameraViewTransform"], dtype=float).reshape(4, 4)
        world = np.linalg.inv(view)
        if np.allclose(world[3, :3], 0) and not np.allclose(world[:3, 3], 0):
            world = world.T
        at, look = world[3, :3], -world[2, :3]
        print(f"RESULT {name}: camera at ({at[0]:.3f}, {at[1]:.3f}, {at[2]:.3f}) m, "
              f"looking ({look[0]:.2f}, {look[1]:.2f}, {look[2]:.2f}); "
              f"straight down is (0.00, 0.00, -1.00)", flush=True)
    except Exception as exc:
        print(f"RESULT {name}: camera pose readout failed ({exc})", flush=True)

if HEADLESS:
    print("RESULT done.", flush=True)
else:
    print("RESULT done. Close the window to exit.", flush=True)
    while app.is_running():
        app.update()
app.close()
