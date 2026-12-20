"""PLAN-v2 area 1 step 6, first look: the under-view station alone, before the sorting loop.

Builds the cell and cell.build.station(), holds one catalogue phone at a time in the air at
the station hover (no arm: the phone is spawned where the cup would hold it, timeline not
playing) and takes the station camera's frame. The crop comes from the known hover geometry
(cell.perception_vision.footprint_box), the brand from cell.brand.BrandClassifier. Each
phone is shown back-down (what the station sees when the phone lay face up in the pile) and
screen-down. Also asks the UFACTORY controller, if it answers, whether the station hover
pose is solvable tool-down. Saves station-v1-<model>-<face>.png with the crop box drawn and
station-v1-cam1.png. HEADLESS=1 LIGHT=4000 MODELS=iphone_x,galaxy_s8,pixel_3,moto_g5_plus.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
LIGHT = float(os.environ.get("LIGHT", "4000"))
MODELS = os.environ.get("MODELS", "iphone_x,galaxy_s8,pixel_3,moto_g5_plus,oneplus_7t").split(",")
app = SimulationApp({"headless": HEADLESS, "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import math, time
import numpy as np
import omni.timeline, omni.usd
from pxr import Gf, UsdGeom, UsdPhysics
from PIL import Image, ImageDraw
from cell import geometry as G
from cell import build as B
from cell import phones as P
from cell.brand import BrandClassifier, crop_box, crop_from
from cell.perception_vision import CameraModel, footprint_box

OUT = os.path.dirname(os.path.abspath(__file__))
stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.ensure_physics_scene(stage)
B.build_cell(stage)
omni.timeline.get_timeline_interface().play()      # the render products only deliver frames while the timeline runs
zones = G.pad_layout()
for name, (zx, zy, zyaw) in zones.items():
    B.box(stage, f"/World/zones/{name}", (G.DROP_ZONE_SIZE[0], G.DROP_ZONE_SIZE[1], 0.001), (zx, zy, 0.0005), (0.55, 0.65, 0.75), yaw=zyaw)
st = B.station(stage, light_intensity=LIGHT)
cx, cy, cz = G.OVERHEAD_CAMERAS[G.PILE_CAMERA]
B.camera(stage, f"/World/{G.PILE_CAMERA}", G.OVERHEAD_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(cx, cy, cz)))
rig = B.CameraRig({G.PILE_CAMERA: f"/World/{G.PILE_CAMERA}", B.STATION_CAMERA_NAME: st["camera"]}, annotators=("rgb",))
step = app.update
for _ in range(10):
    step()
cam = CameraModel(stage, st["camera"], G.STATION_CAMERA_HFOV_DEG)
w, h = G.station_view_width()
print(f"RESULT station: box {G.STATION_SIZE} m at {G.STATION} ({math.hypot(*G.STATION):.3f} m from the base), camera at z {G.STATION_CAMERA_Z} m looking up, "
      f"hover TCP z {G.STATION_HOVER_Z:.3f} m, view at the phone {w * 1000:.0f} x {h * 1000:.0f} mm, light {LIGHT:.0f}", flush=True)
clf = BrandClassifier()
t0 = time.time()
hang = 0.006                      # the phone's top hangs this far under the cup tip once lifted (sort-brand-v1: 4 to 7 mm)
rows = []
for name in MODELS:
    model = P.get_model(name)
    L, W, T = model.size_m
    for face_up in (True, False):      # face up in the pile -> the station sees the back
        z_centre = G.STATION_HOVER_Z - hang - T / 2
        yaw = 25.0
        path = "/World/held/phone"
        prim = P.spawn_phone(stage, path, model, (G.STATION[0], G.STATION[1], z_centre), yaw, face_up, 0)
        UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr(True)     # held in the air, as the cup would
        rgb = np.zeros(0)
        for attempt in range(4):           # the first frames after a render product wakes can be empty
            data = rig.capture(step, [B.STATION_CAMERA_NAME], warmup=16)[B.STATION_CAMERA_NAME]
            rgb = np.asarray(data["rgb"])
            if rgb.size:
                break
        box = footprint_box(cam, G.STATION[0], G.STATION[1], z_centre - T / 2, yaw, L, W)
        crop = crop_from(rgb, box) if box is not None else None
        brand, conf, probs = clf.classify(crop) if crop is not None else (None, 0.0, None)
        sees = "back" if face_up else "screen"
        mean = float(crop.mean()) if crop is not None else float("nan")
        img = Image.fromarray(rgb[:, :, :3])
        if box is not None:
            ImageDraw.Draw(img).rectangle(crop_box(box, img.width, img.height), outline=(255, 0, 0), width=2)
        img.save(os.path.join(OUT, f"station-v1-{name}-{sees}.png"))
        print(f"RESULT {name} ({model.brand}) {sees} to the station: box {tuple(round(v) for v in box) if box else None} px, crop mean {mean:.0f}/255, "
              f"brand {brand or 'unknown'} ({clf.brands[int(np.argmax(probs))] if probs is not None else '?'} {conf:.2f})", flush=True)
        rows.append((model.brand, sees, brand, conf, clf.brands[int(np.argmax(probs))] if probs is not None else None))
        stage.RemovePrim(path)
        step()
for sees in ("back", "screen"):
    sel = [r for r in rows if r[1] == sees]
    conf_n = sum(1 for r in sel if r[2] is not None)
    right = sum(1 for r in sel if r[2] == r[0])
    print(f"RESULT {sees} views: {len(sel)} phones, confident {conf_n}, confident and right {right}, mean confidence {np.mean([r[3] for r in sel]):.2f}", flush=True)
print(f"RESULT classifier: {clf.calls} crops in {time.time() - t0:.1f} s wall including the renders", flush=True)
rig.save(step, OUT, "station-v1", names=[G.PILE_CAMERA])
# Is the hover pose reachable tool-down? Ask the controller (reading IK needs no lock).
try:
    from xarm.wrapper import XArmAPI
    api = XArmAPI("127.0.0.1", is_radian=False, baud_checkset=False, check_joint_limit=False)
    if api.connected:
        api.set_tcp_offset([0, 0, 200, 0, 0, 0])
        from cell.arm import tool_down_rpy
        hx, hy, hz = G.station_hover()
        for yaw in (0.0, 45.0, 90.0, 135.0):
            roll, pitch, yw = tool_down_rpy(yaw)
            code, angles = api.get_inverse_kinematics([hx * 1000, hy * 1000, hz * 1000, roll, pitch, yw], input_is_radian=False, return_is_radian=False)
            print(f"RESULT IK at the station hover, yaw {yaw:.0f}: code {code}" + (f", joints {[round(a) for a in angles[:6]]}" if code == 0 else ""), flush=True)
        api.disconnect()
    else:
        print("RESULT IK: controller not reachable", flush=True)
except Exception as e:
    print(f"RESULT IK: {type(e).__name__}: {e}", flush=True)
print("RESULT done.", flush=True)
app.close()
