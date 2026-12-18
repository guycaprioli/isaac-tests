"""Station frame before and after the outside housing and indicator (indicator ON): mean absolute pixel difference
over phones and faces. station-diff-v1.py; HEADLESS=1 MODELS=iphone_x,galaxy_s8,pixel_3."""
import os
from isaacsim import SimulationApp
HEADLESS = os.environ.get("HEADLESS") == "1"
MODELS = os.environ.get("MODELS", "iphone_x,galaxy_s8,pixel_3").split(",")
app = SimulationApp({"headless": HEADLESS})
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
zones = G.brand_zones()
for name, (zx, zy, zyaw) in zones.items():
    B.box(stage, f"/World/zones/{name}", (G.DROP_ZONE_SIZE[0], G.DROP_ZONE_SIZE[1], 0.001), (zx, zy, 0.0005), (0.55, 0.65, 0.75), yaw=zyaw)

st = B.station(stage, light_intensity=4000.0)
step = app.update
for _ in range(10):
    step()
def frames(st, rig):
    out = {}
    for name in MODELS:
        model = P.get_model(name)
        L, W, T = model.size_m
        for face_up in (True, False):
            z = G.STATION_HOVER_Z - 0.006 - T / 2
            prim = P.spawn_phone(stage, "/World/held/phone", model, (G.STATION[0], G.STATION[1], z), 25.0, face_up, 0)
            UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr(True)
            for _ in range(4):
                rgb = np.asarray(rig.capture(step, [B.STATION_CAMERA_NAME], warmup=16)[B.STATION_CAMERA_NAME]["rgb"])
                if rgb.size:
                    break
            out[(name, face_up)] = rgb[:, :, :3].astype(float)
            stage.RemovePrim("/World/held/phone"); step()
    return out
rig = B.CameraRig({B.STATION_CAMERA_NAME: st["camera"]}, annotators=("rgb",))
a = frames(st, rig)
rig = None
stage.RemovePrim("/World/station")
for _ in range(5):
    step()
st2 = B.station(stage, light_intensity=4000.0, style="slr")
B.station_indicator(stage, st2, True)
for nm in os.environ.get("HIDE", "").split(","):
    if nm:
        UsdGeom.Imageable(stage.GetPrimAtPath(f"/World/station/housing/{nm}")).MakeInvisible()
for _ in range(10):
    step()
rig2 = B.CameraRig({B.STATION_CAMERA_NAME: st2["camera"]}, annotators=("rgb",))
b = frames(st2, rig2)
stage.RemovePrim("/World/station")
for _ in range(5):
    step()
st3 = B.station(stage, light_intensity=4000.0)
for _ in range(10):
    step()
rig3 = B.CameraRig({B.STATION_CAMERA_NAME: st3["camera"]}, annotators=("rgb",))
c = frames(st3, rig3)
ctrl = [np.abs(a[k] - c[k]).mean() for k in a]
print(f"RESULT control, plain vs plain rebuilt: mean absolute pixel difference {np.mean(ctrl):.4f}/255 (max of means {max(ctrl):.4f})", flush=True)
from PIL import Image as _I
k0 = list(a)[0]
_I.fromarray(np.clip(np.abs(a[k0]-b[k0])*8,0,255).astype(np.uint8)).save("station-diff-v1-map.png")
_I.fromarray(a[k0].astype(np.uint8)).save("station-diff-v1-a.png"); _I.fromarray(b[k0].astype(np.uint8)).save("station-diff-v1-b.png")
for k in a:
    print(f"RESULT mean pixel value {k[0]} {'back' if k[1] else 'screen'}: box {a[k].mean():.2f}, slr {b[k].mean():.2f} ({100 * (b[k].mean() / a[k].mean() - 1):+.1f} %); phone centre (160 x 120 px): box {a[k][300:420, 560:720].mean():.2f}, slr {b[k][300:420, 560:720].mean():.2f} ({100 * (b[k][300:420, 560:720].mean() / a[k][300:420, 560:720].mean() - 1):+.1f} %)", flush=True)
diffs = []
for k in a:
    d = np.abs(a[k] - b[k])
    diffs.append(d.mean())
    print(f"RESULT diff {k[0]} {'back' if k[1] else 'screen'}: mean abs {d.mean():.4f}/255, max {d.max():.0f}, pixels differing by more than 2: {(d.max(axis=2) > 2).sum()}", flush=True)
print(f"RESULT station frame, plain vs housing + indicator ON: mean absolute pixel difference {np.mean(diffs):.4f}/255 over {len(diffs)} frames (max of means {max(diffs):.4f})", flush=True)
app.close()
