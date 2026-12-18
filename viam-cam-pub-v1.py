"""Isaac side of the Viam camera module: renders cam1 (overhead D435 stand-in) and a wrist-height
camera over the pile and publishes the latest frames to an exchange directory for the Viam
module in viam/sim_camera to serve. Each camera gets colour.png (8-bit RGB), depth.png
(16-bit millimetres) and meta.json (intrinsics, camera world matrix, frame id, time); files
are written to a temp name and renamed, so a reader never sees a half-written frame.
HEADLESS=1 EXCHANGE=~/viam/exchange RATE_HZ=5 DURATION=600 N_PHONES=8.
"""
import os, json, time, math
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
app = SimulationApp({"headless": HEADLESS, "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import numpy as np
import cv2
import omni.timeline, omni.usd
from pxr import Usd, UsdGeom, Gf
from cell import geometry as G
from cell import build as B
from cell import phones as P

EXCHANGE = os.path.expanduser(os.environ.get("EXCHANGE", "~/viam/exchange"))
RATE = float(os.environ.get("RATE_HZ", "5"))
DURATION = float(os.environ.get("DURATION", "600"))
N_PHONES = int(os.environ.get("N_PHONES", "8"))
STOP = os.path.join(EXCHANGE, "stop")
os.makedirs(EXCHANGE, exist_ok=True)
if os.path.exists(STOP):
    os.remove(STOP)

stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.build_cell(stage, collide=True)
cx, cy, cz = G.OVERHEAD_CAMERAS["cam1"]
B.camera(stage, "/World/cam1", G.D435_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(cx, cy, cz)))
# a D405 stand-in 0.30 m over the pile, looking straight down (the arm-mounted one needs the arm)
B.camera(stage, "/World/wristcam", G.D405_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(G.PILE_CENTRE[0], G.PILE_CENTRE[1], 0.30)))
rig = B.CameraRig({"cam1": "/World/cam1", "wrist": "/World/wristcam"}, annotators=("rgb", "distance_to_image_plane"))
omni.timeline.get_timeline_interface().play()
for _ in range(5):
    app.update()
rng = np.random.default_rng(int(os.environ.get("SEED", "3")))
P.random_pile(stage, N_PHONES, G.PILE_SIZE, rng, centre=G.PILE_CENTRE)
for _ in range(150):
    app.update()
W, H = G.CAMERA_RES
FOV = {"cam1": G.D435_HFOV_DEG, "wrist": G.D405_HFOV_DEG}
PATHS = {"cam1": "/World/cam1", "wrist": "/World/wristcam"}


def world_matrix(path):
    M = UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    return [float(M[i][j]) for i in range(4) for j in range(4)]


def publish(name, rgb, depth, frame):
    d = os.path.join(EXCHANGE, name)
    os.makedirs(d, exist_ok=True)
    bgr = cv2.cvtColor(np.ascontiguousarray(rgb[:, :, :3]), cv2.COLOR_RGB2BGR)
    ok, png = cv2.imencode(".png", bgr, [cv2.IMWRITE_PNG_COMPRESSION, 1])
    with open(os.path.join(d, "colour.tmp"), "wb") as fh:
        fh.write(png.tobytes())
    depth_mm = np.where(np.isfinite(depth), depth * 1000.0, 0.0).clip(0, 65535).astype(np.uint16)
    ok, dpng = cv2.imencode(".png", depth_mm, [cv2.IMWRITE_PNG_COMPRESSION, 1])
    with open(os.path.join(d, "depth.tmp"), "wb") as fh:
        fh.write(dpng.tobytes())
    f = (W / 2) / math.tan(math.radians(FOV[name]) / 2)
    meta = {"frame": frame, "time": time.time(), "width": W, "height": H, "fx": f, "fy": f, "cx": W / 2, "cy": H / 2,
            "camera_world_usd_rowvector": world_matrix(PATHS[name]), "depth_units": "mm", "name": name}
    with open(os.path.join(d, "meta.tmp"), "w") as fh:
        json.dump(meta, fh)
    for a, b in (("colour.tmp", "colour.png"), ("depth.tmp", "depth.png"), ("meta.tmp", "meta.json")):
        os.replace(os.path.join(d, a), os.path.join(d, b))


print(f"RESULT publisher: {len(PATHS)} cameras at {RATE} Hz into {EXCHANGE} for up to {DURATION:.0f} s", flush=True)
t0 = time.time(); frame = 0; t_next = t0; render_s = []; written = 0
# the render products stay enabled (keep_running) so each round needs one or two frames, not a
# fresh warm-up; the first round warms up for 10
first = True
while time.time() - t0 < DURATION and not os.path.exists(STOP):
    tr = time.perf_counter()
    data = rig.capture(app.update, list(PATHS), warmup=10 if first else 2, keep_running=True)
    first = False
    for name, d in data.items():
        rgb = np.asarray(d["rgb"]); depth = np.asarray(d["distance_to_image_plane"], dtype=float)
        if rgb.ndim == 1 and rgb.size == W * H * 4:
            rgb = rgb.reshape(H, W, 4)
        if rgb.ndim != 3 or depth.ndim != 2:          # the renderer had nothing yet; try next round
            if frame < 3:
                print(f"RESULT {name}: no frame yet (rgb {rgb.shape} {rgb.dtype}, depth {depth.shape})", flush=True)
            continue
        publish(name, rgb, depth, frame)
        written += 1
    render_s.append(time.perf_counter() - tr)
    frame += 1
    if frame % 50 == 0:
        print(f"RESULT round {frame}: {written} camera frames written; render+write {np.median(render_s[-50:]) * 1000:.0f} ms median per round", flush=True)
    t_next += 1.0 / RATE
    while time.time() < t_next:
        app.update()
        time.sleep(0.002)
    if time.time() > t_next + 1.0:
        t_next = time.time()
print(f"RESULT publisher done: {frame} rounds, {written} camera frames in {time.time() - t0:.0f} s ({frame / max(time.time() - t0, 1e-6):.1f} Hz); render+write {np.median(render_s) * 1000:.0f} ms median per round", flush=True)
app.close()
