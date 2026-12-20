"""Isaac side of the Viam camera module, v2: renders cam1 (overhead D435 stand-in), a wrist-height
camera over the pile and, with the station built, the station's up-looking camera, and publishes
the latest frames to an exchange directory for the Viam module in viam/sim_camera to serve. Each
camera gets colour.png (8-bit RGB), depth.png (16-bit millimetres) and meta.json (intrinsics,
camera world matrix, frame id, time); files are written to a temp name and renamed, so a reader
never sees a half-written frame.
HEADLESS=1 EXCHANGE=~/viam/exchange RATE_HZ=5 DURATION=600 N_PHONES=8
STATION=1        build cell.build.station and publish its camera as `station` (Area 5 step 7)
BOX=x,y,sx,sy,sz an undeclared box on the table (m, world frame, standing on the top) for the
                 live-obstacle test (Area 5 step 6, viam-motion-v3.py), e.g. 0.325,0.50,0.20,0.20,0.18
                 (cam1 sees y >= -0.18 on the table; the pile square is excluded, so put it elsewhere)
v1 is the two-camera publisher this one extends; its behaviour is unchanged with STATION=0 and no BOX.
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
B.camera(stage, "/World/cam1", G.OVERHEAD_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(cx, cy, cz)))
# a D405 stand-in 0.30 m over the pile, looking straight down (the arm-mounted one needs the arm)
B.camera(stage, "/World/wristcam", G.D405_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(G.PILE_CENTRE[0], G.PILE_CENTRE[1], 0.30)))
PATHS = {"cam1": "/World/cam1", "wrist": "/World/wristcam"}
FOV = {"cam1": G.OVERHEAD_HFOV_DEG, "wrist": G.D405_HFOV_DEG}
STATION = os.environ.get("STATION", "1") == "1"
if STATION:
    st = B.station(stage)
    PATHS["station"] = st["camera"]
    FOV["station"] = G.STATION_CAMERA_HFOV_DEG
BOX = os.environ.get("BOX", "")
if BOX:
    bx, by, bsx, bsy, bsz = (float(v) for v in BOX.split(","))
    B.box(stage, "/World/obstacle", (bsx, bsy, bsz), (bx, by, bsz / 2), (0.62, 0.32, 0.18), collide=True)
    print(f"RESULT undeclared box: {bsx * 1000:.0f} x {bsy * 1000:.0f} x {bsz * 1000:.0f} mm at ({bx * 1000:.0f}, {by * 1000:.0f}) on the table", flush=True)
rig = B.CameraRig(PATHS, annotators=("rgb", "distance_to_image_plane", "instance_segmentation"))
from cell.perception import GroundTruthPerception
import re as _re
PHONE_RE = _re.compile(r"(/World/phones/phone_\d+)")
omni.timeline.get_timeline_interface().play()
for _ in range(5):
    app.update()
rng = np.random.default_rng(int(os.environ.get("SEED", "3")))
P.random_pile(stage, N_PHONES, G.PILE_SIZE, rng, centre=G.PILE_CENTRE)
for _ in range(150):
    app.update()
truth = GroundTruthPerception(stage)
W, H = G.CAMERA_RES


def world_matrix(path):
    M = UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    return [float(M[i][j]) for i in range(4) for j in range(4)]


def truth_boxes(seg):
    """Per-phone pixel boxes from the instance masks, with the stage truth for each phone."""
    ids = np.asarray(seg["data"]).astype(np.int64)
    labels = {int(k): str(v) for k, v in seg["info"].get("idToLabels", {}).items()}
    by_phone = {}
    for sid, lab in labels.items():
        m = PHONE_RE.search(lab)
        if m:
            by_phone.setdefault(m.group(1), []).append(sid)
    dets = {d.path: d for d in truth.find_phones()}
    out = []
    for path, sids in by_phone.items():
        mask = np.isin(ids, sids)
        if mask.sum() < 30 or path not in dets:
            continue
        ys, xs = np.nonzero(mask); t = dets[path]
        out.append({"path": path, "model": t.model, "box": [int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())],
                    "pixels": int(mask.sum()), "x": t.x, "y": t.y, "z_top": t.z_top, "yaw_deg": t.yaw_deg,
                    "face_up": bool(t.face_up), "covered": bool(t.covered)})
    return out


def publish(name, rgb, depth, frame, seg=None):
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
            "camera_world_usd_rowvector": world_matrix(PATHS[name]), "depth_units": "mm", "name": name,
            "truth": truth_boxes(seg) if seg is not None else []}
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
        publish(name, rgb, depth, frame, d.get("instance_segmentation"))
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
