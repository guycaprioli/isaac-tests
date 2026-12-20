"""Phase 3 step 3: a training-image writer.

Each layout: a random pile of the textured phone stand-ins under random
lighting (dome level and tint, each LED bar on or off with its own level and
tint), a random table finish, the overhead camera jittered a little, and a
free "hand" camera at a random hover over the pile standing in for the wrist
D405. Captures RGB, depth (16-bit mm) and instance masks from both, and writes
COCO annotations (bbox, polygon mask, category = model) with the stage truth
(pose, face up, covered) as extra fields. HEADLESS=1 LAYOUTS=n SEED=s
DATASET_DIR=dir.

STATION_VIEWS=1 (PLAN-v2 area 2 step 5) also renders the under-view station per layout:
each catalogue phone in turn is held kinematically at the station hover as the cup would
hold it (cell.geometry.station_hover, the phone's upper face hanging 6 mm under the cup
tip), with a stand-in for the tool (cup, stalk and a wrist cylinder, the same sizes as
cell.arm_sim's cup30 build, no arm), a small random tilt and a random yaw, the cup a little
off the phone's centre, and the station's own lights at a random level; the station camera
(looking up from the box floor) is captured and the held phone written as a COCO instance
with camera "station". Faces alternate per model and layout so both faces are balanced.
Every annotation's truth also carries screen_visible: which face looks at that camera
(face_up for the overhead and hand cameras, not face_up for the station). STATION_MODELS=n
limits the models per layout (default all); STATION_ONLY=1 skips the pile captures.
"""
import os, json, time, math, re
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
app = SimulationApp({"headless": HEADLESS, "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import numpy as np
import cv2
import omni.timeline, omni.usd
from pxr import Usd, UsdGeom, UsdLux, UsdPhysics, Gf, Sdf
from cell import geometry as G
from cell import build as B
from cell import phones as P
from cell.perception import GroundTruthPerception
from cell.depth_noise import realsense_like

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, os.environ.get("DATASET_DIR", "dataset-v1"))
LAYOUTS = int(os.environ.get("LAYOUTS", "20"))
SEED = int(os.environ.get("SEED", "0"))
# DEPTH_NOISE=realsense (default) writes RealSense-like depth (D435 overhead, D405 hand) and keeps the
# exact depth beside it under depth_exact/; DEPTH_NOISE=0 writes exact depth only, as before.
DEPTH_NOISE = os.environ.get("DEPTH_NOISE", "realsense") not in ("0", "none", "")
DEPTH_PROFILE = {"cam1": "D435", "hand": "D405", "station": "D405"}
STATION_VIEWS = os.environ.get("STATION_VIEWS") == "1"
STATION_ONLY = STATION_VIEWS and os.environ.get("STATION_ONLY") == "1"
STATION_MODELS = int(os.environ.get("STATION_MODELS", "0"))      # per layout; 0 = every model of the set
for sub in ("images", "depth") + (("depth_exact",) if DEPTH_NOISE else ()):
    os.makedirs(os.path.join(OUT, sub), exist_ok=True)
rng = np.random.default_rng(SEED)

stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
cell = B.build_cell(stage, even_light=True, bar_lights=True, collide=True)
bars = [f"{cell['root']}/{n}" for n in cell["lights"] if n != "dome"]
dome = UsdLux.DomeLight(stage.GetPrimAtPath(f"{cell['root']}/dome_light"))
table_tops = [UsdGeom.Gprim(stage.GetPrimAtPath(f"{cell['root']}/table{i}_top")) for i in (1, 2)]
cx, cy, cz = G.OVERHEAD_CAMERAS["cam1"]
_, cam1_op = B.camera(stage, "/World/cam1", G.OVERHEAD_HFOV_DEG)
_, hand_op = B.camera(stage, "/World/handcam", G.D405_HFOV_DEG)
rig_specs = {"cam1": "/World/cam1", "hand": "/World/handcam"}
station = None
if STATION_VIEWS:
    station = B.station(stage)
    rig_specs["station"] = station["camera"]
rig = B.CameraRig(rig_specs, annotators=("rgb", "distance_to_image_plane", "instance_segmentation"))
omni.timeline.get_timeline_interface().play()
for _ in range(5):
    app.update()
truth = GroundTruthPerception(stage)
W, H = G.CAMERA_RES
f_cam1 = (W / 2) / math.tan(math.radians(G.OVERHEAD_HFOV_DEG) / 2)
f_hand = (W / 2) / math.tan(math.radians(G.D405_HFOV_DEG) / 2)
f_station = (W / 2) / math.tan(math.radians(G.STATION_CAMERA_HFOV_DEG) / 2)
CAM_PATHS = {"cam1": "/World/cam1", "hand": "/World/handcam", "station": station["camera"] if station else None}
FOCAL = {"cam1": f_cam1, "hand": f_hand, "station": f_station}
step = app.update


def pose_matrix(pos, rx=0.0, ry=0.0, rz=0.0):
    """Camera world matrix (Gf row-vector layout): tilt about x, y, turn about z, then place.
    An unrotated USD camera looks down -z, which is straight down the table."""
    M = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(1, 0, 0), rx))
    M = M * Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 1, 0), ry))
    M = M * Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), rz))
    return M * Gf.Matrix4d().SetTranslate(Gf.Vec3d(*pos))


def tint(rng, strength=0.15):
    t = 1.0 + rng.uniform(-strength, strength, size=3)
    return Gf.Vec3f(*(t / t.max()).tolist())


def randomise_scene():
    s = {"dome_intensity": float(rng.uniform(150, 2500)), "bars": []}
    dome.GetIntensityAttr().Set(s["dome_intensity"])
    dome.GetColorAttr().Set(tint(rng, 0.1))
    for path in bars:
        light = UsdLux.RectLight(stage.GetPrimAtPath(path))
        on = rng.uniform() < 0.7
        inten = float(rng.uniform(3000, 40000)) if on else 0.0
        light.GetIntensityAttr().Set(inten)
        light.GetColorAttr().Set(tint(rng, 0.2))
        s["bars"].append(inten)
    if rng.uniform() < 0.25:
        g = float(rng.uniform(0.3, 0.95)); col = (g, g, g * rng.uniform(0.95, 1.05))
    else:
        col = tuple((np.array(B.MAPLE) * rng.uniform(0.6, 1.25, size=3)).clip(0, 1).tolist())
    for top in table_tops:
        top.CreateDisplayColorAttr([Gf.Vec3f(*col)])
    s["table_colour"] = [float(v) for v in col]
    jitter = (float(rng.uniform(-0.015, 0.015)), float(rng.uniform(-0.015, 0.015)), float(rng.uniform(-0.01, 0.01)))
    rot = (float(rng.uniform(-1.5, 1.5)), float(rng.uniform(-1.5, 1.5)), float(rng.uniform(-3, 3)))
    cam1_op.Set(pose_matrix((cx + jitter[0], cy + jitter[1], cz + jitter[2]), *rot))
    s["cam1_jitter_m_deg"] = list(jitter) + list(rot)
    return s


def place_hand_camera(centre):
    pos = (centre[0] + float(rng.uniform(-0.08, 0.08)), centre[1] + float(rng.uniform(-0.08, 0.08)),
           float(rng.uniform(0.18, 0.40)))
    rot = (float(rng.uniform(-12, 12)), float(rng.uniform(-12, 12)), float(rng.uniform(0, 360)))
    hand_op.Set(pose_matrix(pos, *rot))
    return list(pos) + list(rot)


def world_matrix(path):
    M = UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    return [float(M[i][j]) for i in range(4) for j in range(4)]


def clear_phones():
    root = stage.GetPrimAtPath("/World/phones")
    if root:
        for p in list(root.GetChildren()):
            stage.RemovePrim(p.GetPath())


PHONE_RE = re.compile(r"(/World/phones/phone_\d+)")
# PHONE_SET=catalogue piles the 20-model catalogue (cell/catalogue.py) instead of the eight stand-ins;
# PHONE_SET=real piles the models with photographed textures (assets/phones/<model>_real/, phones-v3.py),
# each referenced through its real-texture asset. ASSET_DIR points the asset folder elsewhere.
PHONE_SET = os.environ.get("PHONE_SET", "default")
ASSET_DIR = os.environ.get("ASSET_DIR") or None
REAL_TEXTURE = PHONE_SET == "real"
if PHONE_SET == "catalogue":
    from cell.catalogue import CATALOGUE
    MODEL_SET = list(CATALOGUE)
elif REAL_TEXTURE:
    MODEL_SET = [P.get_model(n, ASSET_DIR) for n in P.real_models(ASSET_DIR)]
    if not MODEL_SET:
        raise SystemExit(f"PHONE_SET=real: no assets/phones/<model>_real/ folders with textures under {ASSET_DIR or P.ASSET_DIR}")
    print(f"RESULT real-texture models: {[(m.name, P.real_faces(m, ASSET_DIR)) for m in MODEL_SET]}", flush=True)
else:
    MODEL_SET = list(P.MODELS)
model_names = [m.name for m in MODEL_SET]
coco = {"images": [], "annotations": [],
        "categories": [{"id": i + 1, "name": m.name, "brand": getattr(m, "brand", "other")} for i, m in enumerate(MODEL_SET)],
        "scenes": [], "phone_set": PHONE_SET}
cat_id = {c["name"]: c["id"] for c in coco["categories"]}
img_id = ann_id = 0
t0 = time.time()

def write_capture(cam, d, layout, name, dets, phone_of_label, extra_truth=None, depth_mask_range=None):
    """Write one camera's RGB, depth and COCO instances. `phone_of_label(label)` maps an
    instance-segmentation label to the phone path it belongs to (or None); `dets` maps
    phone paths to ground-truth detections. Returns the number of instances written."""
    global img_id, ann_id
    rgb = np.asarray(d["rgb"])
    if rgb.ndim != 3:
        print(f"RESULT layout {layout}: no frame from {cam} after retries, skipped", flush=True)
        return 0
    rgb = rgb[:, :, :3]
    depth = np.asarray(d["distance_to_image_plane"], dtype=float)
    seg = d["instance_segmentation"]
    ids = np.asarray(seg["data"]).astype(np.int64)
    labels = {int(k): str(v) for k, v in seg["info"].get("idToLabels", {}).items()}
    cv2.imwrite(os.path.join(OUT, "images", name + ".png"), cv2.cvtColor(np.ascontiguousarray(rgb), cv2.COLOR_RGB2BGR))
    exact_mm = np.where(np.isfinite(depth), depth * 1000.0, 0.0).clip(0, 65535).astype(np.uint16)
    if DEPTH_NOISE:
        cv2.imwrite(os.path.join(OUT, "depth_exact", name + ".png"), exact_mm)
        noisy = realsense_like(depth, DEPTH_PROFILE.get(cam, "D435"), rng)
        depth_mm = (noisy * 1000.0).clip(0, 65535).astype(np.uint16)
    else:
        depth_mm = exact_mm
    cv2.imwrite(os.path.join(OUT, "depth", name + ".png"), depth_mm)
    img_id += 1
    f = FOCAL[cam]
    coco["images"].append({"id": img_id, "file_name": f"images/{name}.png", "depth_file": f"depth/{name}.png",
                           "width": W, "height": H, "camera": cam, "layout": layout,
                           "fx": f, "fy": f, "cx": W / 2, "cy": H / 2, "camera_world": world_matrix(CAM_PATHS[cam]),
                           "depth_noise": DEPTH_PROFILE.get(cam, "D435") if DEPTH_NOISE else "none",
                           "depth_exact_file": f"depth_exact/{name}.png" if DEPTH_NOISE else None})
    by_phone = {}
    for sid, lab in labels.items():
        path = phone_of_label(lab)
        if path:
            by_phone.setdefault(path, []).append(sid)
    mask_source = "instance"
    if not by_phone and depth_mask_range is not None and len(dets) == 1:
        # The station camera's instance labels went missing after pile captures in the same
        # process (the frames themselves were fresh); the held phone is the only thing in
        # that depth band, so its mask comes from the depth image instead.
        lo, hi = depth_mask_range
        by_phone = {next(iter(dets)): None}
        mask_source = "depth"
    written = 0
    for path, sids in by_phone.items():
        det = dets.get(path)
        if det is None:
            continue
        if sids is None:
            mask = (np.isfinite(depth) & (depth >= lo) & (depth <= hi)).astype(np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        else:
            mask = np.isin(ids, sids).astype(np.uint8)
        area = int(mask.sum())
        if area < 30:
            continue
        ys, xs = np.nonzero(mask)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        polys = [c.reshape(-1).astype(float).tolist() for c in contours if len(c) >= 3]
        if not polys:
            continue
        ann_id += 1
        face_up = bool(det.face_up)
        truth = {"x": det.x, "y": det.y, "z_top": det.z_top, "yaw_deg": det.yaw_deg, "face_up": face_up,
                 "tilt_deg": det.tilt_deg, "covered": bool(det.covered),
                 # which face looks at this camera: the overhead and hand cameras look down, the station up
                 "screen_visible": (not face_up) if cam == "station" else face_up, "mask_source": mask_source}
        if extra_truth:
            truth.update(extra_truth)
        coco["annotations"].append({
            "id": ann_id, "image_id": img_id, "category_id": cat_id[det.model], "iscrowd": 0,
            "bbox": [int(xs.min()), int(ys.min()), int(xs.max() - xs.min() + 1), int(ys.max() - ys.min() + 1)],
            "area": area, "segmentation": polys, "truth": truth})
        written += 1
    return written


def pile_phone_of_label(lab):
    m = PHONE_RE.search(lab)
    return m.group(1) if m else None


# ----- the under-view station -------------------------------------------------------------
class HeldTruth:
    """What GroundTruthPerception would say about the held phone, for write_capture."""
    def __init__(self, model, x, y, z_top, yaw_deg, face_up, tilt_deg):
        self.model, self.x, self.y, self.z_top, self.yaw_deg = model, x, y, z_top, yaw_deg
        self.face_up, self.tilt_deg, self.covered = face_up, tilt_deg, False


HANG = 0.006                       # the phone's upper face hangs this far under the cup tip once lifted (sort-brand-v1: 4 to 7 mm)
CUP_R, CUP_H, STALK_R, TOOL_LEN = 0.015, 0.012, 0.012, 0.20      # cell.arm_sim's cup30 build
WRIST_R, WRIST_H = 0.04, 0.10                                     # a stand-in for link6 above the flange


def tool_standin(root, tip, yaw_deg):
    """Cup, stalk and a wrist cylinder standing straight up from the cup tip at `tip` (m),
    as the tool hangs under the flange at the hover. Visual only."""
    UsdGeom.Xform.Define(stage, root)
    for name, r, h, z0, colour in (("cup", CUP_R, CUP_H, 0.0, (0.1, 0.1, 0.1)),
                                   ("stalk", STALK_R, TOOL_LEN - CUP_H, CUP_H, (0.2, 0.2, 0.22)),
                                   ("wrist", WRIST_R, WRIST_H, TOOL_LEN, (0.85, 0.85, 0.86))):
        cyl = UsdGeom.Cylinder.Define(stage, f"{root}/{name}")
        cyl.CreateRadiusAttr(r); cyl.CreateHeightAttr(h); cyl.CreateAxisAttr("Z")
        cyl.CreateDisplayColorAttr([Gf.Vec3f(*colour)])
        xf = UsdGeom.Xformable(cyl.GetPrim())
        xf.AddTranslateOp().Set(Gf.Vec3d(tip[0], tip[1], tip[2] + z0 + h / 2))
        xf.AddRotateZOp().Set(float(yaw_deg))


ghosts = 0
if STATION_VIEWS:
    station_lights = [UsdLux.RectLight(stage.GetPrimAtPath(p)) for p in station["lights"]]
    hx, hy, hz = G.station_hover()
    seeds = (0, 1, 2)


def ghost_pixels(d, path, d_under):
    """Pixels at the hover depth (within 35 mm of the held phone's underside) that are not
    the held phone's own instance: a stale phone the renderer kept."""
    depth = np.asarray(d["distance_to_image_plane"], dtype=float)
    if depth.ndim != 2:
        return 0
    seg = d["instance_segmentation"]
    ids = np.asarray(seg["data"]).astype(np.int64)
    own = [int(k) for k, v in seg["info"].get("idToLabels", {}).items() if path in str(v)]
    band = np.isfinite(depth) & (np.abs(depth - d_under) < 0.035)
    if own:
        band &= ~np.isin(ids, own)
    else:
        return 0                                   # no label to separate the phone from a ghost: judged by the mask fallback
    return int(band.sum())


def station_views(layout):
    """Hold each model at the station hover in turn, capture the station camera, write the
    instance. Returns (captures written, seconds)."""
    global ghosts
    t_s = time.time()
    level = float(rng.uniform(2000, 6000))
    for light in station_lights:
        light.GetIntensityAttr().Set(level)
        light.GetColorAttr().Set(tint(rng, 0.1))
    models = list(MODEL_SET)
    if STATION_MODELS and STATION_MODELS < len(models):
        pick = rng.permutation(len(models))[:STATION_MODELS]
        models = [models[i] for i in sorted(pick)]
    written = 0
    for i, model in enumerate(models):
        L, Wd, T = model.size_m
        face_up = (layout + i) % 2 == 0                 # face up in the pile -> the station sees the back
        yaw = float(rng.uniform(0, 360))
        tilt = float(rng.uniform(0, 5))
        tilt_dir = float(rng.uniform(0, 360))
        tip = (hx + float(rng.uniform(-0.01, 0.01)), hy + float(rng.uniform(-0.01, 0.01)), hz + float(rng.uniform(-0.01, 0.01)))
        # the cup lands a little off the phone's centre, in the phone's frame
        off = (float(rng.uniform(-0.02, 0.02)), float(rng.uniform(-0.012, 0.012)))
        c, s_ = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        centre = (tip[0] - (off[0] * c - off[1] * s_), tip[1] - (off[0] * s_ + off[1] * c), tip[2] - HANG - T / 2)
        path = f"/World/held/{model.name}_{layout}"
        prim = P.spawn_phone(stage, path, model, centre, yaw, face_up, int(rng.choice(seeds)))
        xf = UsdGeom.Xformable(prim)
        rot = P.pose_rotation(yaw, face_up) * Gf.Rotation(Gf.Vec3d(math.cos(math.radians(tilt_dir)), math.sin(math.radians(tilt_dir)), 0.0), tilt)
        q = rot.GetQuat()
        xf.GetOrderedXformOps()[1].Set(Gf.Quatf(q.GetReal(), Gf.Vec3f(*q.GetImaginary())))
        UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr(True)       # held in the air, as the cup would
        tool_standin("/World/held/tool", tip, yaw)
        d = None
        for attempt in range(4):           # the first frames after a change can be empty or stale (the previous phone)
            d = rig.capture(step, ["station"], warmup=10 if attempt == 0 else 8)["station"]
            rgb = np.asarray(d["rgb"])
            labs = [str(v) for v in d["instance_segmentation"]["info"].get("idToLabels", {}).values()]
            if rgb.ndim == 3 and any(path in lab for lab in labs):
                break
        held = HeldTruth(model.name, centre[0], centre[1], centre[2] + T / 2, yaw, face_up, tilt)
        d_under = centre[2] - T / 2 - G.STATION_CAMERA_Z          # the underside's distance from the camera plane
        # A ghost check: the renderer once kept a removed held phone as a stale instance at the
        # hover (dataset-station20a, from layout 3 on: a pale phone fixed in the frame, depth at
        # the hover, no instance label). Anything at the hover depth outside the held phone's
        # own instance mask is such a ghost: the frame is skipped and /World/held flushed.
        ghost_px = ghost_pixels(d, path, d_under)
        if ghost_px > 2000:
            ghosts += 1
            print(f"RESULT layout {layout}: ghost geometry at the hover in the {model.name} frame ({ghost_px} px); frame skipped, held root flushed", flush=True)
            stage.RemovePrim("/World/held")
            for _ in range(5):
                step()
            continue
        n = write_capture("station", d, layout, f"{layout:05d}_station_{model.name}", {path: held},
                          lambda lab, path=path: path if path in lab else None,
                          extra_truth={"held": True, "station": True, "z_bottom": centre[2] - T / 2, "tip": list(tip), "cup_offset": list(off),
                                       "light": level, "capture_attempts": attempt + 1},
                          depth_mask_range=(d_under - 0.025, d_under + 0.03))
        if n == 0:
            labs = sorted(set(str(v) for v in d["instance_segmentation"]["info"].get("idToLabels", {}).values()))
            print(f"RESULT layout {layout}: station frame of {model.name} had no instance after {attempt + 1} captures, skipped; labels {labs[:12]}", flush=True)
        written += n
        stage.RemovePrim(path)
        stage.RemovePrim("/World/held/tool")
        step()
    return written, time.time() - t_s


for layout in range(LAYOUTS):
    t_l = time.time()
    clear_phones()
    scene = randomise_scene()
    n = 0
    if not STATION_ONLY:
        n = int(rng.integers(2, 13))
        centre = (G.PILE_CENTRE[0] + float(rng.uniform(-0.08, 0.08)), G.PILE_CENTRE[1] + float(rng.uniform(-0.08, 0.08)))
        patch = G.PILE_SIZE * float(rng.uniform(0.5, 1.0))
        P.random_pile(stage, n, patch, rng, centre=centre, models=model_names, asset_dir=ASSET_DIR, real_texture=REAL_TEXTURE)
        for _ in range(120):                      # two seconds for the pile to settle
            step()
        scene.update({"layout": layout, "n_phones": n, "pile_centre": list(centre), "patch_m": patch,
                      "hand_camera": place_hand_camera(centre)})
        dets = {d.path: d for d in truth.find_phones()}
        data = rig.capture(step, ["cam1", "hand"], warmup=10)
        for _retry in range(3):                   # the renderer sometimes hands back an empty first frame
            if all(np.asarray(data[c]["rgb"]).ndim == 3 for c in ("cam1", "hand")):
                break
            data = rig.capture(step, ["cam1", "hand"], warmup=12)
        for cam in ("cam1", "hand"):
            write_capture(cam, data[cam], layout, f"{layout:05d}_{cam}", dets, pile_phone_of_label)
    else:
        scene.update({"layout": layout, "n_phones": 0})
    if STATION_VIEWS:
        n_st, dt_st = station_views(layout)
        scene["station_views"] = n_st
        print(f"RESULT layout {layout}: station {n_st} views in {dt_st:.1f} s", flush=True)
    coco["scenes"].append(scene)
    print(f"RESULT layout {layout}: {n} phones, {len(coco['annotations'])} annotations so far, {time.time() - t_l:.1f} s", flush=True)
    if layout % 5 == 4 or layout == LAYOUTS - 1:
        with open(os.path.join(OUT, "annotations.json"), "w") as fh:
            json.dump(coco, fh)

dt = time.time() - t0
n_station = sum(1 for im in coco["images"] if im["camera"] == "station")
print(f"RESULT dataset: {LAYOUTS} layouts, {len(coco['images'])} images ({n_station} station views, {ghosts} ghost frames skipped), {len(coco['annotations'])} instances in {dt / 60:.1f} min "
      f"({3600 * len(coco['images']) / dt:.0f} images/hour); written to {OUT}", flush=True)
print("RESULT done.", flush=True)
app.close()
