"""Phase 3 step 3: a training-image writer.

Each layout: a random pile of the textured phone stand-ins under random
lighting (dome level and tint, each LED bar on or off with its own level and
tint), a random table finish, the overhead camera jittered a little, and a
free "hand" camera at a random hover over the pile standing in for the wrist
D405. Captures RGB, depth (16-bit mm) and instance masks from both, and writes
COCO annotations (bbox, polygon mask, category = model) with the stage truth
(pose, face up, covered) as extra fields. HEADLESS=1 LAYOUTS=n SEED=s
DATASET_DIR=dir.
"""
import os, json, time, math, re
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
app = SimulationApp({"headless": HEADLESS, "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import numpy as np
import cv2
import omni.timeline, omni.usd
from pxr import Usd, UsdGeom, UsdLux, Gf, Sdf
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
DEPTH_PROFILE = {"cam1": "D435", "hand": "D405"}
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
_, cam1_op = B.camera(stage, "/World/cam1", G.D435_HFOV_DEG)
_, hand_op = B.camera(stage, "/World/handcam", G.D405_HFOV_DEG)
rig = B.CameraRig({"cam1": "/World/cam1", "hand": "/World/handcam"},
                  annotators=("rgb", "distance_to_image_plane", "instance_segmentation"))
omni.timeline.get_timeline_interface().play()
for _ in range(5):
    app.update()
truth = GroundTruthPerception(stage)
W, H = G.CAMERA_RES
f_cam1 = (W / 2) / math.tan(math.radians(G.D435_HFOV_DEG) / 2)
f_hand = (W / 2) / math.tan(math.radians(G.D405_HFOV_DEG) / 2)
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
# PHONE_SET=catalogue piles the 20-model catalogue (cell/catalogue.py) instead of the eight stand-ins
PHONE_SET = os.environ.get("PHONE_SET", "default")
if PHONE_SET == "catalogue":
    from cell.catalogue import CATALOGUE
    MODEL_SET = list(CATALOGUE)
else:
    MODEL_SET = list(P.MODELS)
model_names = [m.name for m in MODEL_SET]
coco = {"images": [], "annotations": [],
        "categories": [{"id": i + 1, "name": m.name, "brand": getattr(m, "brand", "other")} for i, m in enumerate(MODEL_SET)],
        "scenes": [], "phone_set": PHONE_SET}
cat_id = {c["name"]: c["id"] for c in coco["categories"]}
img_id = ann_id = 0
t0 = time.time()
for layout in range(LAYOUTS):
    t_l = time.time()
    clear_phones()
    scene = randomise_scene()
    n = int(rng.integers(2, 13))
    centre = (G.PILE_CENTRE[0] + float(rng.uniform(-0.08, 0.08)), G.PILE_CENTRE[1] + float(rng.uniform(-0.08, 0.08)))
    patch = G.PILE_SIZE * float(rng.uniform(0.5, 1.0))
    P.random_pile(stage, n, patch, rng, centre=centre, models=model_names)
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
    for cam, f in (("cam1", f_cam1), ("hand", f_hand)):
        d = data[cam]
        rgb = np.asarray(d["rgb"])
        if rgb.ndim != 3:
            print(f"RESULT layout {layout}: no frame from {cam} after retries, skipped", flush=True)
            continue
        rgb = rgb[:, :, :3]
        depth = np.asarray(d["distance_to_image_plane"], dtype=float)
        seg = d["instance_segmentation"]
        ids = np.asarray(seg["data"]).astype(np.int64)
        labels = {int(k): str(v) for k, v in seg["info"].get("idToLabels", {}).items()}
        name = f"{layout:05d}_{cam}"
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
        coco["images"].append({"id": img_id, "file_name": f"images/{name}.png", "depth_file": f"depth/{name}.png",
                               "width": W, "height": H, "camera": cam, "layout": layout,
                               "fx": f, "fy": f, "cx": W / 2, "cy": H / 2, "camera_world": world_matrix(f"/World/{'cam1' if cam == 'cam1' else 'handcam'}"),
                               "depth_noise": DEPTH_PROFILE.get(cam, "D435") if DEPTH_NOISE else "none",
                               "depth_exact_file": f"depth_exact/{name}.png" if DEPTH_NOISE else None})
        by_phone = {}
        for sid, lab in labels.items():
            m = PHONE_RE.search(lab)
            if m:
                by_phone.setdefault(m.group(1), []).append(sid)
        for path, sids in by_phone.items():
            det = dets.get(path)
            if det is None:
                continue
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
            coco["annotations"].append({
                "id": ann_id, "image_id": img_id, "category_id": cat_id[det.model], "iscrowd": 0,
                "bbox": [int(xs.min()), int(ys.min()), int(xs.max() - xs.min() + 1), int(ys.max() - ys.min() + 1)],
                "area": area, "segmentation": polys,
                "truth": {"x": det.x, "y": det.y, "z_top": det.z_top, "yaw_deg": det.yaw_deg, "face_up": bool(det.face_up),
                          "tilt_deg": det.tilt_deg, "covered": bool(det.covered)}})
    coco["scenes"].append(scene)
    print(f"RESULT layout {layout}: {n} phones, {len(coco['annotations'])} annotations so far, {time.time() - t_l:.1f} s", flush=True)
    if layout % 5 == 4 or layout == LAYOUTS - 1:
        with open(os.path.join(OUT, "annotations.json"), "w") as fh:
            json.dump(coco, fh)

dt = time.time() - t0
print(f"RESULT dataset: {LAYOUTS} layouts, {len(coco['images'])} images, {len(coco['annotations'])} instances in {dt / 60:.1f} min "
      f"({3600 * len(coco['images']) / dt:.0f} images/hour); written to {OUT}", flush=True)
print("RESULT done.", flush=True)
app.close()
