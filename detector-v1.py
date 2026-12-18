"""Phase 3 step 4: a small detector trained on the sim images as a smoke test.

Converts the COCO sets written by dataset-v1.py (dataset-train, dataset-val)
to the YOLO layout, fine-tunes a nano YOLO model at the cameras' native
1280 px so the 86 x 42 px overhead phones keep their size, then evaluates
on the held-out layouts: mAP, per-model AP, and for the overhead camera the
share of phones found and the box-centre error in pixels against the
annotations. Runs in ~/env_gputest (torch + ultralytics), not in Isaac.
EPOCHS=n MODEL=yolo11n.pt TRAIN_DIR= VAL_DIR=.
"""
import os, json, time, shutil
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
TRAIN = os.path.join(HERE, os.environ.get("TRAIN_DIR", "dataset-train"))
VAL = os.path.join(HERE, os.environ.get("VAL_DIR", "dataset-val"))
YOLO_DIR = os.path.join(HERE, "dataset-yolo")
EPOCHS = int(os.environ.get("EPOCHS", "30"))
MODEL = os.environ.get("MODEL", "yolo11n.pt")
IMGSZ = 1280


def convert(src, split):
    d = json.load(open(os.path.join(src, "annotations.json")))
    cats = sorted(d["categories"], key=lambda c: c["id"])
    idx = {c["id"]: i for i, c in enumerate(cats)}
    img_dir = os.path.join(YOLO_DIR, "images", split)
    lab_dir = os.path.join(YOLO_DIR, "labels", split)
    for p in (img_dir, lab_dir):
        shutil.rmtree(p, ignore_errors=True); os.makedirs(p)
    by_img = {}
    for a in d["annotations"]:
        by_img.setdefault(a["image_id"], []).append(a)
    for im in d["images"]:
        stem = os.path.splitext(os.path.basename(im["file_name"]))[0]
        os.symlink(os.path.join(src, im["file_name"]), os.path.join(img_dir, stem + ".png"))
        W, H = im["width"], im["height"]
        with open(os.path.join(lab_dir, stem + ".txt"), "w") as fh:
            for a in by_img.get(im["id"], []):
                x, y, w, h = a["bbox"]
                fh.write(f"{idx[a['category_id']]} {(x + w / 2) / W:.6f} {(y + h / 2) / H:.6f} {w / W:.6f} {h / H:.6f}\n")
    return [c["name"] for c in cats], d


names, _ = convert(TRAIN, "train")
_, val_coco = convert(VAL, "val")
with open(os.path.join(YOLO_DIR, "data.yaml"), "w") as fh:
    fh.write(f"path: {YOLO_DIR}\ntrain: images/train\nval: images/val\nnames:\n" + "".join(f"  {i}: {n}\n" for i, n in enumerate(names)))
n_train = len(os.listdir(os.path.join(YOLO_DIR, "images", "train")))
n_val = len(os.listdir(os.path.join(YOLO_DIR, "images", "val")))
print(f"RESULT data: {n_train} train images, {n_val} val images, {len(names)} models", flush=True)

from ultralytics import YOLO
import torch
t0 = time.time()
model = YOLO(MODEL)
model.train(data=os.path.join(YOLO_DIR, "data.yaml"), epochs=EPOCHS, imgsz=IMGSZ, batch=8, workers=4,
            project=os.path.join(HERE, "runs"), name="detector-v1", exist_ok=True, plots=False, verbose=False,
            mosaic=1.0, fliplr=0.5, flipud=0.5, degrees=180.0, scale=0.2, hsv_h=0.02, hsv_s=0.5, hsv_v=0.4)
t_train = time.time() - t0
print(f"RESULT training: {EPOCHS} epochs of {n_train} images at {IMGSZ} px in {t_train / 60:.1f} min on {torch.cuda.get_device_name(0)}", flush=True)

best = os.path.join(HERE, "runs", "detector-v1", "weights", "best.pt")
model = YOLO(best)
m = model.val(data=os.path.join(YOLO_DIR, "data.yaml"), imgsz=IMGSZ, batch=8, plots=False, verbose=False)
print(f"RESULT val: mAP50 {m.box.map50:.3f}, mAP50-95 {m.box.map:.3f}, precision {m.box.mp:.3f}, recall {m.box.mr:.3f}", flush=True)
per = {names[i]: float(ap) for i, ap in zip(m.box.ap_class_index, m.box.ap50)} if hasattr(m.box, "ap50") else {}
if per:
    print("RESULT val AP50 per model: " + ", ".join(f"{k} {v:.2f}" for k, v in sorted(per.items())), flush=True)

# Overhead camera: phones found and centre error, against the annotations (visible part)
by_img = {}
for a in val_coco["annotations"]:
    by_img.setdefault(a["image_id"], []).append(a)
cat_name = {c["id"]: c["name"] for c in val_coco["categories"]}
stats = {"cam1": [], "hand": []}
for im in val_coco["images"]:
    path = os.path.join(VAL, im["file_name"])
    res = model.predict(path, imgsz=IMGSZ, conf=0.25, verbose=False)[0]
    pred = [(b, int(c), float(s)) for b, c, s in zip(res.boxes.xyxy.cpu().numpy(), res.boxes.cls.cpu().numpy(), res.boxes.conf.cpu().numpy())]
    for a in by_img.get(im["id"], []):
        x, y, w, h = a["bbox"]
        gx, gy = x + w / 2, y + h / 2
        best_iou, best_p = 0.0, None
        for b, c, s in pred:
            ix = max(0, min(x + w, b[2]) - max(x, b[0])); iy = max(0, min(y + h, b[3]) - max(y, b[1]))
            inter = ix * iy
            union = w * h + (b[2] - b[0]) * (b[3] - b[1]) - inter
            iou = inter / union if union > 0 else 0
            if iou > best_iou:
                best_iou, best_p = iou, (b, c, s)
        found = best_iou >= 0.5
        right_model = found and names[best_p[1]] == cat_name[a["category_id"]]
        err = float(np.hypot((best_p[0][0] + best_p[0][2]) / 2 - gx, (best_p[0][1] + best_p[0][3]) / 2 - gy)) if found else None
        stats[im["camera"]].append((found, right_model, err, a["truth"]["covered"], a["area"]))
for cam, rows in stats.items():
    if not rows:
        continue
    n = len(rows); found = sum(r[0] for r in rows); right = sum(r[1] for r in rows)
    errs = [r[2] for r in rows if r[2] is not None]
    unc = [r for r in rows if not r[3]]
    print(f"RESULT {cam}: {found} of {n} phones found (IoU 0.5), model right on {right}; "
          f"uncovered phones found {sum(r[0] for r in unc)} of {len(unc)}; "
          f"box-centre error mean {np.mean(errs):.1f} px (max {np.max(errs):.1f})" if errs else f"RESULT {cam}: 0 of {n} found", flush=True)
print("RESULT done.", flush=True)
