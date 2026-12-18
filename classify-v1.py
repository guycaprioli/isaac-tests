"""Area 1 step 3: brand recognition with an unknown bin, on the sim images.

Two models from the COCO sets dataset-v1.py writes (PHONE_SET=catalogue, 20 models,
categories carry a "brand"):
1. a one-class phone detector (every category -> "phone"), nano YOLO at 1280 px, so finding
   a phone no longer depends on knowing its model;
2. a brand classifier on crops (resnet18 fine-tuned, five brands), with temperature scaling
   fitted on the validation crops and a confidence threshold chosen so that fewer than 2
   percent of confident answers are wrong; everything below the threshold goes to "unknown".
Reports confident accuracy and the unknown rate per brand on the held-out crops, and the
detector's recall. Runs in ~/env_gputest. TRAIN_DIR=dataset-train20 VAL_DIR=dataset-val20
EPOCHS_DET=30 EPOCHS_CLS=12 CROP=160 MAX_WRONG=0.02.
"""
import os, json, time, shutil, math, random
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
TRAIN = os.path.join(HERE, os.environ.get("TRAIN_DIR", "dataset-train20"))
VAL = os.path.join(HERE, os.environ.get("VAL_DIR", "dataset-val20"))
OUT = os.path.join(HERE, "runs", "classify-v1")
EPOCHS_DET = int(os.environ.get("EPOCHS_DET", "0"))   # 0: keep runs/phone-detector-v2; n: retrain into its own folder
EPOCHS_CLS = int(os.environ.get("EPOCHS_CLS", "12"))
CROP = int(os.environ.get("CROP", "160"))
MAX_WRONG = float(os.environ.get("MAX_WRONG", "0.02"))
BRANDS = ["apple", "samsung", "google", "motorola", "other"]
os.makedirs(OUT, exist_ok=True)


def load(src):
    d = json.load(open(os.path.join(src, "annotations.json")))
    brand_of_cat = {c["id"]: c.get("brand", "other") for c in d["categories"]}
    by_img = {}
    for a in d["annotations"]:
        by_img.setdefault(a["image_id"], []).append(a)
    return d, brand_of_cat, by_img


# ----- 1. one-class detector ----------------------------------------------------------------
def yolo_one_class(src, split, d, by_img):
    img_dir = os.path.join(OUT, "yolo", "images", split); lab_dir = os.path.join(OUT, "yolo", "labels", split)
    for p in (img_dir, lab_dir):
        shutil.rmtree(p, ignore_errors=True); os.makedirs(p)
    for im in d["images"]:
        stem = os.path.splitext(os.path.basename(im["file_name"]))[0]
        os.symlink(os.path.join(src, im["file_name"]), os.path.join(img_dir, stem + ".png"))
        W, H = im["width"], im["height"]
        with open(os.path.join(lab_dir, stem + ".txt"), "w") as fh:
            for a in by_img.get(im["id"], []):
                x, y, w, h = a["bbox"]
                fh.write(f"0 {(x + w / 2) / W:.6f} {(y + h / 2) / H:.6f} {w / W:.6f} {h / H:.6f}\n")


d_tr, brand_tr, by_tr = load(TRAIN)
d_va, brand_va, by_va = load(VAL)
yolo_one_class(TRAIN, "train", d_tr, by_tr); yolo_one_class(VAL, "val", d_va, by_va)
with open(os.path.join(OUT, "yolo", "data.yaml"), "w") as fh:
    fh.write(f"path: {os.path.join(OUT, 'yolo')}\ntrain: images/train\nval: images/val\nnames:\n  0: phone\n")
print(f"RESULT data: {len(d_tr['images'])} train images / {len(d_tr['annotations'])} phones, {len(d_va['images'])} val images / {len(d_va['annotations'])} phones; "
      f"brands in train {dict(zip(*np.unique([brand_tr[a['category_id']] for a in d_tr['annotations']], return_counts=True)))}", flush=True)

from ultralytics import YOLO
import torch
t0 = time.time()
DET_WEIGHTS = os.path.join(HERE, "runs", "phone-detector-v2", "weights", "best.pt")   # the 30-epoch one-class detector (mAP50 0.92)
if EPOCHS_DET > 0:
    # a full retrain writes to its own run folder, never over the kept weights
    det = YOLO("yolo11n.pt")
    det.train(data=os.path.join(OUT, "yolo", "data.yaml"), epochs=EPOCHS_DET, imgsz=1280, batch=8, workers=4,
              project=OUT, name=f"phone-detector-{EPOCHS_DET}ep", exist_ok=True, plots=False, verbose=False,
              fliplr=0.5, flipud=0.5, degrees=180.0, scale=0.2, hsv_h=0.02, hsv_s=0.5, hsv_v=0.4)
    DET_WEIGHTS = os.path.join(OUT, f"phone-detector-{EPOCHS_DET}ep", "weights", "best.pt")
det = YOLO(DET_WEIGHTS)
m = det.val(data=os.path.join(OUT, "yolo", "data.yaml"), imgsz=1280, batch=8, plots=False, verbose=False)
print(f"RESULT phone detector ({DET_WEIGHTS.split('runs/')[-1]}, {'retrained ' + str(EPOCHS_DET) + ' epochs' if EPOCHS_DET > 0 else 'kept weights'}, "
      f"{(time.time() - t0) / 60:.1f} min): mAP50 {m.box.map50:.3f}, mAP50-95 {m.box.map:.3f}, precision {m.box.mp:.3f}, recall {m.box.mr:.3f}", flush=True)

# ----- 2. brand classifier on crops ----------------------------------------------------------
from PIL import Image
import torch.nn as nn
import torchvision
from torchvision import transforms


def crops(src, d, brand_of_cat, by_img, pad=0.15):
    items = []
    for im in d["images"]:
        path = os.path.join(src, im["file_name"])
        for a in by_img.get(im["id"], []):
            if a.get("truth", {}).get("covered"):
                continue                      # train the brand on phones that are visible
            x, y, w, h = a["bbox"]
            if w < 20 or h < 20:
                continue
            if x <= 1 or y <= 1 or x + w >= im["width"] - 2 or y + h >= im["height"] - 2:
                continue                      # cut by the image border (the hand camera's edges)
            face_up = bool(a.get("truth", {}).get("face_up", True))
            items.append((path, (x, y, w, h), BRANDS.index(brand_of_cat[a["category_id"]]), im["camera"], face_up))
    return items


class CropSet(torch.utils.data.Dataset):
    def __init__(self, items, train):
        self.items = items
        aug = [transforms.RandomHorizontalFlip(), transforms.RandomVerticalFlip(), transforms.ColorJitter(0.3, 0.3, 0.3, 0.05)] if train else []
        self.tf = transforms.Compose([transforms.Resize((CROP, CROP))] + aug + [transforms.ToTensor(),
                                      transforms.Normalize([0.485, 0.456, 0.406], [0.229, 0.224, 0.225])])
        self.cache = {}

    def __len__(self):
        return len(self.items)

    def __getitem__(self, i):
        path, (x, y, w, h), label, cam, face_up = self.items[i]
        img = self.cache.get(path)
        if img is None:
            img = Image.open(path).convert("RGB"); self.cache[path] = img
        pad = int(0.15 * max(w, h))
        box = (max(0, x - pad), max(0, y - pad), min(img.width, x + w + pad), min(img.height, y + h + pad))
        return self.tf(img.crop(box)), label


tr_items, va_items = crops(TRAIN, d_tr, brand_tr, by_tr), crops(VAL, d_va, brand_va, by_va)
print(f"RESULT crops: {len(tr_items)} train, {len(va_items)} val (uncovered phones, 15 percent padding, {CROP} px)", flush=True)
dev = "cuda" if torch.cuda.is_available() else "cpu"
net = torchvision.models.resnet18(weights=torchvision.models.ResNet18_Weights.DEFAULT)
net.fc = nn.Linear(net.fc.in_features, len(BRANDS)); net = net.to(dev)
tl = torch.utils.data.DataLoader(CropSet(tr_items, True), batch_size=64, shuffle=True, num_workers=4)
vl = torch.utils.data.DataLoader(CropSet(va_items, False), batch_size=128, shuffle=False, num_workers=4)
opt = torch.optim.AdamW(net.parameters(), lr=3e-4, weight_decay=1e-4)
sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, EPOCHS_CLS)
t0 = time.time()
for ep in range(EPOCHS_CLS):
    net.train(); tot = correct = 0
    for xb, yb in tl:
        xb, yb = xb.to(dev), yb.to(dev)
        loss = nn.functional.cross_entropy(net(xb), yb, label_smoothing=0.05)
        opt.zero_grad(); loss.backward(); opt.step()
    sched.step()
    net.eval(); logits, labels = [], []
    with torch.no_grad():
        for xb, yb in vl:
            logits.append(net(xb.to(dev)).cpu()); labels.append(yb)
    logits, labels = torch.cat(logits), torch.cat(labels)
    acc = (logits.argmax(1) == labels).float().mean().item()
    right = (logits.argmax(1) == labels).numpy()
    cams = [it[3] for it in va_items]; ups = [it[4] for it in va_items]
    per = {}
    for c in sorted(set(cams)):
        for up in (True, False):
            m = np.array([cc == c and u == up for cc, u in zip(cams, ups)])
            if m.any():
                per[f"{c} {'face up' if up else 'face down'}"] = f"{right[m].mean():.2f} (n={int(m.sum())})"
    print(f"RESULT classifier epoch {ep + 1}/{EPOCHS_CLS}: val accuracy {acc:.3f}; {per}", flush=True)
print(f"RESULT classifier trained in {(time.time() - t0) / 60:.1f} min on {dev}", flush=True)
torch.save(net.state_dict(), os.path.join(OUT, "brand-resnet18.pt"))

# temperature scaling on the validation logits (a held-out half for the threshold)
idx = torch.randperm(len(labels), generator=torch.Generator().manual_seed(0))
cal, test = idx[: len(idx) // 2], idx[len(idx) // 2:]
logT = torch.zeros(1, requires_grad=True)
optT = torch.optim.LBFGS([logT], lr=0.1, max_iter=100)
def closure():
    optT.zero_grad(); l = nn.functional.cross_entropy(logits[cal] / logT.exp(), labels[cal]); l.backward(); return l
optT.step(closure)
T = logT.exp().item()
probs = torch.softmax(logits / T, 1)
conf, pred = probs.max(1)
# threshold: the smallest confidence at which the confident answers on the calibration half are wrong < MAX_WRONG
best_t = 1.0
for t in np.linspace(0.5, 0.999, 200):
    sel = conf[cal] >= t
    if sel.sum() == 0:
        continue
    wrong = (pred[cal][sel] != labels[cal][sel]).float().mean().item()
    if wrong <= MAX_WRONG:
        best_t = float(t); break
sel = conf[test] >= best_t
conf_acc = (pred[test][sel] == labels[test][sel]).float().mean().item() if sel.sum() else float("nan")
print(f"RESULT calibration: temperature {T:.2f}, threshold {best_t:.3f} for < {100 * MAX_WRONG:.0f}% wrong among confident answers; "
      f"on the test half: confident on {100 * sel.float().mean().item():.0f}%, confident accuracy {conf_acc:.3f}, raw accuracy {(pred[test] == labels[test]).float().mean().item():.3f}", flush=True)
test_items = [va_items[i] for i in test.tolist()]
for key, pick in (("cam1", lambda it: it[3] == "cam1"), ("hand", lambda it: it[3] == "hand"),
                  ("face up", lambda it: it[4]), ("face down", lambda it: not it[4])):
    m_c = torch.tensor([pick(it) for it in test_items])
    if m_c.sum() == 0:
        continue
    sel_c = conf[test][m_c] >= best_t
    acc_c = (pred[test][m_c][sel_c] == labels[test][m_c][sel_c]).float().mean().item() if sel_c.sum() else float("nan")
    print(f"RESULT {key}: {int(m_c.sum())} crops, raw accuracy {(pred[test][m_c] == labels[test][m_c]).float().mean().item():.3f}, "
          f"unknown rate {100 * (1 - sel_c.float().mean().item()):.0f}%, confident accuracy {acc_c:.3f}", flush=True)
for b, name in enumerate(BRANDS):
    mask = labels[test] == b
    if mask.sum() == 0:
        continue
    c = conf[test][mask] >= best_t
    acc_b = (pred[test][mask][c] == b).float().mean().item() if c.sum() else float("nan")
    print(f"RESULT brand {name}: {int(mask.sum())} crops, unknown rate {100 * (1 - c.float().mean().item()):.0f}%, confident accuracy {acc_b:.3f}", flush=True)
json.dump({"temperature": T, "threshold": best_t, "brands": BRANDS, "crop": CROP}, open(os.path.join(OUT, "brand-calibration.json"), "w"))
print("RESULT done.", flush=True)
