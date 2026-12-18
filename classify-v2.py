"""Area 1, classify-v2: the brand classifier that knows a screen from a back.

classify-v1 learned five brands from crops of whichever face lay up, so a crop that showed
only the screen was still forced to name a brand; the screens of a face-up iPhone X read
"other" at 0.85 and 0.97 in the loop (results/area-1-brands.md). This pass adds a sixth
class, "screen" (a crop showing the screen face, any brand), labelled from the writer's
truth: screen_visible when present, else face_up for the overhead and hand cameras (which
look down) and not face_up for the station camera (which looks up). Training crops come
from the overhead and hand cameras (dataset-train20) and the station views of the writer's
STATION_VIEWS mode (STATION_DIRS, split by layout: every STATION_VAL_EVERY-th layout is
held out). Same recipe as v1: resnet18, 224 px crops with 15 percent padding, 20 epochs,
temperature scaling on half the validation crops, the threshold chosen there so that under
MAX_WRONG of confident answers are wrong, where a confident brand on a screen crop counts as
wrong. The decision is brand-only through cell.brand.brand_mass (the screen mass spread over
the brands), exactly what the sorting loop's fuse() does. Reports per view (cam1, hand,
station) and per face: raw accuracy (six-class argmax), confident coverage, confident
accuracy, and the rate of confident-but-wrong brand answers on screen crops; the same for
classify-v1's weights on the same held-out crops as the baseline. Writes runs/classify-v2
(brand-resnet18.pt, brand-calibration.json with the six classes, report.json); never touches
runs/classify-v1 or runs/phone-detector-v2. Runs in ~/env_gputest.
TRAIN_DIR=dataset-train20 VAL_DIR=dataset-val20 STATION_DIRS=dataset-station20a,dataset-station20b
STATION_VAL_EVERY=5 EPOCHS_CLS=20 CROP=224 MAX_WRONG=0.02 OUT=runs/classify-v2 BASELINE=runs/classify-v1
EVAL_ONLY=1 skips training, loads OUT's weights and redoes the calibration, threshold and
report on the CPU (no GPU lock needed). The threshold is the strictest value on the
calibration half that keeps under MAX_WRONG wrong among confident answers and loses no
more than TOL of the back crops' coverage against the most permissive valid value; the
sweep over 0.5 to 0.95 is printed and kept in report.json.
"""
import os, sys, json, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from cell.brand import BRANDS, SCREEN, brand_mass, crop_box  # noqa: E402


def here(p):
    return p if os.path.isabs(p) else os.path.join(HERE, p)


TRAIN = here(os.environ.get("TRAIN_DIR", "dataset-train20"))
VAL = here(os.environ.get("VAL_DIR", "dataset-val20"))
STATION_DIRS = [here(p) for p in os.environ.get("STATION_DIRS", "dataset-station20a,dataset-station20b").split(",") if p]
STATION_VAL_EVERY = int(os.environ.get("STATION_VAL_EVERY", "5"))
OUT = here(os.environ.get("OUT", os.path.join("runs", "classify-v2")))
BASELINE = here(os.environ.get("BASELINE", os.path.join("runs", "classify-v1")))
EPOCHS_CLS = int(os.environ.get("EPOCHS_CLS", "20"))
CROP = int(os.environ.get("CROP", "224"))
MAX_WRONG = float(os.environ.get("MAX_WRONG", "0.02"))
EVAL_ONLY = os.environ.get("EVAL_ONLY") == "1"
TOL = float(os.environ.get("TOL", "0.01"))          # back coverage a stricter threshold may cost
CLASSES = BRANDS + [SCREEN]
os.makedirs(OUT, exist_ok=True)
assert os.path.abspath(OUT) != os.path.abspath(BASELINE)


class Item:
    __slots__ = ("path", "bbox", "label", "brand", "cam", "screen", "view_key", "crop")

    def __init__(self, path, bbox, label, brand, cam, screen):
        self.path, self.bbox, self.label, self.brand, self.cam, self.screen = path, bbox, label, brand, cam, screen
        self.view_key = cam
        self.crop = None


def load_items(src, keep_layout=None):
    """Uncovered, uncut phones of a writer set as Items; keep_layout(layout) filters images."""
    d = json.load(open(os.path.join(src, "annotations.json")))
    brand_of_cat = {c["id"]: c.get("brand", "other") for c in d["categories"]}
    images = {im["id"]: im for im in d["images"]}
    items = []
    for a in d["annotations"]:
        im = images[a["image_id"]]
        if keep_layout is not None and not keep_layout(im.get("layout", 0)):
            continue
        t = a.get("truth", {})
        if t.get("covered"):
            continue
        x, y, w, h = a["bbox"]
        if w < 20 or h < 20:
            continue
        if x <= 1 or y <= 1 or x + w >= im["width"] - 2 or y + h >= im["height"] - 2:
            continue
        cam = im["camera"]
        if "screen_visible" in t:
            screen = bool(t["screen_visible"])
        else:
            screen = (not t.get("face_up", True)) if cam == "station" else bool(t.get("face_up", True))
        brand = brand_of_cat[a["category_id"]]
        label = CLASSES.index(SCREEN) if screen else CLASSES.index(brand)
        items.append(Item(os.path.join(src, im["file_name"]), (x, y, w, h), label, brand, cam, screen))
    return items


tr_items = load_items(TRAIN)
va_items = load_items(VAL)
for sd in STATION_DIRS:
    if not os.path.isdir(sd):
        print(f"RESULT station dir {sd} missing, skipped", flush=True)
        continue
    tr_items += load_items(sd, lambda L: L % STATION_VAL_EVERY != STATION_VAL_EVERY - 1)
    va_items += load_items(sd, lambda L: L % STATION_VAL_EVERY == STATION_VAL_EVERY - 1)


def summary(items):
    out = {}
    for it in items:
        k = f"{it.cam} {'screen' if it.screen else 'back'}"
        out[k] = out.get(k, 0) + 1
    return dict(sorted(out.items()))


print(f"RESULT crops: {len(tr_items)} train {summary(tr_items)}; {len(va_items)} val {summary(va_items)}; classes {CLASSES}", flush=True)

from PIL import Image  # noqa: E402
import torch  # noqa: E402
import torch.nn as nn  # noqa: E402
import torchvision  # noqa: E402
from torchvision import transforms  # noqa: E402


def precrop(items):
    """Cut every crop once (the padded box), so the loaders hold crops, not frames."""
    t0 = time.time()
    by_path = {}
    for it in items:
        by_path.setdefault(it.path, []).append(it)
    for path, its in by_path.items():
        img = Image.open(path).convert("RGB")
        for it in its:
            it.crop = img.crop(crop_box(it.bbox, img.width, img.height))
    return time.time() - t0


print(f"RESULT precrop: {precrop(tr_items) + precrop(va_items):.0f} s", flush=True)


class CropSet(torch.utils.data.Dataset):
    def __init__(self, items, train):
        self.items = items
        aug = [transforms.RandomHorizontalFlip(), transforms.RandomVerticalFlip(), transforms.ColorJitter(0.3, 0.3, 0.3, 0.05)] if train else []
        self.tf = transforms.Compose([transforms.Resize((CROP, CROP))] + aug + [transforms.ToTensor(),
                                      transforms.Normalize([0.485, 0.456, 0.406], [0.229, 0.224, 0.225])])

    def __len__(self):
        return len(self.items)

    def __getitem__(self, i):
        return self.tf(self.items[i].crop), self.items[i].label


dev = "cuda" if torch.cuda.is_available() and not EVAL_ONLY else "cpu"
torch.manual_seed(0)
net = torchvision.models.resnet18(weights=torchvision.models.ResNet18_Weights.DEFAULT)
net.fc = nn.Linear(net.fc.in_features, len(CLASSES)); net = net.to(dev)
tl = torch.utils.data.DataLoader(CropSet(tr_items, True), batch_size=64, shuffle=True, num_workers=4)
vl = torch.utils.data.DataLoader(CropSet(va_items, False), batch_size=128, shuffle=False, num_workers=4)
opt = torch.optim.AdamW(net.parameters(), lr=3e-4, weight_decay=1e-4)
sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, EPOCHS_CLS)


def run_val(model):
    model.eval(); logits, labels = [], []
    with torch.no_grad():
        for xb, yb in vl:
            logits.append(model(xb.to(dev)).float().cpu()); labels.append(yb)
    return torch.cat(logits), torch.cat(labels)


t0 = time.time()
if EVAL_ONLY:
    net.load_state_dict(torch.load(os.path.join(OUT, "brand-resnet18.pt"), map_location="cpu")); net = net.to(dev)
    logits, labels = run_val(net)
    print(f"RESULT eval only: weights {os.path.join(OUT, 'brand-resnet18.pt')} on {dev}, val accuracy {(logits.argmax(1) == labels).float().mean():.3f}", flush=True)
for ep in range(0 if EVAL_ONLY else EPOCHS_CLS):
    net.train()
    for xb, yb in tl:
        xb, yb = xb.to(dev), yb.to(dev)
        loss = nn.functional.cross_entropy(net(xb), yb, label_smoothing=0.05)
        opt.zero_grad(); loss.backward(); opt.step()
    sched.step()
    logits, labels = run_val(net)
    right = (logits.argmax(1) == labels).numpy()
    per = {}
    for cam in ("cam1", "hand", "station"):
        for screen in (False, True):
            m = np.array([it.cam == cam and it.screen == screen for it in va_items])
            if m.any():
                per[f"{cam} {'screen' if screen else 'back'}"] = f"{right[m].mean():.2f} (n={int(m.sum())})"
    print(f"RESULT classifier epoch {ep + 1}/{EPOCHS_CLS}: val accuracy {right.mean():.3f}; {per}", flush=True)
if not EVAL_ONLY:
    print(f"RESULT classifier trained in {(time.time() - t0) / 60:.1f} min on {dev}", flush=True)
    torch.save(net.state_dict(), os.path.join(OUT, "brand-resnet18.pt"))


# ----- calibration, threshold and the report ------------------------------------------------
def brand_decision(probs, classes):
    """(predicted brand index, brand confidence) per row after the screen mass is spread."""
    m = np.stack([brand_mass(p, classes) for p in probs])
    return m.argmax(1), m.max(1)


def wrong_mask(pred_b, items, classes):
    """A confident answer is wrong when the crop is a screen (no brand to name) or names
    the wrong brand."""
    return np.array([it.screen or classes[k] != it.brand for k, it in zip(pred_b, items)])


def fit_temperature(logits, labels):
    logT = torch.zeros(1, requires_grad=True)
    optT = torch.optim.LBFGS([logT], lr=0.1, max_iter=100)

    def closure():
        optT.zero_grad(); l = nn.functional.cross_entropy(logits / logT.exp(), labels); l.backward(); return l
    optT.step(closure)
    return logT.exp().item()


def sweep(conf, wrong, screen):
    """Per threshold: confident coverage of the back crops, wrong among confident, and the
    rate of screen crops answered with a confident brand."""
    rows = []
    for t in np.linspace(0.5, 0.95, 19):
        sel = conf >= t
        back = ~screen
        rows.append({"t": round(float(t), 3), "back_coverage": float(sel[back].mean()) if back.any() else float("nan"),
                     "wrong_rate": float(wrong[sel].mean()) if sel.any() else 0.0, "n_confident": int(sel.sum()),
                     "screen_confident_rate": float(sel[screen].mean()) if screen.any() else float("nan")})
    return rows


def choose_threshold(conf, wrong, screen):
    """The most permissive valid threshold is the smallest with under MAX_WRONG wrong among
    confident answers; the one chosen is the largest that stays valid and keeps the back
    crops' coverage within TOL of that one, so strictness costs no coverage."""
    rows = sweep(conf, wrong, screen)
    valid = [r for r in rows if r["n_confident"] and r["wrong_rate"] <= MAX_WRONG]
    if not valid:
        return 1.0, rows
    cover = valid[0]["back_coverage"]
    best = valid[0]
    for r in valid:
        if r["back_coverage"] >= cover - TOL:
            best = r
    return best["t"], rows


def report(tag, probs, items, classes, threshold, raw_pred):
    """Per view and per face: n, raw accuracy (argmax over all classes against the six-class
    label), confident coverage, confident accuracy, and on screen crops the rate of
    confident brand answers (the failure this pass is for)."""
    pred_b, conf = brand_decision(probs, classes)
    wrong = wrong_mask(pred_b, items, classes)
    labels6 = np.array([CLASSES.index(SCREEN) if it.screen else CLASSES.index(it.brand) for it in items])
    raw_right = np.array([classes[k] == (SCREEN if it.screen else it.brand) for k, it in zip(raw_pred, items)])
    rows = {}
    groups = [("all", lambda it: True), ("back", lambda it: not it.screen), ("screen", lambda it: it.screen)]
    for cam in ("cam1", "hand", "station"):
        groups += [(f"{cam}", lambda it, c=cam: it.cam == c), (f"{cam} back", lambda it, c=cam: it.cam == c and not it.screen),
                   (f"{cam} screen", lambda it, c=cam: it.cam == c and it.screen)]
    for b in BRANDS:
        groups.append((f"brand {b} (back)", lambda it, b=b: it.brand == b and not it.screen))
    for key, pick in groups:
        m = np.array([pick(it) for it in items])
        if not m.any():
            continue
        sel = conf[m] >= threshold
        n_conf = int(sel.sum())
        acc_c = float((~wrong[m][sel]).mean()) if n_conf else float("nan")
        row = {"n": int(m.sum()), "raw_accuracy": float(raw_right[m].mean()), "coverage": float(sel.mean()),
               "confident_accuracy": acc_c, "confident_wrong": int(wrong[m][sel].sum())}
        if "screen" in key or key == "all":
            scr = m & np.array([it.screen for it in items])
            row["screen_confident_brand_rate"] = float((conf[scr] >= threshold).mean()) if scr.any() else float("nan")
        rows[key] = row
        extra = f", screen crops read as a confident brand {100 * row['screen_confident_brand_rate']:.1f}%" if "screen_confident_brand_rate" in row else ""
        print(f"RESULT {tag} {key}: {row['n']} crops, raw accuracy {row['raw_accuracy']:.3f}, confident on {100 * row['coverage']:.0f}%, "
              f"confident accuracy {acc_c:.3f} ({row['confident_wrong']} wrong){extra}", flush=True)
    return rows


idx = torch.randperm(len(labels), generator=torch.Generator().manual_seed(0))
cal, test = idx[: len(idx) // 2], idx[len(idx) // 2:]
T = fit_temperature(logits[cal], labels[cal])
probs = torch.softmax(logits / T, 1).numpy()
cal_items = [va_items[i] for i in cal.tolist()]
test_items = [va_items[i] for i in test.tolist()]
pred_cal, conf_cal = brand_decision(probs[cal.numpy()], CLASSES)
best_t, sweep_rows = choose_threshold(conf_cal, wrong_mask(pred_cal, cal_items, CLASSES), np.array([it.screen for it in cal_items]))
print(f"RESULT calibration: temperature {T:.2f}, threshold {best_t:.3f} for < {100 * MAX_WRONG:.0f}% wrong among confident answers "
      f"(a confident brand on a screen crop counts as wrong), the strictest within {100 * TOL:.0f}% of the best back coverage; "
      f"{len(cal_items)} calibration crops, {len(test_items)} test crops", flush=True)
for r in sweep_rows:
    print(f"RESULT sweep t={r['t']:.3f}: back coverage {100 * r['back_coverage']:.1f}%, wrong among confident {100 * r['wrong_rate']:.1f}% of {r['n_confident']}, "
          f"screen crops confident {100 * r['screen_confident_rate']:.1f}%", flush=True)
rows_v2 = report("v2", probs[test.numpy()], test_items, CLASSES, best_t, logits[test].argmax(1).numpy())
json.dump({"temperature": T, "threshold": best_t, "brands": CLASSES, "crop": CROP, "max_wrong": MAX_WRONG, "coverage_tolerance": TOL,
           "train_crops": len(tr_items), "val_crops": len(va_items), "epochs": EPOCHS_CLS,
           "sources": {"train": TRAIN, "val": VAL, "station": STATION_DIRS, "station_val_every": STATION_VAL_EVERY}},
          open(os.path.join(OUT, "brand-calibration.json"), "w"), indent=1)

# ----- the baseline: classify-v1's weights on the same test crops ------------------------------
rows_v1 = None
try:
    cal1 = json.load(open(os.path.join(BASELINE, "brand-calibration.json")))
    classes1 = list(cal1.get("brands", BRANDS))
    net1 = torchvision.models.resnet18(weights=None)
    net1.fc = nn.Linear(net1.fc.in_features, len(classes1))
    net1.load_state_dict(torch.load(os.path.join(BASELINE, "brand-resnet18.pt"), map_location="cpu"))
    net1 = net1.to(dev)
    if int(cal1.get("crop", 224)) != CROP:
        raise RuntimeError(f"baseline crop {cal1.get('crop')} px differs from {CROP}")
    logits1, _ = run_val(net1)
    probs1 = torch.softmax(logits1 / float(cal1["temperature"]), 1).numpy()
    print(f"RESULT baseline {BASELINE.split('runs/')[-1]}: classes {classes1}, temperature {cal1['temperature']:.2f}, threshold {cal1['threshold']:.3f}", flush=True)
    rows_v1 = report("v1", probs1[test.numpy()], test_items, classes1, float(cal1["threshold"]), logits1[test].argmax(1).numpy())
except Exception as e:
    print(f"RESULT baseline skipped: {type(e).__name__}: {e}", flush=True)
json.dump({"v2": rows_v2, "v1_baseline": rows_v1, "temperature": T, "threshold": best_t, "classes": CLASSES, "sweep_calibration_half": sweep_rows},
          open(os.path.join(OUT, "report.json"), "w"), indent=1)
print("RESULT done.", flush=True)
