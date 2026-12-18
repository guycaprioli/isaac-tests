"""Area 3 steps 1 and 2: DetectorPerception (boxes plus depth) against the truth in a saved
image set written by dataset-v1.py. For each image the detector's boxes (precomputed by
detect-boxes-v1.py, or run in process with WEIGHTS=) and the depth image go through
cell/perception_detector.py; the detections are matched to the truth instances by box IoU
and compared: centre, yaw and face-height error on uncovered phones, the covered verdict
on every matched phone (per layout), boxes that merged two touching phones, misses and
false boxes. DEPTH=exact,noisy runs the geometry on the exact depth and on a RealSense-like
noised copy (cell/depth_noise.py: D435 for cam1, D405 for the hand camera).
DATASET=dataset-val20 BOXES=boxes-detector-v1.json (in the dataset dir) MASK=auto|depth|colour|box
CAMERAS=cam1,hand PIX_OFFSET=0 (added to the recorded principal point). CLOUD=1|0 turns the
point-cloud fallback for oversize faces (Area 3 step 5, cell/perception_cloud.py) on or off; the
centre error on the touching phones (uncovered, whole, coplanar, masks within 3 px) is reported
on its own. The image sets live in the main checkout (gitignored). Either venv.
"""
import json, math, os, sys, time
from collections import defaultdict
import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cell.depth_noise import realsense_like
from cell.perception_detector import DetectorPerception, JsonBoxes, match_boxes, yaw_error_deg, touching_truth_pairs
from cell.perception_detector import iou as iou_box
from cell.perception_vision import CameraModel

HERE = os.path.dirname(os.path.abspath(__file__))
DATASET_NAME = os.environ.get("DATASET", "dataset-val20")
DATASET = next(p for p in (os.path.join(HERE, DATASET_NAME), os.path.join(HERE.split("/.claude/")[0], DATASET_NAME)) if os.path.isdir(p))
CLOUD = os.environ.get("CLOUD", "1") == "1"
SHOW = os.environ.get("SHOW", "0") == "1"
BOXES = os.environ.get("BOXES", "boxes-detector-v1.json")
WEIGHTS = os.environ.get("WEIGHTS")
DEPTHS = os.environ.get("DEPTH", "exact,noisy").split(",")
MASK = os.environ.get("MASK", "auto")
CAMERAS = os.environ.get("CAMERAS", "cam1,hand").split(",")
PIX_OFFSET = float(os.environ.get("PIX_OFFSET", "0"))
PROFILE = {"cam1": "D435", "hand": "D405"}

coco = json.load(open(os.path.join(DATASET, "annotations.json")))
anns = defaultdict(list)
for a in coco["annotations"]:
    anns[a["image_id"]].append(a)
cat_name = {c["id"]: c["name"] for c in coco["categories"]}
try:                                   # phone sizes, to measure how much of a covered phone is covered (needs USD)
    from cell import catalogue as _C, phones as _P
    SIZE = {m.name: m.size_m for m in list(_C.CATALOGUE) + list(_P.MODELS)}
except Exception:
    SIZE = {}
BORDER_PX = 2                          # truth instances cut by the image edge are not scored (their centre is off the image)
CLEAR_OVERLAP_M2 = 5e-4
OVERSIZE_M2 = 1.3 * 0.1509 * 0.0757    # a face bigger than 1.3 x the largest catalogue phone (iPhone 11): two coplanar phones in one set                # 5 cm2 of another phone on it: clearly covered; less is a sliver the truth rule still counts


def rect_px(t, size, origin, scale=1000.0):
    L, W = size[0] * scale / 2, size[1] * scale / 2
    c, s_ = math.cos(math.radians(t["yaw_deg"])), math.sin(math.radians(t["yaw_deg"]))
    pts = [((t["x"] - origin[0]) * scale + c * px - s_ * py, (t["y"] - origin[1]) * scale + s_ * px + c * py)
           for px, py in ((-L, -W), (L, -W), (L, W), (-L, W))]
    return np.array(pts, dtype=np.int32).reshape(-1, 1, 2)


def overlap_area(a, others):
    """m^2 of higher phones' footprints on phone a's footprint (1 mm raster), nan without sizes."""
    if not SIZE:
        return float("nan")
    origin = (a["truth"]["x"] - 0.25, a["truth"]["y"] - 0.25)
    base = np.zeros((500, 500), dtype=np.uint8)
    cv2.fillPoly(base, [rect_px(a["truth"], SIZE[cat_name[a["category_id"]]], origin)], 1)
    top = np.zeros_like(base)
    for o in others:
        if o is a or o["truth"]["z_top"] <= a["truth"]["z_top"] + 0.003:
            continue
        cv2.fillPoly(top, [rect_px(o["truth"], SIZE[cat_name[o["category_id"]]], origin)], 1)
    return float((base & top).sum()) * 1e-6
if WEIGHTS:
    from cell.perception_detector import UltralyticsBoxes
    source = UltralyticsBoxes(os.path.join(HERE, WEIGHTS), conf=float(os.environ.get("CONF", "0.25")))
    box_name = WEIGHTS
else:
    source = JsonBoxes(os.path.join(DATASET, BOXES))
    box_name = f"{BOXES} ({source.meta.get('weights')}, conf {source.meta.get('conf')})"
per = DetectorPerception(source, mask=MASK, cover_fraction=float(os.environ.get("COVER_FRACTION", "0.03")),
                         hull_dilate_px=int(os.environ.get("HULL_DILATE", "3")), cloud_fallback=CLOUD)


def load_depth(im, variant):
    exact_file = im.get("depth_exact_file") or im["depth_file"]       # sets written before the noise change hold exact depth
    d = cv2.imread(os.path.join(DATASET, exact_file), cv2.IMREAD_UNCHANGED).astype(float) / 1000.0
    if variant == "noisy":
        d = realsense_like(d, PROFILE.get(im["camera"], "D435"), np.random.default_rng(1000 + im["id"]))
    elif variant == "file":
        d = cv2.imread(os.path.join(DATASET, im["depth_file"]), cv2.IMREAD_UNCHANGED).astype(float) / 1000.0
    return d


class Stats:
    def __init__(self):
        self.truth = self.matched = self.lost = self.false = self.merged = 0
        self.dxy, self.dyaw, self.dz, self.dtilt = [], [], [], []
        self.cov_right = self.cov_total = 0
        self.by_layout = defaultdict(lambda: [0, 0])
        self.covered_truth_right = self.covered_truth_total = 0
        self.clear_right = self.clear_total = self.sliver_right = self.sliver_total = 0
        self.oversize = self.border_cut = 0
        self.fallback_images = self.fallback_free = 0
        self.splits = self.split_dets = 0
        self.touch_dxy, self.touch_truth, self.touch_matched = [], 0, 0
        self.modes = defaultdict(int)
        self.ms = []


stats = {(c, v): Stats() for c in CAMERAS for v in DEPTHS}
for im in coco["images"]:
    cam = im["camera"]
    if cam not in CAMERAS:
        continue
    rgb = cv2.cvtColor(cv2.imread(os.path.join(DATASET, im["file_name"])), cv2.COLOR_BGR2RGB)
    camera = CameraModel.from_intrinsics(im["fx"], im["fy"], im["cx"] + PIX_OFFSET, im["cy"] + PIX_OFFSET, im["camera_world"],
                                         res=(im["width"], im["height"]))
    truth_all = anns[im["id"]]
    truth = [a for a in truth_all if a["bbox"][0] > BORDER_PX and a["bbox"][1] > BORDER_PX
             and a["bbox"][0] + a["bbox"][2] < im["width"] - BORDER_PX and a["bbox"][1] + a["bbox"][3] < im["height"] - BORDER_PX]
    tboxes = [[a["bbox"][0], a["bbox"][1], a["bbox"][0] + a["bbox"][2], a["bbox"][1] + a["bbox"][3]] for a in truth]
    touching = {k for pair in touching_truth_pairs(truth, im, cat_name)[0] for k in pair} if cam == "cam1" else set()
    for variant in DEPTHS:
        st = stats[(cam, variant)]
        depth = load_depth(im, variant)
        t0 = time.time()
        dets = per.find_phones_in(rgb, depth, camera, im["file_name"])
        st.ms.append(1000 * (time.time() - t0))
        # one row per detection: a box gives one, or several when the cloud fallback split its face
        kept = [{"det": d, "box": b, "rec": r} for r in per.last if r["kept"] for d, b in zip(r.get("dets", []), r.get("boxes", []))]
        for r in per.last:
            st.modes[r["mode"] or r["reason"]] += 1
            if r.get("cloud") and len(r.get("dets", [])) > 1:
                st.splits += 1; st.split_dets += len(r["dets"])
            if SHOW and r.get("cloud"):
                b = r["box"]
                inside = [f"{cat_name[a['category_id']]}{'(cov)' if a['truth']['covered'] else ''} iou {iou_box([b.x0, b.y0, b.x1, b.y1], [a['bbox'][0], a['bbox'][1], a['bbox'][0] + a['bbox'][2], a['bbox'][1] + a['bbox'][3]]):.2f}"
                          for a in truth_all if iou_box([b.x0, b.y0, b.x1, b.y1], [a['bbox'][0], a['bbox'][1], a['bbox'][0] + a['bbox'][2], a['bbox'][1] + a['bbox'][3]]) > 0.05]
                c = r["cloud"]
                print(f"  SPLIT? {variant} {im['file_name']} box{r['index']} face {r['det'].length*1000:.0f}x{r['det'].width*1000:.0f}: {c['candidates']} candidates {c['origins']} -> {c.get('pieces')} pieces, "
                      f"{len(r['dets'])} detections ({[(round(d.length*1000), round(d.width*1000)) for d in r['dets']]}); truth in box: {inside}")
        pboxes = [[k["box"].x0, k["box"].y0, k["box"].x1, k["box"].y1] for k in kept]
        pairs, lost_t, lost_p, merged = match_boxes(pboxes, tboxes, truth_free=[not a["truth"]["covered"] for a in truth])
        st.truth += len(truth); st.matched += len(pairs); st.lost += len(lost_t); st.false += len(lost_p); st.merged += len(merged)
        st.border_cut += len(truth_all) - len(truth)
        for i, j in pairs:
            d, t = kept[i]["det"], truth[j]["truth"]
            right = d.covered == t["covered"]
            st.cov_right += right; st.cov_total += 1
            st.by_layout[im["layout"]][0] += right; st.by_layout[im["layout"]][1] += 1
            st.oversize += d.length * d.width > OVERSIZE_M2
            if t["covered"]:
                st.covered_truth_right += right; st.covered_truth_total += 1
                ov = overlap_area(truth[j], truth_all)
                if ov >= CLEAR_OVERLAP_M2:
                    st.clear_right += right; st.clear_total += 1
                else:
                    st.sliver_right += right; st.sliver_total += 1
            else:
                st.dxy.append(1000 * np.hypot(d.x - t["x"], d.y - t["y"]))
                st.dyaw.append(yaw_error_deg(d.yaw_deg, t["yaw_deg"]))
                st.dz.append(1000 * (d.z_top - t["z_top"]))
                st.dtilt.append(abs(d.tilt_deg - t["tilt_deg"]))
                if j in touching:
                    st.touch_dxy.append(st.dxy[-1]); st.touch_matched += 1
                    if SHOW:
                        print(f"  {variant} {im['file_name']} {cat_name[truth[j]['category_id']]}: centre {st.dxy[-1]:.1f} mm yaw {st.dyaw[-1]:.1f} deg "
                              f"{'split piece' if '.' in d.path.split(':')[-1] else 'whole box'} face {d.length*1000:.0f} x {d.width*1000:.0f} mm; cloud {kept[i]['rec'].get('cloud')}")
        st.touch_truth += len(touching)
        if dets and all(d.covered for d in dets):
            st.fallback_images += 1
            top = max(dets, key=lambda d: d.z_top)
            i = next(k for k, r in enumerate(kept) if r["det"] is top)
            j = next((jj for ii, jj in pairs if ii == i), None)
            st.fallback_free += (j is not None and not truth[j]["truth"]["covered"])

print(f"RESULT setup: {DATASET_NAME}, boxes {box_name}, mask {MASK}, depth {DEPTHS}, principal point offset {PIX_OFFSET:+.1f} px, "
      f"cover fraction {per.cover_fraction}, hull dilation {per.hull_dilate_px} px, cloud fallback {'on' if CLOUD else 'off'}")
for (cam, variant), st in stats.items():
    if st.truth == 0:
        continue
    a = lambda v: (f"mean {np.mean(v):.1f} max {np.max(v):.1f}" if v else "n/a")
    layouts_ok = sum(1 for r, n in st.by_layout.values() if r >= 0.8 * n)
    worst = min((r / n for r, n in st.by_layout.values()), default=float("nan"))
    print(f"RESULT {cam} {variant}: truth {st.truth} (+{st.border_cut} cut by the image edge, not scored), matched {st.matched}, missed {st.lost}, "
          f"false boxes {st.false}, merged boxes {st.merged}, oversize faces {st.oversize}; {dict(st.modes)}; {np.mean(st.ms):.0f} ms per frame; "
          f"cloud splits {st.splits} ({st.split_dets} detections); touching phones {st.touch_matched}/{st.touch_truth} matched, "
          f"centre mm {a(st.touch_dxy)}, within 3 mm {sum(1 for v in st.touch_dxy if v <= 3.0)}/{len(st.touch_dxy)}")
    print(f"RESULT {cam} {variant} uncovered ({len(st.dxy)}): centre mm {a(st.dxy)}; yaw deg {a(st.dyaw)}; "
          f"top mm signed mean {np.mean(st.dz) if st.dz else float('nan'):+.1f} abs {a(np.abs(st.dz).tolist())}; tilt deg {a(st.dtilt)}")
    print(f"RESULT {cam} {variant} covered: right {st.cov_right}/{st.cov_total} ({st.cov_right / max(1, st.cov_total):.2f}); "
          f"on truly covered {st.covered_truth_right}/{st.covered_truth_total} (clearly covered, >= 5 cm2: {st.clear_right}/{st.clear_total}; "
          f"sliver: {st.sliver_right}/{st.sliver_total}); layouts at >= 0.8: {layouts_ok}/{len(st.by_layout)}, worst {worst:.2f}; "
          f"all-covered fallback in {st.fallback_images} frames, its highest pick was free in {st.fallback_free}")
print("RESULT done.", flush=True)
