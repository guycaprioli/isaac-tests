"""Area 3 step 5: the point-cloud split (cell/perception_cloud.py) against the truth in a saved
image set written by dataset-v1.py, on the touching cases: pairs of uncovered truth phones at
the same height whose masks come within TOUCH_PX of each other in the overhead image (the case
the box path reads as one face). For each pair the region a merged detector box would span
(the union of the two truth boxes, padded) goes through split_region; the candidates are
matched to the two truth masks by overlap and the pair counts as right when exactly two
candidates come out, one on each phone. Centre, yaw and height errors are reported on those
phones, and the time per call. Then the whole frame goes through cloud_detections for the time
per frame and the overall count against the truth (matched by box IoU).
DEPTH=exact,noisy (noisy: cell.depth_noise.realsense_like D435 on cam1), DATASET=dataset-val20,
TOUCH_PX=3, PAD_PX=4, CELL_MM=5, SHOW=1 prints every pair. Either venv, no GPU lock needed.
"""
import json, math, os, sys, time
from collections import defaultdict
import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cell.depth_noise import realsense_like
from cell.perception_cloud import CloudSettings, PHONE_MIN_AREA, split_region, cloud_detections, candidate_detection, region_points
from cell.perception_detector import match_boxes, yaw_error_deg, noise_sigma, touching_truth_pairs
from cell.perception_vision import CameraModel

HERE = os.path.dirname(os.path.abspath(__file__))
DATASET_NAME = os.environ.get("DATASET", "dataset-val20")
# the image sets are gitignored and live in the main checkout, so a worktree looks there too
DATASET = next(p for p in (os.path.join(HERE, DATASET_NAME), os.path.join(HERE.split("/.claude/")[0], DATASET_NAME)) if os.path.isdir(p))
DEPTHS = os.environ.get("DEPTH", "exact,noisy").split(",")
TOUCH_PX = int(os.environ.get("TOUCH_PX", "3"))
PAD_PX = int(os.environ.get("PAD_PX", "4"))
CELL = float(os.environ.get("CELL_MM", "5")) / 1000.0
SHOW = os.environ.get("SHOW", "0") == "1"
WHOLE = os.environ.get("WHOLE", "1") == "1"
COPLANAR_M = 0.003

coco = json.load(open(os.path.join(DATASET, "annotations.json")))
anns = defaultdict(list)
for a in coco["annotations"]:
    anns[a["image_id"]].append(a)
cat_name = {c["id"]: c["name"] for c in coco["categories"]}
VISIBLE_MIN = float(os.environ.get("VISIBLE_MIN", "0.6"))     # a truth phone counts as whole when its visible mask is at least this of its footprint
settings = CloudSettings(cell=CELL, normal_tol_deg=float(os.environ.get("NORMAL_TOL", "8")))


def touching_pairs(truth, w, h, im):
    return touching_truth_pairs(truth, im, cat_name, TOUCH_PX, COPLANAR_M, VISIBLE_MIN)


def load_depth(im, variant):
    exact_file = im.get("depth_exact_file") or im["depth_file"]
    d = cv2.imread(os.path.join(DATASET, exact_file), cv2.IMREAD_UNCHANGED).astype(float) / 1000.0
    if variant == "noisy":
        d = realsense_like(d, "D435", np.random.default_rng(1000 + im["id"]))
    return d


class Stats:
    def __init__(self):
        self.pairs = self.right = self.under = self.over = self.slivers = 0
        self.dxy, self.dyaw, self.dz, self.floor = [], [], [], []
        self.ms = []
        self.cuts = defaultdict(int)
        self.frame_ms, self.frame_truth, self.frame_matched, self.frame_lost, self.frame_false, self.frame_merged = [], 0, 0, 0, 0, 0
        self.frame_dxy, self.frame_oversize = [], 0
        self.frame_dxy_touch = []


stats = {v: Stats() for v in DEPTHS}
for im in coco["images"]:
    if im["camera"] != "cam1":
        continue
    w, h = im["width"], im["height"]
    rgb = cv2.cvtColor(cv2.imread(os.path.join(DATASET, im["file_name"])), cv2.COLOR_BGR2RGB)
    camera = CameraModel.from_intrinsics(im["fx"], im["fy"], im["cx"], im["cy"], im["camera_world"], res=(w, h))
    truth = anns[im["id"]]
    pairs, masks = touching_pairs(truth, w, h, im)
    touching_ids = {i for p in pairs for i in p}
    for variant in DEPTHS:
        st = stats[variant]
        depth = load_depth(im, variant)
        for (i, j) in pairs:
            st.pairs += 1
            bi, bj = truth[i]["bbox"], truth[j]["bbox"]
            u0 = max(0, int(min(bi[0], bj[0])) - PAD_PX); v0 = max(0, int(min(bi[1], bj[1])) - PAD_PX)
            u1 = min(w, int(max(bi[0] + bi[2], bj[0] + bj[2])) + PAD_PX + 1); v1 = min(h, int(max(bi[1] + bi[3], bj[1] + bj[3])) + PAD_PX + 1)
            region = (u0, u1, v0, v1)
            pts, valid, _ = region_points(depth, camera, region)
            sigma = noise_sigma(pts[..., 2], valid)
            t0 = time.time()
            res = split_region(depth, camera, rgb, region, settings=settings, sigma=sigma)
            st.ms.append(1000 * (time.time() - t0))
            # candidates on each of the two phones: overlap with the truth mask over 30 percent of the candidate
            # a sliver (under half the smallest phone) is not a candidate phone, as in DetectorPerception
            slivers = [c for c in res.candidates if c.area < 0.5 * PHONE_MIN_AREA]
            res.candidates = [c for c in res.candidates if c.area >= 0.5 * PHONE_MIN_AREA]
            st.slivers += len(slivers)
            owners = []
            for c in res.candidates:
                full = np.zeros((h, w), dtype=bool); full[v0:v1, u0:u1] = c.mask
                n = full.sum()
                ov = [(full & masks[k]).sum() / max(1, n) for k in (i, j)]
                owners.append(int(np.argmax(ov)) if max(ov) > 0.3 else -1)
            on_i = [c for c, o in zip(res.candidates, owners) if o == 0]
            on_j = [c for c, o in zip(res.candidates, owners) if o == 1]
            n_phone = len(on_i) + len(on_j)
            right = len(on_i) == 1 and len(on_j) == 1
            st.right += right; st.under += n_phone < 2; st.over += n_phone > 2
            for cand in res.candidates:
                st.cuts[cand.origin] += 1
            errs = []
            if right:
                for k, cand in ((i, on_i[0]), (j, on_j[0])):
                    d = candidate_detection(cand, pts, 0.0, im["file_name"], "c")
                    t = truth[k]["truth"]
                    st.dxy.append(1000 * math.hypot(d.x - t["x"], d.y - t["y"]))
                    st.dyaw.append(yaw_error_deg(d.yaw_deg, t["yaw_deg"]))
                    st.dz.append(1000 * abs(d.z_top - t["z_top"]))
                    # the floor: the centroid of the truth mask's own points, what any visible-face method sees
                    tm = masks[k][v0:v1, u0:u1] & valid
                    floor = 1000 * math.hypot(pts[tm][:, 0].mean() - t["x"], pts[tm][:, 1].mean() - t["y"]) if tm.any() else float("nan")
                    st.floor.append(floor)
                    errs.append(f"{cat_name[truth[k]['category_id']]} {st.dxy[-1]:.1f} mm (truth mask {floor:.1f}) {st.dyaw[-1]:.1f} deg (truth {t['tilt_deg']:.0f} deg tilt, {t['z_top']*1000:.0f} mm)")
            if SHOW:
                names = f"{cat_name[truth[i]['category_id']]} + {cat_name[truth[j]['category_id']]}"
                desc = "; ".join(f"{c.origin} {c.rect_size[0]*1000:.0f}x{c.rect_size[1]*1000:.0f} r{c.rectangularity:.2f} on {o}" for c, o in zip(res.candidates, owners))
                print(f"  {variant} {im['file_name']} pair {names}: {'right' if right else 'WRONG'} ({len(res.candidates)} cands, {res.components} comps, {res.cuts} cuts, {res.ms:.0f} ms) {desc} {res.notes[:2]} | {'; '.join(errs)}")
        if WHOLE:
            pts_f, valid_f, _ = region_points(depth, camera)
            sigma_f = noise_sigma(pts_f[..., 2], valid_f)
            t0 = time.time()
            dets, res, pts = cloud_detections(depth, camera, rgb, settings=settings, sigma=sigma_f)
            st.frame_ms.append(1000 * (time.time() - t0))
            scored = [k for k, a in enumerate(truth) if a["bbox"][0] > 2 and a["bbox"][1] > 2
                      and a["bbox"][0] + a["bbox"][2] < w - 2 and a["bbox"][1] + a["bbox"][3] < h - 2]
            tboxes = [[truth[k]["bbox"][0], truth[k]["bbox"][1], truth[k]["bbox"][0] + truth[k]["bbox"][2], truth[k]["bbox"][1] + truth[k]["bbox"][3]] for k in scored]
            pboxes = []
            for c in res.candidates:
                ys, xs = np.nonzero(c.mask)
                pboxes.append([xs.min(), ys.min(), xs.max() + 1, ys.max() + 1])
            prs, lost_t, lost_p, merged = match_boxes(pboxes, tboxes, truth_free=[not truth[k]["truth"]["covered"] for k in scored])
            st.frame_truth += len(scored); st.frame_matched += len(prs); st.frame_lost += len(lost_t); st.frame_false += len(lost_p); st.frame_merged += len(merged)
            for pi, tj in prs:
                k = scored[tj]
                t = truth[k]["truth"]
                if not t["covered"] and pi < len(dets):
                    d = dets[pi]
                    e = 1000 * math.hypot(d.x - t["x"], d.y - t["y"])
                    st.frame_dxy.append(e)
                    if k in touching_ids:
                        st.frame_dxy_touch.append(e)
                st.frame_oversize += res.candidates[pi].oversize

print(f"RESULT setup: {DATASET_NAME} cam1, touching = uncovered, whole (visible >= {VISIBLE_MIN:.1f} of the footprint), coplanar (< {COPLANAR_M*1000:.0f} mm) truth masks within {TOUCH_PX} px, "
      f"region = union of the two truth boxes + {PAD_PX} px, cell {CELL*1000:.0f} mm, depth {DEPTHS}")
for variant, st in stats.items():
    a = lambda v: (f"mean {np.mean(v):.1f} max {np.max(v):.1f}" if v else "n/a")
    print(f"RESULT {variant} touching pairs {st.pairs}: count right {st.right} ({st.right / max(1, st.pairs):.2f}), under-split {st.under}, over-split {st.over}; "
          f"{np.mean(st.ms):.0f} ms per pair region; candidate origins {dict(st.cuts)}; slivers dropped {st.slivers}")
    print(f"RESULT {variant} touching phones split right ({len(st.dxy)}): centre mm {a(st.dxy)}, within 3 mm {sum(1 for v in st.dxy if v <= 3.0)}/{len(st.dxy)}; "
          f"yaw deg {a(st.dyaw)}; top mm {a(st.dz)}; the truth mask's own centroid: centre mm {a(st.floor)}")
    if st.frame_ms:
        print(f"RESULT {variant} whole frame: {np.mean(st.frame_ms):.0f} ms per frame (max {np.max(st.frame_ms):.0f}); truth {st.frame_truth}, matched {st.frame_matched}, "
              f"missed {st.frame_lost}, extra {st.frame_false}, merged {st.frame_merged}, oversize {st.frame_oversize}; uncovered centre mm {a(st.frame_dxy)}; "
              f"on touching phones {a(st.frame_dxy_touch)} ({len(st.frame_dxy_touch)})")
print("RESULT done.", flush=True)
