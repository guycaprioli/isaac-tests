"""Area 3 step 5 at the wrist: WristDepthRefiner's split (cell/perception_vision.py, split=True)
against the truth on the hand-camera frames of a saved image set (dataset-v1.py), on the
touching cases: pairs of uncovered truth phones at the same height whose masks come within
5 mm of each other in the hand image (the case the overhead at D435 noise reads as one face,
or boxes as one). The hand frames are a free hover (0.18 to 0.40 m, tilted up to 12 deg), not
the loop's hover, so the test set is built with care: a trial aims the refiner at one phone of
a pair, the aimed phone whole (visible mask at least 0.6 of its footprint) with its centre
inside the image, the neighbour at least 0.3 visible. The aim is the truth centre with the
overhead's error added (3 mm in xy, 2 mm in height, seeded), and, as the merged-box case, the
midpoint between the two centres. The depth is the saved exact depth (1 mm quantised) with
D405 noise applied (DEPTH=noisy; exact for reference); the 1 mm quantisation of the saved
depth is a staircase on a tilted face that the live float depth never shows, so by default it
is dithered by a uniform +-0.5 mm first (DITHER=0 leaves the staircase, for the record).
Scored per trial: whether the split applied, the phone-sized pieces (at least half the
smallest phone, as step 5 counted) on the two phones (count right: exactly one on each; right:
that, and the kept one on the aimed phone), the kept piece's centre against the aimed phone's
truth centre and against its visible face's own extents midpoint (the floor for a partly
hidden face), the pick point, the yaw, the seam-straddle flag and the pick shift, the time; and
the plain refiner's answer on the same aim for comparison. DATASET=dataset-val20, SHOW=1
prints every trial. Either venv with scipy, no GPU lock needed.
"""
import json, math, os, sys, time
from collections import defaultdict
import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cell.depth_noise import realsense_like
from cell.perception import Detection
from cell.perception_cloud import PHONE_MIN_AREA
from cell.perception_detector import polygon_mask, visible_fraction, yaw_error_deg
from cell.perception_vision import CameraModel, WristDepthRefiner

HERE = os.path.dirname(os.path.abspath(__file__))
DATASET_NAME = os.environ.get("DATASET", "dataset-val20")
DATASET = next(p for p in (os.path.join(HERE, DATASET_NAME), os.path.join(HERE.split("/.claude/")[0], DATASET_NAME)) if os.path.isdir(p))
DEPTHS = os.environ.get("DEPTH", "noisy,exact").split(",")
SHOW = os.environ.get("SHOW", "0") == "1"
DITHER = os.environ.get("DITHER", "1") == "1"
TOUCH_M = 0.005
COPLANAR_M = 0.003
AIM_SIGMA_M, AIM_Z_SIGMA_M = 0.003, 0.002
VISIBLE_AIM, VISIBLE_OTHER = 0.6, 0.3
MARGIN_PX = 40

coco = json.load(open(os.path.join(DATASET, "annotations.json")))
anns = defaultdict(list)
for a in coco["annotations"]:
    anns[a["image_id"]].append(a)
cat_name = {c["id"]: c["name"] for c in coco["categories"]}


def mask_midpoint(mask, depth, camera, t):
    """The visible truth face's own extents midpoint in the world (what any visible-face method
    sees for a phone whose face is partly hidden): the mask's world points along the truth yaw."""
    v, u = np.nonzero(mask & np.isfinite(depth) & (depth > 0.05))
    if len(u) < 20:
        return None
    pts = camera.pixels_to_world(u, v, depth[v, u])
    c, s = math.cos(math.radians(t["yaw_deg"])), math.sin(math.radians(t["yaw_deg"]))
    along = pts[:, 0] * c + pts[:, 1] * s
    across = -pts[:, 0] * s + pts[:, 1] * c
    ma = (np.percentile(along, 1) + np.percentile(along, 99)) / 2
    mc = (np.percentile(across, 1) + np.percentile(across, 99)) / 2
    return ma * c - mc * s, ma * s + mc * c


def load_depth(im):
    f = im.get("depth_exact_file") or im["depth_file"]
    return cv2.imread(os.path.join(DATASET, f), cv2.IMREAD_UNCHANGED).astype(float) / 1000.0


class Stats:
    def __init__(self):
        self.trials = self.applied = self.right = self.kept_on_aim = self.under = self.over = self.straddle = self.shifted = 0
        self.pairs, self.pairs_right = set(), set()
        self.dxy, self.dyaw, self.dz, self.plain_dxy, self.plain_pull, self.ms = [], [], [], [], [], []
        self.kept_dxy, self.kept_floor, self.floor = [], [], []
        self.seam_trials = self.seam_right = self.seam_applied = 0
        self.seam_dxy, self.seam_floor = [], []


stats = {v: Stats() for v in DEPTHS}
trials = []
for im in coco["images"]:
    if im["camera"] != "hand":
        continue
    w, h = im["width"], im["height"]
    truth = anns[im["id"]]
    camera = CameraModel.from_intrinsics(im["fx"], im["fy"], im["cx"], im["cy"], im["camera_world"], res=(w, h))
    cam_z = float(camera.position()[2])
    masks = [polygon_mask(a, w, h) for a in truth]
    vis = [visible_fraction(a, im, cat_name) for a in truth]
    for i in range(len(truth)):
        for j in range(i + 1, len(truth)):
            ti, tj = truth[i]["truth"], truth[j]["truth"]
            if ti["covered"] or tj["covered"] or abs(ti["z_top"] - tj["z_top"]) >= COPLANAR_M:
                continue
            scale = im["fx"] / max(0.05, cam_z - ti["z_top"])
            tp = max(2, int(round(TOUCH_M * scale)))
            k = np.ones((2 * tp + 1, 2 * tp + 1), np.uint8)
            if not (cv2.dilate(masks[i].astype(np.uint8), k).astype(bool) & masks[j]).any():
                continue
            for a_i, o_i in ((i, j), (j, i)):
                ta = truth[a_i]["truth"]
                p = camera.world_to_pixel((ta["x"], ta["y"], ta["z_top"]))
                if vis[a_i] < VISIBLE_AIM or vis[o_i] < VISIBLE_OTHER or p is None or not (MARGIN_PX < p[0] < w - MARGIN_PX and MARGIN_PX < p[1] < h - MARGIN_PX):
                    continue
                trials.append((im, camera, truth, (i, j), a_i, o_i, masks[a_i], masks[o_i]))

print(f"RESULT setup: {DATASET_NAME} hand frames, saved depth {'dithered +-0.5 mm' if DITHER else 'as saved (1 mm steps)'}, touching = uncovered, coplanar (< {COPLANAR_M*1000:.0f} mm) truth masks within {TOUCH_M*1000:.0f} mm; "
      f"a trial aims at a phone at least {VISIBLE_AIM} visible with its centre {MARGIN_PX} px inside the image, the neighbour at least {VISIBLE_OTHER} visible; "
      f"{len(trials)} trials over {len({(t[0]['id'],) + t[3] for t in trials})} pairs; aim error {AIM_SIGMA_M*1000:.0f} mm xy, {AIM_Z_SIGMA_M*1000:.0f} mm z; depth {DEPTHS}")

depth_cache = {}
for n_trial, (im, camera, truth, pair, a_i, o_i, mask_a, mask_o) in enumerate(trials):
    ta, to = truth[a_i]["truth"], truth[o_i]["truth"]
    name_a, name_o = cat_name[truth[a_i]["category_id"]], cat_name[truth[o_i]["category_id"]]
    rgb = cv2.cvtColor(cv2.imread(os.path.join(DATASET, im["file_name"])), cv2.COLOR_BGR2RGB)
    rng = np.random.default_rng(100 + n_trial)
    aim_off = rng.normal(0.0, AIM_SIGMA_M, 2)
    z_off = rng.normal(0.0, AIM_Z_SIGMA_M)
    for variant in DEPTHS:
        st = stats[variant]
        key = (im["id"], variant)
        if key not in depth_cache:
            d = load_depth(im)
            if DITHER:
                ok = d > 0.05
                d = np.where(ok, d + np.random.default_rng(3000 + im["id"]).uniform(-0.0005, 0.0005, d.shape), d)
            depth_cache[key] = realsense_like(d, "D405", np.random.default_rng(2000 + im["id"])) if variant == "noisy" else d
        depth = depth_cache[key]
        source = lambda: {"distance_to_image_plane": depth, "rgb": rgb}
        pair_key = (im["id"],) + pair
        st.pairs.add(pair_key)
        for mode in ("aim", "seam"):
            if mode == "aim":
                ex, ey, ez = ta["x"] + aim_off[0], ta["y"] + aim_off[1], ta["z_top"] + z_off
            else:
                ex, ey, ez = (ta["x"] + to["x"]) / 2 + aim_off[0], (ta["y"] + to["y"]) / 2 + aim_off[1], (ta["z_top"] + to["z_top"]) / 2 + z_off
            est = Detection("overhead", None, ex, ey, ez, ez - 0.004, 0.0, None)
            ref = WristDepthRefiner(None, None, None, model=camera, source=source, split=True)
            t0 = time.time()
            det = ref.refine(est)
            ms = 1000 * (time.time() - t0)
            info = ref.last_split
            plain = WristDepthRefiner(None, None, None, model=camera, source=source, split=False).refine(
                Detection("overhead", None, ex, ey, ez, ez - 0.004, 0.0, None))
            pieces = info.get("pieces", [])
            phones = [p for p in pieces if p[2] >= 0.5 * PHONE_MIN_AREA or p[3]]
            # a piece is on a phone when more than 30 percent of its pixels lie in that phone's truth mask (as step 5 scored)
            on_mask = lambda p, m: m[p[6][:, 0], p[6][:, 1]].mean() > 0.3
            on_a = [p for p in phones if on_mask(p, mask_a)]
            on_o = [p for p in phones if on_mask(p, mask_o)]
            kept = next((p for p in pieces if p[3]), None)
            kept_on_a = kept is not None and on_mask(kept, mask_a)
            kept_on_o = kept is not None and on_mask(kept, mask_o)
            count_right = len(on_a) == 1 and len(on_o) == 1
            if mode == "aim":
                st.trials += 1
                st.applied += bool(det.wrist_split_applied)
                right = bool(det.wrist_seen) and count_right and kept_on_a
                st.right += right
                if kept is not None:
                    st.kept_dxy.append(1000 * math.hypot(kept[0] - ta["x"], kept[1] - ta["y"]))
                    mid = mask_midpoint(mask_a, depth, camera, ta)
                    if mid is not None:
                        st.kept_floor.append(1000 * math.hypot(kept[0] - mid[0], kept[1] - mid[1]))
                        st.floor.append(1000 * math.hypot(mid[0] - ta["x"], mid[1] - ta["y"]))
                    else:
                        st.kept_floor.append(float("nan")); st.floor.append(float("nan"))
                st.kept_on_aim += kept_on_a
                st.under += len(on_a) + len(on_o) < 2
                st.over += len(on_a) + len(on_o) > 2
                st.straddle += bool(det.wrist_seam_straddle)
                st.shifted += det.wrist_pick_shift_mm > 0
                st.ms.append(ms)
                if det.wrist_seen:
                    e = 1000 * math.hypot(det.x - ta["x"], det.y - ta["y"])
                    st.dxy.append(e)
                    st.dyaw.append(yaw_error_deg(det.yaw_deg, ta["yaw_deg"]))
                    st.dz.append(1000 * abs(det.z_top - ta["z_top"]))
                if plain.wrist_seen:
                    st.plain_dxy.append(1000 * math.hypot(plain.x - ta["x"], plain.y - ta["y"]))
                    st.plain_pull.append(plain.wrist_shift_mm)
                if not right:
                    st.pairs_right.discard(pair_key)
                    st.pairs.add(("wrong",) + pair_key)
                desc = (f"{variant} {im['file_name']} aim {name_a} (+{name_o}, tilt {ta['tilt_deg']:.0f}/{to['tilt_deg']:.0f}, top {ta['z_top']*1000:.0f} mm, cam {camera.position()[2]:.2f} m): "
                        f"{'right' if right else 'WRONG'} applied {det.wrist_split_applied} phone-sized pieces on aim {len(on_a)} other {len(on_o)} of {len(phones)} ({len(pieces)} all) "
                        f"(copl {info.get('coplanar')}, merged {info.get('merged')}, reason '{info.get('reason')}'); pick {st.dxy[-1] if det.wrist_seen else float('nan'):.1f} mm, "
                        f"kept piece {st.kept_dxy[-1] if kept is not None else float('nan'):.1f} mm from the truth centre, {st.kept_floor[-1] if kept is not None and st.kept_floor else float('nan'):.1f} from the visible face's midpoint (itself {st.floor[-1] if kept is not None and st.floor else float('nan'):.1f} off); "
                        f"yaw {st.dyaw[-1] if det.wrist_seen else float('nan'):.1f} deg; plain {st.plain_dxy[-1] if plain.wrist_seen else float('nan'):.1f} mm (pulled {plain.wrist_shift_mm:.1f}); "
                        f"straddle {det.wrist_seam_straddle} shift {det.wrist_pick_shift_mm:.0f} mm; {ms:.0f} ms")
            else:
                st.seam_trials += 1
                st.seam_applied += bool(det.wrist_split_applied)
                # the merged-box aim: either phone may be kept; right when the kept piece is whole on one
                # phone, the other phone has its own piece, and the centre is within 3 mm of the kept one's truth
                tk = ta if kept_on_a else (to if kept_on_o else None)
                e = 1000 * math.hypot(kept[0] - tk["x"], kept[1] - tk["y"]) if tk is not None else float("nan")
                mid = mask_midpoint(mask_a if tk is ta else mask_o, depth, camera, tk) if tk is not None else None
                ef = 1000 * math.hypot(kept[0] - mid[0], kept[1] - mid[1]) if mid is not None else float("nan")
                right = count_right and tk is not None and (e <= 3.0 or ef <= 3.0)
                st.seam_right += right
                if tk is not None:
                    st.seam_dxy.append(e)
                    if mid is not None:
                        st.seam_floor.append(ef)
                desc = (f"{variant} {im['file_name']} seam {name_a}|{name_o}: {'right' if right else 'WRONG'} applied {det.wrist_split_applied} kept on "
                        f"{'aim' if kept_on_a else ('other' if kept_on_o else 'neither')} pieces {len(on_a)}/{len(on_o)} of {len(phones)} ({len(pieces)} all) centre {e:.1f} mm from the truth, {ef:.1f} from the visible midpoint; "
                        f"plain centre error to the nearer phone {min(1000 * math.hypot(plain.x - t['x'], plain.y - t['y']) for t in (ta, to)):.1f} mm; {ms:.0f} ms")
            if SHOW:
                print("  " + desc, flush=True)

for variant, st in stats.items():
    a = lambda v: (f"mean {np.mean(v):.1f} max {np.max(v):.1f}" if v else "n/a")
    wrong_pairs = {k[1:] for k in st.pairs if k[0] == "wrong"}
    pairs = {k for k in st.pairs if k[0] != "wrong"}
    print(f"RESULT {variant} aimed trials {st.trials} over {len(pairs)} pairs: split applied {st.applied}, right (two pieces, kept on the aimed phone) {st.right}, "
          f"kept on the aimed phone {st.kept_on_aim}, under-split {st.under}, over-split {st.over}; pairs right on every trial {len(pairs) - len(wrong_pairs)} of {len(pairs)}; "
          f"seam straddle {st.straddle}, pick shifted {st.shifted}; {np.mean(st.ms):.0f} ms per look (max {np.max(st.ms):.0f})")
    print(f"RESULT {variant} aimed: pick point mm {a(st.dxy)}, within 3 mm {sum(1 for v in st.dxy if v <= 3.0)}/{len(st.dxy)}; "
          f"kept piece centre vs truth mm {a(st.kept_dxy)}, within 3 mm {sum(1 for v in st.kept_dxy if v <= 3.0)}/{len(st.kept_dxy)}, "
          f"vs the visible face's own midpoint {a(st.kept_floor)}, within 3 mm {sum(1 for v in st.kept_floor if v <= 3.0)}/{len(st.kept_floor)} "
          f"(that midpoint is {a(st.floor)} off the truth); yaw deg {a(st.dyaw)}; top mm {a(st.dz)}; "
          f"plain refiner on the same aims: centre mm {a(st.plain_dxy)}, within 3 mm {sum(1 for v in st.plain_dxy if v <= 3.0)}/{len(st.plain_dxy)}, its face pulled {a(st.plain_pull)} mm from the aim")
    print(f"RESULT {variant} seam aims {st.seam_trials}: applied {st.seam_applied}, right (one phone-sized piece on each phone, the kept one within 3 mm of its phone's centre or visible midpoint) {st.seam_right}; "
          f"kept centre vs truth mm {a(st.seam_dxy)}, vs the visible midpoint {a(st.seam_floor)}, within 3 mm {sum(1 for v in st.seam_floor if v <= 3.0)}/{len(st.seam_floor)}")
print("RESULT done.", flush=True)
