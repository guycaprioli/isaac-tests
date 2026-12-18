"""Proposals and bookkeeping for labelling real photos of presorted lots (PLAN-v2 Area 2
step 4, docs/camera-day.md sections 9 and 10, docs/labelling.md for the person's workflow).

A lot folder holds one capture folder per arrangement, `<arr>_<lighting>/`, each with the
camera frames (`cam1.png`, `cam2.png`, ...), their depth (`cam1-depth.png`, 16-bit
millimetres, optional) and a `meta.json` (lot brand, arrangement, lighting, serials,
intrinsics). label-v1.py drives this module: the one-class phone detector proposes boxes,
every box takes the lot's brand (the lot label), a mask is proposed per box and the result
is one `annotations.json` per lot in dataset-v1.py's COCO layout, plus LabelMe files next to
the images for a person to correct the boxes in, and contact sheets to scan.

Masks (`propose_mask`): where a depth image exists and its noise is low, the pixels inside
the box that stand above the box's own border depth by more than `lift_mm` (the depth split
of cell/perception_detector.py, in image depth here: the table is the far side), then the
planar sets among them (the module's sequential RANSAC on camera-frame points, from the
capture's intrinsics or the D435 field of view) and the plane that reaches most sides of
the box, then the largest: the box's own phone, not the one lying across it; where the depth
is too noisy or missing, the pixels whose colour is unlike the box's border ring (the colour
split of the same module); and when neither gives a plausible phone, the box itself. Every
annotation records `mask_source` (depth, colour, box, labelme) so the training scripts can
tell a proposal from a drawn polygon.

Truth fields on real annotations: `truth.lot_brand` (the lot label, None for a mixed or
held-out lot), `truth.screen_visible` (None until the --face pass or a person fills it) and
`score` (the detector's confidence). Per image a `review` flag and `review_reasons` list say
what a person should look at. No torch here; this module imports in every venv.
"""
from __future__ import annotations

import json
import os
import re
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from cell import geometry as G
from cell.brand import BRANDS
from cell.perception_detector import (bbox_fill, border_height, colour_split, iou, largest_component, main_components,
                                      match_boxes, noise_sigma, planar_sets, polygon_mask, sides_touched, visible_fraction)

UNLABELLED = "unlabelled"                       # the category of a box in a mixed or held-out lot
CATEGORIES = [{"id": i + 1, "name": b, "brand": b} for i, b in enumerate(BRANDS)] + \
             [{"id": len(BRANDS) + 1, "name": UNLABELLED, "brand": None}]
DEPTH_SUFFIX = "-depth"
SKIP_STEMS = ("sheet",)                          # files in a capture folder that are not camera frames
SKIP_DIRS = ("sheets",)                          # folders in a lot that are not captures (label-v1 writes sheets/)
LOW_SCORE = 0.5                                  # a proposal below this confidence asks for a look
OVERLAP_IOU = 0.4                                # two proposals overlapping this much: a double, or a merge beside a single
PLANE_TOL_M = 0.0025                             # a face's plane-fit tolerance (exact or near-exact depth only)
MIN_FACE_PIXELS = 30
OVERSIZE = 1.8                                   # a box this many times the lot's median box area: a merge
MIN_MASK_FRACTION = 0.25                         # a mask smaller than this share of its box is not a phone
LABELME_VERSION = "5.5.0"
CAPTURE_RE = re.compile(r"^(?P<arr>\d+)[_-](?P<light>.+)$")


# ----- the lot folder -----------------------------------------------------------------

@dataclass
class Frame:
    cam: str
    rgb_path: str
    depth_path: Optional[str]


@dataclass
class Capture:
    dir: str
    name: str
    meta: dict = field(default_factory=dict)
    frames: List[Frame] = field(default_factory=list)

    @property
    def arrangement(self) -> Optional[int]:
        if "arrangement" in self.meta:
            return int(self.meta["arrangement"])
        m = CAPTURE_RE.match(self.name)
        return int(m.group("arr")) if m else None

    @property
    def lighting(self) -> Optional[str]:
        if "lighting" in self.meta:
            return str(self.meta["lighting"])
        m = CAPTURE_RE.match(self.name)
        return m.group("light") if m else None


def _is_frame(fn: str) -> bool:
    stem, ext = os.path.splitext(fn)
    return ext.lower() in (".png", ".jpg", ".jpeg") and not stem.endswith(DEPTH_SUFFIX) and not stem.startswith(SKIP_STEMS)


def find_captures(lot_dir: str) -> List[Capture]:
    """The capture folders of a lot, sorted by name, each with its frames and meta.json."""
    caps = []
    for name in sorted(os.listdir(lot_dir)):
        d = os.path.join(lot_dir, name)
        if not os.path.isdir(d) or name.startswith(".") or name in SKIP_DIRS:
            continue
        frames = []
        for fn in sorted(os.listdir(d)):
            if not _is_frame(fn):
                continue
            stem, ext = os.path.splitext(fn)
            depth = os.path.join(d, stem + DEPTH_SUFFIX + ".png")
            frames.append(Frame(stem, os.path.join(d, fn), depth if os.path.exists(depth) else None))
        if not frames:
            continue
        meta = {}
        mp = os.path.join(d, "meta.json")
        if os.path.exists(mp):
            with open(mp) as fh:
                meta = json.load(fh)
        caps.append(Capture(d, name, meta, frames))
    return caps


def is_lot(path: str) -> bool:
    """A lot folder holds capture folders with frames; a date folder holds lot folders."""
    return bool(find_captures(path)) if os.path.isdir(path) else False


def lot_dirs(path: str) -> List[str]:
    """`path` itself if it is a lot, else its lot subfolders (a date folder)."""
    if is_lot(path):
        return [path]
    return [os.path.join(path, n) for n in sorted(os.listdir(path)) if is_lot(os.path.join(path, n))]


def lot_brand(lot_dir: str, captures: Sequence[Capture]) -> Tuple[Optional[str], bool]:
    """(brand, held_out) of a lot: from any capture's meta.json (`brand` or `lot_brand`,
    `held_out`), else from the folder name. A brand outside cell.brand.BRANDS, or "mixed",
    is None: the boxes stay unlabelled for a person."""
    brand, held_out = None, False
    for c in captures:
        b = c.meta.get("lot_brand", c.meta.get("brand"))
        if b:
            brand = str(b).strip().lower()
        held_out = held_out or bool(c.meta.get("held_out", False))
    if brand is None:
        brand = os.path.basename(os.path.normpath(lot_dir)).strip().lower()
    if brand not in BRANDS:
        return None, held_out or brand == "mixed"
    return brand, held_out


def read_rgb(path: str) -> np.ndarray:
    bgr = cv2.imread(path, cv2.IMREAD_COLOR)
    if bgr is None:
        raise FileNotFoundError(path)
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def read_depth_mm(path: Optional[str]) -> Optional[np.ndarray]:
    """A 16-bit depth PNG in millimetres as float, 0 where invalid; None without a file."""
    if path is None:
        return None
    d = cv2.imread(path, cv2.IMREAD_UNCHANGED)
    if d is None:
        return None
    if d.ndim == 3:
        d = d[..., 0]
    return d.astype(float)


# ----- masks and polygons -------------------------------------------------------------

def depth_levels(depth: np.ndarray, mask: np.ndarray, gap_mm: float = 6.0) -> List[np.ndarray]:
    """Split the masked pixels into depth levels: sorted depths cut where neighbours are more
    than `gap_mm` apart. Each level is a boolean mask; the phone the box was drawn round is
    one level, a phone lying across it another."""
    vals = depth[mask]
    if len(vals) == 0:
        return []
    order = np.sort(vals)
    cuts = np.nonzero(np.diff(order) > gap_mm)[0]
    bounds = np.concatenate([[order[0]], order[cuts + 1]])
    tops = np.concatenate([order[cuts], [order[-1]]])
    return [mask & (depth >= lo) & (depth <= hi) for lo, hi in zip(bounds, tops)]


def camera_points(depth_box_mm: np.ndarray, u0: int, v0: int, intrinsics: Optional[dict], image_width: int) -> np.ndarray:
    """Camera-frame points (h, w, 3) in metres for a box region of a depth image: from the
    capture's intrinsics (fx, fy, cx, cy) or, without them, a pinhole with the D435's
    horizontal field of view at the image width and the centre at the image middle (good
    enough to tell one face's plane from another; not for measuring)."""
    h, w = depth_box_mm.shape
    if intrinsics and all(intrinsics.get(k) for k in ("fx", "fy", "cx", "cy")):
        fx, fy, cx, cy = (float(intrinsics[k]) for k in ("fx", "fy", "cx", "cy"))
    else:
        fx = fy = (image_width / 2) / np.tan(np.radians(G.D435_HFOV_DEG) / 2)
        cx, cy = image_width / 2, None
    vv, uu = np.mgrid[v0:v0 + h, u0:u0 + w].astype(float)
    if cy is None:
        cy = v0 + h / 2                                # unknown image height here: the box's own middle is close enough
    z = depth_box_mm / 1000.0
    return np.dstack([(uu - cx) * z / fx, (vv - cy) * z / fy, z])


def pick_face(sets: Sequence[Tuple[np.ndarray, np.ndarray]], margin: int) -> np.ndarray:
    """Among candidate face masks (mask, extent) the one that reaches most sides of the box
    (the box's own phone: its outline is the box; a phone lying across it reaches two), then
    the largest."""
    best, best_key = None, (-1, -1)
    for mask, extent in sets:
        key = (sides_touched(extent, margin), int(mask.sum()))
        if key > best_key:
            best, best_key = mask, key
    return best


def depth_mask(depth_box: np.ndarray, lift_mm: float = 4.0, points: Optional[np.ndarray] = None,
               tol_m: float = PLANE_TOL_M) -> Tuple[np.ndarray, float]:
    """The pixels of a box that stand above the box's border depth by more than lift_mm (the
    table is the far side in image depth, so the border is the ring's upper quartile), then
    the box's own face among them: with camera-frame `points` the planar sets of those
    pixels (phones in a pile lie tilted on each other, so their depth ranges overlap and only
    a plane fit separates the faces), without them the depth levels cut at gaps of 6 mm; in
    both cases the face that reaches most sides of the box, then the largest. Returns (mask,
    noise sigma in mm); an empty mask when the ring is unusable or the depth is too noisy to
    split a phone's thickness (sigma above lift_mm / 2)."""
    valid = depth_box > 0
    empty = np.zeros(depth_box.shape, dtype=bool)
    if valid.sum() < 16:
        return empty, float("nan")
    sigma = noise_sigma(depth_box, valid)
    if not np.isfinite(sigma) or sigma > lift_mm / 2:
        return empty, sigma
    border = border_height(depth_box, valid, quantile=75.0)
    if not np.isfinite(border):
        return empty, sigma
    above = valid & (depth_box < border - lift_mm)
    if above.sum() < MIN_FACE_PIXELS:
        return empty, sigma
    margin = max(4, int(0.1 * min(depth_box.shape))) + 1          # the detector's box is loose by a few percent, the region one pixel more
    if points is not None:
        faces = [(m, ext) for m, _, _, ext in planar_sets(points, above, tol_m, MIN_FACE_PIXELS)]
    else:
        faces = [(m, m) for m in (main_components(level) for level in depth_levels(depth_box, above)) if m.any()]
    best = pick_face(faces, margin)
    return (empty if best is None else best), sigma


def colour_mask(rgb_box: np.ndarray) -> np.ndarray:
    """The pixels of a box unlike its border ring's colour, largest component."""
    if rgb_box.shape[0] < 4 or rgb_box.shape[1] < 4:
        return np.zeros(rgb_box.shape[:2], dtype=bool)
    return largest_component(colour_split(rgb_box))


def fill_holes(mask: np.ndarray, max_fraction: float = 0.1) -> np.ndarray:
    """A mask closed 3 x 3 with its small interior holes filled (missing depth pixels, a dark
    logo under the colour split): a hole is a background component that touches no edge of
    the region and is at most `max_fraction` of the mask; a phone lying across the mask's
    phone leaves a larger gap, which stays open."""
    if not mask.any():
        return mask
    m = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)).astype(bool)
    n, labels, stats, _ = cv2.connectedComponentsWithStats((~m).astype(np.uint8), connectivity=4)
    h, w = m.shape
    out = m.copy()
    limit = max_fraction * m.sum()
    for i in range(1, n):
        x, y, cw, ch, area = stats[i]
        touches_edge = x == 0 or y == 0 or x + cw == w or y + ch == h
        if not touches_edge and area <= limit:
            out[labels == i] = True
    return out


def plausible(mask: np.ndarray) -> bool:
    """A proposed mask is a phone when it covers a fair share of its box and spans it."""
    h, w = mask.shape
    return mask.sum() >= MIN_MASK_FRACTION * h * w and bbox_fill(mask) >= 0.5


def propose_mask(rgb: np.ndarray, depth_mm: Optional[np.ndarray], box_xyxy: Sequence[float], lift_mm: float = 4.0,
                 use_depth: bool = True, intrinsics: Optional[dict] = None) -> Tuple[np.ndarray, Tuple[int, int, int, int], str, float]:
    """The mask for one detector box, as a full-image boolean array. Returns (mask, region
    (u0, u1, v0, v1), mask_source, depth noise sigma in mm or nan)."""
    H, W = rgb.shape[:2]
    x0, y0, x1, y1 = box_xyxy[:4]
    u0, v0 = max(0, int(np.floor(x0))), max(0, int(np.floor(y0)))
    u1, v1 = min(W, int(np.ceil(x1)) + 1), min(H, int(np.ceil(y1)) + 1)
    full = np.zeros((H, W), dtype=bool)
    if u1 - u0 < 4 or v1 - v0 < 4:
        full[v0:v1, u0:u1] = True
        return full, (u0, u1, v0, v1), "box", float("nan")
    sigma = float("nan")
    local, source = None, "box"
    if use_depth and depth_mm is not None:
        d = depth_mm[v0:v1, u0:u1]
        m, sigma = depth_mask(d, lift_mm, camera_points(d, u0, v0, intrinsics, W))
        m = fill_holes(m)
        if plausible(m):
            local, source = m, "depth"
    if local is None:
        m = fill_holes(colour_mask(rgb[v0:v1, u0:u1]))
        if plausible(m):
            local, source = m, "colour"
    if local is None:
        local = np.ones((v1 - v0, u1 - u0), dtype=bool)
    full[v0:v1, u0:u1] = local
    return full, (u0, u1, v0, v1), source, sigma


def polygons_from_mask(mask: np.ndarray, epsilon_px: float = 1.0, min_fraction: float = 0.02) -> List[List[float]]:
    """COCO polygons ([x0, y0, x1, y1, ...] per piece) of a boolean mask: external contours,
    simplified to `epsilon_px`, pieces under `min_fraction` of the largest dropped."""
    contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    polys = []
    for c in contours:
        if len(c) < 3:
            continue
        approx = cv2.approxPolyDP(c, epsilon_px, True) if epsilon_px > 0 else c
        if len(approx) < 3:
            approx = c
        polys.append((cv2.contourArea(c), approx.reshape(-1).astype(float).tolist()))
    if not polys:
        return []
    biggest = max(a for a, _ in polys)
    return [p for a, p in sorted(polys, reverse=True) if a >= min_fraction * biggest]


def box_polygon(bbox: Sequence[float]) -> List[List[float]]:
    x, y, w, h = [float(v) for v in bbox]
    return [[x, y, x + w, y, x + w, y + h, x, y + h]]


def mask_bbox(mask: np.ndarray) -> Optional[List[int]]:
    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        return None
    return [int(xs.min()), int(ys.min()), int(xs.max() - xs.min() + 1), int(ys.max() - ys.min() + 1)]


def xyxy_to_xywh(b: Sequence[float]) -> List[float]:
    return [float(b[0]), float(b[1]), float(b[2] - b[0]), float(b[3] - b[1])]


def xywh_to_xyxy(b: Sequence[float]) -> List[float]:
    return [float(b[0]), float(b[1]), float(b[0] + b[2]), float(b[1] + b[3])]


# ----- proposals per image ------------------------------------------------------------

def propose_image(rgb: np.ndarray, depth_mm: Optional[np.ndarray], boxes: Sequence[Sequence[float]], lift_mm: float = 4.0,
                  use_depth: bool = True, intrinsics: Optional[dict] = None) -> List[dict]:
    """One proposal per detector box ([x0, y0, x1, y1, conf]): the detector's box (not the
    mask's: the box is what the person corrects), the mask's polygons and area, mask_source
    and score."""
    out = []
    for b in boxes:
        mask, (u0, u1, v0, v1), source, sigma = propose_mask(rgb, depth_mm, b, lift_mm, use_depth, intrinsics)
        polys = polygons_from_mask(mask) if source != "box" else []
        bbox = [int(u0), int(v0), int(u1 - u0), int(v1 - v0)]
        if not polys:
            polys, source = box_polygon(bbox), "box"
        out.append({"bbox": bbox, "area": int(mask.sum()), "segmentation": polys, "mask_source": source,
                    "score": float(b[4]) if len(b) > 4 else 1.0, "depth_sigma_mm": None if not np.isfinite(sigma) else round(sigma, 2)})
    return out


def review_reasons(proposals: Sequence[dict], median_area: Optional[float] = None) -> List[str]:
    """Why a person should look at an image: no boxes; a low-confidence box; two boxes that
    overlap (a double, or a merge beside a single); a box far larger than the lot's typical
    box (a merge); a mask that fell back to the box."""
    reasons = []
    if not proposals:
        return ["no boxes"]
    if any(p["score"] < LOW_SCORE for p in proposals):
        reasons.append("low confidence")
    xyxy = [xywh_to_xyxy(p["bbox"]) for p in proposals]
    if any(iou(xyxy[i], xyxy[j]) > OVERLAP_IOU for i in range(len(xyxy)) for j in range(i + 1, len(xyxy))):
        reasons.append("overlapping boxes")
    if median_area and any(p["bbox"][2] * p["bbox"][3] > OVERSIZE * median_area for p in proposals):
        reasons.append("oversize box")
    if any(p["mask_source"] == "box" for p in proposals):
        reasons.append("box mask")
    return reasons


def flag_annotation(p: dict, median_area: Optional[float] = None) -> bool:
    """Whether one proposal is itself a reason for review (drawn orange on the sheet)."""
    return p["score"] < LOW_SCORE or p["mask_source"] == "box" or bool(median_area and p["bbox"][2] * p["bbox"][3] > OVERSIZE * median_area)


# ----- the COCO file ------------------------------------------------------------------

def new_coco(lot_dir: str, brand: Optional[str], held_out: bool = False, **info) -> dict:
    """An empty annotations file for one lot in dataset-v1.py's layout, categories fixed to
    the five brands plus `unlabelled` so ids agree across lots."""
    return {"info": {"lot": os.path.basename(os.path.normpath(lot_dir)), "lot_brand": brand, "held_out": bool(held_out),
                     "tool": "label-v1", "corrections": {"kept": 0, "moved": 0, "added": 0, "deleted": 0, "reviewed_images": 0}, **info},
            "images": [], "annotations": [], "categories": [dict(c) for c in CATEGORIES]}


def category_id(coco: dict, name: Optional[str]) -> int:
    """The category id of a brand (or label a person typed); a new label becomes a category
    whose brand is the label itself."""
    name = (name or UNLABELLED).strip().lower()
    for c in coco["categories"]:
        if c["name"] == name:
            return c["id"]
    cid = max(c["id"] for c in coco["categories"]) + 1
    coco["categories"].append({"id": cid, "name": name, "brand": name})
    return cid


def add_image(coco: dict, lot_dir: str, cap: Capture, frame: Frame, width: int, height: int) -> dict:
    """An image entry: the writer's keys (file paths relative to the lot folder, camera,
    intrinsics and camera_world from meta.json when present) plus capture, arrangement,
    lighting, source (what the frame was made from, for the fake lot) and the review flag."""
    meta = cap.meta
    intr = (meta.get("intrinsics") or {}).get(frame.cam) or {}
    worlds = meta.get("camera_world") or {}
    source = meta.get("source")
    if isinstance(source, dict) and frame.cam in source:          # make-fake-lot.py keys the source per camera
        source = source[frame.cam]
    im = {"id": len(coco["images"]) + 1,
          "file_name": os.path.relpath(frame.rgb_path, lot_dir).replace(os.sep, "/"),
          "depth_file": os.path.relpath(frame.depth_path, lot_dir).replace(os.sep, "/") if frame.depth_path else None,
          "width": int(width), "height": int(height), "camera": frame.cam, "capture": cap.name,
          "arrangement": cap.arrangement, "lighting": cap.lighting,
          "fx": intr.get("fx"), "fy": intr.get("fy"), "cx": intr.get("cx"), "cy": intr.get("cy"),
          "camera_world": worlds.get(frame.cam), "source": source,
          "review": False, "review_reasons": [], "reviewed": False}
    coco["images"].append(im)
    return im


def add_annotation(coco: dict, image: dict, p: dict, brand: Optional[str]) -> dict:
    ann = {"id": len(coco["annotations"]) + 1, "image_id": image["id"], "category_id": category_id(coco, brand), "iscrowd": 0,
           "bbox": [int(round(v)) for v in p["bbox"]], "area": int(p["area"]), "segmentation": p["segmentation"],
           "score": p.get("score"), "mask_source": p.get("mask_source", "box"), "depth_sigma_mm": p.get("depth_sigma_mm"),
           "edited": False, "truth": {"lot_brand": brand, "screen_visible": None}}
    coco["annotations"].append(ann)
    return ann


def image_intrinsics(image: dict) -> Optional[dict]:
    """The fx, fy, cx, cy of an image entry when all four are set."""
    if all(image.get(k) for k in ("fx", "fy", "cx", "cy")):
        return {k: image[k] for k in ("fx", "fy", "cx", "cy")}
    return None


def annotations_of(coco: dict, image_id: int) -> List[dict]:
    return [a for a in coco["annotations"] if a["image_id"] == image_id]


def set_review(image: dict, reasons: Sequence[str]) -> None:
    image["review_reasons"] = list(reasons)
    image["review"] = bool(reasons)


def write_coco(path: str, coco: dict) -> None:
    tmp = path + ".tmp"
    with open(tmp, "w") as fh:
        json.dump(coco, fh, indent=1)
    os.replace(tmp, path)


def load_coco(path: str) -> dict:
    with open(path) as fh:
        return json.load(fh)


def renumber(coco: dict) -> None:
    """Annotation ids 1..n in image order after an import."""
    coco["annotations"].sort(key=lambda a: (a["image_id"], a["id"]))
    for i, a in enumerate(coco["annotations"]):
        a["id"] = i + 1


# ----- contact sheets -----------------------------------------------------------------

def draw_boxes(rgb: np.ndarray, anns: Sequence[dict], median_area: Optional[float] = None, thickness: int = 2,
               origin: Tuple[int, int] = (0, 0), scale: float = 1.0) -> np.ndarray:
    """A BGR copy of the image with every annotation's box and polygon drawn: green when
    nothing flags it, orange when flag_annotation does, with index, score and the face (S
    screen, B back) when filled. `origin` and `scale` map annotation pixels onto `rgb` when it
    is a crop of the frame enlarged by `scale`."""
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR).copy()
    ox, oy = origin

    def P(x, y):
        return int(round((x - ox) * scale)), int(round((y - oy) * scale))
    for i, a in enumerate(anns):
        x, y, w, h = a["bbox"]
        flagged = flag_annotation({"score": a.get("score") or 1.0, "mask_source": a.get("mask_source", "box"), "bbox": a["bbox"]}, median_area)
        colour = (0, 140, 255) if flagged else (60, 220, 60)
        for seg in a.get("segmentation", []):
            pts = np.array(seg, dtype=float).reshape(-1, 2)
            pts = np.round((pts - (ox, oy)) * scale).astype(np.int32)
            cv2.polylines(bgr, [pts], True, (255, 200, 0), 1)
        cv2.rectangle(bgr, P(x, y), P(x + w, y + h), colour, thickness)
        label = f"{i + 1}" + (f" {a['score']:.2f}" if a.get("score") is not None else "")
        sv = (a.get("truth") or {}).get("screen_visible")
        if sv is not None:
            label += " S" if sv else " B"
        px, py = P(x, y)
        cv2.putText(bgr, label, (px, max(12, py - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, colour, 1, cv2.LINE_AA)
    return bgr


def enlarged_panel(rgb: np.ndarray, anns: Sequence[dict], region: Tuple[int, int, int, int], median_area: Optional[float] = None,
                   target_width: int = 960) -> np.ndarray:
    """The region of the frame enlarged to `target_width` (cubic), boxes drawn at that scale
    so lines and text stay thin."""
    x0, y0, x1, y1 = region
    scale = target_width / max(1, x1 - x0)
    crop = cv2.resize(rgb[y0:y1, x0:x1], (target_width, int(round((y1 - y0) * scale))), interpolation=cv2.INTER_CUBIC)
    return draw_boxes(crop, anns, median_area, origin=(x0, y0), scale=scale)


def boxes_region(anns: Sequence[dict], width: int, height: int, margin: float = 0.15, max_fraction: float = 0.3) -> Optional[Tuple[int, int, int, int]]:
    """The region round every box with a margin, as (x0, y0, x1, y1), when it is smaller than
    `max_fraction` of the frame: the overhead camera's pile is small in its frame, and the
    sheet shows it enlarged next to the full frame. None when the boxes span the frame."""
    if not anns:
        return None
    x0 = min(a["bbox"][0] for a in anns); y0 = min(a["bbox"][1] for a in anns)
    x1 = max(a["bbox"][0] + a["bbox"][2] for a in anns); y1 = max(a["bbox"][1] + a["bbox"][3] for a in anns)
    m = margin * max(x1 - x0, y1 - y0)
    x0, y0, x1, y1 = int(max(0, x0 - m)), int(max(0, y0 - m)), int(min(width, x1 + m)), int(min(height, y1 + m))
    if (x1 - x0) * (y1 - y0) > max_fraction * width * height or x1 - x0 < 8 or y1 - y0 < 8:
        return None
    return x0, y0, x1, y1


def contact_sheet(panels: Sequence[Tuple[str, np.ndarray]], title: str, panel_width: int = 960) -> np.ndarray:
    """Panels (caption, BGR image) scaled to one width and tiled side by side under a title bar."""
    tiles = []
    for caption, img in panels:
        s = panel_width / img.shape[1]
        t = cv2.resize(img, (panel_width, int(round(img.shape[0] * s))), interpolation=cv2.INTER_AREA)
        bar = np.full((22, panel_width, 3), 40, dtype=np.uint8)
        cv2.putText(bar, caption, (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (230, 230, 230), 1, cv2.LINE_AA)
        tiles.append(np.vstack([bar, t]))
    h = max(t.shape[0] for t in tiles)
    tiles = [np.vstack([t, np.zeros((h - t.shape[0], panel_width, 3), dtype=np.uint8)]) if t.shape[0] < h else t for t in tiles]
    body = np.hstack(tiles)
    head = np.full((28, body.shape[1], 3), 25, dtype=np.uint8)
    cv2.putText(head, title, (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
    return np.vstack([head, body])


# ----- LabelMe -------------------------------------------------------------------------

def labelme_path(lot_dir: str, image: dict) -> str:
    """LabelMe looks for `<image stem>.json` beside the image."""
    return os.path.join(lot_dir, os.path.splitext(image["file_name"])[0] + ".json")


def labelme_export(coco: dict, image: dict) -> dict:
    """One LabelMe file for an image: a rectangle per annotation labelled with its brand,
    group_id the annotation id (so an unmoved box keeps its mask on import), shape flags
    `screen` and `back` for the face, the image flag `review`."""
    cats = {c["id"]: c["name"] for c in coco["categories"]}
    shapes = []
    for a in annotations_of(coco, image["id"]):
        x, y, w, h = a["bbox"]
        sv = (a.get("truth") or {}).get("screen_visible")
        desc = []
        if a.get("score") is not None:
            desc.append(f"score {a['score']:.2f}")
        desc.append(f"mask {a.get('mask_source', 'box')}")
        shapes.append({"label": cats.get(a["category_id"], UNLABELLED), "points": [[float(x), float(y)], [float(x + w), float(y + h)]],
                       "group_id": a["id"], "description": "; ".join(desc), "shape_type": "rectangle",
                       "flags": {"screen": sv is True, "back": sv is False}})
    return {"version": LABELME_VERSION, "flags": {"review": bool(image.get("review"))}, "shapes": shapes,
            "imagePath": os.path.basename(image["file_name"]), "imageData": None,
            "imageHeight": image["height"], "imageWidth": image["width"]}


def _shape_bbox(shape: dict) -> Optional[List[float]]:
    pts = np.array(shape.get("points") or [], dtype=float).reshape(-1, 2)
    if len(pts) < 2:
        return None
    x0, y0 = pts.min(axis=0)
    x1, y1 = pts.max(axis=0)
    if x1 - x0 < 1 or y1 - y0 < 1:
        return None
    return [float(x0), float(y0), float(x1 - x0), float(y1 - y0)]


def labelme_import(coco: dict, image: dict, data: dict, remask: Optional[Callable[[Sequence[float]], dict]] = None,
                   same_iou: float = 0.98) -> Dict[str, int]:
    """Replace an image's annotations with a LabelMe file's shapes. A rectangle whose
    group_id names an existing annotation and whose box is the same (IoU above same_iou)
    keeps that annotation's mask and score; a moved or new rectangle gets a fresh mask from
    `remask(bbox)` (a dict with segmentation, area, mask_source) or the box polygon; a
    polygon shape is the mask itself (mask_source labelme). The label is the category, the
    flags `screen` / `back` set truth.screen_visible (neither: unchanged if kept, else None).
    The image is marked reviewed; its review flag follows the file's `review` flag. Returns
    the correction counts."""
    old = {a["id"]: a for a in annotations_of(coco, image["id"])}
    lot = coco["info"].get("lot_brand")
    stats = {"kept": 0, "moved": 0, "added": 0, "deleted": 0}
    new = []
    for shape in data.get("shapes", []):
        bbox = _shape_bbox(shape)
        if bbox is None:
            continue
        flags = shape.get("flags") or {}
        sv = True if flags.get("screen") else (False if flags.get("back") else None)
        prev = old.get(shape.get("group_id")) if shape.get("group_id") is not None else None
        kind = shape.get("shape_type", "rectangle")
        if kind == "polygon":
            pts = np.array(shape["points"], dtype=float).reshape(-1)
            ann = {"segmentation": [pts.tolist()], "mask_source": "labelme", "score": prev.get("score") if prev else None,
                   "area": int(round(cv2.contourArea(pts.reshape(-1, 2).astype(np.float32)))), "edited": True, "depth_sigma_mm": None}
            stats["moved" if prev else "added"] += 1
        elif prev is not None and iou(xywh_to_xyxy(bbox), xywh_to_xyxy(prev["bbox"])) >= same_iou:
            ann = {k: prev[k] for k in ("segmentation", "mask_source", "score", "area", "depth_sigma_mm", "pred") if k in prev}
            ann["edited"] = prev.get("edited", False)
            bbox = list(prev["bbox"])
            if sv is None:
                sv = (prev.get("truth") or {}).get("screen_visible")
            stats["kept"] += 1
        else:
            fresh = remask(bbox) if remask else None
            ann = dict(fresh) if fresh else {"segmentation": box_polygon(bbox), "area": int(round(bbox[2] * bbox[3])), "mask_source": "box"}
            ann.update({"score": prev.get("score") if prev else None, "edited": True})
            ann.setdefault("depth_sigma_mm", None)
            stats["moved" if prev else "added"] += 1
        ann.update({"id": prev["id"] if prev else 0, "image_id": image["id"], "iscrowd": 0,
                    "category_id": category_id(coco, shape.get("label")), "bbox": [int(round(v)) for v in bbox],
                    "truth": {"lot_brand": lot, "screen_visible": sv}})
        new.append(ann)
    stats["deleted"] = len(old) - stats["kept"] - stats["moved"]
    coco["annotations"] = [a for a in coco["annotations"] if a["image_id"] != image["id"]] + new
    image["reviewed"] = True
    image["review"] = bool((data.get("flags") or {}).get("review", False))
    image["review_reasons"] = ["flagged in labelme"] if image["review"] else []
    corr = coco["info"].setdefault("corrections", {"kept": 0, "moved": 0, "added": 0, "deleted": 0, "reviewed_images": 0})
    for k, v in stats.items():
        corr[k] = corr.get(k, 0) + v
    corr["reviewed_images"] = corr.get("reviewed_images", 0) + 1
    return stats


# ----- comparison with a truth file (the fake lot from dataset-val20) ----------------

def truth_screen_visible(ann: dict, camera: str) -> Optional[bool]:
    """What classify-v2 reads as the face: screen_visible when present, else face_up for the
    cameras that look down and not face_up for the station."""
    t = ann.get("truth") or {}
    if "screen_visible" in t:
        return bool(t["screen_visible"])
    if "face_up" in t:
        return (not t["face_up"]) if camera == "station" else bool(t["face_up"])
    return None


def compare_to_truth(coco: dict, truth: dict, min_iou: float = 0.5, visible_min: float = 0.6) -> dict:
    """Score a lot's annotations against a writer's truth file. Each image's `source.file_name`
    names the truth image. Counts truth phones all and visible (visible_fraction at least
    visible_min, uncovered), boxes found (recall at min_iou), extra and merged proposals,
    polygon IoU of matched pairs, agreement of filled screen_visible with the truth's and the
    lot label against the truth brand (and how often the classifier's `pred` flagged a
    mismatch)."""
    t_images = {im["file_name"]: im for im in truth["images"]}
    t_anns: Dict[int, List[dict]] = {}
    for a in truth["annotations"]:
        t_anns.setdefault(a["image_id"], []).append(a)
    t_cat = {c["id"]: c["name"] for c in truth["categories"]}
    t_brand = {c["id"]: c.get("brand", "other") for c in truth["categories"]}
    p_brand = {c["id"]: c.get("brand") for c in coco["categories"]}
    n = {"images": 0, "truth": 0, "truth_visible": 0, "found": 0, "found_visible": 0, "proposals": 0, "extra": 0, "merged": 0,
         "face_filled": 0, "face_agree": 0, "lot_label_right": 0, "lot_label_wrong": 0, "flag_on_wrong": 0, "flag_on_right": 0,
         "by_source": {}}
    ious: List[float] = []
    ious_by_source: Dict[str, List[float]] = {}
    for im in coco["images"]:
        src = (im.get("source") or {}).get("file_name")
        if src not in t_images:
            continue
        tim = t_images[src]
        tl = t_anns.get(tim["id"], [])
        pl = annotations_of(coco, im["id"])
        n["images"] += 1
        n["truth"] += len(tl)
        n["proposals"] += len(pl)
        visible = [not (a.get("truth") or {}).get("covered", False) and visible_fraction(a, tim, t_cat) >= visible_min for a in tl]
        n["truth_visible"] += sum(visible)
        pairs, lost_t, lost_p, merged = match_boxes([xywh_to_xyxy(a["bbox"]) for a in pl], [xywh_to_xyxy(a["bbox"]) for a in tl],
                                                   min_iou=min_iou, truth_free=visible)
        n["found"] += len(pairs)
        n["found_visible"] += sum(1 for _, j in pairs if visible[j])
        n["extra"] += len(lost_p)
        n["merged"] += len(merged)
        w, h = tim["width"], tim["height"]
        for i, j in pairs:
            pm, tm = polygon_mask(pl[i], w, h), polygon_mask(tl[j], w, h)
            u = (pm | tm).sum()
            v = float((pm & tm).sum() / u) if u else 0.0
            ious.append(v)
            ious_by_source.setdefault(pl[i].get("mask_source", "box"), []).append(v)
            sv = (pl[i].get("truth") or {}).get("screen_visible")
            tsv = truth_screen_visible(tl[j], tim.get("camera", "cam1"))
            if sv is not None and tsv is not None:
                n["face_filled"] += 1
                n["face_agree"] += int(sv == tsv)
            lot = p_brand.get(pl[i]["category_id"])
            if lot is not None:
                right = lot == t_brand[tl[j]["category_id"]]
                n["lot_label_right" if right else "lot_label_wrong"] += 1
                pred = pl[i].get("pred") or {}
                if pred.get("brand") is not None and pred.get("brand") != lot:
                    n["flag_on_right" if right else "flag_on_wrong"] += 1
    n["recall"] = n["found"] / n["truth"] if n["truth"] else float("nan")
    n["recall_visible"] = n["found_visible"] / n["truth_visible"] if n["truth_visible"] else float("nan")
    n["precision"] = n["found"] / n["proposals"] if n["proposals"] else float("nan")
    n["polygon_iou_mean"] = float(np.mean(ious)) if ious else float("nan")
    n["polygon_iou_median"] = float(np.median(ious)) if ious else float("nan")
    n["polygon_iou_over_0.7"] = float(np.mean([v >= 0.7 for v in ious])) if ious else float("nan")
    n["by_source"] = {k: {"n": len(v), "iou_mean": float(np.mean(v))} for k, v in ious_by_source.items()}
    n["face_agreement"] = n["face_agree"] / n["face_filled"] if n["face_filled"] else float("nan")
    return n
