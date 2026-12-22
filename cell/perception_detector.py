"""Perception from detector boxes plus depth (PLAN-v2 Area 3 steps 1 and 2).

A box from the phone detector says where a phone is in the image; the depth image
says which pixels inside the box are the phone: the ones that stand above the
box's own border (the table, or whatever lies round the phone). Those pixels go
through the same face geometry as the mask path (cell.perception_vision:
plane fit, footprint centre, long-axis yaw, extents, face height at the centre,
tilt), so the sorting loop sees the same Detection records whether the mask came
from the simulator, a segmentation head or a box.

Two things the mask path took from the simulator are decided here without truth:
- covered ("something lies on it"): inside the box, the points higher than the
  fitted face by more than 3 mm cover more than 3 percent of the box; or the
  visible face is too small to be a whole phone (partly hidden).
- the box's own pixels when the depth cannot split them: a D435 at 1.6 m has about
  11 mm of per-pixel noise, more than a phone is thick, so when the border ring's
  depth spread says the depth is that noisy the mask comes from colour instead
  (pixels unlike the border ring's median colour), and the plane fit averages the
  noisy depth over the whole face.

Boxes come from a BoxSource: UltralyticsBoxes runs the model in process (needs
torch and ultralytics, so the gputest venv), JsonBoxes reads boxes that
detect-boxes-v1.py wrote, so the Isaac side never needs torch. This module imports
in both venvs: ultralytics is imported lazily and USD is not needed.
"""
from __future__ import annotations

import logging

_WARNED_OVERSIZE = False       # the oversize-check skip is logged once per process
import json
import math
import os
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Protocol, Sequence, Tuple

import cv2
import numpy as np

from cell import geometry as G
from cell.perception import Detection, Perception
from cell.perception_cloud import CloudSettings, face_is_oversize, split_points
from cell.perception_vision import CameraModel, face_geometry, fit_plane

# A whole phone's top face is at least this big (m^2): 0.75 of the smallest catalogue phone,
# the iPhone 4 at 115 x 59 mm. A visible face smaller than this is a partly hidden phone.
MIN_FACE_AREA = 0.75 * 0.1152 * 0.0586


@dataclass
class Box:
    x0: float
    y0: float
    x1: float
    y1: float
    conf: float = 1.0
    label: str = "phone"

    def clipped(self, w: int, h: int) -> Tuple[int, int, int, int]:
        """Integer pixel bounds [u0, u1) x [v0, v1) inside a w x h image."""
        u0, v0 = max(0, int(math.floor(self.x0))), max(0, int(math.floor(self.y0)))
        u1, v1 = min(w, int(math.ceil(self.x1)) + 1), min(h, int(math.ceil(self.y1)) + 1)
        return u0, u1, v0, v1

    def area(self) -> float:
        return max(0.0, self.x1 - self.x0) * max(0.0, self.y1 - self.y0)

    def as_list(self) -> list:
        return [float(self.x0), float(self.y0), float(self.x1), float(self.y1), float(self.conf), str(self.label)]

    @classmethod
    def from_list(cls, row: Sequence) -> "Box":
        return cls(float(row[0]), float(row[1]), float(row[2]), float(row[3]),
                   float(row[4]) if len(row) > 4 else 1.0, str(row[5]) if len(row) > 5 else "phone")


class BoxSource(Protocol):
    def boxes(self, rgb: Optional[np.ndarray], key: Optional[str] = None) -> List[Box]:
        """Detector boxes on an RGB image (H, W, 3, uint8); `key` names the frame for sources
        that hold precomputed boxes."""
        ...


class UltralyticsBoxes:
    """Boxes from an Ultralytics YOLO checkpoint, run in process (torch and ultralytics
    needed, so ~/env_gputest). The same call viam/sim_vision/vision_yolo.py makes."""

    def __init__(self, weights: str, conf: float = 0.25, imgsz: int = 1280, device: str = "0"):
        from ultralytics import YOLO      # lazy: the Isaac venv has no ultralytics
        import torch
        self.conf, self.imgsz = conf, imgsz
        self.device = device if device == "cpu" or torch.cuda.is_available() else "cpu"
        self.model = YOLO(weights)
        self.model.predict(np.zeros((64, 64, 3), dtype=np.uint8), imgsz=64, device=self.device, verbose=False)
        self.calls = 0

    def boxes(self, rgb: np.ndarray, key: Optional[str] = None) -> List[Box]:
        res = self.model.predict(rgb, imgsz=self.imgsz, conf=self.conf, device=self.device, verbose=False)[0]
        self.calls += 1
        out = []
        for b, c, s in zip(res.boxes.xyxy.cpu().numpy(), res.boxes.cls.cpu().numpy(), res.boxes.conf.cpu().numpy()):
            out.append(Box(*(float(v) for v in b), float(s), str(self.model.names[int(c)])))
        return out


class JsonBoxes:
    """Boxes precomputed by detect-boxes-v1.py: {"weights":..., "conf":..., "boxes": {key: [[x0,y0,x1,y1,conf,label],...]}}
    keyed by the image's file name in the dataset."""

    def __init__(self, path: str):
        with open(path) as fh:
            data = json.load(fh)
        self.meta = {k: v for k, v in data.items() if k != "boxes"}
        self.table: Dict[str, List[Box]] = {k: [Box.from_list(r) for r in rows] for k, rows in data["boxes"].items()}

    def boxes(self, rgb: Optional[np.ndarray] = None, key: Optional[str] = None) -> List[Box]:
        if key not in self.table:
            raise KeyError(f"no boxes for {key!r}")
        return list(self.table[key])

    @staticmethod
    def write(path: str, boxes_by_key: Dict[str, List[Box]], **meta):
        with open(path, "w") as fh:
            json.dump(dict(meta, boxes={k: [b.as_list() for b in v] for k, v in boxes_by_key.items()}), fh)


GPUTEST_PYTHON = os.path.expanduser("~/env_gputest/bin/python")


class SubprocessBoxes:
    """Boxes from the detector running in another process (cell.detector_worker in the
    gputest venv, which has ultralytics; the Isaac venv does not and is left alone). One
    frame in, one JSON of boxes out, over pipes: about 3 MB per 1280x720 frame, a few
    milliseconds on top of the model's own 40 ms. The worker is started on the first call
    and stopped by close() or when this object goes away."""

    def __init__(self, weights: str, conf: float = 0.25, imgsz: int = 1280, device: str = "0",
                 python: str = GPUTEST_PYTHON, fake: bool = False, cwd: Optional[str] = None):
        self.weights, self.conf, self.imgsz, self.device = weights, conf, imgsz, device
        self.python, self.fake = python, fake
        self.cwd = cwd or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        self.proc = None
        self.names: List[str] = []
        self.worker_device = ""
        self.calls, self.ms_total, self.last_ms = 0, 0.0, 0.0

    def start(self):
        import subprocess
        from cell.detector_worker import LENGTH, HEADER  # noqa: F401
        cmd = [self.python, "-m", "cell.detector_worker", "--weights", self.weights, "--conf", str(self.conf),
               "--imgsz", str(self.imgsz), "--device", str(self.device)] + (["--fake"] if self.fake else [])
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, cwd=self.cwd)
        hello = self._read()
        if not hello.get("ready"):
            raise RuntimeError(f"detector worker did not start: {hello}")
        self.names, self.worker_device = list(hello.get("names", [])), str(hello.get("device", ""))
        return self

    def _read(self) -> dict:
        from cell.detector_worker import LENGTH, _read_exact
        n, = LENGTH.unpack(_read_exact(self.proc.stdout, LENGTH.size))
        return json.loads(_read_exact(self.proc.stdout, n))

    def boxes(self, rgb: np.ndarray, key: Optional[str] = None) -> List[Box]:
        from cell.detector_worker import HEADER
        if self.proc is None:
            self.start()
        img = np.ascontiguousarray(np.asarray(rgb)[:, :, :3], dtype=np.uint8)
        h, w, c = img.shape
        self.proc.stdin.write(HEADER.pack(h, w, c))
        self.proc.stdin.write(img.tobytes())
        self.proc.stdin.flush()
        reply = self._read()
        self.calls += 1
        self.last_ms = float(reply.get("ms", 0.0))
        self.ms_total += self.last_ms
        return [Box.from_list(r) for r in reply["boxes"]]

    def close(self):
        if self.proc is not None:
            from cell.detector_worker import HEADER
            try:
                self.proc.stdin.write(HEADER.pack(0, 0, 0)); self.proc.stdin.flush()
                self.proc.wait(timeout=10)
            except Exception:
                self.proc.kill()
            self.proc = None

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass


# ----- the depth split ----------------------------------------------------------------
def ring_pixels(h: int, w: int, width: int = 1) -> np.ndarray:
    """Boolean (h, w): the outer `width` pixels of a box region."""
    ring = np.ones((h, w), dtype=bool)
    if h > 2 * width and w > 2 * width:
        ring[width:-width, width:-width] = False
    return ring


def border_height(z: np.ndarray, valid: np.ndarray, width: int = 1, quantile: float = 25.0):
    """The box's border height: the lower quartile of the border ring's world heights (the
    median when the ring is all table; the lower quartile still reads the table when part of
    the ring crosses a neighbouring phone, since nothing sits below the table). nan with no
    usable ring."""
    ring = ring_pixels(*z.shape, width=width) & valid
    vals = z[ring]
    if len(vals) < 4:
        return float("nan")
    return float(np.percentile(vals, quantile))


def noise_sigma(z: np.ndarray, valid: np.ndarray) -> float:
    """Per-pixel height noise of a depth image region, from the differences of horizontally
    adjacent valid pixels (robust: 1.4826 MAD / sqrt 2). Exact depth gives a fraction of a
    millimetre (the slope of tilted faces); a D435 at 1.6 m about 11 mm. nan with too few pairs."""
    pair = valid[:, 1:] & valid[:, :-1]
    if pair.sum() < 10:
        return float("nan")
    d = (z[:, 1:] - z[:, :-1])[pair]
    return float(1.4826 * np.median(np.abs(d - np.median(d))) / math.sqrt(2.0))


def depth_split(z: np.ndarray, valid: np.ndarray, lift: float = 0.004):
    """The mask of pixels standing more than `lift` above the box's border height. Returns
    (mask, border_z); the mask is empty when the border is unusable."""
    border_z = border_height(z, valid)
    if not np.isfinite(border_z):
        return np.zeros_like(valid), border_z
    return valid & (z > border_z + lift), border_z


def colour_split(rgb_box: np.ndarray, min_distance: float = 30.0):
    """Pixels whose colour is unlike the border ring's median colour: the phone against a plain
    table. The threshold is the larger of `min_distance` (0..255 scale, Euclidean in RGB) and
    four times the ring's own colour spread, so a textured or shaded table does not count."""
    ring = ring_pixels(*rgb_box.shape[:2])
    px = rgb_box.astype(float)
    ref = np.median(px[ring], axis=0)
    dist = np.linalg.norm(px - ref, axis=-1)
    ring_spread = 1.4826 * np.median(np.abs(dist[ring] - np.median(dist[ring])))
    return dist > max(min_distance, 4.0 * ring_spread)


def components(mask: np.ndarray):
    """8-connected components of a boolean mask as (labels, areas) with areas[0] the background."""
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
    return labels, stats[:, cv2.CC_STAT_AREA]


def largest_component(mask: np.ndarray) -> np.ndarray:
    """The largest 8-connected component of a boolean mask (the mask itself when empty)."""
    if not mask.any():
        return mask
    labels, areas = components(mask)
    if len(areas) <= 2:
        return mask
    return labels == 1 + int(np.argmax(areas[1:]))


def main_components(mask: np.ndarray, keep_fraction: float = 0.25) -> np.ndarray:
    """The largest component and every other one at least `keep_fraction` of its size: the
    pieces of one phone's face cut in two by a phone lying across it stay, a neighbour's
    corner caught in the box goes."""
    if not mask.any():
        return mask
    labels, areas = components(mask)
    if len(areas) <= 2:
        return mask
    big = areas[1:].max()
    keep = [i + 1 for i, a in enumerate(areas[1:]) if a >= keep_fraction * big]
    return np.isin(labels, keep)


def convex_hull_mask(mask: np.ndarray, dilate_px: int = 3) -> np.ndarray:
    """Filled convex hull of a mask's pixels, dilated a little: the phone's whole outline,
    including the part another phone hides."""
    ys, xs = np.nonzero(mask)
    if len(xs) < 3:
        return mask.copy()
    hull = cv2.convexHull(np.column_stack([xs, ys]).astype(np.int32))
    out = np.zeros(mask.shape, dtype=np.uint8)
    cv2.fillConvexPoly(out, hull, 1)
    if dilate_px > 0:
        out = cv2.dilate(out, np.ones((2 * dilate_px + 1, 2 * dilate_px + 1), dtype=np.uint8))
    return out.astype(bool)


def sides_touched(mask: np.ndarray, margin_px: int = 3) -> int:
    """How many of the box's four sides the mask comes within `margin_px` of. The phone the
    detector drew the box round touches all four (its outline is the box); a neighbour caught
    in a corner touches two, a phone lying across it the two it crosses."""
    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        return 0
    h, w = mask.shape
    return int(xs.min() <= margin_px) + int(ys.min() <= margin_px) + int(xs.max() >= w - 1 - margin_px) + int(ys.max() >= h - 1 - margin_px)


def bbox_fill(mask: np.ndarray) -> float:
    """How much of the box the mask's own bounding box spans (0..1): the phone the detector
    drew the box round fills it; a neighbour caught in a corner does not."""
    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        return 0.0
    h, w = mask.shape
    return float((xs.max() - xs.min() + 1) * (ys.max() - ys.min() + 1)) / float(h * w)


def robust_plane(pts: np.ndarray, tol: float, iters: int = 120, seed: int = 0):
    """The plane most of the points lie on: RANSAC over point triples, then least squares on
    the inliers within `tol`. Returns (centroid, unit normal with z >= 0, inlier mask)."""
    n = len(pts)
    if n < 20:
        c, nrm = fit_plane(pts)
        return c, nrm, np.ones(n, dtype=bool)
    rng = np.random.default_rng(seed)
    best_inliers = None
    for _ in range(iters):
        i = rng.choice(n, 3, replace=False)
        p0, p1, p2 = pts[i]
        nrm = np.cross(p1 - p0, p2 - p0)
        norm = np.linalg.norm(nrm)
        if norm < 1e-12:
            continue
        nrm /= norm
        inl = np.abs((pts - p0) @ nrm) < tol
        if best_inliers is None or inl.sum() > best_inliers.sum():
            best_inliers = inl
    if best_inliers is None or best_inliers.sum() < 3:
        c, nrm = fit_plane(pts)
        return c, nrm, np.ones(n, dtype=bool)
    c, nrm = fit_plane(pts[best_inliers])
    inl = np.abs((pts - c) @ nrm) < tol
    if inl.sum() >= 3:
        c, nrm = fit_plane(pts[inl])
    return c, nrm, inl


def planar_sets(pts_all: np.ndarray, cand: np.ndarray, tol: float, min_pixels: int, max_sets: int = 4):
    """Sequential RANSAC over the candidate pixels of a box: the largest plane, then the largest
    among what is left, until a set would be smaller than min_pixels or a tenth of the
    candidates. Returns [(mask, centroid, normal)] largest first."""
    remaining = cand.copy()
    n_cand = int(cand.sum())
    sets = []
    flat = pts_all.reshape(-1, 3)
    for _ in range(max_sets):
        idx = np.flatnonzero(remaining)
        if len(idx) < max(min_pixels, 0.1 * n_cand):
            break
        c, n, inl = robust_plane(flat[idx], tol)
        if inl.sum() < min_pixels:
            break
        inliers = np.zeros(cand.shape, dtype=bool)
        inliers.flat[idx[inl]] = True
        remaining &= ~inliers
        # A plane's inliers also pick up stray pixels on other surfaces that happen to lie
        # within tol of it (phone edges, a coplanar corner): the set is its main contiguous
        # pieces; its extent (every piece that is not a speck) is what the detector's box spans.
        mask = main_components(inliers)
        if mask.sum() >= min_pixels:
            c, n = fit_plane(flat[mask.ravel()])
            sets.append((mask, c, n, main_components(inliers, 0.05)))
    return sets


def trimmed_plane(pts: np.ndarray, passes: int = 2, k: float = 2.5, seed_window: float = 0.05):
    """Least-squares plane with the far residuals dropped: for depth too noisy for RANSAC's
    millimetre tolerance, where the plane is the average over the whole face. The first fit
    is seeded with the points within `seed_window` of the median height, so a tall object in
    the box (a tool, the arm) cannot pull the plane before the trimming starts. Returns
    (centroid, unit normal, inlier mask)."""
    keep = np.abs(pts[:, 2] - np.median(pts[:, 2])) < seed_window
    if keep.sum() < 20:
        keep = np.ones(len(pts), dtype=bool)
    c, nrm = fit_plane(pts[keep])
    for _ in range(passes):
        if keep.sum() < 20:
            break
        c, nrm = fit_plane(pts[keep])
        res = (pts - c) @ nrm
        s = 1.4826 * np.median(np.abs(res[keep] - np.median(res[keep])))
        if s <= 0:
            break
        keep = np.abs(res) < k * s
    return c, nrm, keep


def box_mean(values: np.ndarray, valid: np.ndarray, size: int = 15) -> np.ndarray:
    """Mean of `values` over a size x size window counting valid pixels only (nan where none)."""
    k = (size, size)
    num = cv2.blur(np.where(valid, values, 0.0), k)
    den = cv2.blur(valid.astype(float), k)
    with np.errstate(invalid="ignore", divide="ignore"):
        return np.where(den > 0, num / den, np.nan)


# ----- the perception --------------------------------------------------------------------
class DetectorPerception(Perception):
    """Phones from detector boxes and a depth image. `boxes` is a BoxSource; `frames` is a
    callable returning (rgb, depth_m, CameraModel, key) for the live path (RigFrames in
    Isaac, a Viam camera later); find_phones_in takes the arrays directly for saved frames.

    Clean depth (per-pixel noise under `lift` / 2, so exact sim depth or a D405 at the hover):
    the pixels standing `lift` above the box's border height are the candidates; sequential
    RANSAC splits them into contiguous planar sets (the phone, a neighbour caught in the box,
    a phone lying on it). A box's phone is its highest substantial set (at least a quarter of
    the largest set and spanning half the box) that no other box has already claimed: boxes
    are resolved top phone first, each claiming its face pixels, so the part of a top phone
    that crosses a lower phone's box is left to the top phone's own box and the lower box
    settles on the lower phone; a box whose every set is claimed is a duplicate and dropped.
    The face goes through face_geometry; "covered" is the valid pixels higher than the face
    plane by more than `cover_height` inside the face's convex hull (its whole outline,
    hidden part included) over more than `cover_fraction` of the box, or a visible face
    smaller than `min_face_area` (partly hidden).

    Noisy depth (a D435 at 1.6 m, about 11 mm per pixel): no pixel can be told from the table
    by height, so the mask comes from colour (unlike the border ring's median colour; the box
    interior when even that fails), the plane is the trimmed least-squares average over the
    face, and the covered test runs on a 15 x 15 window mean of the height above the plane
    with the step raised to `noise_fraction` of the noise. mask= forces "depth", "colour" or
    "box" instead of "auto"; noisy_mask= says what "auto" falls back to on noisy depth
    ("colour", the default, or "box": the box interior, which gives the centre to 2 mm but no
    yaw; results/area-3-perception.md).

    noisy_policy "locate" (for the sorting loop at real-camera noise): a detection built on
    noisy depth carries only what the overhead can be trusted for at that noise, the centre
    and a height for the pick rank; its tilt is reported 0 and covered False, so the wrist
    camera at the hover decides both (WristDepthRefiner). "full" (default) reports the noisy
    tilt and covered verdict as computed. `keep(det)` drops detections it returns False for
    (the pickup area is known; the arm and the drop zones in the view are not phones to pick).
    `brand_classifier` (cell.brand.BrandClassifier) scores each detection's box crop.

    cloud_fallback (Area 3 step 5): a face bigger than any catalogue phone (two touching
    coplanar phones in one planar set, or one detector box round two phones) goes through
    cell.perception_cloud.split_points on the box's own pixels; when that gives two or more
    candidates each becomes a detection (paths box{i}.0, box{i}.1, ...) through the same
    geometry and covered test. On noisy depth the colour mask is trusted and only the
    rectangle test cuts it."""

    def __init__(self, boxes: BoxSource, frames: Optional[Callable] = None, table_z: float = 0.0,
                 min_pixels: int = 150, lift: float = 0.004, plane_tol: float = 0.003,
                 cover_height: float = 0.003, cover_fraction: float = 0.03,
                 min_face_area: float = MIN_FACE_AREA, mask: str = "auto", noise_fraction: float = 0.6,
                 hull_dilate_px: int = 3, claim_overlap: float = 0.5, noisy_mask: str = "colour",
                 noisy_policy: str = "full", keep: Optional[Callable] = None, brand_classifier=None,
                 max_above_border: float = 0.08, max_height: float = 0.10, max_box_scale: float = 8.0,
                 cloud_fallback: bool = True, cloud_settings: Optional[CloudSettings] = None):
        self.boxes, self.frames, self.table_z = boxes, frames, table_z
        self.cloud_fallback, self.cloud_settings = cloud_fallback, cloud_settings or CloudSettings()
        self.cloud_splits, self.cloud_ms = 0, 0.0
        self.min_pixels, self.lift, self.plane_tol = min_pixels, lift, plane_tol
        self.cover_height, self.cover_fraction, self.min_face_area = cover_height, cover_fraction, min_face_area
        self.mask_mode, self.noise_fraction = mask, noise_fraction
        self.hull_dilate_px, self.claim_overlap = hull_dilate_px, claim_overlap
        self.noisy_mask, self.noisy_policy, self.keep = noisy_mask, noisy_policy, keep
        self.brand_classifier = brand_classifier
        self.max_above_border = max_above_border    # noisy masks: nothing this far above the box's border is the box's phone
        # Not a phone, so it claims no pixels and makes no detection: a planar set higher than
        # max_height above the table (the arm or the tool in the view), or a box more than
        # max_box_scale times a phone's footprint at table height (a box drawn round the arm).
        self.max_height, self.max_box_scale = max_height, max_box_scale
        self.last: List[dict] = []          # one record per box of the last frame, for diagnostics
        self.last_capture = None
        self.frames_seen, self.noisy_boxes, self.dropped = 0, 0, 0

    def find_phones(self) -> List[Detection]:
        if self.frames is None:
            raise RuntimeError("DetectorPerception needs a frame source for find_phones(); use find_phones_in for saved frames")
        rgb, depth, camera, key = self.frames()
        self.last_capture = (rgb, depth, camera, key)
        dets = self.find_phones_in(rgb, depth, camera, key)
        meta = getattr(self.frames, "last_meta", None)      # a real frame source's (cell/frames_real.py, issue #135)
        if meta:
            for d in dets:
                d.stamp(meta)
        return dets

    def find_phones_in(self, rgb: np.ndarray, depth_m: np.ndarray, camera: CameraModel, key: Optional[str] = None) -> List[Detection]:
        dets = self._detect(rgb, depth_m, camera, key)
        self.frames_seen += 1
        self.noisy_boxes += sum(1 for r in self.last if r.get("noisy"))
        if self.keep is not None:
            kept = [d for d in dets if self.keep(d)]
            self.dropped += len(dets) - len(kept)
            dets = kept
        if self.brand_classifier is not None and dets and rgb is not None:
            from cell.perception_vision import brand_from_crops
            by_path = {d.path: b for r in self.last for d, b in zip(r.get("dets", []), r.get("boxes", []))}
            boxes = []
            for d in dets:
                b = by_path[d.path]
                boxes.append((b.x0, b.y0, b.x1 - b.x0, b.y1 - b.y0))
            brand_from_crops(self.brand_classifier, np.asarray(rgb), dets, boxes, key or "cam")
        return dets

    def _detect(self, rgb: np.ndarray, depth_m: np.ndarray, camera: CameraModel, key: Optional[str] = None) -> List[Detection]:
        depth = np.asarray(depth_m, dtype=float)
        H, W = depth.shape[:2]
        self.last = [self._prepare(i, box, rgb, depth, camera) for i, box in enumerate(self.boxes.boxes(rgb, key))]
        # top phone first: a box's highest set, then the bigger one
        order = sorted((r for r in self.last if r["sets"]), key=lambda r: (r["sets"][0]["z"], r["sets"][0]["area"]), reverse=True)
        claimed = np.zeros((H, W), dtype=bool)
        dets: Dict[int, List[Detection]] = {}
        for rec in order:
            u0, u1, v0, v1 = rec["region"]
            taken = claimed[v0:v1, u0:u1]
            free = [s for s in rec["sets"] if (s["mask"] & taken).sum() < self.claim_overlap * s["area"]]
            if free and free[0] is rec["sets"][0]:
                chosen = free[0]
            else:
                # The best set belongs to a box already resolved (a phone lying across this one, or a
                # second box on the same phone). A set that still reaches three sides of the box is
                # this box's own phone under it; anything less and the box is a duplicate.
                chosen = next((s for s in free if s.get("sides", 4) >= 3), None)
            if chosen is None:
                rec["reason"] = "duplicate"
                continue
            found, claim = self._finish(rec, chosen, key)
            claimed[v0:v1, u0:u1] |= claim
            if found:
                dets[rec["index"]] = found
        return [d for i in sorted(dets) for d in dets[i]]

    def _prepare(self, i, box, rgb, depth, camera) -> dict:
        """Everything about one box that does not depend on the other boxes: its region, world
        points, noise level, mask mode and candidate planar sets (highest first)."""
        H, W = depth.shape[:2]
        rec = {"index": i, "box": box, "kept": False, "mode": None, "pixels": 0, "reason": "", "sets": []}
        u0, u1, v0, v1 = box.clipped(W, H)
        rec["region"] = (u0, u1, v0, v1)
        if u1 - u0 < 4 or v1 - v0 < 4:
            rec["reason"] = "tiny box"
            return rec
        try:
            scale = camera.f / max(float(camera.position()[2]) - self.table_z, 0.1)      # px per m at table height
            if (u1 - u0) * (v1 - v0) > self.max_box_scale * G.PHONE_SIZE[0] * G.PHONE_SIZE[1] * scale * scale:
                rec["reason"] = "box too big"
                return rec
        except Exception as exc:                 # a camera model without a pose: no size check
            global _WARNED_OVERSIZE
            if not _WARNED_OVERSIZE:
                _WARNED_OVERSIZE = True
                logging.getLogger(__name__).warning("oversize box check skipped (%s: %s); further skips are not logged",
                                                    type(exc).__name__, exc)
        d = depth[v0:v1, u0:u1]
        valid = np.isfinite(d) & (d > 0.01)
        if valid.sum() < self.min_pixels:
            rec["reason"] = "no depth"
            return rec
        vv, uu = np.mgrid[v0:v1, u0:u1]
        pts_all = camera.pixels_to_world(uu, vv, np.where(valid, d, 1.0))     # (h, w, 3)
        sigma = noise_sigma(pts_all[..., 2], valid)
        noisy = not np.isfinite(sigma) or sigma > self.lift / 2
        mode = self.mask_mode
        if mode == "auto":
            mode = self.noisy_mask if noisy else "depth"
        rec.update(pts_all=pts_all, valid=valid, sigma=sigma, noisy=noisy, mode=mode, rgb=rgb)
        if mode == "depth":
            cand, border_z = depth_split(pts_all[..., 2], valid, self.lift)
            rec["border_z"] = border_z
            raw = planar_sets(pts_all, cand, self.plane_tol, self.min_pixels) if cand.sum() >= self.min_pixels else []
            sets = [{"mask": m, "c": c, "n": n, "area": int(m.sum()), "fill": bbox_fill(ext), "extent": ext,
                     "z": float(np.median(pts_all[m][:, 2]))} for m, c, n, ext in raw]
            sets = [s_ for s_ in sets if s_["z"] - self.table_z < self.max_height]      # the arm is not a phone
            # substantial: at least a quarter of the largest set, spanning at least half the box
            if sets:
                biggest = max(s["area"] for s in sets)
                sets = [s for s in sets if s["area"] >= max(self.min_pixels, 0.25 * biggest) and s["fill"] >= 0.5]
            # The phone the box was drawn round reaches all four sides of the box (its outline is
            # the box, a detector box being loose by a few percent); a phone lying across it
            # reaches the two sides it crosses. Then the higher, then the bigger.
            margin = max(3, int(0.08 * min(valid.shape)))
            for s_ in sets:
                s_["sides"] = sides_touched(s_["extent"], margin)
            sets.sort(key=lambda s: (s["sides"], s["z"], s["area"]), reverse=True)
        else:
            mask, plane, fill, plane_mask = self._split_by_colour(rgb[v0:v1, u0:u1], pts_all, valid, mode == "box")
            sets = [] if plane is None else [{"mask": mask, "c": plane[0], "n": plane[1], "area": int(mask.sum()),
                                              "fill": fill, "z": float(np.median(pts_all[mask][:, 2])), "plane_mask": plane_mask}]
            sets = [s_ for s_ in sets if s_["z"] - self.table_z < self.max_height]
        rec["sets"] = sets
        rec["sets_fill_z"] = [(s.get("sides"), round(s["fill"], 2), round(s["z"] * 1000, 1), s["area"]) for s in sets]
        if not sets:
            rec["reason"] = "too few pixels"
        return rec

    def _split_by_colour(self, rgb_box, pts_all, valid, force_box=False):
        """The noisy-depth mask of a box: by colour, or the box interior. Returns (mask, plane or
        None, fill, plane_mask): plane_mask is the subset the trimmed plane was fitted on."""
        # Nothing standing more than max_above_border over the box's border height belongs to
        # the box's phone: the arm or the tool over the pile, a phone could not be that high.
        z = pts_all[..., 2]
        border_z = border_height(z, valid)
        usable = valid & (z < border_z + self.max_above_border) if np.isfinite(border_z) else valid
        mask = np.zeros(valid.shape, dtype=bool)
        if not force_box:
            mask = largest_component(colour_split(rgb_box) & usable)
        fill = bbox_fill(mask)
        if force_box or mask.sum() < self.min_pixels or fill < 0.5:
            # the phone's colour is the table's: take the box interior, which gives the centre and
            # the height but not the yaw
            mask = usable.copy()
            h, w = mask.shape
            sv, su = max(1, h // 10), max(1, w // 10)
            mask[:sv], mask[-sv:], mask[:, :su], mask[:, -su:] = False, False, False, False
            fill = -1.0
        if mask.sum() < self.min_pixels:
            return mask, None, fill, mask
        c, n, inl = trimmed_plane(pts_all[mask])
        plane_mask = np.zeros(valid.shape, dtype=bool)
        plane_mask[mask] = inl
        return mask, (c, n), fill, plane_mask

    def _finish(self, rec, chosen, key):
        """The Detections for a box once its face set is chosen, and the mask of pixels the box
        claims. One detection through face geometry and the covered test; or, when that face is
        bigger than any phone and the cloud fallback is on, the point-cloud split of the face's
        pixels: the biggest piece is the box's phone (its face now without the others' pixels),
        and another piece becomes a detection of its own only when no other detector box covers
        it (the detector drew one box round two phones); a piece another box covers is that
        box's phone and is left to it, unclaimed."""
        rec.update(pixels=int(chosen["mask"].sum()), fill=chosen["fill"])
        det = self._detection(rec, chosen["mask"], chosen.get("plane_mask"), key, "")
        if det is None:
            return [], chosen["mask"]
        rec["det"], rec["dets"], rec["boxes"] = det, [det], [rec["box"]]
        # The fallback runs on clean depth only: at D435 noise the mask is a colour mask with no
        # height to split by, and cutting it by the rectangle test alone made things worse
        # (results/area-3-perception.md step 5: false boxes 18 to 69 on dataset-val20).
        if not self.cloud_fallback or rec["noisy"] or not face_is_oversize(det.length, det.width, self.cloud_settings):
            return [det], chosen["mask"]
        u0, u1, v0, v1 = rec["region"]
        rgb = rec.get("rgb")
        res = split_points(rec["pts_all"], rec["valid"] & chosen["mask"], None if rgb is None else rgb[v0:v1, u0:u1],
                           self.table_z, self.cloud_settings, rec["sigma"], trust_mask=bool(rec["noisy"]))
        self.cloud_ms += res.ms
        rec["cloud"] = {"candidates": len(res.candidates), "ms": res.ms, "origins": [c.origin for c in res.candidates],
                        "notes": res.notes, "pieces": 0, "orphans": 0}
        from cell.perception_cloud import PHONE_MIN_AREA, phone_like
        pieces = sorted((c for c in res.candidates if c.area >= 0.5 * PHONE_MIN_AREA), key=lambda c: -c.area)
        rec["cloud"]["pieces"] = len(pieces)
        if len(pieces) < 2:
            return [det], chosen["mask"]
        others = [r["box"] for r in self.last if r is not rec]
        dets, boxes, claim = [], [], np.zeros_like(chosen["mask"])
        for k, cand in enumerate(pieces):
            ys, xs = np.nonzero(cand.mask)
            pbox = Box(u0 + xs.min(), v0 + ys.min(), u0 + xs.max(), v0 + ys.max(), rec["box"].conf, rec["box"].label)
            if k > 0 and (not phone_like(cand.rect_size[0], cand.rect_size[1]) or any(_covers(b, pbox) for b in others)):
                continue              # not a whole phone, or another box's phone: leave it to that box
            d = self._detection(rec, cand.mask & rec["valid"], None, key, f".{len(dets)}")
            if d is None:
                continue
            dets.append(d); boxes.append(rec["box"] if k == 0 else pbox)     # the main piece keeps the detector's box
            claim |= cand.mask
        if not dets:
            return [det], chosen["mask"]
        if len(dets) == 1:
            dets[0].path = det.path                       # the box's one phone, with a trimmed face
        rec["cloud"]["orphans"] = len(dets) - 1
        if len(dets) > 1:
            self.cloud_splits += 1
        rec["det"], rec["dets"], rec["boxes"] = dets[0], dets, boxes
        return dets, claim

    def _detection(self, rec, face_mask, plane_mask, key, suffix) -> Optional[Detection]:
        """One Detection from a face mask inside the box's region: face geometry and the covered test."""
        u0, u1, v0, v1 = rec["region"]
        pts_all, valid = rec["pts_all"], rec["valid"]
        if face_mask.sum() < 20:
            return None
        face_pts = pts_all[face_mask]
        plane_pts = pts_all[plane_mask] if plane_mask is not None and plane_mask.sum() >= 20 else face_pts
        face = face_geometry(face_pts, self.table_z, plane_points=plane_pts)
        # Covered: inside the face's outline (convex hull), valid pixels higher than the face
        # plane by more than cover_height (another phone's edge, a corner lying on this one)
        # over more than cover_fraction of the box; or a visible face too small for a whole phone.
        height = (pts_all - face.plane_centre) @ face.normal
        hull = convex_hull_mask(face_mask, self.hull_dilate_px) & valid & ~face_mask
        if rec["noisy"]:
            step = max(self.cover_height, self.noise_fraction * rec["sigma"])
            smooth = box_mean(height, valid)
            above = hull & np.isfinite(smooth) & (smooth > step)
        else:
            above = hull & (height > self.cover_height)
        n_above = int(above.sum())
        box_px = (u1 - u0) * (v1 - v0)
        face_area = face.length * face.width
        covered = n_above > self.cover_fraction * box_px or face_area < self.min_face_area
        rec.update(kept=True, n_above=n_above, face_area=face_area, covered=bool(covered))
        box = rec["box"]
        label = None if box.label in ("phone", "", None) else box.label
        tilt = float(face.tilt_deg)
        tilt_dir = _tilt_dir(face)
        if rec["noisy"] and self.noisy_policy == "locate":
            # At this noise the overhead's tilt (6 deg mean error) and covered verdict (0.65 right)
            # are not worth acting on: the wrist decides both at the hover. The footprint from a
            # box-interior mask is the box, not the phone: report the standard phone size.
            tilt, covered, tilt_dir = 0.0, False, None
            if rec.get("fill") == -1.0:
                face.length, face.width = G.PHONE_SIZE[0], G.PHONE_SIZE[1]
        det = Detection(
            path=f"{key or 'frame'}:box{rec['index']}{suffix}", model=label, x=float(face.centre[0]), y=float(face.centre[1]),
            z_top=float(face.z_top), z_centre=float(face.z_top - G.PHONE_SIZE[2] / 2), yaw_deg=float(face.yaw_deg),
            face_up=None, length=float(face.length), width=float(face.width), thickness=G.PHONE_SIZE[2],
            tilt_deg=tilt, tilt_dir_deg=tilt_dir, covered=bool(covered), confidence=float(box.conf),
            z_max=float(np.percentile(face_pts[:, 2], 99) - self.table_z))
        return det

    def classify(self, det: Detection) -> Optional[str]:
        return det.model


def _covers(box: Box, piece: Box, fraction: float = 0.5) -> bool:
    """True when `box` holds more than `fraction` of `piece`'s area."""
    ix0, iy0, ix1, iy1 = max(box.x0, piece.x0), max(box.y0, piece.y0), min(box.x1, piece.x1), min(box.y1, piece.y1)
    inter = max(0.0, ix1 - ix0) * max(0.0, iy1 - iy0)
    return piece.area() > 0 and inter / piece.area() > fraction


class RigFrames:
    """Frame source for the live Isaac path: the rig's capture of one camera, as
    (rgb, depth_m, CameraModel, camera_name). `depth_noise` names a cell.depth_noise
    profile ("D435", "D405", "none") applied to the renderer's exact depth before
    perception sees it, so the loop runs at a real camera's noise; the renderer's own
    frame is kept in `last_exact` for scoring."""

    def __init__(self, stage, rig, step, camera_name=G.PILE_CAMERA, hfov_deg=G.OVERHEAD_HFOV_DEG,
                 depth_noise: str = "none", seed: int = 0):
        from cell.perception_vision import rig_path
        self.rig, self.step, self.name = rig, step, camera_name
        self.model = CameraModel(stage, rig_path(rig, camera_name), hfov_deg)
        self.depth_noise = depth_noise
        self.rng = np.random.default_rng(seed)
        self.last_exact = None
        self.last_data = None

    def __call__(self):
        data = self.rig.capture(self.step, [self.name])[self.name]
        self.last_data = data
        rgb = np.ascontiguousarray(np.asarray(data["rgb"])[:, :, :3])
        depth = np.asarray(data["distance_to_image_plane"], dtype=float)
        self.last_exact = depth
        if self.depth_noise not in (None, "none"):
            from cell.depth_noise import realsense_like
            depth = realsense_like(depth, self.depth_noise, self.rng)
        return rgb, depth, self.model, self.name


# ----- evaluation helpers (truth from dataset-v1.py annotations) ---------------------------
def iou(a: Sequence[float], b: Sequence[float]) -> float:
    """IoU of two [x0, y0, x1, y1] boxes."""
    ix0, iy0, ix1, iy1 = max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, ix1 - ix0) * max(0.0, iy1 - iy0)
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0


def match_boxes(pred: List[Sequence[float]], truth: List[Sequence[float]], min_iou: float = 0.5, merged_cover: float = 0.6,
                truth_free: Optional[Sequence[bool]] = None):
    """Greedy one-to-one matching by IoU. Returns (pairs [(pred_i, truth_j)], unmatched truth
    indices, unmatched pred indices, merged pred indices: a matched box that also holds more
    than `merged_cover` of another, unmatched truth box, i.e. two touching phones in one box;
    with `truth_free` (uncovered flags) only free phones count, so a hidden phone's sliver
    inside the box of the phone on it is not a merge)."""
    cand = sorted(((iou(p, t), i, j) for i, p in enumerate(pred) for j, t in enumerate(truth)), reverse=True)
    used_p, used_t, pairs = set(), set(), []
    for s, i, j in cand:
        if s < min_iou:
            break
        if i in used_p or j in used_t:
            continue
        pairs.append((i, j)); used_p.add(i); used_t.add(j)
    lost_t = [j for j in range(len(truth)) if j not in used_t]
    lost_p = [i for i in range(len(pred)) if i not in used_p]
    merged = []
    for i, _ in pairs:
        p = pred[i]
        for j in lost_t:
            if truth_free is not None and not truth_free[j]:
                continue
            t = truth[j]
            ix0, iy0, ix1, iy1 = max(p[0], t[0]), max(p[1], t[1]), min(p[2], t[2]), min(p[3], t[3])
            inter = max(0.0, ix1 - ix0) * max(0.0, iy1 - iy0)
            ta = (t[2] - t[0]) * (t[3] - t[1])
            if ta > 0 and inter / ta > merged_cover:
                merged.append(i)
                break
    return pairs, lost_t, lost_p, merged


# body sizes (mm) of the catalogue models (cell/catalogue.py needs USD to import) for the evaluation scripts
SIZE_MM = {"iphone_4": (115.2, 58.6), "iphone_6": (138.1, 67.0), "iphone_x": (143.6, 70.9), "iphone_11": (150.9, 75.7),
           "galaxy_s2": (125.3, 66.1), "galaxy_s5": (142.0, 72.5), "galaxy_s8": (148.9, 68.1), "galaxy_s20": (151.7, 69.1),
           "nexus_5": (137.9, 69.2), "pixel": (143.8, 69.5), "pixel_3": (145.6, 68.2), "pixel_4a": (144.0, 69.4),
           "droid_razr": (130.7, 68.9), "moto_g": (129.9, 65.9), "moto_g5_plus": (150.2, 74.0), "moto_g_power": (159.9, 75.8),
           "lumia_920": (130.3, 70.8), "htc_one_m8": (146.4, 70.6), "lg_g4": (148.9, 76.1), "oneplus_7t": (160.9, 74.4)}


def polygon_mask(ann: dict, w: int, h: int) -> np.ndarray:
    """A dataset-v1 annotation's segmentation polygons as a boolean (h, w) mask."""
    m = np.zeros((h, w), dtype=np.uint8)
    for seg in ann["segmentation"]:
        cv2.fillPoly(m, [np.round(np.array(seg, dtype=float).reshape(-1, 2)).astype(np.int32)], 1)
    return m.astype(bool)


def visible_fraction(ann: dict, image: dict, cat_name: Dict[int, str]) -> float:
    """The truth's visible mask area over the phone's whole footprint in pixels at its height."""
    L, W = SIZE_MM.get(cat_name.get(ann["category_id"]), (150.0, 75.0))
    cam_z = image["camera_world"][14]
    scale = image["fx"] / max(0.1, cam_z - ann["truth"]["z_top"])
    return ann["area"] / (L * W * 1e-6 * scale * scale)


def touching_truth_pairs(truth: List[dict], image: dict, cat_name: Dict[int, str], touch_px: int = 3,
                         coplanar_m: float = 0.003, visible_min: float = 0.6):
    """The touching cases of Area 3 step 5 in one image: pairs (i, j) of truth phones that are
    uncovered, whole (visible mask at least visible_min of the footprint), at the same height
    (within coplanar_m) and whose masks come within touch_px of each other. Returns (pairs, masks)."""
    w, h = image["width"], image["height"]
    masks = [polygon_mask(a, w, h) for a in truth]
    whole = [visible_fraction(a, image, cat_name) >= visible_min for a in truth]
    k = np.ones((2 * touch_px + 1, 2 * touch_px + 1), dtype=np.uint8)
    dil = [cv2.dilate(m.astype(np.uint8), k).astype(bool) for m in masks]
    pairs = []
    for i in range(len(truth)):
        for j in range(i + 1, len(truth)):
            ti, tj = truth[i]["truth"], truth[j]["truth"]
            if ti["covered"] or tj["covered"] or abs(ti["z_top"] - tj["z_top"]) >= coplanar_m or not (whole[i] and whole[j]):
                continue
            if (dil[i] & masks[j]).any():
                pairs.append((i, j))
    return pairs, masks


def yaw_error_deg(a: float, b: float) -> float:
    """Smallest angle between two long-axis directions (180-degree symmetry)."""
    return abs((a - b + 90.0) % 180.0 - 90.0)


def _tilt_dir(face):
    """The direction the face's outward normal leans (deg about z), None when the face has no normal (issue #21)."""
    n = getattr(face, "normal", None)
    if n is None:
        return None
    from cell.tilt_pick import tilt_of_normal
    return float(tilt_of_normal(n)[1])
