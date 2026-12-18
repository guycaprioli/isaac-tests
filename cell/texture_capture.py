"""Textures for the phone stand-ins photographed off real phones with the D435 (phones-v3.py).

A texture capture (capture-v1.py --texture <model> --face back) is one phone lying on a
plain table under the camera, one face up. The pipeline here turns it into the stand-in's
texture file:

1. find the phone: the detector's box when one is given, else the largest planar region
   standing more than `lift_mm` above the table plane (the table is the largest plane in
   the depth image, by the RANSAC of cell.perception_detector); the region's mask is then
   tightened with the colour difference against the table (the depth edge of a D435 bleeds
   a few pixels, the colour edge does not);
2. fit the phone's plane to the depth points under the mask (robust_plane);
3. the rectangle: the mask's outline cast onto that plane (ray-plane intersection, so no
   per-pixel depth noise enters) and the minimum-area rectangle round it in the plane's
   own millimetres: the phone's length and width, and its four corners back in pixels;
4. rectify: a homography from those corners to a fronto-parallel crop at the stand-in's
   texture size (cell.phones: 512 px along the length, the width in proportion), the top
   end to the right as cell.phones.face_uv expects on both faces, the texture `inset_mm`
   inside the measured outline so no table bleeds in;
5. write it as assets/phones/<model>_real/<face>.png, a sides.png in the back's rail colour,
   and measure.json with the measured size beside the catalogue's.

`synth_capture` builds the same input from a known texture (the generated back or screen
of a catalogue model warped onto a tilted plane, a depth image from the plane geometry with
cell.depth_noise's D435 profile), so the pipeline is tested before any phone is placed
(tests/test_texture_capture.py). numpy, cv2 and PIL only: it imports in ~/env_gputest
(no pxr) and in the Isaac venv.

Frames: camera frame as RealSense gives it, x right, y down, z forward, metres. Plane
normals point at the camera. In-plane axes (e1, e2) are chosen so that (e1, e2) reads like
image (x, y): a fronto-parallel phone gets no mirroring, which is what the texture needs
(the camera sees each face exactly as cell.phones' "viewer outside the face").
"""
from __future__ import annotations

import json
import math
import os
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from cell import phones as P
from cell.perception_detector import colour_split, largest_component, robust_plane
from cell.perception_vision import fit_plane

PHONE_LENGTH_MM = (95.0, 190.0)
PHONE_WIDTH_MM = (45.0, 100.0)
MAX_RANGE_M = 1.5                                  # a phone further than this is not "under the camera"
TABLE_TOL_M = 0.004
PLANE_TOL_M = 0.0025
LIFT_MM = 4.0
MIN_PHONE_PX = 400
TOPS = ("auto", "left", "right", "up", "down")
FACES = ("screen", "back")


@dataclass
class Capture:
    rgb: np.ndarray                                # H x W x 3 uint8
    depth_mm: np.ndarray                           # H x W float, 0 invalid, aligned to rgb
    K: dict                                        # fx, fy, cx, cy of rgb (and the aligned depth)
    meta: dict = field(default_factory=dict)
    folder: str = ""
    cam: str = "cam1"


# ----- loading -----------------------------------------------------------------------

def intrinsics_of(meta: dict, cam: str = "cam1") -> Optional[dict]:
    """fx, fy, cx, cy from a capture's meta.json: capture-v1's `intrinsics[cam]`, or the
    flat keys of the first-light frame."""
    src = (meta.get("intrinsics") or {}).get(cam) or meta
    if all(src.get(k) for k in ("fx", "fy", "cx", "cy")):
        return {k: float(src[k]) for k in ("fx", "fy", "cx", "cy")}
    return None


def load_capture(folder: str, cam: Optional[str] = None) -> Capture:
    """A capture folder: <cam>.png, <cam>-depth.png (16-bit mm) and meta.json (capture-v1.py),
    or colour.png and depth.png (the first-light frame)."""
    names = sorted(os.listdir(folder))
    if cam is None:
        stems = [os.path.splitext(n)[0] for n in names if n.endswith(".png") and not n.endswith("-depth.png")]
        stems = [s for s in stems if s not in ("depth", "sheet")]
        if not stems:
            raise FileNotFoundError(f"no colour frame under {folder}")
        cam = "cam1" if "cam1" in stems else stems[0]
    rgb_path = os.path.join(folder, f"{cam}.png")
    depth_path = os.path.join(folder, f"{cam}-depth.png")
    if cam == "colour" and not os.path.exists(depth_path):
        depth_path = os.path.join(folder, "depth.png")
    bgr = cv2.imread(rgb_path, cv2.IMREAD_COLOR)
    if bgr is None:
        raise FileNotFoundError(rgb_path)
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    d = cv2.imread(depth_path, cv2.IMREAD_UNCHANGED)
    if d is None:
        raise FileNotFoundError(depth_path)
    if d.ndim == 3:
        d = d[..., 0]
    meta = {}
    mp = os.path.join(folder, "meta.json")
    if os.path.exists(mp):
        with open(mp) as fh:
            meta = json.load(fh)
    K = intrinsics_of(meta, cam)
    if K is None:
        raise ValueError(f"no intrinsics for {cam} in {mp}")
    return Capture(rgb, d.astype(float), K, meta, folder, cam)


def save_capture(folder: str, rgb: np.ndarray, depth_mm: np.ndarray, K: dict, meta: Optional[dict] = None, cam: str = "cam1") -> str:
    """Write a capture in capture-v1.py's layout (the synthetic test's input on disk)."""
    os.makedirs(folder, exist_ok=True)
    cv2.imwrite(os.path.join(folder, f"{cam}.png"), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    cv2.imwrite(os.path.join(folder, f"{cam}-depth.png"), np.clip(np.round(depth_mm), 0, 65535).astype(np.uint16))
    m = dict(meta or {})
    m.setdefault("intrinsics", {})[cam] = {k: float(v) for k, v in K.items()}
    m.setdefault("serials", {cam: m.get("serial", "synthetic")})
    with open(os.path.join(folder, "meta.json"), "w") as fh:
        json.dump(m, fh, indent=1)
    return folder


# ----- geometry ------------------------------------------------------------------------

def backproject(depth_mm: np.ndarray, K: dict) -> Tuple[np.ndarray, np.ndarray]:
    """Camera-frame points (H, W, 3) in metres and the valid mask (depth > 0, within range)."""
    h, w = depth_mm.shape
    vv, uu = np.mgrid[0:h, 0:w].astype(float)
    z = depth_mm / 1000.0
    valid = (depth_mm > 0) & (z < MAX_RANGE_M)
    pts = np.dstack([(uu - K["cx"]) * z / K["fx"], (vv - K["cy"]) * z / K["fy"], z])
    return pts, valid


def project(pts: np.ndarray, K: dict) -> np.ndarray:
    pts = np.asarray(pts, dtype=float).reshape(-1, 3)
    z = np.maximum(pts[:, 2], 1e-9)
    return np.column_stack([K["fx"] * pts[:, 0] / z + K["cx"], K["fy"] * pts[:, 1] / z + K["cy"]])


def ray_plane(uv: np.ndarray, K: dict, c: np.ndarray, n: np.ndarray) -> np.ndarray:
    """Where the rays through pixels uv (N, 2) meet the plane (c, n)."""
    uv = np.asarray(uv, dtype=float).reshape(-1, 2)
    rays = np.column_stack([(uv[:, 0] - K["cx"]) / K["fx"], (uv[:, 1] - K["cy"]) / K["fy"], np.ones(len(uv))])
    denom = rays @ n
    denom = np.where(np.abs(denom) < 1e-12, 1e-12, denom)
    t = (c @ n) / denom
    return rays * t[:, None]


def facing_camera(c: np.ndarray, n: np.ndarray) -> np.ndarray:
    """The plane normal pointing at the camera (origin)."""
    return -n if float(c @ n) > 0 else n


def plane_axes(n: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """In-plane unit axes (e1, e2) reading like image (x, y) for a normal that faces the camera."""
    x = np.array([1.0, 0.0, 0.0])
    e1 = x - (x @ n) * n
    if np.linalg.norm(e1) < 1e-6:
        e1 = np.array([0.0, 1.0, 0.0]) - (np.array([0.0, 1.0, 0.0]) @ n) * n
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(e1, n)
    e2 /= np.linalg.norm(e2)
    return e1, e2


def tilt_deg(n: np.ndarray) -> float:
    """Angle between the plane normal and the camera axis."""
    return float(math.degrees(math.acos(max(-1.0, min(1.0, abs(float(n[2])))))))


# ----- finding the phone -----------------------------------------------------------------

def table_plane(pts: np.ndarray, valid: np.ndarray, tol: float = TABLE_TOL_M, max_points: int = 20000, seed: int = 0):
    """The largest plane in the depth image: (centroid, normal facing the camera, inlier fraction)."""
    flat = pts[valid]
    if len(flat) < 100:
        raise ValueError(f"{len(flat)} valid depth points: no table to fit")
    rng = np.random.default_rng(seed)
    sub = flat[rng.choice(len(flat), min(max_points, len(flat)), replace=False)]
    c, n, inl = robust_plane(sub, tol, iters=200, seed=seed)
    return c, facing_camera(c, n), float(inl.mean())


def height_above(pts: np.ndarray, c: np.ndarray, n: np.ndarray) -> np.ndarray:
    """Signed height of points over a plane whose normal faces the camera (positive = nearer)."""
    return (pts - c) @ n


def fill_outline(mask: np.ndarray) -> np.ndarray:
    """The mask's largest external contour filled: a phone is one solid shape (dark logos,
    missing depth pixels and glare inside it are holes, not outline)."""
    contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not contours:
        return mask
    big = max(contours, key=cv2.contourArea)
    out = np.zeros(mask.shape, dtype=np.uint8)
    cv2.drawContours(out, [big], -1, 1, thickness=cv2.FILLED)
    return out.astype(bool)


def rectangle_on_plane(mask: np.ndarray, K: dict, c: np.ndarray, n: np.ndarray) -> Optional[dict]:
    """The minimum-area rectangle round the mask's outline cast onto the plane (c, n).
    Returns corners_mm (4, 2) in the plane frame, corners_px (4, 2), length_mm, width_mm,
    centre (3,) and fill (mask pixels over the rectangle's pixels), or None for a mask too
    small to outline."""
    contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not contours:
        return None
    outline = max(contours, key=cv2.contourArea).reshape(-1, 2).astype(float)
    if len(outline) < 8:
        return None
    e1, e2 = plane_axes(n)
    p3 = ray_plane(outline + 0.5, K, c, n) - c
    ab = np.column_stack([p3 @ e1, p3 @ e2]) * 1000.0                    # plane frame, mm
    (rcx, rcy), (rw, rh), ang = cv2.minAreaRect(ab.astype(np.float32))
    corners_mm = cv2.boxPoints(((rcx, rcy), (rw, rh), ang)).astype(float)
    length, width = (rw, rh) if rw >= rh else (rh, rw)
    corners_3d = c + (corners_mm[:, :1] / 1000.0) * e1 + (corners_mm[:, 1:] / 1000.0) * e2
    corners_px = project(corners_3d, K)
    poly = np.zeros(mask.shape, dtype=np.uint8)
    cv2.fillConvexPoly(poly, np.round(corners_px).astype(np.int32), 1)
    rect_px = max(1, int(poly.sum()))
    centre = c + (rcx / 1000.0) * e1 + (rcy / 1000.0) * e2
    return {"corners_mm": corners_mm, "corners_px": corners_px, "length_mm": float(length), "width_mm": float(width),
            "centre": centre, "fill": float(mask.sum()) / rect_px, "e1": e1, "e2": e2}


def phone_like(length_mm: float, width_mm: float, fill: float) -> bool:
    return (PHONE_LENGTH_MM[0] <= length_mm <= PHONE_LENGTH_MM[1] and PHONE_WIDTH_MM[0] <= width_mm <= PHONE_WIDTH_MM[1]
            and fill >= 0.6)


def depth_candidates(pts: np.ndarray, valid: np.ndarray, table, K: dict, region: Optional[Tuple[int, int, int, int]] = None,
                     lift_mm: float = LIFT_MM, min_px: int = MIN_PHONE_PX) -> List[dict]:
    """Phone-shaped planar regions standing above the table: each with its mask (full image),
    plane and rectangle, largest first. `region` (u0, v0, u1, v1) limits the search."""
    c_t, n_t, _ = table
    above = valid & (height_above(pts, c_t, n_t) > lift_mm / 1000.0)
    if region is not None:
        u0, v0, u1, v1 = region
        lim = np.zeros(above.shape, dtype=bool)
        lim[v0:v1, u0:u1] = True
        above &= lim
    above = cv2.morphologyEx(above.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)).astype(bool)
    n_lab, labels, stats, _ = cv2.connectedComponentsWithStats(above.astype(np.uint8), connectivity=8)
    out = []
    for i in range(1, n_lab):
        if stats[i, cv2.CC_STAT_AREA] < min_px:
            continue
        mask = labels == i
        p = pts[mask]
        c, n, inl = robust_plane(p, PLANE_TOL_M, iters=120)
        n = facing_camera(c, n)
        face = np.zeros(mask.shape, dtype=bool)
        face[mask] = inl
        face = fill_outline(largest_component(face))
        if face.sum() < min_px:
            continue
        rect = rectangle_on_plane(face, K, c, n)
        if rect is None or not phone_like(rect["length_mm"], rect["width_mm"], rect["fill"]):
            continue
        out.append({"mask": face, "c": c, "n": n, "rect": rect, "area_px": int(face.sum()), "source": "depth"})
    out.sort(key=lambda d: -d["area_px"])
    return out


def colour_tighten(rgb: np.ndarray, mask: np.ndarray, pad: float = 0.2, band_px: int = 9) -> Tuple[np.ndarray, bool]:
    """Tighten a depth mask with the colour image: inside the mask's padded box, the pixels
    unlike the box's border (the table), kept within `band_px` of the depth mask's edge
    band; the depth mask stands where the colour cannot tell (a phone the table's colour).
    Returns (mask, tightened)."""
    ys, xs = np.nonzero(mask)
    if len(xs) < 16:
        return mask, False
    h, w = mask.shape
    pw, ph = int(pad * (xs.max() - xs.min() + 1)), int(pad * (ys.max() - ys.min() + 1))
    u0, u1 = max(0, xs.min() - pw), min(w, xs.max() + pw + 1)
    v0, v1 = max(0, ys.min() - ph), min(h, ys.max() + ph + 1)
    box = rgb[v0:v1, u0:u1]
    unlike = colour_split(box)
    kern = np.ones((2 * band_px + 1, 2 * band_px + 1), np.uint8)
    near = cv2.dilate(mask[v0:v1, u0:u1].astype(np.uint8), kern).astype(bool)
    cm = fill_outline(largest_component(unlike & near))
    ratio = cm.sum() / max(1, mask.sum())
    if not (0.8 <= ratio <= 1.3):
        return mask, False
    out = np.zeros(mask.shape, dtype=bool)
    out[v0:v1, u0:u1] = cm
    return out, True


def colour_candidate(rgb: np.ndarray, pts: np.ndarray, valid: np.ndarray, table, K: dict,
                     region: Tuple[int, int, int, int], min_px: int = MIN_PHONE_PX) -> Optional[dict]:
    """A phone from the colour difference against the region's border alone (the depth found
    nothing standing above the table: a thin phone in noisy depth); its plane is the table's
    lifted by a phone's thickness, which is within the depth noise at these ranges."""
    u0, v0, u1, v1 = region
    box = rgb[v0:v1, u0:u1]
    if box.shape[0] < 8 or box.shape[1] < 8:
        return None
    local = fill_outline(largest_component(colour_split(box)))
    if local.sum() < min_px:
        return None
    mask = np.zeros(rgb.shape[:2], dtype=bool)
    mask[v0:v1, u0:u1] = local
    c_t, n_t, _ = table
    under = pts[mask & valid]
    if len(under) >= 50:
        c, n = fit_plane(under)
        n = facing_camera(c, n)
    else:
        c, n = c_t + n_t * 0.008, n_t
    rect = rectangle_on_plane(mask, K, c, n)
    if rect is None or not phone_like(rect["length_mm"], rect["width_mm"], rect["fill"]):
        return None
    return {"mask": mask, "c": c, "n": n, "rect": rect, "area_px": int(mask.sum()), "source": "colour"}


def box_region(box, shape, pad: float = 0.15) -> Tuple[int, int, int, int]:
    """A detector box (x0, y0, x1, y1, ...) padded by `pad` of its size, as (u0, v0, u1, v1)."""
    x0, y0, x1, y1 = (float(v) for v in box[:4])
    pw, ph = pad * (x1 - x0), pad * (y1 - y0)
    h, w = shape[:2]
    return (max(0, int(x0 - pw)), max(0, int(y0 - ph)), min(w, int(math.ceil(x1 + pw))), min(h, int(math.ceil(y1 + ph))))


def box_overlap(mask: np.ndarray, box) -> float:
    """The share of a mask's pixels inside a detector box (x0, y0, x1, y1, ...)."""
    x0, y0, x1, y1 = (float(v) for v in box[:4])
    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        return 0.0
    inside = (xs >= x0) & (xs <= x1) & (ys >= y0) & (ys <= y1)
    return float(inside.mean())


def find_phone(cap: Capture, boxes: Optional[Sequence] = None, lift_mm: float = LIFT_MM, erode_px: int = 1) -> dict:
    """The phone in a texture capture: the phone-shaped planar regions standing above the
    table anywhere in the depth image; with detector boxes, the region that lies mostly in a
    box (the box is a hint, never a crop: a short box must not shorten the phone), else the
    largest; the colour difference inside a box as the fallback when the depth shows nothing
    standing. The mask is then tightened with the colour edge and eroded `erode_px` (the
    pixels half on the table, blurred, are not phone). Returns the candidate dict (mask, c, n,
    rect, source) with the table plane under `table`. Raises LookupError when nothing
    phone-shaped stands within MAX_RANGE_M."""
    pts, valid = backproject(cap.depth_mm, cap.K)
    table = table_plane(pts, valid)
    cands = depth_candidates(pts, valid, table, cap.K, None, lift_mm)
    if not cands and boxes:
        for b in boxes:
            cc = colour_candidate(cap.rgb, pts, valid, table, cap.K, box_region(b, cap.rgb.shape, pad=0.3))
            if cc is not None:
                cands.append(cc)
    if not cands:
        raise LookupError("no phone-shaped planar object above the table within range")
    best = max(cands, key=lambda d: d["area_px"])
    if boxes:
        scored = [(max(box_overlap(d["mask"], b) for b in boxes), d["area_px"], d) for d in cands]
        top_overlap, _, in_box = max(scored, key=lambda t: (t[0], t[1]))
        if top_overlap >= 0.5:
            best = in_box
    if best["source"] == "depth":
        tight, done = colour_tighten(cap.rgb, best["mask"])
        if done:
            if erode_px > 0:
                tight = cv2.erode(tight.astype(np.uint8), np.ones((2 * erode_px + 1, 2 * erode_px + 1), np.uint8)).astype(bool)
            rect = rectangle_on_plane(tight, cap.K, best["c"], best["n"])
            if rect is not None and phone_like(rect["length_mm"], rect["width_mm"], rect["fill"]):
                best = dict(best, mask=tight, rect=rect, source="depth+colour")
    best["table"] = table
    best["n_candidates"] = len(cands)
    return best


# ----- rectifying ------------------------------------------------------------------------

def order_corners(corners_px: np.ndarray, top: str) -> np.ndarray:
    """The four pixel corners in texture order: (0, 0) bottom end on the texture's upper
    edge, (W, 0) top end upper, (W, H) top end lower, (0, H) bottom end lower. `top` says
    which way the phone's top end points in the image (left, right, up, down)."""
    pts = np.asarray(corners_px, dtype=float)
    cen = pts.mean(axis=0)
    d = pts - cen
    # the long axis: the longer of the two edge directions
    e01, e12 = pts[1] - pts[0], pts[2] - pts[1]
    a = e01 if np.linalg.norm(e01) >= np.linalg.norm(e12) else e12
    a = a / np.linalg.norm(a)
    want = {"right": np.array([1.0, 0.0]), "left": np.array([-1.0, 0.0]), "down": np.array([0.0, 1.0]), "up": np.array([0.0, -1.0])}[top]
    if a @ want < 0:
        a = -a
    b = np.array([-a[1], a[0]])                                           # +90 deg in image coordinates: texture y
    sa, sb = d @ a, d @ b
    order = [int(np.argmax(-sa - sb)), int(np.argmax(sa - sb)), int(np.argmax(sa + sb)), int(np.argmax(-sa + sb))]
    if len(set(order)) != 4:
        raise ValueError("degenerate rectangle")
    return pts[order]


def inset_corners(corners_px: np.ndarray, corners_mm: np.ndarray, inset_mm: float, K: dict, c: np.ndarray, n: np.ndarray,
                  e1: np.ndarray, e2: np.ndarray) -> np.ndarray:
    """The rectangle shrunk by inset_mm on every side, in pixels (so the texture stops short
    of the measured edge and the table never bleeds in). Corner order is kept."""
    if inset_mm <= 0:
        return corners_px
    cen = corners_mm.mean(axis=0)
    out = []
    for p in corners_mm:
        v = p - cen
        # move each corner toward the centre by inset along both rectangle axes
        ax = corners_mm[1] - corners_mm[0]
        ay = corners_mm[3] - corners_mm[0]
        ax = ax / max(np.linalg.norm(ax), 1e-9)
        ay = ay / max(np.linalg.norm(ay), 1e-9)
        q = p - np.sign(v @ ax) * inset_mm * ax - np.sign(v @ ay) * inset_mm * ay
        out.append(q)
    out = np.asarray(out)
    corners_3d = c + (out[:, :1] / 1000.0) * e1 + (out[:, 1:] / 1000.0) * e2
    return project(corners_3d, K)


def rectify(rgb: np.ndarray, corners_px: np.ndarray, size: Tuple[int, int]) -> np.ndarray:
    """A fronto-parallel crop (w, h) of the quadrilateral corners_px (texture order)."""
    w, h = size
    dst = np.array([[0, 0], [w, 0], [w, h], [0, h]], dtype=np.float32)
    H = cv2.getPerspectiveTransform(np.asarray(corners_px, dtype=np.float32), dst)
    return cv2.warpPerspective(rgb, H, (w, h), flags=cv2.INTER_LANCZOS4, borderMode=cv2.BORDER_REPLICATE)


def top_end_score(crop: np.ndarray, fraction: float = 0.35) -> float:
    """Edge energy of the right end minus the left end of a rectified crop (0..1 scale of
    the larger): a back's camera bump is the busiest part of the face, so a positive score
    says the top end is on the right."""
    g = cv2.cvtColor(crop, cv2.COLOR_RGB2GRAY).astype(float)
    gx = cv2.Sobel(g, cv2.CV_64F, 1, 0, ksize=3)
    gy = cv2.Sobel(g, cv2.CV_64F, 0, 1, ksize=3)
    mag = np.hypot(gx, gy)
    w = crop.shape[1]
    k = max(1, int(fraction * w))
    left, right = mag[:, :k].mean(), mag[:, -k:].mean()
    return float((right - left) / max(right, left, 1e-9))


def choose_top(rgb: np.ndarray, rect: dict, top: str, size: Tuple[int, int], face: str) -> Tuple[str, float]:
    """The top end's image direction: the one asked for, or for `auto` the end with the bump
    (back) by top_end_score over the two orientations along the long axis; a screen has no
    such cue, so auto takes the protocol's placement (top end to the image right)."""
    if top != "auto":
        return top, float("nan")
    pts = np.asarray(rect["corners_px"])
    e01, e12 = pts[1] - pts[0], pts[2] - pts[1]
    a = e01 if np.linalg.norm(e01) >= np.linalg.norm(e12) else e12
    first = "right" if abs(a[0]) >= abs(a[1]) else "down"
    if face != "back":
        return first, float("nan")
    crop = rectify(rgb, order_corners(pts, first), size)
    s = top_end_score(crop)
    opposite = {"right": "left", "left": "right", "down": "up", "up": "down"}
    return (first if s >= 0 else opposite[first]), s


def extract_texture(cap: Capture, model, face: str, boxes: Optional[Sequence] = None, top: str = "auto",
                    lift_mm: float = LIFT_MM, inset_mm: float = 1.0) -> Tuple[np.ndarray, dict]:
    """The whole pipeline for one capture: (texture crop RGB at the model's texture size, info).
    `model` is a PhoneModel or a name, or None for a phone outside the catalogue (the crop is
    then sized from the measured rectangle)."""
    if face not in FACES:
        raise ValueError(f"face must be one of {FACES}")
    if top not in TOPS:
        raise ValueError(f"top must be one of {TOPS}")
    found = find_phone(cap, boxes, lift_mm)
    rect = found["rect"]
    L, W = rect["length_mm"], rect["width_mm"]
    pm = P.get_model(model) if model is not None and not isinstance(model, P.PhoneModel) else model
    if pm is not None:
        size = P._texture_size(pm)
        cat_L, cat_W = pm.size_mm[0], pm.size_mm[1]
    else:
        size = (P.TEXTURE_LONG_EDGE, max(8, int(round(P.TEXTURE_LONG_EDGE * W / L))))
        cat_L = cat_W = None
    top_dir, score = choose_top(cap.rgb, rect, top, size, face)
    ordered = order_corners(rect["corners_px"], top_dir)
    # the same ordering on the plane-frame corners, for the inset
    idx = [int(np.argmin(np.linalg.norm(rect["corners_px"] - q, axis=1))) for q in ordered]
    corners_mm = rect["corners_mm"][idx]
    inner = inset_corners(ordered, corners_mm, inset_mm, cap.K, found["c"], found["n"], rect["e1"], rect["e2"])
    crop = rectify(cap.rgb, inner, size)
    dist = float(np.linalg.norm(rect["centre"]))
    info = {"model": getattr(pm, "name", None), "face": face, "length_mm": round(L, 2), "width_mm": round(W, 2),
            "catalogue_length_mm": cat_L, "catalogue_width_mm": cat_W,
            "diff_length_mm": None if cat_L is None else round(L - cat_L, 2),
            "diff_width_mm": None if cat_W is None else round(W - cat_W, 2),
            "distance_m": round(dist, 4), "tilt_deg": round(tilt_deg(found["n"]), 2),
            "table_tilt_deg": round(tilt_deg(found["table"][1]), 2), "table_inliers": round(found["table"][2], 3),
            "source_px_per_mm": round(cap.K["fx"] / (dist * 1000.0), 3), "texture_px_per_mm": round(size[0] / (cat_L or L), 3),
            "mask_source": found["source"], "mask_px": int(found["mask"].sum()), "rect_fill": round(rect["fill"], 3),
            "top": top_dir, "top_score": None if not np.isfinite(score) else round(score, 3),
            "corners_px": np.round(ordered, 1).tolist(), "inset_mm": inset_mm, "texture_size": list(size),
            "candidates": found["n_candidates"], "boxes": [list(map(float, b[:5])) for b in (boxes or [])],
            "capture": cap.folder, "time": time.strftime("%Y-%m-%dT%H:%M:%S")}
    return crop, info


# ----- writing the asset's files -------------------------------------------------------------

def rail_colour(back_crop: np.ndarray, band: float = 0.05) -> Tuple[float, float, float]:
    """The body colour read off a back texture's border band (RGB 0..1): what the sides band
    is drawn in. The median over the band, so a logo or bump inside does not count."""
    h, w = back_crop.shape[:2]
    bw, bh = max(1, int(band * w)), max(1, int(band * h))
    ring = np.ones((h, w), dtype=bool)
    ring[bh:h - bh, bw:w - bw] = False
    med = np.median(back_crop[ring].reshape(-1, 3), axis=0)
    return tuple(float(v) / 255.0 for v in med)


def write_texture(model, face: str, crop: np.ndarray, info: dict, asset_dir=None) -> Dict[str, str]:
    """Write the crop as assets/phones/<model>_real/<face>.png, for a back also sides.png in
    its rail colour, and merge `info` into measure.json there (one entry per face). A model
    outside the catalogue (a PhoneModel from generic_model) gets its model.json written too.
    Returns the paths written."""
    pm = P.get_model(model, asset_dir)
    d = P.real_dir(pm, asset_dir)
    d.mkdir(parents=True, exist_ok=True)
    out = {}
    tex = d / f"{face}.png"
    cv2.imwrite(str(tex), cv2.cvtColor(np.ascontiguousarray(crop), cv2.COLOR_RGB2BGR))
    out[face] = str(tex)
    if face == "back":
        colour = rail_colour(crop)
        out["sides"] = str(P.sides_texture(pm, colour, d / "sides.png"))
        info = dict(info, rail_colour=[round(c, 4) for c in colour])
    mp = d / "measure.json"
    measure = {}
    if mp.exists():
        with open(mp) as fh:
            measure = json.load(fh)
    measure[face] = info
    with open(mp, "w") as fh:
        json.dump(measure, fh, indent=1)
    out["measure"] = str(mp)
    if P.load_real_model(pm.name, asset_dir) is None and pm.name not in P.MODEL_BY_NAME:
        from cell import catalogue
        if pm.name not in catalogue.CATALOGUE_BY_NAME:
            out["model"] = str(P.save_real_model(pm, asset_dir))
    usd = d / "phone.usda"
    if usd.exists():                                   # a stale asset would keep the old texture list
        usd.unlink()
    return out


# ----- the synthetic test input ----------------------------------------------------------------

def default_intrinsics(width: int = 1280, height: int = 720) -> dict:
    """The real D435's colour intrinsics at 1280 x 720 (results/hardware-log.md)."""
    return {"fx": 910.69 * width / 1280, "fy": 911.0 * height / 720, "cx": 624.97 * width / 1280, "cy": 364.58 * height / 720}


def synth_capture(texture: np.ndarray, size_mm: Tuple[float, float, float], K: Optional[dict] = None,
                  image_size: Tuple[int, int] = (1280, 720), distance_m: float = 0.42, tilt_deg_: float = 12.0,
                  tilt_axis_deg: float = 30.0, yaw_deg: float = 25.0, offset_m: Tuple[float, float] = (0.03, -0.02),
                  noise: str = "D435", seed: int = 0, table_rgb: Tuple[int, int, int] = (128, 124, 116),
                  blur_px: float = 0.8, pixel_noise: float = 2.0) -> Tuple[Capture, dict]:
    """"Photograph" a texture lying on a table: the texture (H x W x 3, the top end on its
    right as cell.phones draws it) is a rectangle of size_mm (L, W, T) on a plane at
    distance_m, tilted tilt_deg_ about an in-plane axis at tilt_axis_deg, its length axis
    yawed yaw_deg in the plane (0 = image right); the table is the parallel plane T below it.
    The depth image is the exact ray-plane depth with cell.depth_noise's `noise` profile; the
    colour image a perspective warp of the texture over a shaded, noisy table, blurred a
    little. Returns (Capture, truth) with truth's corners_px in texture order, the top end's
    image direction, length and width."""
    from cell.depth_noise import realsense_like
    rng = np.random.default_rng(seed)
    K = K or default_intrinsics(*image_size)
    w, h = image_size
    L, W, T = (float(v) / 1000.0 for v in size_mm)
    # plane: normal from facing straight at the camera, tilted about an in-plane axis
    phi = math.radians(tilt_axis_deg)
    axis = np.array([math.cos(phi), math.sin(phi), 0.0])
    n = _rotate(np.array([0.0, 0.0, -1.0]), axis, math.radians(tilt_deg_))
    c = np.array([offset_m[0], offset_m[1], distance_m])
    e1, e2 = plane_axes(n)
    th = math.radians(yaw_deg)
    a = math.cos(th) * e1 + math.sin(th) * e2                            # the length axis (toward the top end)
    b = np.cross(a, n)                                                     # the width axis, (a, b) like image (x, y)
    b /= np.linalg.norm(b)
    corners_3d = np.array([c - a * L / 2 - b * W / 2, c + a * L / 2 - b * W / 2, c + a * L / 2 + b * W / 2, c - a * L / 2 + b * W / 2])
    corners_px = project(corners_3d, K)
    # colour: the texture warped in over a table
    th_, tw_ = texture.shape[:2]
    src = np.array([[0, 0], [tw_, 0], [tw_, th_], [0, th_]], dtype=np.float32)
    Hm = cv2.getPerspectiveTransform(src, corners_px.astype(np.float32))
    yy, xx = np.mgrid[0:h, 0:w].astype(float)
    shade = 1.0 + 0.08 * (xx / w - 0.5) - 0.06 * (yy / h - 0.5)
    table = np.clip(np.array(table_rgb, dtype=float)[None, None, :] * shade[..., None] + rng.normal(0, 3.0, (h, w, 3)), 0, 255)
    warped = cv2.warpPerspective(texture, Hm, (w, h), flags=cv2.INTER_LINEAR)
    inside = np.zeros((h, w), dtype=np.uint8)
    cv2.fillConvexPoly(inside, np.round(corners_px).astype(np.int32), 1)
    rgb = np.where(inside[..., None] > 0, warped.astype(float), table)
    if blur_px > 0:
        rgb = cv2.GaussianBlur(rgb, (0, 0), blur_px)
    rgb = np.clip(rgb + rng.normal(0, pixel_noise, rgb.shape), 0, 255).astype(np.uint8)
    # depth: ray-plane with the phone plane inside the outline, the table plane elsewhere
    uv = np.column_stack([xx.ravel() + 0.5, yy.ravel() + 0.5])
    z_phone = ray_plane(uv, K, c, n)[:, 2].reshape(h, w)
    z_table = ray_plane(uv, K, c - n * T, n)[:, 2].reshape(h, w)
    depth_m = np.where(inside > 0, z_phone, z_table)
    depth_m = realsense_like(depth_m, noise, rng) if noise not in (None, "none") else depth_m
    depth_mm = np.where(depth_m > 0, np.round(depth_m * 1000.0), 0.0)
    top_vec = corners_px[1] - corners_px[0]
    top = ("right" if top_vec[0] > 0 else "left") if abs(top_vec[0]) >= abs(top_vec[1]) else ("down" if top_vec[1] > 0 else "up")
    truth = {"corners_px": corners_px, "top": top, "length_mm": L * 1000, "width_mm": W * 1000, "c": c, "n": n,
             "distance_m": float(np.linalg.norm(c)), "tilt_deg": tilt_deg(n)}
    meta = {"kind": "texture", "synthetic": True, "serial": "synthetic", "noise": noise, "truth": {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in truth.items()}}
    return Capture(rgb, depth_mm, dict(K), meta, "", "cam1"), truth


def _rotate(v: np.ndarray, axis: np.ndarray, angle: float) -> np.ndarray:
    axis = axis / np.linalg.norm(axis)
    return v * math.cos(angle) + np.cross(axis, v) * math.sin(angle) + axis * (axis @ v) * (1 - math.cos(angle))


def texture_error(recovered: np.ndarray, original: np.ndarray, margin: float = 0.03) -> dict:
    """How far a recovered texture is from the original: mean absolute difference (0..255)
    over the RGB pixels, the grey correlation, and the same for the recovered crop turned
    180 deg (so a wrong top end shows as the flipped error being the smaller). A margin of
    the edges is left out (the inset and the edge blur live there)."""
    h, w = original.shape[:2]
    rec = cv2.resize(recovered, (w, h), interpolation=cv2.INTER_AREA)
    mh, mw = int(margin * h), int(margin * w)
    o = original[mh:h - mh, mw:w - mw].astype(float)
    r = rec[mh:h - mh, mw:w - mw].astype(float)
    f = rec[::-1, ::-1][mh:h - mh, mw:w - mw].astype(float)

    def corr(x, y):
        gx, gy = x.mean(axis=2).ravel(), y.mean(axis=2).ravel()
        return float(np.corrcoef(gx, gy)[0, 1]) if gx.std() > 0 and gy.std() > 0 else 0.0

    return {"mae": float(np.abs(o - r).mean()), "corr": corr(o, r),
            "mae_flipped": float(np.abs(o - f).mean()), "corr_flipped": corr(o, f)}
