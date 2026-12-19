"""Point-cloud clustering: the fallback for touching phones (PLAN-v2 Area 3 step 5).

Two phones lying flat against each other at the same height are one planar set to the
depth split in cell.perception_detector (results/area-3-perception.md: nine of the ten
uncovered phones more than 3 mm off had a face larger than any phone). This module takes
the overhead frame's points (depth plus intrinsics plus the camera pose, the cloud
cell.perception_vision already builds), drops the table and splits what stands on it
into phone candidates:

(a) a height grid in the table plane at phone scale (5 mm cells; a cell's height is the
    median of its pixels, so an edge cell reads the phone or the table, never a blend) and
    connected components over the cells that stand above the table;
(b) inside a component, a cut where the height steps by more than `dh_tol` between
    neighbouring cells (a phone lying on another) or the surface normal turns by more than
    `normal_tol_deg` (a tilted phone against a flat one; the normals are smoothed inside the
    height components so a step does not bleed into them): neighbours that disagree are not
    joined, so the components come apart there. Pieces of one phone that this cuts apart (a
    camera bump, a quantisation step) are merged back when their union is phone-sized,
    rectangular and coplanar;
(c) a rectangle test: a candidate whose footprint is more than `max_area_scale` times the
    largest catalogue phone, longer or wider than any phone, or whose rectangularity (area
    over its minimum-area bounding rectangle) is poor, is split. First as two planes (RANSAC
    on the cell heights: a phone resting on another at the same height, where the heights
    blend and the normals turn gradually), else along the best separating line. Two convex
    shapes that touch without overlapping always have a separating line along the contact,
    so the line is searched over orientations and offsets and scored by how rectangular the
    two sides become, whether they are phone-sized, and the height and colour seams across
    it (two different-coloured phones give a strong colour seam; it is used after geometry).
    The line is then refined at pixel level. Each side is tested again (up to four pieces).

Finally every pixel standing above the table in or next to a candidate's cells goes to the
candidate whose (trimmed least-squares) face plane it lies on, so a 5 mm cell on an edge or
a border does not carry a neighbour's pixels. Each candidate is a pixel mask that goes
through the same face_geometry as the mask and box paths, so centre, yaw and height come out
the same way. DetectorPerception calls split_points on the face pixels of a box whose face is
oversize (on noisy depth with the colour mask trusted: only the rectangle test then);
cloud_detections runs a whole frame. Plain numpy, cv2 (minAreaRect) and scipy (connected
components); no Open3D.
"""
from __future__ import annotations

import logging
import math
import time
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

from cell import geometry as G
from cell.perception import Detection
from cell.perception_vision import CameraModel, face_geometry

# Catalogue limits (m): read from cell.catalogue when USD is importable, else these figures
# (the Moto G Power 159.9 x 75.8 is the biggest footprint, the OnePlus 7T the longest at
# 160.9, the LG G4 the widest at 76.1, the iPhone 4 the smallest at 115.2 x 58.6).
PHONE_MAX_AREA = 0.1599 * 0.0758
PHONE_MAX_LENGTH = 0.1609
PHONE_MAX_WIDTH = 0.0761
PHONE_MIN_AREA = 0.1152 * 0.0586
PHONE_MIN_WIDTH = 0.0586
PHONE_MIN_LENGTH = 0.1152
try:                                                   # pragma: no cover - needs USD
    from cell import catalogue as _C
    _sizes = [m.size_m for m in _C.CATALOGUE]
    PHONE_MAX_AREA = max(a * b for a, b, _ in _sizes)
    PHONE_MAX_LENGTH = max(a for a, _, _ in _sizes)
    PHONE_MAX_WIDTH = max(b for _, b, _ in _sizes)
    PHONE_MIN_AREA = min(a * b for a, b, _ in _sizes)
    PHONE_MIN_WIDTH = min(b for _, b, _ in _sizes)
    PHONE_MIN_LENGTH = min(a for a, _, _ in _sizes)
except Exception as _exc:
    logging.getLogger(__name__).warning("perception_cloud: catalogue size limits not read (%s: %s); "
                                        "using the written-in phone sizes", type(_exc).__name__, _exc)


@dataclass
class CloudSettings:
    cell: float = 0.005                 # grid cell in the table plane (m); a phone is about 30 x 15 cells
    lift: float = 0.004                 # a cell stands on the table when its mean height is above this (m)
    dh_tol: float = 0.003               # neighbouring cells more than this apart in height are not joined (m)
    normal_tol_deg: float = 8.0         # neighbouring cells whose normals differ by more are not joined (0: off)
    max_height: float = 0.10            # cells higher than this are not phones (the arm)
    min_area: float = 4e-4              # a candidate under 4 cm2 is a speck or a sliver
    max_area_scale: float = 1.3         # oversize: footprint over this times the largest phone
    dim_scale: float = 1.12             # oversize: longer or wider than any phone by this factor
    min_rectangularity: float = 0.80    # poor: footprint area over its bounding rectangle under this
    min_gain: float = 0.06              # a cut on a poor (not oversize) candidate must raise rectangularity by this
    min_side_area: float = 0.5 * PHONE_MIN_AREA    # a side of a cut below this is a sliver (allowed only off an oversize candidate)
    min_side_width: float = 0.8 * PHONE_MIN_WIDTH  # a side of a cut narrower than this is a strip, not a phone: no such cut
    merge_rectangularity: float = 0.85  # two adjacent pieces whose union is this rectangular, phone-sized and coplanar are one phone
    merge_plane_tol: float = 0.0025     # coplanar: the smaller piece's cells within this of the bigger piece's plane (median, m)
    angle_step_deg: float = 5.0         # seam orientations tried, plus the bounding rectangle's own axes
    phone_like_weight: float = 0.3      # score for a cut whose sides are phone-sized (long and short within the catalogue, 10 percent loose)
    max_cut_cells: int = 2400           # a candidate with more cells than this (about six phones) is reported oversize, not cut
    colour_scale: float = 60.0          # a colour seam of this many RGB units (0..255) counts as a full seam
    max_depth: int = 2                  # cuts are tried on the sides again this many times (up to 4 pieces)
    plane_tol: float = 0.0015           # RANSAC plane tolerance on the cell heights for the plane split (m)
    plane_min_fraction: float = 0.05    # a plane split needs both planes to hold at least this share of the cells (and 8 cells)
    refine_mm: float = 1.0              # pixel-level seam refinement step (mm) within one cell of the cell cut
    noisy_sigma: float = 0.002          # above this per-pixel height noise the normal test is off and lift grows
    prior_weight: float = 0.3           # score for a cut that leaves the side holding prior_xy centred on it (the wrist split: the overhead's aim)
    prior_flat: float = 0.005           # full score while the side's centre is within this (m) of the prior along the cut's normal (the aim's own error) ...
    prior_reach: float = 0.03           # ... falling to nothing at this distance, so the prior settles a cut only when the geometry does not


@dataclass
class Candidate:
    """A phone candidate: its pixel mask (region-local), footprint figures and how it came about."""
    mask: np.ndarray
    area: float                         # footprint area (m2), from the cells
    rect_size: Tuple[float, float]      # minimum-area rectangle (long, short) in m
    rect_angle_deg: float
    rectangularity: float
    z: float                            # median height of the face above the table (m)
    origin: str = "component"           # "component", "cut:colour", "cut:height", "cut:geometry"
    oversize: bool = False


@dataclass
class SplitResult:
    candidates: List[Candidate]
    ms: float
    noisy: bool = False
    grid_cells: int = 0
    components: int = 0
    cuts: int = 0
    notes: List[str] = field(default_factory=list)


# ----- the height grid -------------------------------------------------------------------
class HeightGrid:
    """Points in the table plane binned into square cells: per cell the mean height above
    the table, the mean colour, the pixel count, and the list of pixels, so a label on the
    cells maps back to a pixel mask."""

    def __init__(self, xy: np.ndarray, h: np.ndarray, pix: np.ndarray, cell: float, rgb: Optional[np.ndarray] = None,
                 n_pixels: Optional[int] = None):
        self.cell = cell
        self.xy = np.asarray(xy, dtype=float)
        self.row_of_pixel = np.full(int(n_pixels if n_pixels is not None else pix.max() + 1), -1, dtype=int)
        self.row_of_pixel[pix] = np.arange(len(pix))
        self.x0, self.y0 = float(xy[:, 0].min()), float(xy[:, 1].min())
        ix = np.floor((xy[:, 0] - self.x0) / cell).astype(int)
        iy = np.floor((xy[:, 1] - self.y0) / cell).astype(int)
        self.nx, self.ny = int(ix.max()) + 1, int(iy.max()) + 1
        self.cell_of_pixel = iy * self.nx + ix                     # per point, its cell id
        n = self.nx * self.ny
        self.count = np.bincount(self.cell_of_pixel, minlength=n).astype(float)
        with np.errstate(invalid="ignore", divide="ignore"):
            self.h_mean = np.bincount(self.cell_of_pixel, weights=h, minlength=n) / self.count
        # the cell's height is the median of its pixels: a cell on a phone's edge reads the phone
        # when most of its pixels are phone, the table otherwise, never something in between
        order = np.lexsort((h, self.cell_of_pixel))
        cid, hs = self.cell_of_pixel[order], np.asarray(h, dtype=float)[order]
        starts = np.flatnonzero(np.r_[True, cid[1:] != cid[:-1]])
        counts = np.diff(np.r_[starts, len(cid)])
        self.h = np.full(n, np.nan)
        self.h[cid[starts]] = hs[starts + counts // 2]
        self.rgb = None
        if rgb is not None:
            with np.errstate(invalid="ignore", divide="ignore"):
                self.rgb = np.stack([np.bincount(self.cell_of_pixel, weights=rgb[:, k].astype(float), minlength=n) / self.count
                                     for k in range(3)], axis=1)
        self.pix = pix                                                # pixel flat indices, aligned with xy

    def centres(self, cells: np.ndarray) -> np.ndarray:
        """World xy of the centres of these cell ids, (n, 2)."""
        iy, ix = np.divmod(cells, self.nx)
        return np.column_stack([self.x0 + (ix + 0.5) * self.cell, self.y0 + (iy + 0.5) * self.cell])

    def pixels_of(self, cells: np.ndarray) -> np.ndarray:
        """Flat pixel indices of the points in these cells."""
        sel = np.isin(self.cell_of_pixel, cells)
        return self.pix[sel]

    def xy_of_pixels(self, pix: np.ndarray) -> np.ndarray:
        """World xy of these flat pixel indices, (n, 2)."""
        return self.xy[self.row_of_pixel[pix]]

    def neighbours(self, occupied: np.ndarray):
        """Pairs (a, b) of occupied cell ids that are 4-neighbours."""
        occ = occupied.reshape(self.ny, self.nx)
        ids = np.arange(self.nx * self.ny).reshape(self.ny, self.nx)
        right = occ[:, :-1] & occ[:, 1:]
        down = occ[:-1, :] & occ[1:, :]
        a = np.concatenate([ids[:, :-1][right], ids[:-1, :][down]])
        b = np.concatenate([ids[:, 1:][right], ids[1:, :][down]])
        return a, b

    def normals(self, labels: np.ndarray) -> np.ndarray:
        """Unit normal per cell from the gradient of the height smoothed (3 x 3) over the cells
        with the same label, so a step between two phones does not bleed into either face's
        normal; (n, 3), z up, [0, 0, 1] for unlabelled cells (label < 0)."""
        out = np.tile(np.array([0.0, 0.0, 1.0]), (self.nx * self.ny, 1))
        L = labels.reshape(self.ny, self.nx)
        Hg = self.h.reshape(self.ny, self.nx)
        k = np.ones((3, 3))
        for lab in np.unique(labels[labels >= 0]):
            ys, xs = np.nonzero(L == lab)
            y0, y1, x0, x1 = ys.min(), ys.max() + 1, xs.min(), xs.max() + 1
            m = (L[y0:y1, x0:x1] == lab)
            H = np.where(m, Hg[y0:y1, x0:x1], np.nan)
            v = np.where(m, H, 0.0); w = m.astype(float)
            num = cv2.filter2D(v, -1, k, borderType=cv2.BORDER_CONSTANT); den = cv2.filter2D(w, -1, k, borderType=cv2.BORDER_CONSTANT)
            with np.errstate(invalid="ignore", divide="ignore"):
                S = np.where(m & (den > 0), num / den, np.nan)
            gx = _masked_gradient(S, axis=1) / self.cell
            gy = _masked_gradient(S, axis=0) / self.cell
            n = np.stack([-gx, -gy, np.ones_like(gx)], axis=-1)
            n /= np.linalg.norm(n, axis=-1, keepdims=True)
            ids = (np.arange(y0, y1)[:, None] * self.nx + np.arange(x0, x1)[None, :])[m]
            out[ids] = n[m]
        return out


def _masked_gradient(S: np.ndarray, axis: int) -> np.ndarray:
    """Central difference where both neighbours are finite, one-sided where one is, 0 otherwise."""
    fwd = np.roll(S, -1, axis=axis); bwd = np.roll(S, 1, axis=axis)
    if axis == 1:
        fwd[:, -1] = np.nan; bwd[:, 0] = np.nan
    else:
        fwd[-1, :] = np.nan; bwd[0, :] = np.nan
    both = np.isfinite(fwd) & np.isfinite(bwd)
    g = np.where(both, (fwd - bwd) / 2.0, np.where(np.isfinite(fwd), fwd - S, np.where(np.isfinite(bwd), S - bwd, 0.0)))
    return np.where(np.isfinite(g), g, 0.0)


# ----- rectangles ------------------------------------------------------------------------
def min_rect(xy: np.ndarray, pad: float = 0.0):
    """Minimum-area bounding rectangle of points (n, 2) in m: ((long, short), angle_deg of the long
    side, area). `pad` is added to both sides (a cell's width when the points are cell centres)."""
    if len(xy) < 3:
        return (pad, pad), 0.0, pad * pad
    (cx, cy), (w, h), ang = cv2.minAreaRect(xy.astype(np.float32))
    w, h = w + pad, h + pad
    if w < h:
        w, h, ang = h, w, ang + 90.0
    return (float(w), float(h)), float(ang % 180.0), float(w * h)


def rectangularity(area: float, rect_area: float) -> float:
    return float(area / rect_area) if rect_area > 0 else 0.0


# ----- the split -------------------------------------------------------------------------
def region_points(depth: np.ndarray, camera: CameraModel, region: Optional[Tuple[int, int, int, int]] = None,
                  table_z: float = 0.0, pixel_mask: Optional[np.ndarray] = None):
    """World points of a frame region: (pts (h, w, 3), valid (h, w), region)."""
    H, W = depth.shape[:2]
    u0, u1, v0, v1 = region if region is not None else (0, W, 0, H)
    u0, u1, v0, v1 = max(0, min(u0, W)), max(0, min(u1, W)), max(0, min(v0, H)), max(0, min(v1, H))
    u1, v1 = max(u0, u1), max(v0, v1)                  # a region off the frame is empty, not negative
    d = np.asarray(depth[v0:v1, u0:u1], dtype=float)
    valid = np.isfinite(d) & (d > 0.01)
    if pixel_mask is not None:
        valid &= pixel_mask
    vv, uu = np.mgrid[v0:v1, u0:u1]
    pts = camera.pixels_to_world(uu, vv, np.where(valid, d, 1.0))
    return pts, valid, (u0, u1, v0, v1)


def split_region(depth: np.ndarray, camera: CameraModel, rgb: Optional[np.ndarray] = None,
                 region: Optional[Tuple[int, int, int, int]] = None, table_z: float = 0.0,
                 pixel_mask: Optional[np.ndarray] = None, settings: Optional[CloudSettings] = None,
                 sigma: Optional[float] = None, trust_mask: bool = False, prior_xy=None) -> SplitResult:
    """Phone candidates in a region of a frame (pixel bounds [u0, u1) x [v0, v1), the whole
    frame when None). `pixel_mask` (region-local) restricts the points considered, e.g. a
    box's face set. `rgb` is the colour image (H, W, 3) for the colour seam. `sigma` is the
    per-pixel height noise when the caller knows it (cell.perception_detector.noise_sigma).
    `prior_xy` is a world point believed to be a phone's centre (the overhead's aim at the
    wrist): a cut that leaves the piece holding it centred on it scores higher, so two like
    phones with no seam cue are parted at the aimed phone's edge rather than at the middle of
    the visible union (which a neighbour clipped by the frame edge gets wrong).
    Returns candidates with region-local pixel masks."""
    pts, valid, (u0, u1, v0, v1) = region_points(depth, camera, region, table_z, pixel_mask)
    rgb_region = None if rgb is None else np.asarray(rgb)[v0:v1, u0:u1, :3]
    return split_points(pts, valid, rgb_region, table_z, settings, sigma, trust_mask, prior_xy)


def split_points(pts: np.ndarray, valid: np.ndarray, rgb_region: Optional[np.ndarray] = None, table_z: float = 0.0,
                 settings: Optional[CloudSettings] = None, sigma: Optional[float] = None, trust_mask: bool = False,
                 prior_xy=None) -> SplitResult:
    """split_region on world points already built: `pts` (h, w, 3), `valid` (h, w) the pixels to
    consider, `rgb_region` (h, w, 3) or None. `trust_mask`: the valid pixels are known to be
    phone (a mask from colour on noisy depth), so every cell holding one is occupied and only
    the rectangle test splits them."""
    s = settings or CloudSettings()
    t0 = time.time()
    h_reg, w_reg = valid.shape
    res = SplitResult([], 0.0)
    if valid.sum() < 10:
        res.ms = 1000 * (time.time() - t0)
        return res
    flat = np.flatnonzero(valid)
    P = pts.reshape(-1, 3)[flat]
    h = P[:, 2] - table_z
    colour = None if rgb_region is None else np.asarray(rgb_region)[..., :3].reshape(-1, 3)[flat]
    grid = HeightGrid(P[:, :2], h, flat, s.cell, colour, n_pixels=h_reg * w_reg)
    res.grid_cells = int((grid.count > 0).sum())
    noisy = sigma is not None and np.isfinite(sigma) and sigma > s.noisy_sigma
    lift = s.lift if not noisy else max(s.lift, 0.5 * sigma)
    if trust_mask:
        occupied = (grid.count > 0) & np.isfinite(grid.h) & (grid.h < s.max_height)
        noisy = True                                   # no height or normal test on a trusted mask
    else:
        occupied = (grid.count > 0) & np.isfinite(grid.h) & (grid.h > lift) & (grid.h < s.max_height)
    res.noisy = noisy
    if occupied.sum() < 2:
        res.ms = 1000 * (time.time() - t0)
        return res
    # (b) neighbours joined only when the height agrees (a phone lying on another is a step),
    # then, inside those components, only when the normal agrees too (a tilted phone against
    # a flat one); both tests are off at real-camera noise, where the rectangle test is all
    a, b = grid.neighbours(occupied)
    ncell = grid.nx * grid.ny
    dh_tol = s.dh_tol if not noisy else max(s.dh_tol, 1.5 * (sigma if sigma is not None and np.isfinite(sigma) else 0.0))
    join = np.abs(grid.h[a] - grid.h[b]) < dh_tol if not trust_mask else np.ones(len(a), dtype=bool)
    labels = _label(a[join], b[join], ncell, occupied)
    if not noisy and s.normal_tol_deg > 0:
        n = grid.normals(labels)
        cosang = np.clip((n[a] * n[b]).sum(axis=1), -1.0, 1.0)
        join &= np.degrees(np.arccos(cosang)) < s.normal_tol_deg
        labels = _label(a[join], b[join], ncell, occupied)
    comps = [np.flatnonzero(labels == k) for k in np.unique(labels[occupied])]
    res.components = len(comps)
    # a phone cut in two by its own camera bump or a quantisation step is put back together
    tol = s.merge_plane_tol if not noisy else max(s.merge_plane_tol, 1.5 * (sigma if sigma is not None and np.isfinite(sigma) else 0.0))
    labels, merged = _merge_fragments(grid, labels, a, b, s, tol)
    if merged:
        res.notes.append(f"merged {merged} fragments")
        comps = [np.flatnonzero(labels == k) for k in np.unique(labels[occupied])]
    # (c) the rectangle test and the cut on each component
    for cells in comps:
        if len(cells) * s.cell * s.cell < s.min_area:
            continue
        for cand in _split_candidate(grid, cells, s, depth=0, res=res, prior_xy=prior_xy):
            res.candidates.append(cand)
    res.candidates = [c for c in res.candidates if c.area >= s.min_area]
    # Pixels. A cell is 5 mm, so a cell on a phone's edge holds table pixels and a cell on the
    # border of two candidates holds pixels of both; and the phone pixels in a cell with mostly
    # table were never in any cell set. On clean depth every pixel standing above the table in or
    # next to a candidate's cells goes to the candidate whose face plane it lies on (ties, as
    # between two coplanar phones, keep the cell or cut-line assignment). On noisy depth or a
    # trusted mask the cells' pixels are the candidates' pixels as they stand.
    if not noisy:
        _assign_pixels(grid, res.candidates, P, h, flat, s, lift, occupied)
    for cand in res.candidates:
        m = np.zeros(h_reg * w_reg, dtype=bool)
        m[cand.mask] = True
        cand.mask = m.reshape(h_reg, w_reg)
    res.candidates = [c for c in res.candidates if c.mask.sum() >= 20]
    res.candidates.sort(key=lambda c: (-c.z, -c.area))
    res.ms = 1000 * (time.time() - t0)
    return res


def _label(a: np.ndarray, b: np.ndarray, ncell: int, occupied: np.ndarray) -> np.ndarray:
    """Connected-component label per cell over the joined pairs (a, b); -1 off the occupied cells."""
    from scipy.sparse import coo_matrix                      # lazy: the gputest venv has no scipy and never clusters
    from scipy.sparse.csgraph import connected_components
    adj = coo_matrix((np.ones(len(a)), (a, b)), shape=(ncell, ncell))
    _, labels = connected_components(adj, directed=False)
    return np.where(occupied, labels, -1)


def _robust_plane(xy: np.ndarray, hh: np.ndarray, passes: int = 3, k: float = 3.0, floor: float = 0.0008):
    """Plane h = p0 x + p1 y + p2 by least squares with the far residuals trimmed (k times the
    robust spread, at least `floor`): the pixels on a phone's side faces and the table seen
    through a gap do not pull the face plane."""
    n = len(hh)
    if n < 3:
        return np.array([0.0, 0.0, float(np.median(hh)) if n else 0.0])
    A = np.column_stack([xy, np.ones(n)])
    keep = np.ones(n, dtype=bool)
    p = np.linalg.lstsq(A, hh, rcond=None)[0]
    for _ in range(passes):
        r = A @ p - hh
        spread = 1.4826 * np.median(np.abs(r[keep] - np.median(r[keep])))
        keep = np.abs(r) < max(floor, k * spread)
        if keep.sum() < 3:
            break
        p = np.linalg.lstsq(A[keep], hh[keep], rcond=None)[0]
    return p


def _assign_pixels(grid: HeightGrid, cands: List[Candidate], P: np.ndarray, h: np.ndarray, flat: np.ndarray,
                   s: CloudSettings, lift: float, occupied: np.ndarray, tie: float = 0.001):
    """Every point above the table in a candidate's cells, or in a mostly-table cell next to one
    (a phone's edge pixels, which no cell set held), goes to the candidate (among those owning
    the cell or its 8 neighbours) whose least-squares face plane predicts its height within
    dh_tol; when two planes fit within `tie` of each other the current assignment stands
    (coplanar neighbours, settled by the cut line). Points in occupied cells no candidate owns
    (a dropped speck or sliver) are left alone. Candidates hold flat pixel indices here and are
    updated in place."""
    ncell = grid.nx * grid.ny
    n_c = len(cands)
    if n_c == 0:                    # nothing to assign to (stuck_stack, clean-up hover: argmin of an empty sequence)
        return
    row_of = grid.row_of_pixel
    cur = np.full(len(flat), -1, dtype=int)                 # current candidate per point
    owner = np.full(ncell, -1, dtype=int)
    planes = np.zeros((n_c, 3))
    for k, c in enumerate(cands):
        rows = row_of[c.mask]
        cur[rows] = k
        owner[np.unique(grid.cell_of_pixel[rows])] = k
        planes[k] = _robust_plane(P[rows, :2], h[rows])
    # candidates in reach of each cell: its owner and its 8 neighbours' owners
    reach = np.zeros((ncell, n_c), dtype=bool)
    own_grid = owner.reshape(grid.ny, grid.nx)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            shifted = np.full_like(own_grid, -1)
            ys = slice(max(0, dy), grid.ny + min(0, dy)); yd = slice(max(0, -dy), grid.ny + min(0, -dy))
            xs = slice(max(0, dx), grid.nx + min(0, dx)); xd = slice(max(0, -dx), grid.nx + min(0, -dx))
            shifted[yd, xd] = own_grid[ys, xs]
            flat_sh = shifted.ravel()
            has = flat_sh >= 0
            reach[np.flatnonzero(has), flat_sh[has]] = True
    above = (h > lift) & (h < s.max_height)
    cell_ok = (owner >= 0) | ~occupied                       # a candidate's cell, or a mostly-table cell
    rows = np.flatnonzero(above & cell_ok[grid.cell_of_pixel])
    cells = grid.cell_of_pixel[rows]
    in_reach = reach[cells]                                  # (n_rows, n_c)
    pred = P[rows, :2] @ planes[:, :2].T + planes[:, 2][None, :]
    resid = np.abs(pred - h[rows][:, None])
    resid[~in_reach] = np.inf
    best = np.argmin(resid, axis=1)
    best_res = resid[np.arange(len(rows)), best]
    c0 = cur[rows]
    has_cur = c0 >= 0
    cur_res = np.where(has_cur, resid[np.arange(len(rows)), np.where(has_cur, c0, 0)], np.inf)
    with np.errstate(invalid="ignore"):
        keep_cur = has_cur & np.isfinite(cur_res) & (cur_res - best_res < tie)
    choice = np.where(keep_cur, c0, best)
    choice[~np.isfinite(best_res) | (best_res >= s.dh_tol)] = -1     # on no candidate's plane: a side face, an edge
    new = np.full(len(flat), -1, dtype=int)
    new[rows] = choice
    for k, c in enumerate(cands):
        c.mask = flat[new == k]


def _cells_plane(grid: HeightGrid, cells: np.ndarray):
    """Least-squares plane h = p0 x + p1 y + p2 through these cells' centres and heights."""
    xy = grid.centres(cells)
    A = np.column_stack([xy, np.ones(len(cells))])
    p, *_ = np.linalg.lstsq(A, grid.h[cells], rcond=None)
    return p


def _merge_fragments(grid: HeightGrid, labels: np.ndarray, a: np.ndarray, b: np.ndarray, s: CloudSettings, plane_tol: float):
    """Adjacent components whose union is phone-sized, rectangular (merge_rectangularity) and
    coplanar (the smaller one's cells within plane_tol of the bigger one's plane) are joined:
    one phone's face split by its camera bump, a quantisation step or the normal test on a
    curved edge. Returns (labels, number of merges)."""
    labels = labels.copy()
    merges = 0
    while True:
        la, lb = labels[a], labels[b]
        cross = (la != lb) & (la >= 0) & (lb >= 0)
        if not cross.any():
            break
        pairs = np.unique(np.sort(np.column_stack([la[cross], lb[cross]]), axis=1), axis=0)
        merged = False
        for p, q in pairs:
            cp, cq = np.flatnonzero(labels == p), np.flatnonzero(labels == q)
            if len(cp) < len(cq):
                cp, cq, p, q = cq, cp, q, p
            union = np.concatenate([cp, cq])
            _, area, size, _, r, oversize = _describe(grid, union, s)
            if oversize or r < s.merge_rectangularity:
                continue
            plane = _cells_plane(grid, cp)
            xy = grid.centres(cq)
            resid = grid.h[cq] - (plane[0] * xy[:, 0] + plane[1] * xy[:, 1] + plane[2])
            if np.median(np.abs(resid)) > plane_tol:
                continue
            labels[cq] = p
            merges += 1
            merged = True
            break
        if not merged:
            break
    return labels, merges


def _describe(grid: HeightGrid, cells: np.ndarray, s: CloudSettings):
    xy = grid.centres(cells)
    area = len(cells) * s.cell * s.cell
    (long, short), ang, rect_area = min_rect(xy, pad=s.cell)
    r = rectangularity(area, rect_area)
    oversize = (area > s.max_area_scale * PHONE_MAX_AREA or long > s.dim_scale * PHONE_MAX_LENGTH
                or short > s.dim_scale * PHONE_MAX_WIDTH)
    return xy, area, (long, short), ang, r, oversize


def _split_candidate(grid: HeightGrid, cells: np.ndarray, s: CloudSettings, depth: int, res: SplitResult,
                     origin: str = "component", prior_xy=None) -> List[Candidate]:
    xy, area, size, ang, r, oversize = _describe(grid, cells, s)
    z = float(np.median(grid.h[cells]))
    whole = Candidate(mask=grid.pixels_of(cells), area=area, rect_size=size, rect_angle_deg=ang,
                      rectangularity=r, z=z, origin=origin, oversize=oversize)
    poor = r < s.min_rectangularity
    if depth >= s.max_depth or not (oversize or poor) or len(cells) < 8:
        return [whole]
    if len(cells) > s.max_cut_cells:
        res.notes.append(f"{len(cells)} cells in one candidate: too many to cut")
        return [whole]
    # two faces at different tilts (a phone resting on another at the same height, where the
    # heights blend and the normals turn gradually) come apart as two planes
    planes = plane_split(grid, cells, s) if not res.noisy else None
    if planes is not None:
        res.cuts += 1
        out = []
        for part in planes:
            out.extend(_split_candidate(grid, part, s, depth + 1, res, origin="cut:plane", prior_xy=prior_xy))
        return out
    cut = best_cut(grid, cells, xy, s, ang, oversize, prior_xy)
    if cut is None:
        res.notes.append(f"no cut for a {'oversize' if oversize else 'poor'} candidate {size[0]*1000:.0f} x {size[1]*1000:.0f} mm r {r:.2f}")
        return [whole]
    side_a, side_b, gain, kind, line = cut
    if not oversize and gain < s.min_gain:
        res.notes.append(f"best cut of a poor candidate {size[0]*1000:.0f} x {size[1]*1000:.0f} mm r {r:.2f} gains only {gain:.2f}")
        return [whole]
    res.cuts += 1
    out = []
    for side in (side_a, side_b):
        out.extend(_split_candidate(grid, side, s, depth + 1, res, origin=f"cut:{kind}", prior_xy=prior_xy))
    # the cut line, refined at pixel level, decides the pixels near the seam
    _refine_pixels(grid, out, line, s)
    return out


def plane_split(grid: HeightGrid, cells: np.ndarray, s: CloudSettings, iters: int = 80, seed: int = 0):
    """Two planes through a candidate's cells, when there are two: RANSAC finds the plane most
    cells lie on (within plane_tol); if the rest is at least plane_min_fraction of the cells and
    holds a plane of its own, every cell goes to the nearer of the two planes (twice, refitting),
    and each side's main contiguous piece is a part; specks go back to the other side. Returns
    [cells_a, cells_b] or None."""
    n = len(cells)
    if n < 2 * max(8, int(s.plane_min_fraction * n)):
        return None
    xy = grid.centres(cells)
    hh = grid.h[cells]
    A = np.column_stack([xy, np.ones(n)])
    rng = np.random.default_rng(seed)
    best = None
    for _ in range(iters):
        i = rng.choice(n, 3, replace=False)
        try:
            p = np.linalg.solve(A[i], hh[i])
        except np.linalg.LinAlgError:
            continue
        inl = np.abs(A @ p - hh) < s.plane_tol
        if best is None or inl.sum() > best.sum():
            best = inl
    if best is None or best.sum() < s.plane_min_fraction * n:
        return None
    rest = ~best
    if rest.sum() < max(8, s.plane_min_fraction * n):
        return None
    pa = np.linalg.lstsq(A[best], hh[best], rcond=None)[0]
    pb = np.linalg.lstsq(A[rest], hh[rest], rcond=None)[0]
    if np.median(np.abs(A[rest] @ pb - hh[rest])) > s.plane_tol:
        return None                                       # the rest is not a plane (bumps, edges, noise)
    for _ in range(2):
        side = np.abs(A @ pa - hh) <= np.abs(A @ pb - hh)
        if side.sum() < 3 or (~side).sum() < 3:
            return None
        pa = np.linalg.lstsq(A[side], hh[side], rcond=None)[0]
        pb = np.linalg.lstsq(A[~side], hh[~side], rcond=None)[0]
    # the two planes must differ: a few degrees of tilt or a height step across the candidate
    na_, nb_ = np.array([-pa[0], -pa[1], 1.0]), np.array([-pb[0], -pb[1], 1.0])
    ang = math.degrees(math.acos(np.clip(na_ @ nb_ / (np.linalg.norm(na_) * np.linalg.norm(nb_)), -1.0, 1.0)))
    gap = float(np.median(np.abs(A @ pa - A @ pb)))
    if ang < 2.0 and gap < s.dh_tol:
        return None
    parts = []
    for sel in (side, ~side):
        if sel.sum() < max(8, s.plane_min_fraction * n):
            return None
        parts.append(cells[sel])
    # contiguity: each side's main piece; the specks join the other side
    occ = np.zeros(grid.nx * grid.ny, dtype=bool)
    out = []
    moved = [np.zeros(0, dtype=int), np.zeros(0, dtype=int)]
    for k, part in enumerate(parts):
        occ[:] = False; occ[part] = True
        a, b = grid.neighbours(occ)
        labels = _label(a, b, grid.nx * grid.ny, occ)
        labs, counts = np.unique(labels[part], return_counts=True)
        main = labs[np.argmax(counts)]
        keep = part[labels[part] == main]
        moved[1 - k] = part[labels[part] != main]
        out.append(keep)
    out = [np.concatenate([out[0], moved[0]]), np.concatenate([out[1], moved[1]])]
    if min(len(out[0]), len(out[1])) < max(8, s.plane_min_fraction * n):
        return None
    return out


def phone_like(long: float, short: float, loose: float = 0.10) -> float:
    """1.0 when a footprint's long and short sides both lie within the catalogue's range, `loose`
    wider on each side; 0.0 otherwise."""
    ok_long = (1 - loose) * PHONE_MIN_LENGTH <= long <= (1 + loose) * PHONE_MAX_LENGTH
    ok_short = (1 - loose) * PHONE_MIN_WIDTH <= short <= (1 + loose) * PHONE_MAX_WIDTH
    return 1.0 if ok_long and ok_short else 0.0


def best_cut(grid: HeightGrid, cells: np.ndarray, xy: np.ndarray, s: CloudSettings, rect_angle: float, oversize: bool = False,
             prior_xy=None):
    """The separating line that makes the two sides of a candidate most rectangular, with the
    height and colour seams across it as extra evidence, and, with `prior_xy`, a cut that
    leaves the side holding that point centred on it (a weaker term than a seam). Returns
    (cells_a, cells_b, gain, kind, (nx, ny, rho)) or None; the line is n . (x, y) = rho."""
    prior = None if prior_xy is None else np.array([float(prior_xy[0]), float(prior_xy[1])])
    area = len(cells) * s.cell * s.cell
    _, _, rect_area = min_rect(xy, pad=s.cell)
    r_whole = rectangularity(area, rect_area)
    angles = set(np.arange(0.0, 180.0, s.angle_step_deg).tolist()) | {rect_angle % 180.0, (rect_angle + 90.0) % 180.0}
    cell_set = {int(c): i for i, c in enumerate(cells)}
    # neighbour pairs inside the candidate, for the seam terms
    occ = np.zeros(grid.nx * grid.ny, dtype=bool); occ[cells] = True
    pa, pb = grid.neighbours(occ)
    dh_pair = np.abs(grid.h[pa] - grid.h[pb])
    dc_pair = np.linalg.norm(grid.rgb[pa] - grid.rgb[pb], axis=1) if grid.rgb is not None else np.zeros(len(pa))
    sa_idx = np.array([cell_set[int(c)] for c in pa], dtype=int) if len(pa) else np.zeros(0, dtype=int)
    sb_idx = np.array([cell_set[int(c)] for c in pb], dtype=int) if len(pb) else np.zeros(0, dtype=int)
    sliver_cells = max(4, int(s.min_side_area / (s.cell * s.cell)))
    min_cells = max(4, int(s.min_area / (s.cell * s.cell))) if oversize else sliver_cells
    iy, ix = np.divmod(cells, grid.nx)
    at_edge = (ix == 0) | (iy == 0) | (ix == grid.nx - 1) | (iy == grid.ny - 1)     # cells on the region's border
    best = None
    for ang in sorted(angles):
        t = math.radians(ang)
        n = np.array([-math.sin(t), math.cos(t)])          # normal to a line at angle `ang`
        proj = xy @ n
        lo, hi = proj.min(), proj.max()
        if hi - lo < 2 * s.cell:
            continue
        prior_proj = None if prior is None else float(prior @ n)
        for rho in np.arange(lo + s.cell, hi, s.cell):
            side = proj < rho
            na = int(side.sum()); nb = len(cells) - na
            if na < min_cells or nb < min_cells:
                continue
            (la, sa_), _, rect_a = min_rect(xy[side], pad=s.cell)
            (lb, sb_), _, rect_b = min_rect(xy[~side], pad=s.cell)
            # A side narrower than a phone is a strip, not a phone, unless it reaches the region's
            # edge (the rest of that phone lies outside the region) or is a sliver; a cut that
            # leaves two strips (one phone cut lengthwise) is never right.
            strip_a = sa_ < s.min_side_width and na >= sliver_cells and not at_edge[side].any()
            strip_b = sb_ < s.min_side_width and nb >= sliver_cells and not at_edge[~side].any()
            if (strip_a and strip_b) or ((strip_a or strip_b) and (sa_ < s.min_side_width and sb_ < s.min_side_width)):
                continue
            ra = rectangularity(na * s.cell * s.cell, rect_a)
            rb = rectangularity(nb * s.cell * s.cell, rect_b)
            r_split = (na * ra + nb * rb) / len(cells)
            gain = r_split - r_whole
            # phone-sized sides, and among those the balanced cut (two like phones side by side
            # with no seam cue: the middle; a colour or height seam outweighs this)
            ea = proj[side].max() - proj[side].min() + s.cell
            eb = proj[~side].max() - proj[~side].min() + s.cell
            like = 0.5 * (phone_like(la, sa_) + phone_like(lb, sb_)) * (1.0 - abs(ea - eb) / (ea + eb))
            # seam evidence: the pairs the line separates
            if len(pa):
                cross = side[sa_idx] != side[sb_idx]
                n_cross = int(cross.sum())
                h_seam = float(np.mean(dh_pair[cross])) / G.PHONE_SIZE[2] if n_cross else 0.0
                c_seam = float(np.mean(dc_pair[cross])) / s.colour_scale if n_cross else 0.0
            else:
                h_seam = c_seam = 0.0
            score = gain + s.phone_like_weight * like + 0.5 * min(1.0, h_seam) + 0.5 * min(1.0, c_seam)
            if prior_proj is not None and s.prior_weight > 0:
                # the side the prior falls on, when it is a phone-sized side, centred on the prior
                # along this line's normal (a prior at a seam earns nothing: no phone is centred there)
                on_a = prior_proj < rho
                p_side = proj[side] if on_a else proj[~side]
                if phone_like(la, sa_) if on_a else phone_like(lb, sb_):
                    off = abs((p_side.min() + p_side.max()) / 2 - prior_proj)
                    score += s.prior_weight * max(0.0, min(1.0, 1.0 - (off - s.prior_flat) / max(1e-6, s.prior_reach - s.prior_flat)))
            if best is None or score > best[0]:
                kind = "height" if h_seam >= 0.5 and h_seam >= c_seam else ("colour" if c_seam >= 0.5 else "geometry")
                best = (score, gain, side.copy(), kind, (n[0], n[1], float(rho)), r_split)
    if best is None:
        return None
    score, gain, side, kind, line, r_split = best
    return cells[side], cells[~side], gain, kind, line


def _refine_pixels(grid: HeightGrid, pieces: List[Candidate], line, s: CloudSettings):
    """The cell cut quantises the seam to a cell (5 mm); the pixels within a cell of the line
    are reassigned by the line itself, with its offset refined to where the two sides are most
    rectangular in pixel terms (1 mm steps). Pieces hold flat pixel indices at this stage."""
    if len(pieces) < 2:
        return
    nx, ny, rho = line
    n = np.array([nx, ny])
    # the piece nearest the line on each side (the two sides of this cut); the rest keep theirs
    offset = [float(np.median(grid.xy_of_pixels(p.mask) @ n - rho)) if len(p.mask) else 0.0 for p in pieces]
    neg = [i for i in np.argsort(offset) if offset[i] < 0]; pos = [i for i in np.argsort(offset) if offset[i] >= 0]
    if not neg or not pos:
        return
    A, B = pieces[neg[-1]], pieces[pos[0]]
    pix = np.concatenate([A.mask, B.mask])
    xy = grid.xy_of_pixels(pix)
    proj = xy @ n
    sub = np.random.default_rng(0).choice(len(xy), min(len(xy), 1500), replace=False)
    best_rho, best_score = rho, -1.0
    # the cell cut first, then the offsets nearest it: a move must better the score by half a
    # percent, so a seam with no shape cue (two like phones side by side) stays at the cell cut
    # instead of wandering within the cell on the subsample's noise
    for d in sorted(np.arange(-s.cell, s.cell + 1e-9, s.refine_mm / 1000.0), key=abs):
        sa = proj[sub] < rho + d
        na, nb = int(sa.sum()), int((~sa).sum())
        if na < 20 or nb < 20:
            continue
        # both sides share one point density, so count^2 / rectangle area ranks as rectangularity does
        score = na * na / max(1e-12, min_rect(xy[sub][sa])[2]) + nb * nb / max(1e-12, min_rect(xy[sub][~sa])[2])
        if score > best_score * 1.005:
            best_score, best_rho = score, rho + d
    side_a = proj < best_rho
    A.mask, B.mask = pix[side_a], pix[~side_a]


# ----- detections from candidates ----------------------------------------------------------
def candidate_detection(cand: Candidate, pts: np.ndarray, table_z: float, key: str, index: str,
                        confidence: float = 1.0) -> Optional[Detection]:
    """A Detection from a candidate's pixels, through face_geometry as the mask path does."""
    face_pts = pts[cand.mask]
    if len(face_pts) < 20:
        return None
    face = face_geometry(face_pts, table_z)
    return Detection(
        path=f"{key}:{index}", model=None, x=float(face.centre[0]), y=float(face.centre[1]),
        z_top=float(face.z_top), z_centre=float(face.z_top - G.PHONE_SIZE[2] / 2), yaw_deg=float(face.yaw_deg),
        face_up=None, length=float(face.length), width=float(face.width), thickness=G.PHONE_SIZE[2],
        tilt_deg=float(face.tilt_deg), tilt_dir_deg=_tilt_dir(face), covered=bool(cand.area < 0.75 * PHONE_MIN_AREA), confidence=float(confidence),
        z_max=float(np.percentile(face_pts[:, 2], 99) - table_z))


def cloud_detections(depth: np.ndarray, camera: CameraModel, rgb: Optional[np.ndarray] = None, table_z: float = 0.0,
                     settings: Optional[CloudSettings] = None, key: str = "cloud", sigma: Optional[float] = None,
                     region: Optional[Tuple[int, int, int, int]] = None):
    """The whole frame (or a region) through the cloud split: (detections, SplitResult, candidates)."""
    res = split_region(depth, camera, rgb, region, table_z, settings=settings, sigma=sigma)
    pts, valid, (u0, u1, v0, v1) = region_points(depth, camera, region, table_z)
    dets = []
    for i, cand in enumerate(res.candidates):
        d = candidate_detection(cand, pts, table_z, key, f"cloud{i}")
        if d is not None:
            dets.append(d)
    return dets, res, pts


def face_is_oversize(length: float, width: float, settings: Optional[CloudSettings] = None) -> bool:
    """The trigger for the fallback: a face footprint bigger than any catalogue phone."""
    s = settings or CloudSettings()
    long, short = max(length, width), min(length, width)
    return (long * short > s.max_area_scale * PHONE_MAX_AREA or long > s.dim_scale * PHONE_MAX_LENGTH
            or short > s.dim_scale * PHONE_MAX_WIDTH)


def _tilt_dir(face):
    """The direction the face's outward normal leans (deg about z), None without a normal (issue #21)."""
    n = getattr(face, "normal", None)
    if n is None:
        return None
    from cell.tilt_pick import tilt_of_normal
    return float(tilt_of_normal(n)[1])
