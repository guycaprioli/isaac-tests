"""Topness of a tall mound from fused snapshot depth views (view-fusion-v1.py).

Pure numpy (+ scipy.ndimage, matplotlib for the figure): the capture side of view-fusion-v1.py
saves exact depth, RGB, camera matrices and the phones' physics poses; this module
  - computes the truth: a phone is free when no other phone's body lies over its top face
    (vertical rays from a grid on the face; over COVER_FREE_MAX of the face hit = covered),
  - applies the RealSense noise model per pixel (cell.depth_noise), back-projects and fuses
    a camera set into one cloud, builds a 5 mm top-surface height map,
  - segments it into planar patches, decides free or covered per patch from the step-ups
    round its border and from occlusion edges in the depth images, ranks topmost-first,
  - scores each set against the truth.
"""
from __future__ import annotations

import math
from typing import Dict, List, Sequence

import numpy as np

from cell import geometry as G

# --- Where the cameras go (capture side) -------------------------------------------------
# NE and NW uprights at 1.2 m, mounted 7 cm inboard of the column axis (the camera
# cannot sit inside the pipe); the north top rail's middle at 1.4 m; the south one hung
# from the south camera pipe at x = 0, 1.3 m, looking north over the arm base (the only
# point on the pile-base line that gives about 50 deg at 1.3 m: on the pile's own pipe,
# between the pile and the base, the most oblique spot is 70 deg).
_IN = 0.07 / math.hypot(G.COLUMN_X - G.PILE_CENTRE[0], G.COLUMN_Y - G.PILE_CENTRE[1])
OBLIQUE_POSITIONS = {
    "obl_ne": (G.COLUMN_X - _IN * (G.COLUMN_X - G.PILE_CENTRE[0]), G.COLUMN_Y - _IN * (G.COLUMN_Y - G.PILE_CENTRE[1]), 1.2),
    "obl_nw": (-G.COLUMN_X + _IN * (G.COLUMN_X + G.PILE_CENTRE[0]), G.COLUMN_Y - _IN * (G.COLUMN_Y - G.PILE_CENTRE[1]), 1.2),
    "obl_n": (0.0, G.COLUMN_Y - 0.05, 1.4),
    "obl_s": (0.0, -G.CAMERA_PIPE_Y, 1.3),
}
SHOWCASE_EYE = (0.50, 0.02, 0.48)
SHOWCASE_TARGET = (0.0, G.PILE_CENTRE[1], 0.05)
SHOWCASE_HFOV = 42.0
PARK_WAY = ((0.30, -0.30, 0.40), (-0.40, -0.30, 0.35))   # TCP, m: up and round the south first
PARK = (-0.60, 0.0, 0.12)           # due west, arm stretched low along the seam: out of the south camera's line over the base
# (a first capture parked at (-0.45, -0.30, 0.25) put the upper arm in the south camera's view: it hid a third of
# the free faces there; runs/view-fusion-v1/seed11-park-sw.npz)
HOVER_Z = 0.15                      # SortSettings.hover_mm
HOVER_CLEAR_M = 0.08                # the hover goes up when the mound is taller: tool tip this far over the top
WRIST_RANGE_M = 0.35                # D405 pre-scan: camera this far over the mound top
WRIST_OFFSETS = ((0.0, -0.07), (-0.07, 0.05), (0.07, 0.05))

# Catalogue limits (perception_cloud's written-in figures, m^2 and m)
PHONE_MIN_AREA = 0.1152 * 0.0586
PHONE_MAX_AREA = 0.1599 * 0.0758
PHONE_THICK_MIN = 0.006


def lookat(pos, target, up=(0.0, 0.0, 1.0)) -> np.ndarray:
    """Camera-to-world, USD row-vector layout: -Z forward, +Y up in the image."""
    pos, target, up = (np.asarray(a, dtype=float) for a in (pos, target, up))
    z = pos - target
    z /= np.linalg.norm(z)
    x = np.cross(up, z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    m = np.eye(4)
    m[0, :3], m[1, :3], m[2, :3], m[3, :3] = x, y, z, pos
    return m


def elevation_deg(pos, target) -> float:
    d = np.asarray(target, dtype=float) - np.asarray(pos, dtype=float)
    return math.degrees(math.atan2(-d[2], math.hypot(d[0], d[1])))


def box_corners(centre, R, size) -> np.ndarray:
    h = np.asarray(size, dtype=float) / 2
    s = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)], dtype=float)
    return np.asarray(centre, dtype=float) + (s * h) @ np.asarray(R, dtype=float).T


def phones_to_lists(phones):
    return [{"path": p["path"], "model": p["model"], "centre": [float(v) for v in p["centre"]],
             "R": [[float(v) for v in row] for row in p["R"]], "size": [float(v) for v in p["size"]]} for p in phones]


def phones_from_lists(lst):
    return [{"path": p["path"], "model": p["model"], "centre": np.array(p["centre"]), "R": np.array(p["R"]),
             "size": np.array(p["size"])} for p in lst]


# --- Truth: which phones have another phone over their top face ---------------------------
COVER_FREE_MAX = 0.10       # up to this share of the top face under another phone's body still counts as free
COVER_NEIGHBOUR_MIN = 0.01  # a neighbour covering at least this share is listed as a covering neighbour
BOX_EPS = 0.0005            # boxes shrunk by this for the ray tests, so phones touching edge to edge do not count


def top_face(p, n_long=24, n_short=12, inset=0.03):
    """The face of a phone's box whose outward normal points most upward: (sample points N x 3, normal, 4 corners)."""
    R, c, h = np.asarray(p["R"], float), np.asarray(p["centre"], float), np.asarray(p["size"], float) / 2
    nz, k, s = max(((sg * R[2, kk], kk, sg) for kk in range(3) for sg in (1, -1)), key=lambda t: t[0])
    a, b = [i for i in range(3) if i != k]
    if h[a] < h[b]:
        a, b = b, a
    us = np.linspace(-(1 - inset) * h[a], (1 - inset) * h[a], n_long)
    vs = np.linspace(-(1 - inset) * h[b], (1 - inset) * h[b], n_short)
    U, V = np.meshgrid(us, vs, indexing="ij")
    fc = c + s * h[k] * R[:, k]
    pts = fc + U[..., None] * R[:, a] + V[..., None] * R[:, b]
    corners = np.array([fc + sa * h[a] * R[:, a] + sb * h[b] * R[:, b] for sa, sb in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
    return pts.reshape(-1, 3), s * R[:, k], corners


def ray_box_t(origins, direction, centre, R, size, eps=BOX_EPS):
    """Entry distance of rays origins + t * direction (t >= 0) into an oriented box; inf where they miss."""
    R = np.asarray(R, float)
    h = np.maximum(np.asarray(size, float) / 2 - eps, 1e-6)
    ol = (np.asarray(origins, float) - np.asarray(centre, float)) @ R
    dl = np.asarray(direction, float) @ R
    tmin = np.full(len(ol), -np.inf)
    tmax = np.full(len(ol), np.inf)
    for i in range(3):
        if abs(dl[i]) < 1e-12:
            out = np.abs(ol[:, i]) > h[i]
            tmin[out], tmax[out] = np.inf, -np.inf
            continue
        t1, t2 = (-h[i] - ol[:, i]) / dl[i], (h[i] - ol[:, i]) / dl[i]
        tmin = np.maximum(tmin, np.minimum(t1, t2))
        tmax = np.minimum(tmax, np.maximum(t1, t2))
    hit = tmax >= np.maximum(tmin, 0.0)
    return np.where(hit, np.maximum(tmin, 0.0), np.inf)


def truth_topness(phones):
    """Per phone: free (bool), cover (share of the top face with another phone's body above it), by {j: share},
    face samples, face corners, top height (mean of the face corners' z)."""
    up = np.array([0.0, 0.0, 1.0])
    out = []
    faces = [top_face(p) for p in phones]
    for i, p in enumerate(phones):
        pts, n, corners = faces[i]
        o = pts + up * 1e-4
        any_hit = np.zeros(len(pts), bool)
        by = {}
        for j, q in enumerate(phones):
            if j == i:
                continue
            if np.linalg.norm(np.asarray(q["centre"])[:2] - np.asarray(p["centre"])[:2]) > 0.25:
                continue
            hit = np.isfinite(ray_box_t(o, up, q["centre"], q["R"], q["size"]))
            f = float(hit.mean())
            if f >= COVER_NEIGHBOUR_MIN:
                by[j] = f
            any_hit |= hit
        cover = float(any_hit.mean())
        out.append({"free": cover <= COVER_FREE_MAX, "cover": cover, "by": by, "pts": pts, "corners": corners,
                    "normal": n, "top_z": float(corners[:, 2].mean()),
                    "tilt_deg": math.degrees(math.acos(min(1.0, abs(float(n[2])))))})
    return out


# The pick side of the table the cameras watch, less the strip at the arm (the arm's 0.20 m keep-out round the base
# and where the arm parks along the seam): a phone is never there, the arm's own links are.
ROI_X, ROI_Y = (-0.60, 0.60), (0.20, 0.90)


class Grid:
    """A height grid in the table plane: x0..x1, y0..y1 in cells of `cell` m; arrays are [row = y, col = x]."""

    def __init__(self, xlim=ROI_X, ylim=ROI_Y, cell=0.005, centre=None, half=None):
        if centre is not None:                      # a square round a point (tests)
            xlim, ylim = (centre[0] - half, centre[0] + half), (centre[1] - half, centre[1] + half)
        self.cell = cell
        self.x0, self.y0 = xlim[0], ylim[0]
        self.nx, self.ny = int(round((xlim[1] - xlim[0]) / cell)), int(round((ylim[1] - ylim[0]) / cell))
        self.X, self.Y = np.meshgrid(self.x0 + (np.arange(self.nx) + 0.5) * cell, self.y0 + (np.arange(self.ny) + 0.5) * cell)

    @property
    def shape(self):
        return (self.ny, self.nx)

    def index(self, x, y):
        ix = np.floor((np.asarray(x) - self.x0) / self.cell).astype(int)
        iy = np.floor((np.asarray(y) - self.y0) / self.cell).astype(int)
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        return ix, iy, ok

    def extent(self):
        return (self.x0, self.x0 + self.nx * self.cell, self.y0, self.y0 + self.ny * self.cell)


def truth_surface(phones, grid):
    """Which phone owns the top surface over each cell (-1 = table) and the surface height there."""
    o = np.stack([grid.X.ravel(), grid.Y.ravel(), np.ones(grid.X.size)], axis=1)
    down = np.array([0.0, 0.0, -1.0])
    best = np.full(len(o), np.inf)
    label = np.full(len(o), -1)
    for j, q in enumerate(phones):
        t = ray_box_t(o, down, q["centre"], q["R"], q["size"], eps=0.0)
        better = t < best
        best[better], label[better] = t[better], j
    h = np.where(np.isfinite(best), 1.0 - best, 0.0)
    return label.reshape(grid.X.shape), h.reshape(grid.X.shape)


# --- Depth to a fused cloud ----------------------------------------------------------------
def intrinsics(hfov_deg, W=1280, H=720):
    f = (W / 2) / math.tan(math.radians(hfov_deg) / 2)
    return f, (W - 1) / 2, (H - 1) / 2


def backproject(depth, M, hfov_deg, mask=None):
    """World points of the valid pixels (depth along the optical axis, m); returns (points, depth, (rows, cols))."""
    Hh, W = depth.shape
    f, cx, cy = intrinsics(hfov_deg, W, Hh)
    ok = np.isfinite(depth) & (depth > 0.05)
    if mask is not None:
        ok &= mask
    v, u = np.nonzero(ok)
    d = depth[v, u].astype(float)
    pc = np.stack([(u - cx) / f * d, -(v - cy) / f * d, -d, np.ones_like(d)], axis=1)
    return (pc @ np.asarray(M, float))[:, :3], d, (v, u)


def project(points, M, hfov_deg, W=1280, H=720):
    """World points -> (u, v, depth); depth <= 0 behind the camera."""
    f, cx, cy = intrinsics(hfov_deg, W, H)
    p = np.c_[np.asarray(points, float), np.ones(len(points))] @ np.linalg.inv(np.asarray(M, float))
    d = -p[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        return cx + p[:, 0] / d * f, cy - p[:, 1] / d * f, d


def occlusion_pairs(depth, profile, sigma_fn, baseline=2, k=3.0, floor=0.006):
    """Depth jumps in one image: (far rows, far cols, near rows, near cols) for each pixel pair `baseline` apart
    (along rows and columns) whose depths differ by more than max(floor, k * sqrt(2) * sigma(depth)): the far pixel
    lies on a surface that something nearer the camera hides right beside it."""
    d = np.where(np.isfinite(depth) & (depth > 0.05), depth, np.nan)
    out = [[], [], [], []]
    H, W = d.shape
    for dv, du in ((baseline, 0), (0, baseline)):
        a = d[:H - dv, :W - du]
        b = d[dv:, du:]
        thr = np.maximum(floor, k * math.sqrt(2) * sigma_fn(np.fmin(a, b), profile))
        with np.errstate(invalid="ignore"):
            jump = np.abs(b - a) > thr
        v, u = np.nonzero(jump)
        a_far = a[v, u] > b[v, u]
        fv, fu = np.where(a_far, v, v + dv), np.where(a_far, u, u + du)
        nv, nu = np.where(a_far, v + dv, v), np.where(a_far, u + du, u)
        for lst, arr in zip(out, (fv, fu, nv, nu)):
            lst.append(arr)
    return tuple(np.concatenate(x) for x in out)


def pixels_to_world(v, u, depth, M, hfov_deg):
    Hh, W = depth.shape
    f, cx, cy = intrinsics(hfov_deg, W, Hh)
    d = depth[v, u].astype(float)
    pc = np.stack([(u - cx) / f * d, -(v - cy) / f * d, -d, np.ones_like(d)], axis=1)
    return (pc @ np.asarray(M, float))[:, :3]


# --- Height map ----------------------------------------------------------------------------
HEIGHT_Q = 0.5              # the cell's height: this weighted quantile of its inlier points (see height_map)
OUTLIER_K = 3.0             # points farther than this many of their own sigma from the cell median are dropped


def _group_quantile(cid, z, w, q):
    """Weighted quantile of z per group; cid sorted ascending, z sorted within each group. Returns (groups, value, weight)."""
    groups, start, count = np.unique(cid, return_index=True, return_counts=True)
    cw = np.cumsum(w)
    base = np.where(start > 0, cw[np.maximum(start - 1, 0)], 0.0)
    total = cw[start + count - 1] - base
    idx = np.searchsorted(cw, base + q * total, side="left")
    idx = np.clip(idx, start, start + count - 1)
    return groups, z[idx], total


def height_map(points, sig, grid, q=HEIGHT_Q, k=OUTLIER_K):
    """Top-surface height per cell from a fused cloud with per-point height sigma (m): the cell median first, the
    points beyond k sigma from it dropped (stray pixels, edge mixtures, a wall seen edge-on), then the q-quantile of
    the rest weighted by 1/sigma^2. With q = 0.5 this is the robust centre of the surface; a higher q leans to the
    max (the spec's "max z per cell"), which at D435 noise reads the noise more than the surface.
    Returns (H with NaN where no point fell, the least point sigma per cell: which camera class covers it)."""
    ix, iy, ok = grid.index(points[:, 0], points[:, 1])
    cid = (iy * grid.nx + ix)[ok]
    z, s = points[ok, 2], np.maximum(sig[ok], 2e-4)
    w = 1.0 / s ** 2
    o = np.lexsort((z, cid))
    cid, z, s, w = cid[o], z[o], s[o], w[o]
    g, med, _ = _group_quantile(cid, z, w, 0.5)
    medp = np.zeros(grid.nx * grid.ny); medp[g] = med
    keep = np.abs(z - medp[cid]) <= k * np.maximum(s, 0.002)
    g, val, W = _group_quantile(cid[keep], z[keep], w[keep], q)
    H = np.full(grid.nx * grid.ny, np.nan); H[g] = val
    smin = np.full(grid.nx * grid.ny, np.inf)
    np.minimum.at(smin, cid[keep], s[keep])
    return H.reshape(grid.shape), smin.reshape(grid.shape)


def fill_smooth(H, max_gap=3):
    """Fill holes of up to max_gap cells from the nearest valid cell, then a 3 x 3 median and a 1-cell Gaussian.
    Returns (smoothed map S for heights and planes, the median-only map E for edges, known mask)."""
    from scipy import ndimage as ndi
    bad = ~np.isfinite(H)
    if bad.all():
        return np.zeros_like(H), np.zeros_like(H), np.zeros(H.shape, bool)
    dist, (iy, ix) = ndi.distance_transform_edt(bad, return_indices=True)
    F = H[iy, ix]
    known = dist <= max_gap
    E = ndi.median_filter(F, size=3)
    return ndi.gaussian_filter(E, 1.0), E, known


def second_difference(S, b=2):
    """Largest |S(c + b d) - 2 S(c) + S(c - b d)| over the four directions d (rows, columns, both diagonals): zero on
    any plane, tilted or not; about half the step on either side of a height step."""
    P = np.pad(S, b, mode="edge")
    n0, n1 = S.shape
    c = P[b:b + n0, b:b + n1]
    out = np.zeros_like(S)
    for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
        a = P[b + b * dy:b + b * dy + n0, b + b * dx:b + b * dx + n1]
        z = P[b - b * dy:b - b * dy + n0, b - b * dx:b - b * dx + n1]
        out = np.maximum(out, np.abs(a + z - 2 * c))
    return out


def local_plane_residual(S, r=2):
    """RMS residual of a plane fitted to each (2r+1)^2 window (closed form with box filters)."""
    from scipy import ndimage as ndi
    n = 2 * r + 1
    off = np.arange(-r, r + 1, dtype=float)
    sxx = (off ** 2).sum() * n
    m = ndi.uniform_filter(S, n, mode="nearest")
    m2 = ndi.uniform_filter(S * S, n, mode="nearest")
    kx = np.tile(off, (n, 1))                       # x varies along columns
    bx = ndi.correlate(S, kx, mode="nearest") / sxx
    by = ndi.correlate(S, kx.T, mode="nearest") / sxx
    var = m2 - m * m - (bx ** 2 + by ** 2) * sxx / (n * n)
    return np.sqrt(np.maximum(var, 0.0)), bx, by


# --- Segmentation and topness from depth alone ---------------------------------------------
STEP_MIN = 0.004            # the least height step (m) the method looks for: half a thin phone and a bit
FREE_EVIDENCE_MAX = 0.15    # a patch whose border evidence of something higher is under this may be free
FREE_AREA_MIN = 0.6         # ... and whose visible area is at least this times the smallest catalogue phone
COMPLETE_UP_MAX = 0.35      # a whole-phone outline is free unless this share of its border ring steps up
EDGE_BAND_M = 0.01          # the planarity test strips about this much off each side of a patch
PHONE_MIN_LENGTH, PHONE_MIN_WIDTH = 0.1152, 0.0586
EDGE_MIN, EDGE_K = 0.0025, 3.5   # planarity threshold: max(2.5 mm, 3.5 x the raw cell scatter)
JOIN_MIN, JOIN_K = 0.0035, 1.8   # neighbours join when their heights differ by under max(3.5 mm, 1.8 x the scatter)
PATCH_AREA_MIN = 0.25       # patches smaller than this times the smallest phone are dropped (slivers, noise)


FINE_SIGMA = 0.002          # a cell with a point this precise is covered by a near camera (the D405)


def table_threshold(S, known, smin=None):
    """Per-cell height above which a cell is off the table: the table level plus 3 x its scatter in the smoothed map,
    at least 4 mm, worked out separately for cells a near camera covers (a point sigma under FINE_SIGMA) and the
    rest. From the low tail, which is table: sigma = (p25 - p5) / 0.971 and level = p25 + 0.674 sigma (normal
    quantiles), so a quarter of the cells of a class must be table. The smoothed map keeps the noise model's
    low-frequency ripple, which the cell-to-cell scatter does not see."""
    T = np.full(S.shape, 0.004)
    classes = [np.ones(S.shape, bool)] if smin is None else [smin < FINE_SIGMA, smin >= FINE_SIGMA]
    for c in classes:
        v = S[known & c]
        if v.size < 50:
            continue
        p5, p25 = np.percentile(v, [5, 25])
        sig = (p25 - p5) / 0.971
        T[c] = max(0.004, p25 + 0.674 * sig + 3.0 * sig)
    return T


def segment(S, E, known, grid, sigma_raw, T=None):
    """Planar patches: cells off the table, locally planar on the lightly filtered map E, joined to 4-neighbours whose
    E heights differ by less than the join threshold. "Locally planar": the largest second difference over 2 cells
    (zero on any plane, about the step's height beside a step) is under max(EDGE_MIN, EDGE_K x the raw cells' scatter);
    the thresholds follow the set's own noise, so a noisy set finds only the steps its noise lets through.
    Returns (label image, ring step threshold, planarity threshold)."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    step = max(STEP_MIN, 2.5 * SIGMA_S_FACTOR * sigma_raw)
    T = table_threshold(S, known) if T is None else T
    above = known & (S > np.maximum(step, T))     # off the table (z = 0) by more than its noise
    d2 = second_difference(E)
    planar_t = max(EDGE_MIN, EDGE_K * sigma_raw)
    ok = above & (d2 < planar_t)
    join_t = max(JOIN_MIN, JOIN_K * sigma_raw)
    S = E
    n = grid.nx * grid.ny
    idx = np.arange(n).reshape(grid.shape)
    rows, cols = [], []
    for a, b, sa, sb in ((idx[:, :-1], idx[:, 1:], S[:, :-1], S[:, 1:]), (idx[:-1, :], idx[1:, :], S[:-1, :], S[1:, :])):
        oka = ok.ravel()[a.ravel()] & ok.ravel()[b.ravel()] & (np.abs(sa - sb).ravel() < join_t)
        rows.append(a.ravel()[oka]); cols.append(b.ravel()[oka])
    rows, cols = np.concatenate(rows), np.concatenate(cols)
    A = coo_matrix((np.ones(len(rows)), (rows, cols)), shape=(n, n))
    _, lab = connected_components(A, directed=False)
    lab = lab.reshape(grid.shape)
    lab = np.where(ok, lab, -1)
    min_cells = PATCH_AREA_MIN * PHONE_MIN_AREA / grid.cell ** 2
    ids, counts = np.unique(lab[lab >= 0], return_counts=True)
    good = set(ids[counts >= min_cells].tolist())
    out = np.full(lab.shape, -1)
    for k, i in enumerate(sorted(good, key=lambda i: -counts[ids == i][0])):
        out[lab == i] = k
    return out, step, planar_t


def patch_features(lab, S, known, grid, step, occl=None):
    """Per patch: area, height, plane, rectangularity, the share of its border ring that steps up above its plane,
    the share of its inner band on the far side of an occlusion edge, the free decision."""
    from scipy import ndimage as ndi
    out = []
    st = np.ones((3, 3), bool)
    for k in range(lab.max() + 1):
        m = lab == k
        ys, xs = np.nonzero(m)
        X, Y, Z = grid.X[m], grid.Y[m], S[m]
        A = np.c_[X - X.mean(), Y - Y.mean(), np.ones_like(X)]
        coef, *_ = np.linalg.lstsq(A, Z, rcond=None)
        ring = ndi.binary_dilation(m, st, iterations=3) & ~ndi.binary_dilation(m, st, iterations=1) & known
        plane_r = coef[0] * (grid.X[ring] - X.mean()) + coef[1] * (grid.Y[ring] - Y.mean()) + coef[2]
        up = (S[ring] - plane_r) > step
        frac_up = float(up.mean()) if ring.any() else 0.0
        band = m & ~ndi.binary_erosion(m, st, iterations=3)
        occl_frac = float(occl[band].mean()) if (occl is not None and band.any()) else 0.0
        P = np.c_[X - X.mean(), Y - Y.mean()]
        ev, evec = np.linalg.eigh(np.cov(P.T) if len(P) > 2 else np.eye(2))
        uv = P @ evec
        ext = uv.max(0) - uv.min(0) + grid.cell
        area = m.sum() * grid.cell ** 2
        rect = float(area / max(ext[0] * ext[1], 1e-9))
        evidence = frac_up + OCCL_WEIGHT * occl_frac
        # A whole phone's outline (the patch's extents, grown by the step band the planarity test strips off each
        # side, reach the smallest catalogue phone, and the patch fills its rectangle): a taller neighbour beside it
        # explains its step-ups; a truncated outline with step-ups is a phone partly under another.
        complete = (ext.max() + 2 * EDGE_BAND_M >= 0.95 * PHONE_MIN_LENGTH and ext.min() + 2 * EDGE_BAND_M >= 0.95 * PHONE_MIN_WIDTH
                    and rect >= 0.75)
        free = ((evidence < FREE_EVIDENCE_MAX and area >= FREE_AREA_MIN * PHONE_MIN_AREA)
                or (complete and frac_up < COMPLETE_UP_MAX))
        tilt = math.degrees(math.atan(math.hypot(coef[0], coef[1])))
        out.append({"k": k, "area": float(area), "height": float(np.median(Z)), "x": float(X.mean()), "y": float(Y.mean()),
                    "frac_up": frac_up, "occl_frac": occl_frac, "evidence": float(evidence), "rect": rect,
                    "complete": bool(complete), "long": float(ext.max()), "short": float(ext.min()), "tilt_deg": tilt, "free": bool(free),
                    "oversize": bool(area > 1.3 * PHONE_MAX_AREA)})
    return out


def rank(patches):
    """Topmost-first: the patches judged free, highest first, then the rest, highest first."""
    return sorted(patches, key=lambda p: (not p["free"], -p["height"]))


def match(patches, lab, truth_label, grid=None):
    """Each patch's truth phone: the phone whose top surface is at the patch's pick point, its most interior cell
    (where a suction pick would go; -1 = the table). purity: the share of the patch's cells that phone owns."""
    from scipy import ndimage as ndi
    for p in patches:
        m = lab == p["k"]
        dist = ndi.distance_transform_edt(m)
        iy, ix = np.unravel_index(int(np.argmax(dist)), m.shape)
        p["truth"] = int(truth_label[iy, ix])
        p["pick_cell"] = (int(iy), int(ix))
        if grid is not None:
            p["px"], p["py"] = float(grid.X[iy, ix]), float(grid.Y[iy, ix])
        lbl = truth_label[m]
        p["purity"] = float(np.mean(lbl == p["truth"]))
    return patches


def score(ranked, truth, sets_visibility=None):
    """Precision of the top 5 and 10 (truly free), recall of the free set (free phones that some patch judged free
    stands for), truly covered phones in the top 10."""
    def ok(p):
        return p["truth"] >= 0 and truth[p["truth"]]["free"]
    free_ids = {i for i, t in enumerate(truth) if t["free"]}
    top5, top10 = ranked[:5], ranked[:10]
    found = {p["truth"] for p in ranked if p["free"] and p["truth"] in free_ids}
    return {"p1": float(bool(ranked) and ok(ranked[0])), "wrong_free": sum(1 for p in ranked if p["free"] and not ok(p)),
            "p5": sum(ok(p) for p in top5) / max(1, len(top5)), "p10": sum(ok(p) for p in top10) / max(1, len(top10)),
            "recall": len(found) / max(1, len(free_ids)), "covered_top10": sum(1 for p in top10 if p["truth"] >= 0 and not truth[p["truth"]]["free"]),
            "table_top10": sum(1 for p in top10 if p["truth"] < 0), "n_patches": len(ranked),
            "n_judged_free": sum(1 for p in ranked if p["free"])}


def face_visibility(truth, cams, ids=None, tol=0.004):
    """Share of the top-face samples of the given phones that at least one camera sees (exact depth at the pixel
    within tol of the sample's own depth). cams: list of (exact depth, M, hfov). Returns (mean share, per phone)."""
    ids = range(len(truth)) if ids is None else ids
    per = {}
    for i in ids:
        pts = truth[i]["pts"]
        seen = np.zeros(len(pts), bool)
        for depth, M, hfov in cams:
            Hh, W = depth.shape
            u, v, d = project(pts, M, hfov, W, Hh)
            iu, iv = np.round(u).astype(int), np.round(v).astype(int)
            inside = (d > 0) & (iu >= 0) & (iu < W) & (iv >= 0) & (iv < Hh)
            dd = np.full(len(pts), np.inf)
            dd[inside] = depth[iv[inside], iu[inside]]
            seen |= inside & (np.abs(dd - d) <= tol + 0.002 * d)
        per[i] = float(seen.mean())
    return (float(np.mean(list(per.values()))) if per else float("nan")), per


# --- The experiment ------------------------------------------------------------------------
SETS = {
    "a": ("down only", ["cam1"]),
    "b": ("down + NE + NW", ["cam1", "obl_ne", "obl_nw"]),
    "c": ("down + NE + NW + N", ["cam1", "obl_ne", "obl_nw", "obl_n"]),
    "d": ("down + all four", ["cam1", "obl_ne", "obl_nw", "obl_n", "obl_s"]),
    "e": ("down + wrist pre-scan", ["cam1", "wrist_0", "wrist_1", "wrist_2"]),
}
OCCL_WEIGHT = float(__import__("os").environ.get("OCCL_WEIGHT", "0.5"))   # weight of the occlusion-edge share in a patch's evidence
OCCL_NEAR_M = 0.02          # an occlusion edge counts for the far surface when the occluding point is this close horizontally
NOISE_DRAWS = int(__import__("os").environ.get("NOISE_DRAWS", "10"))   # the noise model applied this many times
SIGMA_S_FACTOR = 0.5        # the smoothed map's noise as a share of the raw cells' scatter (fill_smooth's filters)


def load(path):
    import json
    z = np.load(path, allow_pickle=False)
    meta = json.loads(str(z["meta"]))
    phones = phones_from_lists(json.loads(str(z["phones"])))
    phones_h = phones_from_lists(json.loads(str(z["phones_hover"])))
    return z, meta, phones, phones_h


def run_set(names, frames, meta, grid, truth_label, zmax, seed, noisy_cache):
    """Fuse the named cameras of `frames` (name -> (exact depth, M, hfov, profile)) and estimate topness."""
    from cell.depth_noise import realsense_like, sigma as dsigma
    pts, sig = [], []
    occl = np.zeros(grid.shape, bool)
    for name in names:
        depth, M, hfov, prof, key = frames[name]
        if key not in noisy_cache:
            rng = np.random.default_rng([*np.atleast_1d(seed).tolist(), sum(map(ord, key))])
            noisy_cache[key] = realsense_like(np.where(np.isfinite(depth), depth, 0.0), prof, rng)
        nd = noisy_cache[key]
        p, d, _ = backproject(nd, M, hfov)
        ix, iy, ok = grid.index(p[:, 0], p[:, 1])
        ok &= (p[:, 2] > -0.01) & (p[:, 2] < zmax)
        pts.append(p[ok]); sig.append(dsigma(d[ok], prof))
        # Occlusion edges: the far pixel's surface has something higher right at its edge (the near pixel's point
        # within OCCL_NEAR_M horizontally and at least STEP_MIN above): a step up or an overhang seen in this image.
        fv, fu, nv, nu = occlusion_pairs(nd, prof, dsigma)
        X, Y = pixels_to_world(fv, fu, nd, M, hfov), pixels_to_world(nv, nu, nd, M, hfov)
        keep = (np.hypot(*(Y[:, :2] - X[:, :2]).T) < OCCL_NEAR_M) & (Y[:, 2] - X[:, 2] > STEP_MIN) & (X[:, 2] > 0.004) & (Y[:, 2] < zmax)
        jx, jy, okf = grid.index(X[keep, 0], X[keep, 1])
        occl[jy[okf], jx[okf]] = True
    P, Sg = np.vstack(pts), np.concatenate(sig)
    H, smin = height_map(P, Sg, grid)
    S, E, known = fill_smooth(H)
    fin = np.isfinite(H) & known
    sigma_raw = float(1.4826 * np.median(np.abs(H[fin] - S[fin]))) if fin.any() else 0.0
    T = table_threshold(S, known, smin)
    lab, step, planar_t = segment(S, E, known, grid, sigma_raw, T)
    patches = [p for p in patch_features(lab, S, known, grid, step, occl) if p["height"] > float(np.median(T[lab == p["k"]]))]
    table_t = float(T.max())
    match(patches, lab, truth_label, grid)
    return {"names": names, "n_points": len(P), "H": H, "S": S, "known": known, "lab": lab, "patches": patches,
            "ranked": rank(patches), "step": step, "table_t": table_t, "planar_t": planar_t, "sigma_raw": sigma_raw, "occl": occl}


def main(path, out_dir, suffix="", fig_dir=None):
    import time
    t0 = time.time()
    z, meta, phones, phones_h = load(path)
    seed = int(meta["seed"])
    say = lambda m: print(m, flush=True)
    say(f"RESULT view-fusion-v1 analysis of {path}: seed {seed}, {meta['n_phones']} phones, pile {meta['pile']}, "
        f"mound top {meta['mound_top'] * 1000:.0f} mm, hover TCP z {meta['tcp_hover_mm'][2]:.0f} mm")
    for n in meta["cams"]:
        if n == "showcase":
            continue
        M = z[f"{n}_M"]
        pos = M[3, :3]
        say(f"RESULT camera {n}: {meta['profile'][n]} at ({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}) m, "
            f"elevation {elevation_deg(pos, (G.PILE_CENTRE[0], G.PILE_CENTRE[1], 0.03)):.0f} deg, "
            f"range to the pile centre {np.linalg.norm(pos - np.array([G.PILE_CENTRE[0], G.PILE_CENTRE[1], 0.03])):.2f} m")
    grid = Grid()
    results = {}
    for mode, ph in (("parked", phones), ("hover", phones_h)):
        truth = truth_topness(ph)
        label, th = truth_surface(ph, grid)
        free_ids = [i for i, t in enumerate(truth) if t["free"]]
        if mode == "parked":
            say(f"RESULT truth: {len(free_ids)} of {len(truth)} phones free (top face covered <= {COVER_FREE_MAX:.0%}); "
                f"covered {len(truth) - len(free_ids)}; free tops {sorted(round(truth[i]['top_z'] * 1000) for i in free_ids)} mm")
            for i, t in enumerate(truth):
                nb = ", ".join(f"{phones[j]['path'].split('/')[-1]} {f:.0%}" for j, f in sorted(t["by"].items(), key=lambda kv: -kv[1]))
                say(f"RESULT   truth {ph[i]['path'].split('/')[-1]} ({ph[i]['model']}): {'free' if t['free'] else 'covered'}, "
                    f"cover {t['cover']:.0%}, top {t['top_z'] * 1000:.0f} mm, tilt {t['tilt_deg']:.0f} deg" + (f"; under {nb}" if nb else ""))
        pre = "" if mode == "parked" else "hover_"
        frames = {}
        for n in meta["cams"]:
            if n == "showcase":
                continue
            src = pre if (f"{pre}{n}_depth" in z.files) else ""
            frames[n] = (z[f"{src}{n}_depth"], z[f"{src}{n}_M"], meta["hfov"][n], meta["profile"][n], f"{src}{n}")
        zmax = 0.45 if mode == "parked" else meta["tcp_hover_mm"][2] / 1000.0 - 0.03
        cache, noise_caches = {}, {}
        for key, (label_txt, names) in SETS.items():
            r = run_set(names, frames, meta, grid, label, zmax, seed, cache)
            sc = score(r["ranked"], truth)
            vis, per = face_visibility(truth, [(frames[n][0], frames[n][1], frames[n][2]) for n in names], free_ids)
            sc["coverage"] = vis
            sc["coverage_full"] = sum(1 for v in per.values() if v >= 0.95) / max(1, len(per))
            r["score"], r["truth"], r["vis"] = sc, truth, per
            draws = [sc]
            for d in range(1, NOISE_DRAWS):         # the same scene under fresh noise: the spread of each score
                rd = run_set(names, frames, meta, grid, label, zmax, (seed, d), noise_caches.setdefault((mode, d), {}))
                draws.append(score(rd["ranked"], truth))
            r["mean"] = {k: float(np.mean([x[k] for x in draws])) for k in ("p1", "p5", "p10", "recall", "covered_top10", "wrong_free", "n_patches", "n_judged_free")}
            r["sd"] = {k: float(np.std([x[k] for x in draws])) for k in ("p1", "p5", "p10", "recall", "covered_top10", "wrong_free", "n_patches", "n_judged_free")}
            r["mean"]["coverage"] = vis
            results[(mode, key)] = r
            m_, s_ = r["mean"], r["sd"]
            say(f"RESULT {mode} set ({key}) over {NOISE_DRAWS} noise draws: P@5 {m_['p5']:.2f} +- {s_['p5']:.2f}, P@10 {m_['p10']:.2f} +- {s_['p10']:.2f}, "
                f"recall {m_['recall']:.2f} +- {s_['recall']:.2f}, covered in top 10 {m_['covered_top10']:.1f} +- {s_['covered_top10']:.1f}, "
                f"candidates {m_['n_patches']:.1f}, judged free {m_['n_judged_free']:.1f} of which truly covered {m_['wrong_free']:.1f}, "
                f"first pick free {m_['p1']:.2f}")
            say(f"RESULT {mode} set ({key}) {label_txt}, noise draw 0: P@5 {sc['p5']:.2f}, P@10 {sc['p10']:.2f}, recall {sc['recall']:.2f}, "
                f"covered in top 10 {sc['covered_top10']}, table in top 10 {sc['table_top10']}, face coverage {sc['coverage']:.3f} "
                f"(free faces >= 95% seen {sc['coverage_full']:.2f}); {sc['n_patches']} patches, {sc['n_judged_free']} judged free; "
                f"{r['n_points']} points, cell scatter {r['sigma_raw'] * 1000:.1f} mm, table threshold up to {r['table_t'] * 1000:.1f} mm, "
                f"planarity {r['planar_t'] * 1000:.1f} mm, step {r['step'] * 1000:.1f} mm")
            if mode == "parked":
                errs = r["S"][r["known"] & (label >= 0)] - th[r["known"] & (label >= 0)]
                say(f"RESULT   ({key}) height map vs truth surface on phone cells: median abs {np.median(np.abs(errs)) * 1000:.1f} mm, "
                    f"p90 {np.percentile(np.abs(errs), 90) * 1000:.1f} mm")
                for rk, p in enumerate(r["ranked"][:10]):
                    t = truth[p["truth"]] if p["truth"] >= 0 else None
                    say(f"RESULT     ({key}) #{rk + 1}: patch pick point ({p['px']:.3f}, {p['py']:.3f}) h {p['height'] * 1000:.0f} mm area "
                        f"{p['area'] * 1e4:.0f} cm2 up {p['frac_up']:.2f} occl {p['occl_frac']:.2f} -> judged {'free' if p['free'] else 'covered'}; "
                        f"truth {ph[p['truth']]['path'].split('/')[-1] if t else 'table'} "
                        f"{('free' if t['free'] else 'covered %.0f%%' % (t['cover'] * 100)) if t else ''} (purity {p['purity']:.2f})")
    say(f"RESULT table: mean over {NOISE_DRAWS} noise draws; set | candidates | first pick free | P@5 | P@10 | recall | covered in top 10 | "
        f"judged free but covered | free-face coverage  (parked / arm at hover)")
    for key, (label_txt, _) in SETS.items():
        a, b = results[("parked", key)]["mean"], results[("hover", key)]["mean"]
        say(f"RESULT table: ({key}) {label_txt:24s} | {a['n_patches']:.1f} / {b['n_patches']:.1f} | {a['p1']:.2f} / {b['p1']:.2f} | "
            f"{a['p5']:.2f} / {b['p5']:.2f} | {a['p10']:.2f} / {b['p10']:.2f} | {a['recall']:.2f} / {b['recall']:.2f} | "
            f"{a['covered_top10']:.1f} / {b['covered_top10']:.1f} | {a['wrong_free']:.1f} / {b['wrong_free']:.1f} | {a['coverage']:.3f} / {b['coverage']:.3f}")
    write_scores(results, meta, out_dir)
    figure(z, meta, phones, results, grid, fig_dir or out_dir, suffix)
    say(f"RESULT analysis took {time.time() - t0:.0f} s")
    return results


def write_scores(results, meta, out_dir):
    """results/view-fusion/seed<N>.json: per mode and set the noise-draw means and sds, the truth counts (summary input)."""
    import json, os
    d = os.path.join(out_dir, "results", "view-fusion")
    os.makedirs(d, exist_ok=True)
    truth = results[("parked", "a")]["truth"]
    out = {"seed": meta["seed"], "n_phones": meta["n_phones"], "mound_top": meta["mound_top"], "noise_draws": NOISE_DRAWS,
           "n_free": sum(t["free"] for t in truth), "sets": {k: v[0] for k, v in SETS.items()}, "scores": {}}
    for (mode, key), r in results.items():
        out["scores"][f"{mode}/{key}"] = {"mean": r["mean"], "sd": r["sd"]}
    with open(os.path.join(d, f"seed{meta['seed']}.json"), "w") as fh:
        json.dump(out, fh, indent=1)


# --- The figures ---------------------------------------------------------------------------
GREEN, RED = "#1fbf3f", "#e8302a"


def _outlines(ax, img, M, hfov, truth, depth=None, lw=1.6, min_seen=0.3):
    """Draw each phone's top-face outline on a camera image: green free, red covered; only phones whose face the
    camera sees at least min_seen of (exact depth) when depth is given."""
    Hh, W = img.shape[:2]
    ax.imshow(img)
    for i, t in enumerate(truth):
        if depth is not None:
            _, per = face_visibility(truth, [(depth, M, hfov)], [i])
            if per[i] < min_seen:
                continue
        u, v, d = project(t["corners"], M, hfov, W, Hh)
        if (d <= 0).any():
            continue
        ax.plot(np.r_[u, u[0]], np.r_[v, v[0]], color=GREEN if t["free"] else RED, lw=lw)
    ax.set_xlim(0, W); ax.set_ylim(Hh, 0); ax.set_xticks([]); ax.set_yticks([])


def _crop_box(truth, M, hfov, W=1280, H=720, pad=0.25, aspect=16 / 9):
    pts = np.vstack([t["corners"] for t in truth])
    u, v, d = project(pts, M, hfov, W, H)
    ok = (d > 0) & (u > -W) & (u < 2 * W)
    u0, u1, v0, v1 = u[ok].min(), u[ok].max(), v[ok].min(), v[ok].max()
    cu, cv = (u0 + u1) / 2, (v0 + v1) / 2
    w = max(u1 - u0, (v1 - v0) * aspect) * (1 + 2 * pad)
    h = w / aspect
    w, h = min(w, W), min(h, H)
    cu, cv = min(max(cu, w / 2), W - w / 2), min(max(cv, h / 2), H - h / 2)
    return cu - w / 2, cu + w / 2, cv + h / 2, cv - h / 2


def _heightmap_panel(ax, r, grid, truth, title, vmax):
    S = np.where(r["known"], r["S"], np.nan)
    ax.imshow(S * 1000, origin="lower", extent=grid.extent(), cmap="viridis", vmin=0, vmax=vmax * 1000, interpolation="nearest")
    lab = r["lab"]
    ax.contour(grid.X, grid.Y, (lab >= 0).astype(float), levels=[0.5], colors="white", linewidths=0.6)
    for t in truth:
        if t["free"]:
            c = t["corners"]
            ax.plot(np.r_[c[:, 0], c[0, 0]], np.r_[c[:, 1], c[0, 1]], color=GREEN, lw=0.9, ls="--")
    for rk, p in enumerate(r["ranked"][:10]):
        good = p["truth"] >= 0 and truth[p["truth"]]["free"]
        ax.text(p.get("px", p["x"]), p.get("py", p["y"]), str(rk + 1), color="white" if good else "#ff6b5e", fontsize=15, fontweight="bold", ha="center", va="center",
                path_effects=_stroke(), clip_on=True)
        if not good:
            ax.add_patch(__import__("matplotlib.patches", fromlist=["Circle"]).Circle((p.get("px", p["x"]), p.get("py", p["y"])), 0.028, fill=False, color=RED, lw=3.0, clip_on=True))
    pad = 0.02
    xs = np.concatenate([t["corners"][:, 0] for t in truth]); ys = np.concatenate([t["corners"][:, 1] for t in truth])
    ax.set_xlim(xs.min() - pad, xs.max() + pad); ax.set_ylim(ys.min() - pad, ys.max() + pad)
    ax.set_title(title, fontsize=13)
    ax.set_xticks([]); ax.set_yticks([])


def _stroke():
    import matplotlib.patheffects as pe
    return [pe.withStroke(linewidth=3, foreground="black")]


def figure(z, meta, phones, results, grid, out_dir, suffix=""):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.gridspec import GridSpec
    truth = results[("parked", "a")]["truth"]
    truth_h = results[("hover", "a")]["truth"]
    view = {n: (z[f"{n}_rgb"], z[f"{n}_M"], meta["hfov"][n], z[f"{n}_depth"] if f"{n}_depth" in z.files else None) for n in meta["cams"]}
    hview = {n: (z[f"hover_{n}_rgb"], z[f"hover_{n}_M"], meta["hfov"][n], z[f"hover_{n}_depth"] if f"hover_{n}_depth" in z.files else None)
             for n in meta["cams"] if f"hover_{n}_rgb" in z.files}
    titles = {"cam1": "cam1 (down, 1.64 m)", "obl_ne": "NE upright 1.2 m", "obl_nw": "NW upright 1.2 m", "obl_n": "north rail 1.4 m",
              "obl_s": "south pipe 1.3 m", "wrist_0": "wrist D405 #1", "wrist_1": "wrist D405 #2", "wrist_2": "wrist D405 #3",
              "showcase": "showcase"}
    # Per-camera sheet
    tiles = [("", n) for n in ("cam1", "obl_ne", "obl_nw", "obl_n", "obl_s", "wrist_0", "wrist_1", "wrist_2", "showcase")] + \
            [("hover_", n) for n in ("cam1", "obl_s", "showcase")]
    fig, axes = plt.subplots(3, 4, figsize=(19.2, 11.2), dpi=100)
    for ax, (pre, n) in zip(axes.ravel(), tiles):
        img, M, hfov, dep = (view if pre == "" else hview)[n]
        tr = truth if pre == "" else truth_h
        _outlines(ax, img, M, hfov, tr, dep)
        if n != "showcase":
            x0, x1, y0, y1 = _crop_box(tr, M, hfov)
            ax.set_xlim(x0, x1); ax.set_ylim(y0, y1)
        ax.set_title(("arm at hover: " if pre else "") + titles[n] + ("" if n == "showcase" else " (cropped)"), fontsize=13)
    fig.suptitle(f"view-fusion-v1, seed {meta['seed']}: {meta['n_phones']} phones, PILE={meta['pile']}; phone top faces seen by each "
                 f"camera, green free, red covered (truth)", fontsize=15)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    p1 = f"{out_dir}/view-fusion-v1{suffix}-cameras.png"
    fig.savefig(p1); plt.close(fig)
    # Main figure: explicit axes, 1920 x 1260 px
    fig = plt.figure(figsize=(19.2, 12.6), dpi=100)
    fig.suptitle("Which phone is on top? Snapshot depth (RealSense noise per pixel) fused from several cameras, "
                 "ranked topmost-first, scored against the truth", fontsize=16, y=0.985)
    ax = fig.add_axes([0.005, 0.605, 0.47, 0.335])
    img, M, hfov, dep = view["showcase"]
    _outlines(ax, img, M, hfov, truth, dep, lw=1.4)
    ax.set_title(f"the mound: seed {meta['seed']}, {meta['n_phones']} phones, PILE={meta['pile']}, top {meta['mound_top'] * 1000:.0f} mm; "
                 f"truth: {sum(t['free'] for t in truth)} free (green), {sum(not t['free'] for t in truth)} covered (red)", fontsize=13)
    axt = fig.add_axes([0.485, 0.605, 0.51, 0.335]); axt.axis("off")
    cols = ["camera set", "candi-\ndates", "P@5", "P@10", "recall of\nfree set", "covered\nin top 10", "'free' but\ncovered", "free-face\ncoverage"]
    rows = []
    for key, (label_txt, _) in SETS.items():
        a_, b_ = results[("parked", key)]["mean"], results[("hover", key)]["mean"]
        rows.append([f"({key}) {label_txt}", f"{a_['n_patches']:.0f} ({b_['n_patches']:.0f})", f"{a_['p5']:.2f} ({b_['p5']:.2f})",
                     f"{a_['p10']:.2f} ({b_['p10']:.2f})", f"{a_['recall']:.2f} ({b_['recall']:.2f})",
                     f"{a_['covered_top10']:.1f} ({b_['covered_top10']:.1f})", f"{a_['wrong_free']:.1f} ({b_['wrong_free']:.1f})",
                     f"{a_['coverage']:.2f} ({b_['coverage']:.2f})"])
    tb = axt.table(cellText=rows, colLabels=cols, loc="center", cellLoc="center", colWidths=[0.27, 0.08, 0.105, 0.105, 0.115, 0.105, 0.105, 0.115])
    tb.auto_set_font_size(False); tb.set_fontsize(12.5); tb.scale(1, 3.1)
    for (rr, cc), cell in tb.get_celld().items():
        if rr == 0:
            cell.set_facecolor("#dddddd"); cell.set_text_props(fontweight="bold")
        if cc == 0 and rr > 0:
            cell.set_text_props(ha="left")
    axt.set_title(f"mean of {NOISE_DRAWS} noise draws on this scene; arm parked (in brackets: arm over the pile at the hover)", fontsize=14)
    for i, n in enumerate(("cam1", "obl_ne", "obl_nw", "obl_n", "obl_s", "wrist_0", "wrist_1", "wrist_2")):
        ax = fig.add_axes([0.005 + i * 0.1244, 0.455, 0.119, 0.12])
        img, M, hfov, dep = view[n]
        _outlines(ax, img, M, hfov, truth, dep, lw=0.8)
        x0, x1, y0, y1 = _crop_box(truth, M, hfov, pad=0.06)
        ax.set_xlim(x0, x1); ax.set_ylim(y0, y1)
        ax.set_title(titles[n], fontsize=12)
    vmax = max(t["top_z"] for t in truth) + 0.01
    keys = ("a", "b", "d", "e")
    W5 = 0.99 / 5
    ax = fig.add_axes([0.005, 0.01, W5 - 0.006, 0.40])
    label, th = truth_surface(phones, grid)
    col = np.zeros(label.shape + (3,)) + 0.85
    for i, t in enumerate(truth):
        col[label == i] = (0.12, 0.75, 0.25) if t["free"] else (0.91, 0.19, 0.16)
    shade = 0.45 + 0.55 * np.clip(th / vmax, 0, 1)
    ax.imshow(col * np.where(label >= 0, shade, 1.0)[..., None], origin="lower", extent=grid.extent(), interpolation="nearest")
    xs = np.concatenate([t["corners"][:, 0] for t in truth]); ys = np.concatenate([t["corners"][:, 1] for t in truth])
    ax.set_xlim(xs.min() - 0.02, xs.max() + 0.02); ax.set_ylim(ys.min() - 0.02, ys.max() + 0.02)
    ax.set_xticks([]); ax.set_yticks([])
    ax.set_title("truth from above (north up)\ngreen free, red covered, brighter higher", fontsize=13)
    for j, key in enumerate(keys):
        r = results[("parked", key)]
        sc = r["score"]
        _heightmap_panel(fig.add_axes([0.005 + (j + 1) * W5, 0.01, W5 - 0.006, 0.40]), r, grid, truth,
                         f"({key}) {SETS[key][0]} (noise draw 0)\n{sc['n_patches']} candidates, {sc['covered_top10']} covered in top 10", vmax)
    fig.text(0.5, 0.428, "fused height maps, colour = height 0 to %.0f mm, white = patch outlines, dashed green = truly free faces; "
             "numbers = rank, red circle = a covered phone in the top 10" % (vmax * 1000),
             ha="center", fontsize=13)
    p2 = f"{out_dir}/view-fusion-v1{suffix}.png"
    fig.savefig(p2); plt.close(fig)
    print(f"RESULT figures: {p2}, {p1}", flush=True)


# --- Across scenes (SUMMARY=1) ----------------------------------------------------------------
SUMMARY_METRICS = (("p1", "first pick free"), ("p5", "P@5"), ("p10", "P@10"), ("recall", "recall of free set"),
                   ("covered_top10", "covered in top 10"), ("wrong_free", "judged free but covered"), ("coverage", "free-face coverage"))


def summary(out_dir):
    """Read results/view-fusion/seed*.json, print the scene-to-scene table (mean, sd and range over the scenes of each
    scene's noise-draw mean) and draw view-fusion-v1-seeds.png."""
    import glob, json, os
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    files = sorted(glob.glob(os.path.join(out_dir, "results", "view-fusion", "seed*.json")), key=lambda f: int(f.split("seed")[-1][:-5]))
    runs = [json.load(open(f)) for f in files]
    seeds = [r["seed"] for r in runs]
    say = lambda m: print(m, flush=True)
    say(f"RESULT seeds: {seeds}; free phones {[r['n_free'] for r in runs]}; mound tops {[round(1000 * r['mound_top']) for r in runs]} mm")
    table = {}
    for mode in ("parked", "hover"):
        for key, (label, _) in SETS.items():
            for m, _name in SUMMARY_METRICS:
                v = np.array([r["scores"][f"{mode}/{key}"]["mean"][m] for r in runs], dtype=float)
                table[(mode, key, m)] = v
            say(f"RESULT scenes {mode} ({key}) {label:24s}: " + "; ".join(
                f"{name} {table[(mode, key, m)].mean():.2f} +- {table[(mode, key, m)].std():.2f} "
                f"[{table[(mode, key, m)].min():.2f}, {table[(mode, key, m)].max():.2f}]" for m, name in SUMMARY_METRICS))
    show = (("p1", "first pick free"), ("p5", "P@5"), ("p10", "P@10"), ("covered_top10", "covered in top 10"),
            ("wrong_free", "judged free but covered"), ("coverage", "free-face coverage"))
    fig, axes = plt.subplots(2, len(show), figsize=(19.2, 9.0), dpi=100)
    cols = ["#7f7f7f", "#1f77b4", "#2ca02c", "#9467bd", "#d62728"]
    for row, mode in enumerate(("parked", "hover")):
        for c, (m, name) in enumerate(show):
            ax = axes[row, c]
            for j, key in enumerate(SETS):
                v = table[(mode, key, m)]
                ax.scatter(np.full(len(v), j) + np.linspace(-0.18, 0.18, len(v)), v, color=cols[j], s=28, alpha=0.8)
                ax.plot([j - 0.3, j + 0.3], [v.mean()] * 2, color="black", lw=2.5)
            ax.set_xticks(range(len(SETS)))
            ax.set_xticklabels([f"({k})" for k in SETS], fontsize=12)
            ax.set_title(f"{name}\n{'arm parked' if mode == 'parked' else 'arm over the pile'}", fontsize=13)
            ax.grid(axis="y", alpha=0.3)
            ax.tick_params(axis="y", labelsize=11)
    fig.suptitle(f"view-fusion-v1 across {len(seeds)} mounds (seeds {seeds[0]} to {seeds[-1]}, 40 phones, PILE=high): one dot per scene "
                 f"(its mean of {runs[0]['noise_draws']} noise draws), bar = mean over scenes\n(a) down only, (b) + NE + NW, "
                 f"(c) + N rail, (d) + S pipe, (e) down + wrist pre-scan", fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    p = os.path.join(out_dir, "view-fusion-v1-seeds.png")
    fig.savefig(p)
    say(f"RESULT figure: {p}")
    return table
