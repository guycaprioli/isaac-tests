"""Stack height on each drop pad, measured from overhead depth (PLAN-v2 area 3, pad-height-v1.py).

The sorting loop plans a set-down from a dead-reckoned stack height (phones placed x a thickness), which
drifts as phones land offset and tilted (results/area-4-motion.md). This module measures the top of each
pad's stack from a depth frame of the drop camera (cam2, optionally cam1 for the pads it also sees) or from
an already fused cloud, so the set-down can be planned from what is there; a force sensor stays behind it
as the backstop.

Method, per pad (pure numpy, no Isaac):
  1. The pad's footprint from geometry: centre, yaw, DROP_ZONE_SIZE plus `margin` on every side (phones hang
     over the pad edge). Only the image rows and columns that can see the footprint between the table and
     `max_stack_m` are back-projected, so a pad costs a few thousand pixels, not the frame.
  2. Points inside the footprint between `table_z - 0.03` and `table_z + max_stack_m` are kept; points that
     project into the footprint from higher up (the arm, a carried phone) are counted as occluders.
  3. A height grid over the footprint (`cell_m` cells, median per cell). At 1.64 m one cell's noise is about
     6 mm (the D435 model's smooth ripple, half its 11 mm per-pixel sigma, does not average down inside a cell),
     so the layers of a stack (7 to 12 mm apart) cannot be told apart cell by cell: the top is found as a region.
  4. Matched filter: a rectangle that fits inside the smallest phone's face (`window_m`) is slid over the grid at
     a few yaws about the pad's axis; the placement with the highest mean height (less a mild pull toward the
     pad centre, where the sorter aims) is the top phone. A highest mean under `empty_max_m` (half the thinnest
     phone) is an empty pad: top = table_z, method "empty".
  5. A plane is fitted over the window, then over the cells of a large phone's footprint round it that lie no
     more than lo_k sigma below it (lower layers and the table round the top phone drop out), a few rounds.
     `top_m` is the plane's height at the pad centre (kept within the range the plane spans over the phone's
     footprint); `top_max_m` its highest point over that footprint (what a set-down must clear); its normal
     gives `tilt_deg`. A plane whose mean sits under `empty_max_m` is a ripple of the table: "empty".
  6. Confidence from the point count against the count the footprint should give at that range, the
     occluded fraction, the top-layer area against a phone's, and the fit residual. Too few points (the arm
     or a carried phone over the pad) -> top None, method "occluded" or "no_points". With `expected_top_m`
     (the dead-reckoned top, a sanity check) a measurement farther off than `plausible_m` is "implausible".

Noise: sigma(z) from cell.depth_noise sets the thresholds' floor; the per-cell noise is measured from the
data (MAD of the plane residuals).
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

import numpy as np

from cell import geometry as G
from cell.depth_noise import sigma as depth_sigma

SMALL_PHONE_AREA = 0.1152 * 0.0586     # iPhone 4, the smallest footprint in the catalogue (m^2)
PHONE_AREA = G.PHONE_SIZE[0] * G.PHONE_SIZE[1]


@dataclass
class PadCamera:
    """A depth camera the estimator reads: camera-to-world 4x4 in USD row-vector layout (translation in the
    last row, camera looks down its -Z, +Y up in the image), horizontal FOV and the noise profile name."""
    M: np.ndarray
    hfov_deg: float
    profile: str = "D435"
    res: Tuple[int, int] = G.CAMERA_RES

    @property
    def f(self) -> float:
        return (self.res[0] / 2) / math.tan(math.radians(self.hfov_deg) / 2)

    @property
    def position(self) -> np.ndarray:
        return np.asarray(self.M, float)[3, :3]

    def project(self, pts: np.ndarray):
        """World points -> (u, v, depth)."""
        W, H = self.res
        p = np.c_[np.asarray(pts, float), np.ones(len(pts))] @ np.linalg.inv(np.asarray(self.M, float))
        d = -p[:, 2]
        with np.errstate(divide="ignore", invalid="ignore"):
            return (W - 1) / 2 + p[:, 0] / d * self.f, (H - 1) / 2 - p[:, 1] / d * self.f, d

    def backproject(self, depth: np.ndarray, roi=None):
        """World points of the valid pixels inside roi = (v0, v1, u0, u1); returns (points, depth along the axis)."""
        H, W = depth.shape
        v0, v1, u0, u1 = roi if roi is not None else (0, H, 0, W)
        sub = depth[v0:v1, u0:u1]
        ok = np.isfinite(sub) & (sub > 0.05)
        v, u = np.nonzero(ok)
        d = sub[v, u].astype(float)
        f, cx, cy = self.f, (W - 1) / 2, (H - 1) / 2
        u = u + u0
        v = v + v0
        pc = np.stack([(u - cx) / f * d, -(v - cy) / f * d, -d, np.ones_like(d)], axis=1)
        return (pc @ np.asarray(self.M, float))[:, :3], d

    @classmethod
    def looking_down(cls, x, y, z, hfov_deg, profile="D435", res=G.CAMERA_RES) -> "PadCamera":
        M = np.eye(4)
        M[3, :3] = (x, y, z)
        return cls(M, hfov_deg, profile, res)


@dataclass
class PadHeight:
    top_m: Optional[float]           # top of the stack at the pad centre (table_z for an empty pad); None when unmeasurable
    n_points: int                    # points inside the footprint and the height window
    tilt_deg: Optional[float]        # tilt of the top plane
    confidence: float                # 0 to 1
    method: str                      # "plane", "empty", "occluded", "no_points", "implausible"
    top_max_m: Optional[float] = None    # highest point of the top plane over the cells it covers
    sigma_cell_m: Optional[float] = None   # noise of one cell's height, from the residuals
    top_area_m2: float = 0.0         # area of the cells on the top plane
    occluded_frac: float = 0.0       # share of the footprint's pixels that see something above max_stack_m
    expected_points: int = 0
    notes: str = ""

    def ok(self, min_confidence: float = 0.5) -> bool:
        return self.top_m is not None and self.confidence >= min_confidence


@dataclass
class PadHeightSettings:
    margin_m: float = 0.03           # added to DROP_ZONE_SIZE on every side (pads are 70 mm apart: keep under 35)
    max_stack_m: float = 0.16        # height window above the table; anything higher is an occluder
    cell_m: float = 0.008            # height-grid cell
    min_cell_points: int = 3
    window_m: Tuple[float, float] = (0.105, 0.050)   # matched-filter rectangle: inside the smallest phone's face (115 x 59)
    window_yaws_deg: Tuple[float, ...] = (-20.0, -10.0, 0.0, 10.0, 20.0)   # in the pad frame (the sorter lays phones along the pad)
    centre_prior: float = 0.02       # window score = mean height - this x distance from the pad centre (m per m): the sorter aims at the centre
    window_seen_frac: float = 0.7    # a window placement needs this share of its cells seen
    grow_m: Tuple[float, float] = (0.16, 0.076)      # the plane may take cells over the largest phone's footprint
    empty_max_m: float = 0.0035      # highest window mean below this (half the thinnest phone, 6.9 mm) -> empty pad
    lo_k: float = 1.5                # plane inliers: residual within (-lo_k, +hi_k) sigma_cell
    lo_cap_m: Optional[float] = None   # cap on the lower rejection distance (m); None: lo_k sigma_cell
    grow_max_sigma_m: Optional[float] = None   # no growth past the window when sigma_cell exceeds this (m)
    hi_k: float = 3.0
    rounds: int = 4
    min_point_frac: float = 0.25     # of the expected count: fewer -> no measurement
    occluded_max: float = 0.5        # more of the footprint hidden than this -> no measurement
    occluded_warn: float = 0.2       # more hidden than this -> a height is still given, confidence at most 0.4
    max_tilt_deg: float = 15.0       # a steeper top plane is doubtful (phones on a stack lie within a few degrees)
    plausible_m: float = 0.04        # with an expected top (a sanity check only): farther than this -> "implausible", low confidence


def pad_rect(centre_xy, yaw_deg, size=G.DROP_ZONE_SIZE, margin=0.0):
    """Corners (4 x 2) of the pad's footprint, long side along yaw."""
    a = math.radians(yaw_deg)
    ex = np.array([math.cos(a), math.sin(a)]) * (size[0] / 2 + margin)
    ey = np.array([-math.sin(a), math.cos(a)]) * (size[1] / 2 + margin)
    c = np.asarray(centre_xy, float)
    return np.array([c - ex - ey, c + ex - ey, c + ex + ey, c - ex + ey])


def fit_plane(x, y, z, w=None):
    """Least squares z = a x + b y + c (weighted); returns (a, b, c)."""
    A = np.c_[x, y, np.ones_like(x)]
    if w is not None:
        sw = np.sqrt(w)
        A, z = A * sw[:, None], z * sw
    sol, *_ = np.linalg.lstsq(A, z, rcond=None)
    return sol


def tilt_of(a, b) -> float:
    return math.degrees(math.atan(math.hypot(a, b)))


class PadHeightEstimator:
    """Measures the stack top of each pad from depth frames.

    cameras: name -> PadCamera (or anything with M, hfov_deg, profile, res).
    pads: name -> (x, y, yaw_deg), default geometry.pad_layout().
    Feed frames with update({camera name: depth image in metres along the optical axis}) and call measure(pad),
    or pass a fused cloud with measure_points(pad, points).
    """

    def __init__(self, cameras: Mapping[str, PadCamera], pads: Optional[Mapping[str, tuple]] = None,
                 settings: Optional[PadHeightSettings] = None, table_z: float = 0.0, size=None):
        self.cameras = dict(cameras)
        # default: every brand pad of the layout; the reject area is a flat set-down grid, not a stack, so it is left out
        self.pads = dict({n: p for n, p in G.pad_layout().items() if n != G.REJECT_ZONE} if pads is None else pads)
        self.s = settings or PadHeightSettings()
        self.table_z = float(table_z)
        self.size = None if size is None else tuple(size)   # None: each pad's own footprint (geometry.zone_size)
        self.frames: Dict[str, List[np.ndarray]] = {}
        self._roi: Dict[Tuple[str, str], Optional[tuple]] = {}

    # --- input ---------------------------------------------------------------------------
    def update(self, frames: Mapping[str, object]):
        """Latest depth per camera: an image, or a list of images of the same view (fused as more points)."""
        self.frames = {}
        for name, d in frames.items():
            if name not in self.cameras or d is None:
                continue
            self.frames[name] = [np.asarray(x) for x in d] if isinstance(d, (list, tuple)) else [np.asarray(d)]

    def roi(self, pad: str, cam: str):
        """Image rows and columns from which `cam` sees the pad footprint between the table and max_stack_m, or
        None when it does not see it at all."""
        key = (pad, cam)
        if key not in self._roi:
            c = self.cameras[cam]
            x, y, yaw = self.pads[pad][:3]
            r = pad_rect((x, y), yaw, self.size_of(pad), self.s.margin_m)
            pts = np.vstack([np.c_[r, np.full(4, self.table_z + z)] for z in (-0.03, self.s.max_stack_m)])
            u, v, d = c.project(pts)
            W, H = c.res
            if np.any(d <= 0):
                self._roi[key] = None
            else:
                u0, u1 = int(max(0, math.floor(u.min()))), int(min(W, math.ceil(u.max()) + 1))
                v0, v1 = int(max(0, math.floor(v.min()))), int(min(H, math.ceil(v.max()) + 1))
                # the whole footprint at table level must be in the image, or this camera is not used for the pad
                ut, vt, _ = c.project(np.c_[r, np.full(4, self.table_z)])
                inside = (ut.min() >= 0) & (ut.max() <= W - 1) & (vt.min() >= 0) & (vt.max() <= H - 1)
                self._roi[key] = (v0, v1, u0, u1) if (u1 > u0 and v1 > v0 and inside) else None
        return self._roi[key]

    def expected_points(self, pad: str, cam: str) -> int:
        """Pixels the footprint covers at table level in `cam`'s image (per frame)."""
        c = self.cameras[cam]
        x, y, yaw = self.pads[pad][:3]
        d = float(np.linalg.norm(c.position - np.array([x, y, self.table_z])))
        px = d / c.f
        sz = self.size_of(pad)
        return int((sz[0] + 2 * self.s.margin_m) * (sz[1] + 2 * self.s.margin_m) / px ** 2)

    def size_of(self, pad: str):
        """(long, short) footprint of the pad in m: the size given to the constructor, else geometry.zone_size(pad)
        (PAD_SIZE for the 18 pads of the three-per-brand layout, DROP_ZONE_SIZE for a legacy single-pad name)."""
        return self.size if self.size is not None else tuple(G.zone_size(pad))

    def _pad_frame(self, pad, pts):
        x, y, yaw = self.pads[pad][:3]
        a = math.radians(yaw)
        dx, dy = pts[:, 0] - x, pts[:, 1] - y
        return dx * math.cos(a) + dy * math.sin(a), -dx * math.sin(a) + dy * math.cos(a)

    def _inside(self, pad, pts):
        u, v = self._pad_frame(pad, pts)
        sz = self.size_of(pad)
        hu, hv = sz[0] / 2 + self.s.margin_m, sz[1] / 2 + self.s.margin_m
        return (np.abs(u) <= hu) & (np.abs(v) <= hv)

    def gather(self, pad: str):
        """(points in the window, sigma per point, occluder count, expected count) from every camera that sees the pad."""
        pts, sig, n_occ, n_exp = [], [], 0, 0
        for cam, frames in self.frames.items():
            box = self.roi(pad, cam)
            if box is None:
                continue
            c = self.cameras[cam]
            for depth in frames:
                p, d = c.backproject(depth, box)
                if not len(p):
                    n_exp += self.expected_points(pad, cam)
                    continue
                ins = self._inside(pad, p)
                z = p[:, 2] - self.table_z
                win = ins & (z > -0.03) & (z <= self.s.max_stack_m)
                # an occluder seen above the window projects onto the footprint further from the camera: test the
                # ray's foot at table level, not the point itself
                hi = z > self.s.max_stack_m
                if hi.any():
                    cp = c.position
                    t = (cp[2] - self.table_z) / np.maximum(cp[2] - p[hi, 2], 1e-6)
                    foot = cp[None, :] + (p[hi] - cp[None, :]) * t[:, None]
                    n_occ += int(self._inside(pad, foot).sum())
                pts.append(p[win])
                sig.append(depth_sigma(d[win], c.profile) if c.profile in ("D435", "D405", "OAKDPRO") else np.full(int(win.sum()), 0.002))
                n_exp += self.expected_points(pad, cam)
        if pts:
            return np.vstack(pts), np.concatenate(sig), n_occ, n_exp
        return np.zeros((0, 3)), np.zeros(0), n_occ, n_exp

    # --- measurement ---------------------------------------------------------------------
    def measure(self, pad: str, expected_top_m: Optional[float] = None) -> PadHeight:
        if pad not in self.pads:
            raise KeyError(pad)
        p, sig, n_occ, n_exp = self.gather(pad)
        return self._estimate(pad, p, sig, n_occ, n_exp, expected_top_m)

    def measure_points(self, pad: str, points: np.ndarray, sigma_m=None, expected_top_m: Optional[float] = None) -> PadHeight:
        """From a fused cloud (N x 3, world): only the points inside the footprint and window are used. sigma_m: the
        per-point depth noise (scalar or per point); default 6 mm, the D435 model at 1.2 m (11 mm at 1.64 m)."""
        points = np.asarray(points, float)
        ins = self._inside(pad, points)
        z = points[:, 2] - self.table_z
        win = ins & (z > -0.03) & (z <= self.s.max_stack_m)
        sig = np.full(int(win.sum()), 0.006) if sigma_m is None else np.broadcast_to(np.asarray(sigma_m, float), (len(points),))[win]
        n_exp = int(win.sum()) if not ins.any() else int(ins.sum())
        return self._estimate(pad, points[win], sig, int((ins & (z > self.s.max_stack_m)).sum()), n_exp, expected_top_m)

    def measure_all(self, expected: Optional[Mapping[str, float]] = None) -> Dict[str, PadHeight]:
        return {pad: self.measure(pad, (expected or {}).get(pad)) for pad in self.pads}

    def height_grid(self, pad, p):
        """Median height per cell over the footprint: (H with NaN where a cell has too few points, cell centres u, v)."""
        s = self.s
        u, v = self._pad_frame(pad, p)
        z = p[:, 2] - self.table_z
        hu, hv = self.size_of(pad)[0] / 2 + s.margin_m, self.size_of(pad)[1] / 2 + s.margin_m
        nu, nv = int(math.ceil(2 * hu / s.cell_m)), int(math.ceil(2 * hv / s.cell_m))
        iu = np.clip(((u + hu) / s.cell_m).astype(int), 0, nu - 1)
        iv = np.clip(((v + hv) / s.cell_m).astype(int), 0, nv - 1)
        cid = iv * nu + iu
        order = np.lexsort((z, cid))
        cs, zs = cid[order], z[order]
        starts = np.r_[0, np.nonzero(np.diff(cs))[0] + 1] if len(cs) else np.zeros(0, int)
        counts = np.diff(np.r_[starts, len(cs)])
        H = np.full(nu * nv, np.nan)
        C = np.zeros(nu * nv, int)
        for a, k in zip(starts, counts):
            if k >= s.min_cell_points:
                H[cs[a]] = zs[a + (k - 1) // 2] if k % 2 else 0.5 * (zs[a + k // 2 - 1] + zs[a + k // 2])
                C[cs[a]] = k
        U = (np.arange(nu) + 0.5) * s.cell_m - hu
        V = (np.arange(nv) + 0.5) * s.cell_m - hv
        return H.reshape(nv, nu), C.reshape(nv, nu), np.meshgrid(U, V)

    def _best_window(self, H, UU, VV):
        """Matched filter: the placement (centre cell, yaw) of a small-phone rectangle with the highest mean
        height over the seen cells it covers. Returns (mask of its cells, mean) or (None, nan)."""
        s = self.s
        ok = np.isfinite(H)
        Hz = np.where(ok, H, 0.0)
        nv, nu = H.shape
        best = (None, float("nan"), -np.inf)
        L, W = s.window_m
        for yaw in s.window_yaws_deg:
            a = math.radians(yaw)
            r = int(math.ceil(0.5 * math.hypot(L, W) / s.cell_m)) + 1
            ky, kx = np.mgrid[-r:r + 1, -r:r + 1] * s.cell_m
            ku = kx * math.cos(a) + ky * math.sin(a)
            kv = -kx * math.sin(a) + ky * math.cos(a)
            K = ((np.abs(ku) <= L / 2) & (np.abs(kv) <= W / 2)).astype(float)
            shape = (nv + 2 * r + 1, nu + 2 * r + 1)
            FK = np.fft.rfft2(K[::-1, ::-1], shape)
            num = np.fft.irfft2(np.fft.rfft2(Hz, shape) * FK, shape)[r:r + nv, r:r + nu]
            den = np.fft.irfft2(np.fft.rfft2(ok.astype(float), shape) * FK, shape)[r:r + nv, r:r + nu]
            good = den >= s.window_seen_frac * K.sum()
            if not good.any():
                continue
            mean = np.where(good, num / np.maximum(den, 1e-9), -np.inf)
            score = mean - s.centre_prior * np.hypot(UU, VV)
            j = int(np.argmax(score))
            if score.flat[j] > best[2]:
                cu, cv = UU.flat[j], VV.flat[j]
                du, dv = UU - cu, VV - cv
                mu = du * math.cos(a) + dv * math.sin(a)
                mv = -du * math.sin(a) + dv * math.cos(a)
                best = (((np.abs(mu) <= L / 2) & (np.abs(mv) <= W / 2), (cu, cv, yaw)), float(mean.flat[j]), float(score.flat[j]))
        return best[:2]

    def _estimate(self, pad, p, sig, n_occ, n_exp, expected_top_m) -> PadHeight:
        s = self.s
        n = len(p)
        occ_frac = n_occ / max(n + n_occ, 1)
        if n_exp <= 0:
            return PadHeight(None, n, None, 0.0, "no_points", occluded_frac=occ_frac, notes="no camera sees the pad")
        if occ_frac > s.occluded_max or n < s.min_point_frac * n_exp:
            method = "occluded" if n_occ > 0 else "no_points"
            return PadHeight(None, n, None, 0.0, method, occluded_frac=occ_frac, expected_points=n_exp,
                             notes=f"{n} of {n_exp} expected points, {occ_frac:.0%} occluded")
        H, C, (UU, VV) = self.height_grid(pad, p)
        ok = np.isfinite(H)
        cell_area = s.cell_m ** 2
        sig_px = float(np.median(sig)) if len(sig) else 0.002
        n_cell = float(np.median(C[ok])) if ok.any() else 1.0
        # one cell's noise from the model: the white part over the cell's points, plus the smooth ripple (half sigma)
        sig_cell = math.sqrt((1.2533 * sig_px) ** 2 / max(n_cell, 1.0) + (0.5 * sig_px) ** 2)
        point_frac = min(1.0, n / max(n_exp, 1))
        c_pts = point_frac * (1 - occ_frac)
        win, wmean = self._best_window(H, UU, VV)
        if win is None:
            return PadHeight(None, n, None, 0.0, "no_points", occluded_frac=occ_frac, expected_points=n_exp,
                             notes="no window with enough seen cells")
        mask, (wu, wv, wyaw) = win
        if wmean < s.empty_max_m:
            res = PadHeight(self.table_z, n, 0.0, float(c_pts), "empty", top_max_m=self.table_z, sigma_cell_m=sig_cell,
                            occluded_frac=occ_frac, expected_points=n_exp, notes=f"highest window {wmean * 1000:.1f} mm")
            return self._plausible(res, expected_top_m)
        # plane over the window, then over the window grown to a large phone's footprint, keeping only the cells that
        # are not below the plane by more than lo_k sigma (lower layers, the table round a short top phone)
        a = math.radians(wyaw)
        du, dv = UU - wu, VV - wv
        mu = du * math.cos(a) + dv * math.sin(a)
        mv = -du * math.sin(a) + dv * math.cos(a)
        L, W = s.grow_m
        grown = ok & (np.abs(mu) <= L / 2) & (np.abs(mv) <= W / 2)
        # start flat at the window's median and keep the window cells near it: a window that also covers table or a
        # lower layer (the top phone partly hidden) then fits the upper level, not a tilted blend of the two
        c0 = float(np.median(H[mask & ok]))
        inl = mask & ok & (np.abs(H - c0) < max(2.5 * sig_cell, s.empty_max_m))
        if inl.sum() < 3:
            inl = mask & ok
        A = B = 0.0
        sc = sig_cell
        for _ in range(s.rounds):
            A, B, c0 = fit_plane(UU[inl], VV[inl], H[inl])
            r = H - (A * UU + B * VV + c0)
            sc = max(sig_cell, 1.4826 * float(np.median(np.abs(r[inl]))))
            lo = s.lo_k * sc if s.lo_cap_m is None else min(s.lo_k * sc, s.lo_cap_m)
            region = grown if (s.grow_max_sigma_m is None or sig_cell <= s.grow_max_sigma_m) else (mask & ok)
            new = region & (r > -lo) & (r < s.hi_k * sc)
            if new.sum() < 3 or np.array_equal(new, inl):
                break
            inl = new
        A, B, c0 = fit_plane(UU[inl], VV[inl], H[inl])
        plane = A * UU + B * VV + c0
        resid = 1.4826 * float(np.median(np.abs((H - plane)[inl])))
        # the plane's highest point over a large phone's footprint at the window, and its value at the pad centre,
        # kept inside the range the plane spans there (the centre can lie off the top phone)
        foot = (np.abs(mu) <= L / 2) & (np.abs(mv) <= W / 2)
        top_max = float(plane[foot].max())
        top_min = float(plane[foot].min())
        top_centre = min(max(float(c0), top_min), top_max)
        tilt = tilt_of(A, B)
        area = float(inl.sum()) * cell_area
        if float(np.mean(plane[inl])) < s.empty_max_m:
            # the window found a ripple of the noise, and the plane over the cells round it sits on the table
            res = PadHeight(self.table_z, n, 0.0, float(c_pts), "empty", top_max_m=self.table_z, sigma_cell_m=sig_cell,
                            occluded_frac=occ_frac, expected_points=n_exp,
                            notes=f"highest window {wmean * 1000:.1f} mm, its plane {float(np.mean(plane[inl])) * 1000:.1f} mm")
            return self._plausible(res, expected_top_m)
        c_area = min(1.0, area / (0.6 * SMALL_PHONE_AREA))
        c_fit = 1.0 / (1.0 + max(0.0, resid / max(sig_cell, 1e-4) - 1.5) ** 2)
        c_tilt = 1.0 if tilt < s.max_tilt_deg else 0.3
        conf = float(max(0.0, min(1.0, c_pts * c_area * c_fit * c_tilt)))
        notes = f"window at ({wu * 1000:.0f}, {wv * 1000:.0f}) mm yaw {wyaw:.0f} deg, mean {wmean * 1000:.1f} mm"
        if occ_frac > s.occluded_warn:
            conf = min(conf, 0.4)
            notes += f"; {occ_frac:.0%} of the footprint hidden"
        res = PadHeight(self.table_z + top_centre, n, tilt, conf, "plane", top_max_m=self.table_z + top_max,
                        sigma_cell_m=resid, top_area_m2=area, occluded_frac=occ_frac, expected_points=n_exp, notes=notes)
        return self._plausible(res, expected_top_m)

    def _plausible(self, res: PadHeight, expected_top_m):
        if expected_top_m is None or res.top_m is None:
            return res
        if abs(res.top_m - expected_top_m) > self.s.plausible_m:
            res.notes = (res.notes + "; " if res.notes else "") + f"expected {expected_top_m * 1000:.0f} mm, measured {res.top_m * 1000:.0f} mm"
            res.method = "implausible"
            res.confidence = min(res.confidence, 0.25)
        return res


def box_rotation(yaw_deg=0.0, roll_deg=0.0, pitch_deg=0.0) -> np.ndarray:
    """Columns are the box's axes in the world (long, wide, thick): roll about the long axis, pitch about the
    wide axis, then yaw about z."""
    r, p, y = (math.radians(v) for v in (roll_deg, pitch_deg, yaw_deg))
    Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    Rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def render_depth(camera: PadCamera, boxes: Sequence[tuple], table_z: float = 0.0, roi=None) -> np.ndarray:
    """Exact depth (along the optical axis, m) of oriented boxes on a table plane, for tests and offline studies.
    boxes: (centre xyz, R with the box axes as columns, size xyz). Pixels outside roi = (v0, v1, u0, u1) are 0."""
    W, H = camera.res
    v0, v1, u0, u1 = roi if roi is not None else (0, H, 0, W)
    vv, uu = np.mgrid[v0:v1, u0:u1]
    f, cx, cy = camera.f, (W - 1) / 2, (H - 1) / 2
    dc = np.stack([(uu - cx) / f, -(vv - cy) / f, -np.ones_like(uu, dtype=float)], axis=-1).reshape(-1, 3)
    M = np.asarray(camera.M, float)
    dirs = dc @ M[:3, :3]                       # world direction per pixel, scaled so the optical-axis depth is t
    o = M[3, :3]
    with np.errstate(divide="ignore", invalid="ignore"):
        t_best = np.where(dirs[:, 2] < 0, (table_z - o[2]) / dirs[:, 2], np.inf)
        for centre, R, size in boxes:
            R = np.asarray(R, float)
            oc = (o - np.asarray(centre, float)) @ R            # origin in the box frame
            dl = dirs @ R
            half = np.asarray(size, float) / 2
            t1 = (-half - oc) / dl
            t2 = (half - oc) / dl
            tn = np.nanmax(np.minimum(t1, t2), axis=1)
            tf = np.nanmin(np.maximum(t1, t2), axis=1)
            hit = (tn <= tf) & (tf > 0)
            t_best = np.where(hit & (tn < t_best), tn, t_best)
    out = np.zeros((H, W))
    out[v0:v1, u0:u1] = np.where(np.isfinite(t_best), t_best, 0.0).reshape(vv.shape)
    return out


def stack_top_fn(estimator: PadHeightEstimator, frames_fn=None, min_confidence: float = 0.5, use: str = "top_max",
                 expected_fn=None):
    """A `stack_top_fn(pad_name) -> Optional[float]` for the sorting loop's hook: refreshes the frames with
    frames_fn() (camera name -> depth) when given, measures the pad and returns the stack top in metres above the
    table (`top_max_m`, the highest point a set-down must clear, by default; `use="top"` for the centre value), or
    None when the measurement is refused or below min_confidence (the loop then keeps its dead reckoning and the
    force backstop). expected_fn(pad) -> the dead-reckoned top, passed as the sanity check."""
    def fn(pad_name: str) -> Optional[float]:
        if frames_fn is not None:
            estimator.update(frames_fn())
        r = estimator.measure(pad_name, expected_fn(pad_name) if expected_fn else None)
        if not r.ok(min_confidence):
            return None
        v = r.top_max_m if use == "top_max" else r.top_m
        return None if v is None else float(v) - estimator.table_z
    return fn


def timed_measure_all(est: PadHeightEstimator, expected=None):
    t0 = time.perf_counter()
    out = est.measure_all(expected)
    return out, time.perf_counter() - t0
