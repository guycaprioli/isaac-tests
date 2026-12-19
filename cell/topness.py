"""Topness from a point cloud: which phones of a pile have another phone over them, from any camera's world points.

The overhead's own ranking (cell.perception.under_score) compares touching boxes. This module adds a second
opinion from a cloud in world coordinates (a second D435 at an angle, or the wrist camera flying over the pile):
the points inside a phone's footprint that stand clearly above the phone's own face are something lying on it.
The threshold follows the depth noise (the cloud's own scatter), so a noisy camera says "cannot tell" rather than
"covered" (see results/area-11-edge-cases.md, the view_* comparison).

Pure numpy: no stage, no renderer.
"""
from __future__ import annotations

import math
from typing import Callable, List, Optional

import numpy as np

from cell.perception import RANK_TOL_M, UNDER_FLAG, Perception, under_score

CLOUD_FLAG = 0.20           # this share of the points in a footprint above the phone's own face: something lies on it
MIN_POINTS = 40             # fewer points than this in a footprint and the cloud says nothing (occluded, or off the view)
STEP_M = 0.006              # a phone is 7 to 12 mm thick: this is the least step that counts as a phone over it


def points_in_footprint(pts: np.ndarray, det, shrink: float = 0.006) -> np.ndarray:
    """The points whose (x, y) lie inside det's rectangle (length x width, yaw), less `shrink` all round."""
    if pts is None or len(pts) == 0:
        return np.zeros((0, 3))
    c, s = math.cos(math.radians(det.yaw_deg)), math.sin(math.radians(det.yaw_deg))
    dx, dy = pts[:, 0] - det.x, pts[:, 1] - det.y
    u, v = c * dx + s * dy, -s * dx + c * dy
    keep = (np.abs(u) <= det.length / 2 - shrink) & (np.abs(v) <= det.width / 2 - shrink)
    return pts[keep]


def cloud_under(det, pts: np.ndarray, sigma_m: float = 0.0, step_m: float = STEP_M, min_points: int = MIN_POINTS) -> Optional[float]:
    """The share of the cloud inside det's footprint that stands above the phone's own face (its lower third of heights)
    by more than max(step_m, 1.5 sigma). None when the footprint holds too few points to say."""
    inside = points_in_footprint(pts, det)
    if len(inside) < min_points:
        return None
    z = inside[:, 2]
    ref = float(np.percentile(z, 35))
    return float(np.mean(z > ref + max(step_m, 1.5 * sigma_m)))


class RankedPerception:
    """A perception whose pick_order also asks a cloud. `points_fn()` returns the cloud's world points (N x 3) or None;
    `sigma_m` is the noise of that cloud's heights. Everything else is the inner perception's."""

    def __init__(self, inner, points_fn: Callable[[], Optional[np.ndarray]], sigma_m: float = 0.0):
        self.inner, self.points_fn, self.sigma_m = inner, points_fn, sigma_m
        self.rounds, self.cloud_flags, self.cloud_blind = 0, 0, 0

    def __getattr__(self, name):
        return getattr(self.inner, name)

    def find_phones(self):
        return self.inner.find_phones()

    def pick_order(self):
        found = self.inner.find_phones()
        free = [d for d in found if not d.covered]
        if not free and found:
            return sorted(found, key=lambda d: (-round(d.z_top, 3), d.tilt_deg))
        pts = self.points_fn()
        self.rounds += 1
        flag = {}
        for d in free:
            c = cloud_under(d, pts, self.sigma_m) if pts is not None else None
            if c is None:
                self.cloud_blind += 1
            flagged = under_score(d, found) >= UNDER_FLAG or (c is not None and c >= CLOUD_FLAG)
            self.cloud_flags += int(c is not None and c >= CLOUD_FLAG)
            flag[id(d)] = flagged
        return sorted(free, key=lambda d: (d.tilt_deg > Perception.FLAT_ENOUGH_DEG, flag[id(d)], -round(d.z_top, 3), d.tilt_deg))


def lookat_matrix(pos, target, up=(0.0, 0.0, 1.0)) -> np.ndarray:
    """Camera-to-world, row-vector layout (USD): the camera at `pos` looking at `target`, -Z forward, +Y up in the image."""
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


def visible_flags(centres: np.ndarray, world_to_pixel: Callable, depth: np.ndarray, tol_m: float = 0.015) -> np.ndarray:
    """For each of `centres` (N x 3 world points: top-face centres) whether the camera sees it: the exact depth image at the
    centre's pixel is within `tol_m` of the centre's own distance along the optical axis."""
    flags, H, W = np.zeros(len(centres), dtype=bool), depth.shape[0], depth.shape[1]
    for i, p in enumerate(centres):
        r = world_to_pixel(p)
        if r is None:
            continue
        u, v, d = r
        iu, iv = int(round(u)), int(round(v))
        flags[i] = 0 <= iu < W and 0 <= iv < H and abs(float(depth[iv, iu]) - d) <= tol_m
    return flags


def visible_fraction(centres: np.ndarray, world_to_pixel: Callable, depth: np.ndarray, tol_m: float = 0.015) -> float:
    """The share of `centres` one camera sees (see visible_flags); nan for no centres."""
    return float(visible_flags(centres, world_to_pixel, depth, tol_m).mean()) if len(centres) else float("nan")
