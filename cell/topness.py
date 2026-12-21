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

from cell import motion_outcome as MO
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


def face_plane(inside: np.ndarray, tol_m: float, min_share: float = 0.25, iters: int = 80, seed: int = 0):
    """The phone's own face in its footprint's points: RANSAC planes (inliers within tol_m), and of those holding at
    least min_share of the points the LOWEST at the footprint's centre (a phone lying over part of this one is a
    higher plane; the face itself may be tilted). Returns (a, b, c) with z = a x + b y + c, or None."""
    r = np.random.default_rng(seed)
    P = inside if len(inside) <= 3000 else inside[r.choice(len(inside), 3000, replace=False)]
    cx, cy = P[:, 0].mean(), P[:, 1].mean()
    X = np.c_[P[:, 0] - cx, P[:, 1] - cy, np.ones(len(P))]
    best = None
    for _ in range(iters):
        idx = r.choice(len(P), 3, replace=False)
        try:
            coef = np.linalg.solve(X[idx], P[idx, 2])
        except np.linalg.LinAlgError:
            continue
        if math.hypot(coef[0], coef[1]) > 1.2:          # steeper than 50 deg: not a face a camera above reads
            continue
        inl = np.abs(X @ coef - P[:, 2]) < tol_m
        if inl.mean() < min_share:
            continue
        coef, *_ = np.linalg.lstsq(X[inl], P[inl, 2], rcond=None)      # refit on the inliers
        if best is None or coef[2] < best[2] - tol_m or (abs(coef[2] - best[2]) <= tol_m and inl.sum() > best_n):
            best, best_n = coef, int(inl.sum())
    if best is None:
        return None
    return float(best[0]), float(best[1]), float(best[2] - best[0] * cx - best[1] * cy)


def cloud_under(det, pts: np.ndarray, sigma_m: float = 0.0, step_m: float = STEP_M, min_points: int = MIN_POINTS) -> Optional[float]:
    """The share of the cloud inside det's footprint that stands above the phone's own face by more than
    max(step_m, 1.5 sigma). The face is the lowest plane holding 30 percent of the footprint's points (face_plane), so a
    tilted free phone is not read as covered; with no such plane, the footprint's 35th height percentile as before.
    None when the footprint holds too few points to say."""
    inside = points_in_footprint(pts, det)
    if len(inside) < min_points:
        return None
    thr = max(step_m, 1.5 * sigma_m)
    plane = face_plane(inside, tol_m=max(0.002, 0.5 * thr, 1.5 * sigma_m), min_share=0.3)
    if plane is None:
        ref = float(np.percentile(inside[:, 2], 35))
        return float(np.mean(inside[:, 2] > ref + thr))
    a, b, c = plane
    return float(np.mean(inside[:, 2] - (a * inside[:, 0] + b * inside[:, 1] + c) > thr))


class RankedPerception:
    """A perception whose pick_order also asks a cloud. `points_fn()` returns the cloud's world points (N x 3) or None;
    `sigma_m` is the noise of that cloud's heights. Everything else is the inner perception's.

    `fallbacks`: more clouds, (points_fn, sigma_m) each, sigma_m a number or a callable read after points_fn ran; asked
    in order, lazily (a fallback's points_fn runs only in a round where the clouds before it say nothing about some
    candidate), for each candidate the clouds before it cannot judge (cloud_under None: too few points in the
    footprint, or no cloud at all). The wrist pre-scan's cloud first and the overhead quad's after it
    (results/area-3-quad-low.md). `cloud_source` counts which cloud judged each candidate (0 the primary)."""

    def __init__(self, inner, points_fn: Callable[[], Optional[np.ndarray]], sigma_m: float = 0.0, fallbacks=()):
        self.inner, self.points_fn, self.sigma_m = inner, points_fn, sigma_m
        self.fallbacks = list(fallbacks)
        self.rounds, self.cloud_flags, self.cloud_blind = 0, 0, 0
        self.cloud_source: dict = {}
        self.last_top: Optional[float] = None    # the highest phone top the overhead saw last round (the pre-scan's height)
        self.last_flagged: set = set()           # ids of the last pick_order's candidates the cloud or the overhead flagged

    def was_flagged(self, det) -> bool:
        """Whether the last pick_order flagged det (something lies on it): the triggered pre-scan's plan leaves those out."""
        return id(det) in self.last_flagged

    def __getattr__(self, name):
        return getattr(self.inner, name)

    def find_phones(self):
        return self.inner.find_phones()

    def pick_order(self):
        found = self.inner.find_phones()
        self.last_flagged = set()
        if found:
            self.last_top = max(d.z_top for d in found)
        free = [d for d in found if not d.covered]
        if not free and found:
            return sorted(found, key=lambda d: (-round(d.z_top, 3), d.tilt_deg))
        sources = [(self.points_fn, self.sigma_m)] + self.fallbacks
        clouds = {}                                  # source index -> (points, sigma), filled on first use this round

        def cloud(i):
            if i not in clouds:
                fn, sg = sources[i]
                p = fn()
                clouds[i] = (p, float(sg() if callable(sg) else sg))
            return clouds[i]

        self.rounds += 1
        flag = {}
        for d in free:
            c = None
            for i in range(len(sources)):
                pts, sg = cloud(i)
                c = cloud_under(d, pts, sg) if pts is not None else None
                if c is not None:
                    self.cloud_source[i] = self.cloud_source.get(i, 0) + 1
                    break
            if c is None:
                self.cloud_blind += 1
            flagged = under_score(d, found) >= UNDER_FLAG or (c is not None and c >= CLOUD_FLAG)
            self.cloud_flags += int(c is not None and c >= CLOUD_FLAG)
            flag[id(d)] = flagged
        self.last_flagged = {k for k, v in flag.items() if v}
        return sorted(free, key=lambda d: (Perception.tilt_ranked_last(d), flag[id(d)], -round(d.z_top, 3), d.tilt_deg))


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


# --- The wrist pre-scan (SortSettings.prescan) ------------------------------------------------------------------------
# results/area-3-view-fusion.md: three straight-down D405 snapshots 0.35 m over the mound top resolve every phone-on-phone
# step (0.4 mm cell error) where fused D435 views cannot. Before each round of picks the arm carries the wrist camera over
# the pile in those poses through the loop's own joint-space transits, the clouds are fused, and RankedPerception asks
# the fused cloud which overhead candidates have something lying on them.
PRESCAN_RANGE_M = 0.35                                   # the camera this far over the mound top
PRESCAN_OFFSETS = ((0.0, -0.07), (-0.07, 0.05), (0.07, 0.05))   # m from the pile centre: the study's three poses
PRESCAN_TOP_DEFAULT_M = 0.10                             # the mound top assumed before the overhead has said anything
PRESCAN_RADIUS_M = 0.30                                  # points kept within this of the pile centre
PRESCAN_Z_MAX_M = 0.25                                   # and below this height (no arm, no tool in the cloud)
LOCAL_MERGE_RADIUS_M = 0.12                              # a local rescan's points replace the cloud's within this of its centre


def prescan_poses(centre, tool_length_m: float, top_z_m: float = PRESCAN_TOP_DEFAULT_M, n: int = 3,
                  range_m: float = PRESCAN_RANGE_M, min_tcp_z_m: float = 0.15, offsets=PRESCAN_OFFSETS) -> List[tuple]:
    """TCP poses (x, y, z) in mm, tool down, for an n-pose pre-scan (n = 1, 2 or 3) with the wrist camera `range_m`
    over the mound top. The camera sits on the flange, so it is tool_length above the TCP; the TCP never goes below
    `min_tcp_z_m` (the loop's hover). n = 2 takes the two north poses (either side of the centre line)."""
    if n not in (1, 2, 3):
        raise ValueError(f"prescan poses: n = {n}, expected 1, 2 or 3")
    use = {1: [(0.0, 0.0)], 2: list(offsets[1:3]), 3: list(offsets)}[n]
    z = max(min_tcp_z_m, top_z_m + range_m - tool_length_m)
    return [((centre[0] + dx) * 1000.0, (centre[1] + dy) * 1000.0, z * 1000.0) for dx, dy in use]


def cloud_from_depth(depth: np.ndarray, model, centre, stride: int = 3, radius_m: float = PRESCAN_RADIUS_M,
                     z_max_m: float = PRESCAN_Z_MAX_M) -> np.ndarray:
    """World points of a depth image (every `stride`-th pixel) round the pile: model.pixels_to_world(u, v, depth)."""
    d = np.asarray(depth, dtype=float)[::stride, ::stride]
    vv, uu = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
    ok = np.isfinite(d) & (d > 0.05) & (d < 1.5)
    if not ok.any():
        return np.zeros((0, 3))
    w = np.asarray(model.pixels_to_world(uu[ok], vv[ok], d[ok]), dtype=float)
    keep = (np.hypot(w[:, 0] - centre[0], w[:, 1] - centre[1]) < radius_m) & (w[:, 2] > 0.003) & (w[:, 2] < z_max_m)
    return w[keep]


class WristPrescan:
    """Callable: one pre-scan round. `arm` moves (move_joint_space_to_pose_mm, the loop's transit), `capture()` returns
    the wrist frame (a dict with distance_to_image_plane, noise already applied) and `model` the wrist camera model at
    the pose the arm is at. After the poses the arm goes to `park_mm` if given (out of the overhead's view). `top_fn()`
    returns the mound top the overhead last saw (None: the default). Keeps the fused cloud (`points()`) and the cost:
    rounds, poses flown and failed, sim and wall seconds.

    Tall piles (issues #114, #161): `min_tcp_fn()` gives the loop's present pile hover in m (cell.pile_top.pile_heights;
    None or a function returning None: 0.15 m as before), the lowest TCP a pose may have, and in a tall pile the height the
    park move leaves the pile at (straight up or across at it, then straight down onto park_mm). With an arm that has an
    inverse kinematics (inverse_kinematics answers), a pose out of reach tool-down is brought down to that lowest TCP
    (`poses_lowered`) or, still out of reach, skipped and reported (`poses_skipped_reach`): the far edge of the patch at a
    12 in pile's pre-scan height (TCP 0.655 m, 0.68 m from the base) is out of reach tool-down (issue #161).

    Every move result is classified (issue #71, cell.motion_outcome): a refused or soft pose is skipped (counted
    failed); a fault (a controller error, the e-stop, a disconnect, an unknown code) raises ControllerError at once, no
    further pose and no park, unless `auto_recover` (sort_pile sets it from the loop's policy: sim backends only) clears a
    positive controller code with arm.recover() and the pose counts failed."""

    def __init__(self, arm, capture: Callable[[], dict], model, centre, tool_length_m: float, n_poses: int = 3,
                 speed_deg_s: Optional[float] = None, acc_deg_s2: Optional[float] = None, park_mm=None,
                 top_fn: Optional[Callable[[], Optional[float]]] = None, sim_time: Optional[Callable[[], float]] = None, log=None,
                 auto_recover: bool = False, min_tcp_fn: Optional[Callable[[], Optional[float]]] = None):
        self.arm, self.capture, self.model, self.centre = arm, capture, model, tuple(centre)
        self.tool_length_m, self.n_poses = tool_length_m, n_poses
        self.speed, self.acc, self.park_mm, self.top_fn = speed_deg_s, acc_deg_s2, park_mm, top_fn
        self.sim_time = sim_time or (lambda: float(getattr(arm, "sim_time", 0.0)))
        self.log = log or (lambda m: None)
        self.auto_recover = bool(auto_recover)
        self.min_tcp_fn = min_tcp_fn
        self.pts: Optional[np.ndarray] = None
        self.rounds = self.poses_ok = self.poses_failed = self.local_rounds = 0
        self.poses_lowered = self.poses_skipped_reach = 0
        self.reach_log: List[dict] = []
        self.sim_s = self.wall_s = 0.0
        self.per_round: List[dict] = []

    def points(self) -> Optional[np.ndarray]:
        return self.pts

    def __call__(self, reason: str = "every_round"):
        """The full scan: n_poses poses over the pile centre; the fused cloud replaces the last one."""
        top = self._top()
        self._scan(prescan_poses(self.centre, self.tool_length_m, top, self.n_poses, min_tcp_z_m=self._min_tcp()), None, reason)

    def local(self, x: float, y: float, radius_m: float = LOCAL_MERGE_RADIUS_M, reason: str = "local"):
        """A local rescan (SortSettings.prescan_mode "triggered"): one straight-down pose centred on (x, y) m, at the
        same height over the mound top; the points within radius_m of (x, y) replace the last cloud's there, the rest
        of the last cloud is kept. With no earlier cloud the new pose's points are the cloud."""
        top = self._top()
        self._scan(prescan_poses((x, y), self.tool_length_m, top, 1, min_tcp_z_m=self._min_tcp()), (x, y, radius_m), reason)

    def _top(self) -> float:
        top = self.top_fn() if self.top_fn is not None else None
        return PRESCAN_TOP_DEFAULT_M if top is None else max(top, 0.0)

    def _z_max(self) -> float:
        """The cloud's height cut: PRESCAN_Z_MAX_M (0.25 m) as before, the mound top plus 0.05 m over a taller pile (issue #161;
        the tool is 0.15 m over the top at the pre-scan pose, so still out of the cloud)."""
        return max(PRESCAN_Z_MAX_M, self._top() + 0.05)

    def _min_tcp(self) -> float:
        v = self.min_tcp_fn() if self.min_tcp_fn is not None else None
        return 0.15 if v is None else max(0.15, float(v))

    def _reachable(self, x, y, z) -> Optional[bool]:
        """Whether the arm's IK reaches (x, y, z) mm tool down; None when the arm has no IK to ask."""
        ik = getattr(self.arm, "inverse_kinematics", None)
        if ik is None:
            return None
        try:
            from cell.arm import tool_down_rpy
            code, q = ik(x, y, z, *tool_down_rpy(0.0))
        except Exception:
            return None
        if q is None and code != 0:
            from cell.arm import CODE_NOT_READY
            if code == CODE_NOT_READY:
                return None
        return code == 0 and q is not None

    def _reach_poses(self, poses):
        """Each pose as given, brought down to the lowest TCP when out of reach there, or dropped (reported)."""
        out, low = [], self._min_tcp() * 1000.0
        for x, y, z in poses:
            ok = self._reachable(x, y, z)
            if ok is None or ok:
                out.append((x, y, z))
                continue
            if z > low + 1.0 and self._reachable(x, y, low):
                self.poses_lowered += 1
                self.reach_log.append({"pose": (round(x), round(y), round(z)), "action": "lowered", "z": round(low)})
                self.log(f"RESULT   prescan: pose ({x:.0f}, {y:.0f}, {z:.0f}) mm out of reach tool-down; flown lower at TCP z {low:.0f} mm (the pile hover)")
                out.append((x, y, low))
                continue
            self.poses_skipped_reach += 1
            self.reach_log.append({"pose": (round(x), round(y), round(z)), "action": "skipped"})
            self.log(f"RESULT   prescan: pose ({x:.0f}, {y:.0f}, {z:.0f}) mm out of reach tool-down, also at TCP z {low:.0f} mm; skipped "
                     f"({math.hypot(x, y) / 1000:.3f} m from the base)")
        return out

    def _park(self):
        """To park_mm; in a tall pile (the lowest TCP above 0.15 m) first across at that height, then straight down."""
        px, py, pz = self.park_mm
        low = self._min_tcp() * 1000.0
        if low > 150.0 + 1e-6 and pz < low:
            code = self.arm.move_joint_space_to_pose_mm(px, py, low, tool_down=True, yaw_deg=0.0, speed_deg_s=self.speed, mvacc_deg_s2=self.acc)
            MO.check(self.arm, code, f"prescan park via ({px:.0f}, {py:.0f}, {low:.0f}) (over the pile top)", auto_recover=self.auto_recover)
            code = self.arm.move_to_pose_mm(px, py, pz, tool_down=True, yaw_deg=0.0)
            MO.check(self.arm, code, f"prescan park down to {tuple(round(v) for v in self.park_mm)}", auto_recover=self.auto_recover)
            return
        code = self.arm.move_joint_space_to_pose_mm(*self.park_mm, tool_down=True, yaw_deg=0.0, speed_deg_s=self.speed, mvacc_deg_s2=self.acc)
        MO.check(self.arm, code, f"prescan park {tuple(round(v) for v in self.park_mm)}", auto_recover=self.auto_recover)

    def _scan(self, poses, local, reason):
        import time
        t_sim, t_wall = self.sim_time(), time.time()
        clouds, ok = [], 0
        n_planned = len(poses)
        poses = self._reach_poses(poses)
        for x, y, z in poses:
            code = self.arm.move_joint_space_to_pose_mm(x, y, z, tool_down=True, yaw_deg=0.0, speed_deg_s=self.speed, mvacc_deg_s2=self.acc)
            try:
                MO.check(self.arm, code, f"prescan pose ({x:.0f}, {y:.0f}, {z:.0f})", auto_recover=self.auto_recover)
            except MO.ControllerError:
                self.poses_failed += 1
                self.log(f"RESULT   prescan: pose ({x:.0f}, {y:.0f}, {z:.0f}) mm fault (code {code}): the scan stops here")
                raise
            if code != 0:
                self.poses_failed += 1
                self.log(f"RESULT   prescan: pose ({x:.0f}, {y:.0f}, {z:.0f}) mm failed (code {code})")
                continue
            data = self.capture()
            clouds.append(cloud_from_depth(np.asarray(data["distance_to_image_plane"], dtype=float), self.model, self.centre,
                                           z_max_m=self._z_max()))
            ok += 1
        self.poses_ok += ok
        if self.park_mm is not None:
            self._park()
        new = np.vstack(clouds) if clouds else None
        if local is None:
            self.pts = new
        elif new is not None:
            lx, ly, r = local
            near_new = np.hypot(new[:, 0] - lx, new[:, 1] - ly) < r
            if self.pts is None:
                self.pts = new
            else:
                keep_old = np.hypot(self.pts[:, 0] - lx, self.pts[:, 1] - ly) >= r
                self.pts = np.vstack([self.pts[keep_old], new[near_new]])
        ds, dw = self.sim_time() - t_sim, time.time() - t_wall
        self.rounds += 1
        self.local_rounds += int(local is not None)
        self.sim_s += ds
        self.wall_s += dw
        kind = "full" if local is None else "local"
        self.per_round.append({"poses": ok, "points": 0 if self.pts is None else len(self.pts), "sim_s": ds, "wall_s": dw,
                               "kind": kind, "reason": reason})
        where = "" if local is None else f" centred ({local[0]:.3f}, {local[1]:.3f})"
        at = f"at TCP z {poses[0][2]:.0f} mm" if poses else "(every pose out of reach)"
        self.log(f"RESULT   prescan round {self.rounds}: {kind}{where}, reason {reason}, {ok} of {n_planned} poses {at}, "
                 f"{0 if self.pts is None else len(self.pts)} points, {ds:.1f} s sim, {dw:.1f} s wall")

    def summary(self) -> str:
        n = max(1, self.rounds)
        reach = (f", {self.poses_lowered} lowered and {self.poses_skipped_reach} skipped for reach"
                 if self.poses_lowered or self.poses_skipped_reach else "")
        return (f"prescan: {self.rounds} rounds ({self.local_rounds} local), {self.poses_ok} poses flown ({self.poses_failed} failed{reach}), "
                f"{self.sim_s / n:.1f} s sim and {self.wall_s / n:.1f} s wall per round")
