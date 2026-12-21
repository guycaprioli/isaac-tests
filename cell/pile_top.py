"""The pile top from the overhead depth, and the loop heights derived from it (issues #114, #161; FMEA row G10).

Owner decision 2026-12-21 (issue #161): piles up to 12 in (0.305 m) must be handled. Before this module the pick hover,
the wrist refine, the carry and the return transit (the swing back from the pads to the pile) ran at an absolute 150 mm
TCP (SortSettings.hover_mm) and the pre-scan assumed a 0.10 m mound top until the overhead had reported one
(cell.topness.PRESCAN_TOP_DEFAULT_M). A held phone carried at 0.15 m is dragged through a 0.20 m pile; a 0.30 m pile
stands above the hover itself.

`pile_top_from_depth` reads the top off one overhead (cam1) depth frame: the world heights of the valid pixels inside the
pile patch (a disc round the pile centre), a high percentile of them. `pile_heights` turns a measured top into the loop's
heights: at or below the top the fixed heights were set for (PILE_TOP_ASSUMED_M, the pre-scan's default) they are today's,
unchanged; above it every hover and carry height is the top plus a margin, capped by an envelope (the ceiling's own check
refuses anything over 1.12 m on top of that). The loop refuses its first move when the top is unknown.

Pure numpy: no stage, no renderer.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, Optional

import numpy as np

# --- The estimate ----------------------------------------------------------------------------------------------------
# The percentile: the highest pixels of a mound are its top phone's face, at least a phone's footprint (150 x 72 mm,
# 0.011 m2), against a 0.25 m disc (0.196 m2): 5.5 percent of the patch. The 99th percentile sits inside that face, so it
# reads the top while a scatter of flying pixels (D435 edge artefacts, a hole's rim) up to 1 percent of the patch cannot
# lift it; the maximum would follow a single flying pixel. Holes (no depth: 0, nan, inf) are left out before the
# percentile, so a patch with holes reads the same top from its valid pixels; too few valid pixels and the estimate is
# not valid.
PILE_TOP_PERCENTILE = 99.0
PILE_TOP_RADIUS_M = 0.25            # the patch: the 0.36 m pile square's corners are 0.255 m from its centre
PILE_TOP_Z_MAX_M = 0.45             # higher points are not the pile (the arm, the tool, a hand): a 12 in pile is 0.305 m
PILE_TOP_MIN_VALID = 0.20           # this share of the patch's pixels must hold depth
PILE_TOP_MIN_POINTS = 200           # and at least this many
PILE_TOP_MAX_AGE_S = 120.0          # an older frame is stale: about six pick cycles of 12 to 20 s (sim seconds)
PILE_TOP_ARM_CLEAR_M = 0.15         # a frame taken with the TCP within the patch radius plus this does not update the top:
                                    # the arm over the pile is in it (tall_pile30, 2026-12-21: an arm left at the hover after
                                    # a failed re-hover read as a 0.442 m top and stopped the run, results/area-4-pile-heights.md)

# --- The heights -----------------------------------------------------------------------------------------------------
PILE_TOP_ASSUMED_M = 0.10           # the top the fixed heights were set for (cell.topness.PRESCAN_TOP_DEFAULT_M): today's heights up to it
PILE_MARGIN_MM = 150.0              # above it: hover, refine, carry and swing-back TCP this far over the measured top
PILE_HOVER_MAX_MM = 500.0           # the envelope: a 12 in pile's hover is 455 mm; past this the run stops for the operator
PILE_FILTER_SLACK_M = 0.05          # the overhead's "not a phone, the arm" height follows the top plus this (tall piles only)

CODE_PILE_TOP_UNKNOWN = -916        # no valid pile top (no frame, too few valid pixels, stale): no move, the operator
CODE_PILE_TOO_TALL = -917           # the measured top needs a hover over PILE_HOVER_MAX_MM: no move, the operator
CODE_UNDER_PILE_TOP = -918          # a transit over the pile patch planned under the measured top plus margin: refused, nothing sent


@dataclass
class PileTop:
    """One estimate. z_m: the top (world z, table at 0) or None; valid: usable; age_s: how old the frame is (filled in by
    the source when asked); n_valid / n_patch: valid pixels and pixels in the patch; reason: why it is not valid."""
    z_m: Optional[float]
    valid: bool
    age_s: float = 0.0
    n_valid: int = 0
    n_patch: int = 0
    reason: str = ""
    t_frame: float = 0.0

    def describe(self) -> str:
        if not self.valid:
            return f"unknown ({self.reason})"
        return f"{self.z_m:.3f} m (overhead depth, p{PILE_TOP_PERCENTILE:g} of {self.n_valid} of {self.n_patch} patch pixels, frame {self.age_s:.0f} s old)"


def pile_top_from_points(pts: np.ndarray, n_patch: int, percentile: float = PILE_TOP_PERCENTILE, z_max_m: float = PILE_TOP_Z_MAX_M,
                         min_valid: float = PILE_TOP_MIN_VALID, min_points: int = PILE_TOP_MIN_POINTS, t_frame: float = 0.0) -> PileTop:
    """The estimate from the world points (N x 3) of the patch's valid pixels; n_patch counts every pixel in the patch,
    valid or not. Points above z_max_m are not the pile and are dropped (they count as not valid)."""
    pts = np.zeros((0, 3)) if pts is None else np.asarray(pts, dtype=float).reshape(-1, 3)
    z = pts[:, 2] if len(pts) else np.zeros(0)
    z = z[np.isfinite(z) & (z <= z_max_m)]
    n = int(len(z))
    if n_patch <= 0:
        return PileTop(None, False, n_valid=n, n_patch=n_patch, reason="the pile patch is outside the frame", t_frame=t_frame)
    if n < min_points or n < min_valid * n_patch:
        return PileTop(None, False, n_valid=n, n_patch=n_patch, t_frame=t_frame,
                       reason=f"{n} of {n_patch} patch pixels hold depth (need {min_points} and {min_valid:.0%})")
    return PileTop(max(0.0, float(np.percentile(z, percentile))), True, n_valid=n, n_patch=n_patch, t_frame=t_frame)


def pile_top_from_depth(depth: np.ndarray, model, centre, radius_m: float = PILE_TOP_RADIUS_M, stride: int = 2,
                        t_frame: float = 0.0, **kw) -> PileTop:
    """The pile top from one overhead depth image (metres along the optical axis; 0, nan or inf where there is none):
    every `stride`-th pixel is projected with model.pixels_to_world(u, v, d); the patch is the disc of radius_m round
    `centre` (x, y) on the table. A pixel with no depth is placed in the patch by where it would land on the table, so a
    hole counts against the valid share instead of vanishing."""
    if depth is None:
        return PileTop(None, False, reason="no overhead frame", t_frame=t_frame)
    d = np.asarray(depth, dtype=float)[::stride, ::stride]
    vv, uu = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
    ok = np.isfinite(d) & (d > 0.05)
    cx, cy = float(centre[0]), float(centre[1])
    pts = np.asarray(model.pixels_to_world(uu[ok], vv[ok], d[ok]), dtype=float).reshape(-1, 3) if ok.any() else np.zeros((0, 3))
    inside = np.hypot(pts[:, 0] - cx, pts[:, 1] - cy) < radius_m
    n_patch = int(inside.sum())
    if (~ok).any():                     # the holes: where each ray meets the table plane (z = 0)
        n_patch += int(_in_patch_on_table(model, uu[~ok], vv[~ok], cx, cy, radius_m).sum())
    return pile_top_from_points(pts[inside], n_patch, t_frame=t_frame, **kw)


def _in_patch_on_table(model, u, v, cx, cy, radius_m) -> np.ndarray:
    """Whether the rays of pixels (u, v) meet the table (z = 0) inside the patch: two points on each ray, intersected."""
    a = np.asarray(model.pixels_to_world(u, v, np.full(np.shape(u), 1.0)), dtype=float).reshape(-1, 3)
    b = np.asarray(model.pixels_to_world(u, v, np.full(np.shape(u), 2.0)), dtype=float).reshape(-1, 3)
    dz = b[:, 2] - a[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        s = np.where(np.abs(dz) > 1e-9, -a[:, 2] / dz, np.nan)
    p = a + (b - a) * s[:, None]
    return np.isfinite(s) & (s > 0) & (np.hypot(p[:, 0] - cx, p[:, 1] - cy) < radius_m)


class PileTopSource:
    """Callable: the latest estimate with its age. `update(depth, model, t)` is fed every overhead frame (DetectorLoop does
    it in the frame source); `clock()` gives the present time on the same clock as t (sim seconds). A frame whose own
    estimate is not valid does not replace a valid one younger than max_age_s: the last valid one is kept and ages."""

    def __init__(self, centre, clock: Callable[[], float], radius_m: float = PILE_TOP_RADIUS_M, max_age_s: float = PILE_TOP_MAX_AGE_S):
        self.centre, self.clock, self.radius_m, self.max_age_s = tuple(centre), clock, radius_m, max_age_s
        self.last: Optional[PileTop] = None           # the last valid estimate
        self.last_frame: Optional[PileTop] = None     # the last frame's estimate, valid or not
        self.frames = self.invalid_frames = self.occluded_frames = 0

    def update(self, depth, model, t: Optional[float] = None, occluded: str = "") -> PileTop:
        """Feed one frame. `occluded`: why the frame cannot be trusted (the arm over the patch): it is counted, not used."""
        t = float(self.clock() if t is None else t)
        if occluded:
            est = PileTop(None, False, reason=occluded, t_frame=t)
            self.occluded_frames += 1
        else:
            est = pile_top_from_depth(depth, model, self.centre, self.radius_m, t_frame=t)
        self.frames += 1
        self.last_frame = est
        if est.valid:
            self.last = est
        else:
            self.invalid_frames += 1
        return est

    def __call__(self) -> PileTop:
        now = float(self.clock())
        if self.last is None:
            why = self.last_frame.reason if self.last_frame is not None else "no overhead frame yet"
            return PileTop(None, False, reason=why)
        age = max(0.0, now - self.last.t_frame)
        if age > self.max_age_s:
            return PileTop(None, False, age_s=age, n_valid=self.last.n_valid, n_patch=self.last.n_patch, t_frame=self.last.t_frame,
                           reason=f"the last valid frame is {age:.0f} s old (limit {self.max_age_s:.0f} s)")
        return PileTop(self.last.z_m, True, age_s=age, n_valid=self.last.n_valid, n_patch=self.last.n_patch, t_frame=self.last.t_frame)

    def filter_height_m(self, default_m: float = 0.10, assumed_m: float = PILE_TOP_ASSUMED_M, slack_m: float = PILE_FILTER_SLACK_M) -> float:
        """The overhead's "higher than this is the arm, not a phone" height: default_m (today's 0.10 m) unless the last
        valid estimate measured a tall pile, then that top plus slack_m."""
        e = self.last
        if e is None or not e.valid or e.z_m <= assumed_m:
            return default_m
        return max(default_m, e.z_m + slack_m)


# --- The heights -----------------------------------------------------------------------------------------------------
@dataclass
class PileHeights:
    """The loop's heights for one pick. hover_mm: the pile hover, the wrist refine, the carry and the return transit (TCP,
    mm); tall: the measured top is above the assumed one (the heights are derived, not today's); floor_mm: in a tall pile,
    the lowest TCP height a transit may have over the pile patch (None: no check, today's behaviour); ok False: no move
    (code, reason)."""
    top: Optional[PileTop]
    hover_mm: float
    tall: bool = False
    floor_mm: Optional[float] = None
    ok: bool = True
    code: int = 0
    reason: str = ""

    def describe(self) -> str:
        top = "not wired (fixed heights)" if self.top is None else self.top.describe()
        if not self.ok:
            return f"pile top {top}: {self.reason}"
        how = "top + margin" if self.tall else "fixed (top at or below the assumed 0.10 m)"
        return f"pile top {top}; hover, refine, carry and swing-back TCP {self.hover_mm:.0f} mm ({how})"


def pile_heights(top: Optional[PileTop], hover_mm: float, margin_mm: float = PILE_MARGIN_MM, assumed_m: float = PILE_TOP_ASSUMED_M,
                 hover_max_mm: float = PILE_HOVER_MAX_MM) -> PileHeights:
    """The heights for a measured top. None (no estimate wired): today's fixed hover_mm. Not valid: no move
    (CODE_PILE_TOP_UNKNOWN; the pile could be taller than the default). At or below assumed_m: today's hover_mm (the
    heights every scenario so far ran with). Above: max(hover_mm, top + margin), no move past hover_max_mm."""
    if top is None:
        return PileHeights(None, float(hover_mm))
    if not top.valid:
        return PileHeights(top, float(hover_mm), ok=False, code=CODE_PILE_TOP_UNKNOWN,
                           reason=f"pile top unknown ({top.reason}): it could be above the {assumed_m:.2f} m the fixed heights assume; no move (code {CODE_PILE_TOP_UNKNOWN})")
    if top.z_m <= assumed_m:
        return PileHeights(top, float(hover_mm))
    h = max(float(hover_mm), 1000.0 * top.z_m + margin_mm)
    if h > hover_max_mm:
        return PileHeights(top, h, tall=True, floor_mm=h, ok=False, code=CODE_PILE_TOO_TALL,
                           reason=f"pile top {top.z_m:.3f} m needs a hover at {h:.0f} mm, above the {hover_max_mm:.0f} mm envelope; no move (code {CODE_PILE_TOO_TALL})")
    return PileHeights(top, h, tall=True, floor_mm=h)


def arm_over_patch(arm, centre, radius_m: float = PILE_TOP_RADIUS_M, clear_m: float = PILE_TOP_ARM_CLEAR_M) -> str:
    """Why a frame taken now cannot be trusted for the top ("" when it can): the TCP within radius_m + clear_m of the
    patch centre. An arm that does not answer its position is not taken to be over the patch."""
    try:
        code, pos = arm.get_position()
    except Exception:
        return ""
    if code != 0 or not pos:
        return ""
    d = math.hypot(float(pos[0]) / 1000.0 - centre[0], float(pos[1]) / 1000.0 - centre[1])
    return f"the arm is over the pile patch (TCP {d:.2f} m from its centre, z {float(pos[2]):.0f} mm)" if d < radius_m + clear_m else ""


def over_patch(x_mm: float, y_mm: float, centre, radius_m: float = PILE_TOP_RADIUS_M) -> bool:
    return math.hypot(x_mm / 1000.0 - centre[0], y_mm / 1000.0 - centre[1]) < radius_m


def transit_under_top(start_mm, target_mm, floor_mm: Optional[float], centre, radius_m: float = PILE_TOP_RADIUS_M,
                      tol_mm: float = 5.0) -> str:
    """Why a joint-space transit from start_mm to target_mm (x, y, z mm; start None: unknown) passes over the pile patch
    under floor_mm, or "" when it does not (or there is no floor). The rule is the endpoints': a transit with either end
    over the patch must have both ends at or above the floor (the joint path between two equal-height tool-down poses
    stays near that height; its interior is not sampled here)."""
    if floor_mm is None:
        return ""
    ends = [("target", target_mm)] + ([("start", start_mm)] if start_mm is not None else [])
    if not any(over_patch(p[0], p[1], centre, radius_m) for _, p in ends):
        return ""
    low = [(name, p[2]) for name, p in ends if p[2] < floor_mm - tol_mm]
    if not low:
        return ""
    name, z = low[0]
    return f"the transit's {name} is at TCP z {z:.0f} mm, under the {floor_mm:.0f} mm the measured pile top needs over the pile patch"
