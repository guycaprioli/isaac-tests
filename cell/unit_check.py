"""Is the thing on the cup one phone? (overnight campaign, scenario stuck_pair)

Two phones taped together, or a phone in a case with another, come up on the cup as one rigid
unit. The loop reads the top phone's brand and would put both on that brand's pad. This module
holds the pure test (no camera, no arm) the loop runs after the lift, and the bookkeeping of
units that failed it:

- `HeldUnit`: what the wrist camera measured of the held unit. `length_m` and `width_m` are the
  visible extents of the face hanging under the cup (a lower bound when the face runs out of the
  image: `clipped`); `thickness_m` is the face's height above what it lay on at the hover (the
  step from the face down to the surface just outside its edges, `edge_step_thickness`);
  `co_lifted` says whether the coplanar neighbour the wrist split found at the hover came up with
  the cup (None when it could not be seen, or there was none).
- `unit_trip(unit)`: None for one phone, else the reason. The limits are the catalogue's largest
  phone plus a tolerance from the wrist's measured accuracy (see the constants).
- `TripLedger`: where tripped units were set back down, so the second trip of the same unit
  sends it to the unknown pad instead of round the loop again.
- `free_spot`: where in the pile to set a tripped unit down, clear of the other detections.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np

from cell import catalogue as C

# The catalogue's extremes (m): the largest phone a single unit may be.
MAX_LENGTH_M = max(m.size_m[0] for m in C.CATALOGUE)      # 0.1609 (OnePlus 7T)
MAX_WIDTH_M = max(m.size_m[1] for m in C.CATALOGUE)       # 0.0761 (LG G4)
MAX_THICKNESS_M = max(m.size_m[2] for m in C.CATALOGUE)   # 0.0116 (Moto G)
MIN_THICKNESS_M = min(m.size_m[2] for m in C.CATALOGUE)   # 0.0069 (iPhone 6)

# Tolerances. The extents come from the face points under the cup at 0.1 m from the D405
# (0.15 mm per pixel; the D405 edge model drops up to half the pixels within 8 mm of a depth
# edge, which shortens an extent, never lengthens it), so 10 mm over the largest phone is far
# above the noise and far below the 58 mm a second phone adds across (two of the narrowest
# phones side by side are 117 mm). The thickness is a difference of two plane heights at the
# hover (0.25 m, 0.4 mm per pixel, the wrist's height to the millimetre in
# results/area-3-perception.md); the gap between the thickest phone (11.6 mm) and the thinnest
# pair (2 x 6.9 = 13.8 mm) is 2.2 mm, and the threshold sits in its middle.
EXTENT_TOL_M = 0.010
THICKNESS_TOL_M = 0.0011
TRIPS_TO_UNKNOWN = 2          # the second trip of the same unit routes it away from the pile (to the reject area, else the unknown pad)
MARGINAL_THICKNESS_M = 0.001  # a refusal on thickness alone within this of the limit may be noise: one set-back before the reject area
PHONE_THICKNESS_M = 0.0085    # a typical phone, to estimate how many a refused unit holds


@dataclass
class HeldUnit:
    length_m: Optional[float] = None
    width_m: Optional[float] = None
    clipped: bool = False
    thickness_m: Optional[float] = None
    co_lifted: Optional[bool] = None
    centre_dx: Optional[float] = None      # the visible face's extents midpoint less the TCP, world x and y (m): where the unit's
    centre_dy: Optional[float] = None      # middle hangs, so a routed unit can be set down centred on the pad
    stray_face_pts: int = 0                # issue #158 (FMEA S1): on-plane points not connected to the held face, dropped


def unit_trip(u: Optional[HeldUnit], max_length_m: float = MAX_LENGTH_M, max_width_m: float = MAX_WIDTH_M,
              max_thickness_m: float = MAX_THICKNESS_M, extent_tol_m: float = EXTENT_TOL_M,
              thickness_tol_m: float = THICKNESS_TOL_M) -> Optional[str]:
    """None when the held unit can be one phone, else why not. A missing measurement never trips."""
    if u is None:
        return None
    if u.co_lifted:
        return "the coplanar neighbour came up with it"
    if u.length_m is not None and u.width_m is not None:
        long, short = max(u.length_m, u.width_m), min(u.length_m, u.width_m)
        if short > max_width_m + extent_tol_m:
            return f"face {1000 * long:.0f} x {1000 * short:.0f} mm: wider than any phone ({1000 * max_width_m:.0f} mm)"
        if long > max_length_m + extent_tol_m:
            return f"face {1000 * long:.0f} x {1000 * short:.0f} mm: longer than any phone ({1000 * max_length_m:.0f} mm)"
    if u.thickness_m is not None and u.thickness_m > max_thickness_m + thickness_tol_m:
        return f"{1000 * u.thickness_m:.1f} mm thick: thicker than any phone ({1000 * max_thickness_m:.1f} mm)"
    return None


def marginal(u: Optional[HeldUnit], max_thickness_m: float = MAX_THICKNESS_M, thickness_tol_m: float = THICKNESS_TOL_M,
             marginal_m: float = MARGINAL_THICKNESS_M) -> bool:
    """Whether the refusal of `u` is marginal: it trips on thickness alone, within `marginal_m` of the limit
    (nothing else refuses it: no neighbour came up, the face is a phone's size). Such a unit may be one thick
    phone read a little thick, so it gets one set-back before it is sent to the reject area."""
    if u is None or u.co_lifted or u.thickness_m is None:
        return False
    if unit_trip(HeldUnit(u.length_m, u.width_m, u.clipped, None, u.co_lifted)) is not None:
        return False
    limit = max_thickness_m + thickness_tol_m
    return u.thickness_m > limit and u.thickness_m - limit <= marginal_m


FACE_CELL_M = 0.004           # issue #158 (FMEA S1): the grid on which the held face is one connected region; a gap under
                              # one cell is bridged (a taped pair's 1.5 mm seam), one of two cells or more is not
FACE_CONNECTED_ENV = "UNIT_FACE_CONNECTED"   # "0" restores the old face (every on-plane point within 0.25 m) for an A/B


def connected_face(xy: np.ndarray, on_plane: np.ndarray, seed: np.ndarray, centre_xy: Tuple[float, float],
                   radius_m: float = 0.25, cell_m: float = FACE_CELL_M, open_cells: int = 0) -> np.ndarray:
    """The on-plane points that form one connected region with the points under the cup (issue #158, FMEA S1).

    `xy` (n, 2) world x, y of every wrist point; `on_plane` the points within the band of the held face's plane;
    `seed` the on-plane points next to the cup tip (they are the held face). The on-plane points are binned on a
    `cell_m` grid within `radius_m` of `centre_xy`, opened by `open_cells` when given (a strip or bridge narrower than
    about 2 x open_cells cells is cut; off by default: on the diagnosis frames one cell hid a real two-phone lift and two
    cut faces apart along the cup's shadow) and labelled 8-connected; a region that holds a seed point is the face, grown back
    inside the on-plane cells; any other region (a pile top, a stack, the table crossing a tilted plane, the arm's own
    link) is dropped. Returns the
    face mask (a subset of `on_plane`); `on_plane` unchanged when no seed point falls on the grid."""
    from cell.obstacles import label_cells
    on_plane = np.asarray(on_plane, bool)
    seed = np.asarray(seed, bool) & on_plane
    if not seed.any() or not on_plane.any():
        return on_plane
    n = int(math.ceil(2 * radius_m / cell_m)) + 1
    ix = np.floor((xy[:, 0] - centre_xy[0] + radius_m) / cell_m).astype(int)
    iy = np.floor((xy[:, 1] - centre_xy[1] + radius_m) / cell_m).astype(int)
    inside = (ix >= 0) & (ix < n) & (iy >= 0) & (iy < n)
    use = on_plane & inside
    occ = np.zeros((n, n), bool)
    occ[iy[use], ix[use]] = True
    keep = None
    if open_cells > 0:
        # opened first (eroded, labelled, the kept region grown back inside occ): a thin strip or bridge (the arm's own
        # link crossing the plane beside the face) is cut; a phone, 58 mm or more across, survives the erosion
        core = _erode(occ, open_cells)
        lab = label_cells(core)
        ks = np.unique(lab[iy[seed & inside], ix[seed & inside]])
        ks = ks[ks > 0]
        if ks.size:
            keep = _dilate(np.isin(lab, ks), open_cells, occ)
    if keep is None:
        lab = label_cells(occ)
        ks = np.unique(lab[iy[seed & inside], ix[seed & inside]])
        ks = ks[ks > 0]
        if ks.size == 0:
            return on_plane
        keep = np.isin(lab, ks)
    face = np.zeros_like(on_plane)
    face[use] = keep[iy[use], ix[use]]
    return face


def _shift_all(a: np.ndarray, op) -> np.ndarray:
    """op over a cell and its 8 neighbours (outside the grid counts as empty)."""
    p = np.pad(a, 1, constant_values=False)
    out = p[1:-1, 1:-1].copy()
    H, W = a.shape
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            if dy or dx:
                out = op(out, p[1 + dy:H + 1 + dy, 1 + dx:W + 1 + dx])
    return out


def _erode(a: np.ndarray, k: int) -> np.ndarray:
    for _ in range(k):
        a = _shift_all(a, np.logical_and)
    return a


def _dilate(a: np.ndarray, k: int, within: np.ndarray) -> np.ndarray:
    for _ in range(k + 1):                       # one more ring than the erosion: the cells the erosion's edge left
        a = _shift_all(a, np.logical_or) & within
    return a


def phones_in(u: Optional[HeldUnit]) -> int:
    """How many phones a refused unit holds, at least two: its thickness over a typical phone's, else two."""
    if u is None or u.thickness_m is None:
        return 2
    return max(2, int(round(u.thickness_m / PHONE_THICKNESS_M)))


def edge_step_thickness(points: np.ndarray, frame: dict, band_m: Tuple[float, float] = (0.008, 0.020),
                        min_step_m: float = 0.003, min_points: int = 40, pct: float = 10.0) -> Optional[float]:
    """The unit's thickness from the wrist depth at the hover: for every point in a band
    `band_m` outside the face's rectangle (frame: cell.perception_vision._face_frame of the
    face) that lies more than `min_step_m` below the face plane, how far below it lies; the
    `pct` percentile of those steps. A phone on the table steps down its own thickness; one
    lying on another phone steps down its own thickness where the lower one shows (the low
    percentile takes those); two phones taped one on the other step down both on every side.
    The band starts 8 mm out, past the D405's edge artefacts. None when too few points step down
    (the face is surrounded by higher neighbours, or the band is out of view)."""
    if points is None or len(points) == 0:
        return None
    c, n = np.asarray(frame["c"], float), np.asarray(frame["n"], float)
    ca, sa = frame["ca"], frame["sa"]
    along = points[:, 0] * ca + points[:, 1] * sa - frame["mid_a"]
    across = -points[:, 0] * sa + points[:, 1] * ca - frame["mid_c"]
    out_a = np.abs(along) - frame["half_a"]
    out_c = np.abs(across) - frame["half_c"]
    out = np.maximum(out_a, out_c)                    # distance outside the rectangle (Chebyshev, enough for a band)
    band = (out >= band_m[0]) & (out <= band_m[1])
    below = -((points - c) @ n) / max(abs(n[2]), 1e-6)  # vertical drop from the face plane
    steps = below[band & (below > min_step_m)]
    if len(steps) < min_points:
        return None
    return float(np.percentile(steps, pct))


def turn_for_neighbour(tcp_xy, cam_xy, pick_xy, neighbour_xy, min_cos: float = -0.3) -> bool:
    """Whether to turn the tool half round before the descend so the wrist camera (60 mm off the tool
    axis) ends up over the coplanar neighbour the split found: after the lift the camera sees only
    37 mm past the tool axis on its far side, so a partner welded on that side is out of view
    (`WristDepthRefiner.held_unit` gives no verdict). True when the neighbour lies on the far side
    (the cosine between the camera's offset and the neighbour's direction below `min_cos`)."""
    if neighbour_xy is None or cam_xy is None:
        return False
    ox, oy = cam_xy[0] - tcp_xy[0], cam_xy[1] - tcp_xy[1]
    nx, ny = neighbour_xy[0] - pick_xy[0], neighbour_xy[1] - pick_xy[1]
    no, nn = math.hypot(ox, oy), math.hypot(nx, ny)
    if no < 1e-3 or nn < 1e-3:
        return False
    return (ox * nx + oy * ny) / (no * nn) < min_cos


class TripLedger:
    """Where tripped units were set back down, and how often each tripped. A unit is the same one
    when its next detection lies within `match_m` of a recorded set-down: the set-down point is the
    centre of the phone the cup held, and the next look may offer its partner instead, a phone's
    width (59 to 76 mm) beside it."""

    def __init__(self, match_m: float = 0.09):
        self.match_m = match_m
        self.rows: List[dict] = []

    def trips(self, x: float, y: float) -> int:
        r = self._row(x, y)
        return r["trips"] if r else 0

    def _row(self, x, y):
        best, bd = None, self.match_m
        for r in self.rows:
            d = math.hypot(r["x"] - x, r["y"] - y)
            if d <= bd:
                best, bd = r, d
        return best

    def close(self, x: float, y: float) -> None:
        """The unit near (x, y) has left the pile (routed to the unknown pad): forget it, so a later unit set down
        at the same free spot starts at no trips."""
        r = self._row(x, y)
        if r is not None:
            self.rows.remove(r)

    def trip(self, picked_at: Tuple[float, float], put_at: Tuple[float, float]) -> int:
        """Record a trip of the unit picked at `picked_at` and set down at `put_at`; returns its trip count."""
        r = self._row(*picked_at)
        if r is None:
            r = {"x": put_at[0], "y": put_at[1], "trips": 0}
            self.rows.append(r)
        r["trips"] += 1
        r["x"], r["y"] = put_at
        return r["trips"]


def free_spot(others: Iterable[Tuple[float, float]], centre: Tuple[float, float], radius_m: float,
              exclude: Optional[Tuple[float, float]] = None, exclude_m: float = 0.05, n_ring: int = 24,
              rings: Sequence[float] = (0.75, 0.55, 0.35)) -> Tuple[float, float]:
    """A set-down point in the pile clear of the other detections: candidates on rings round the
    pile centre (fractions of `radius_m`, so the unit stays where the pile camera offers it again),
    the one farthest from its nearest detection (detections within `exclude_m` of `exclude`, the
    unit's own old place, are not obstacles: it has just left)."""
    pts = [(float(x), float(y)) for x, y in others
           if exclude is None or math.hypot(x - exclude[0], y - exclude[1]) > exclude_m]
    best, best_d = (centre[0] + rings[0] * radius_m, centre[1]), -1.0
    for f in rings:
        for k in range(n_ring):
            a = 2 * math.pi * k / n_ring
            cx, cy = centre[0] + f * radius_m * math.cos(a), centre[1] + f * radius_m * math.sin(a)
            d = min((math.hypot(cx - x, cy - y) for x, y in pts), default=1.0)
            if d > best_d + 1e-9:
                best, best_d = (cx, cy), d
    return best
