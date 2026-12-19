"""The clean-up pass after a pile (PLAN.md decisions of 2026-12-18): where the wrist camera
flies to look over the work area, how its detections and the overhead's are merged, and which of
them are deliberate placements and which are strays. Geometry and bookkeeping only; the loop
(cell.sorting.sort_pile) flies the poses, takes the frames and picks the strays.

Units: metres in the arm's base frame, except the TCP poses (mm) the arm takes."""
from __future__ import annotations

import math
from typing import Callable, List, Optional, Sequence, Tuple

from cell import geometry as G

SCAN_CAMERA_HEIGHT_M = 0.55      # the wrist camera over the table: a 1.04 x 0.59 m view with the D405
SCAN_REACH_M = 0.78              # phones this far from the base or nearer are to be seen (the arm picks to about 0.72)
SCAN_MIN_RADIUS_M = 0.10         # nothing to see under the base column
SCAN_OVERLAP = 0.10
SCAN_CAMERA_OFFSET_M = 0.06      # the camera sits this far from the tool axis, in a direction the tile maths does not assume
MERGE_MM = 40.0                  # one phone seen from two poses (or two cameras) when closer than this
PLACED_MM = 60.0                 # a detection this near a recorded set-down is a sorted phone, not a stray
HEIGHT_TOL_FRAC = 0.75           # a wrist detection on a pad may stand this many thicknesses above the expected stack


def pile_patch() -> Tuple[float, float, float]:
    """(x, y, radius) of the pile area, which the overhead camera covers."""
    return G.PILE_CENTRE[0], G.PILE_CENTRE[1], G.PILE_SIZE


def required_points(reach: float = SCAN_REACH_M, min_radius: float = SCAN_MIN_RADIUS_M, skip_pile: bool = True,
                    step: float = 0.02) -> List[Tuple[float, float]]:
    """The table points the scan has to see: the annulus min_radius to reach round the base,
    without the pile patch when skip_pile."""
    px, py, pr = pile_patch()
    n = int(reach / step)
    out = []
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            x, y = i * step, j * step
            r = math.hypot(x, y)
            if r > reach or r < min_radius:
                continue
            if skip_pile and math.hypot(x - px, y - py) < pr:
                continue
            out.append((x, y))
    return out


def tile_side(hfov_deg: float = G.D405_HFOV_DEG, cam_height_m: float = SCAN_CAMERA_HEIGHT_M, camera_offset_m: float = SCAN_CAMERA_OFFSET_M) -> float:
    """The square every frame is certain to cover whichever way the camera is turned and
    whichever side of the tool axis it sits: the short side of the footprint less the offset
    each way."""
    w, h = G.footprint(hfov_deg, cam_height_m)
    return max(0.05, min(w, h) - 2 * camera_offset_m)


def _centres(lo: float, hi: float, side: float, pitch: float) -> List[float]:
    span = hi - lo
    if span <= side:
        return [(lo + hi) / 2]
    n = int(math.ceil((span - side) / pitch)) + 1
    return [lo + side / 2 + k * (span - side) / (n - 1) for k in range(n)]


def scan_poses(tool_length_m: float, hfov_deg: float = G.D405_HFOV_DEG, cam_height_m: float = SCAN_CAMERA_HEIGHT_M,
               reach: float = SCAN_REACH_M, min_radius: float = SCAN_MIN_RADIUS_M, overlap: float = SCAN_OVERLAP,
               skip_pile: bool = True) -> List[Tuple[float, float, float]]:
    """Hover poses (TCP x, y, z in mm, tool down) in a serpentine, columns along x, that tile
    required_points() with the wrist camera at cam_height_m above the table. A pose whose tile
    holds no required point is left out; the loop drops the ones the arm cannot reach."""
    side = tile_side(hfov_deg, cam_height_m)
    pts = required_points(reach, min_radius, skip_pile)
    if not pts:
        return []
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    pitch = side * (1.0 - overlap)
    cx, cy = _centres(min(xs), max(xs), side, pitch), _centres(min(ys), max(ys), side, pitch)
    z_mm = max(100.0, (cam_height_m - tool_length_m) * 1000.0)
    poses, flip = [], False
    for x in cx:
        col = []
        for y in (reversed(cy) if flip else cy):
            if any(abs(px - x) <= side / 2 and abs(py - y) <= side / 2 for px, py in pts):
                col.append((x * 1000, y * 1000, z_mm))
        poses.extend(col)
        flip = not flip
    return poses


def covered(poses: Sequence[Tuple[float, float, float]], points: Sequence[Tuple[float, float]], side: float) -> float:
    """The fraction of `points` inside some pose's certain-coverage square."""
    if not points:
        return 1.0
    hit = sum(1 for px, py in points if any(abs(px - x / 1000) <= side / 2 + 1e-9 and abs(py - y / 1000) <= side / 2 + 1e-9 for x, y, _ in poses))
    return hit / len(points)


def merge_detections(dets: Sequence, radius_mm: float = MERGE_MM) -> List:
    """One detection per phone: detections within radius_mm of each other are one phone; of the
    group the one with the best confidence (a wrist view over an overhead one) is kept."""
    kept: List = []
    for d in sorted(dets, key=lambda d: (getattr(d, "_scan", "") != "wrist", -getattr(d, "confidence", 1.0))):
        if all(math.hypot(d.x - k.x, d.y - k.y) * 1000 > radius_mm for k in kept):
            kept.append(d)
    return kept


def on_pad_of(d, zones, margin: float = 0.03) -> Optional[str]:
    """The pad whose rectangle (grown by `margin`) holds detection d, else None."""
    hx, hy = G.DROP_ZONE_SIZE[0] / 2 + margin, G.DROP_ZONE_SIZE[1] / 2 + margin
    for name, (zx, zy, zyaw) in zones.items():
        c, sn = math.cos(math.radians(zyaw)), math.sin(math.radians(zyaw))
        dx, dy = d.x - zx, d.y - zy
        if abs(c * dx + sn * dy) <= hx and abs(-sn * dx + c * dy) <= hy:
            return name
    return None


def is_placement(d, setdowns: Sequence[dict], radius_mm: float = PLACED_MM,
                 stack_top_m: Optional[Callable[[dict], float]] = None, thickness_m: float = 0.008, zones: Optional[dict] = None) -> bool:
    """Whether detection d is a phone the loop put down on purpose: within radius_mm of a recorded
    set-down, or (with `zones`) anywhere on the pad rectangle of a zone that has a recorded set-down: a
    phone set down 58 mm off the pad's centre, or one that slid on the stack, is still the loop's. A wrist
    detection (trusted for height) on a pad stands no higher than the stack the loop knows of plus
    HEIGHT_TOL_FRAC of a thickness, else it is a phone that fell onto the stack; an overhead detection
    (noisy height) counts by position only."""
    cands = [sd for sd in setdowns if math.hypot(d.x - sd["x"], d.y - sd["y"]) * 1000 <= radius_mm]
    if zones:
        pad = on_pad_of(d, zones)
        if pad is not None:
            cands += [sd for sd in setdowns if sd.get("zone") == pad and sd not in cands]
    for sd in cands:
        if stack_top_m is None or getattr(d, "_scan", "") != "wrist":
            return True
        if d.z_top <= stack_top_m(sd) + HEIGHT_TOL_FRAC * thickness_m:
            return True
    return False


def strays_of(dets: Sequence, setdowns: Sequence[dict], stack_top_m: Optional[Callable[[dict], float]] = None,
              radius_mm: float = PLACED_MM, zones: Optional[dict] = None) -> List:
    return [d for d in dets if not is_placement(d, setdowns, radius_mm, stack_top_m, getattr(d, "thickness", 0.008), zones)]


MIN_PHONE_TOP_M = 0.004          # a wrist detection lower than this is a pad plate or the table, not a phone


def not_a_phone_why(d, zones, margin: float = 0.03, station_margin: float = 0.02,
                    min_radius: float = SCAN_MIN_RADIUS_M) -> str:
    """"" when detection d may be a phone; else why it is not one: under the arm's base column,
    inside the under-view station, a wrist reading too low to be a phone (a pad plate, the
    table), or an overhead-only reading on a pad plate (the pads are drawn on the table; a
    phone on a pad is the wrist's to see, with its height)."""
    if math.hypot(d.x, d.y) < min_radius:
        return "at the base"
    sx, sy = G.STATION
    if abs(d.x - sx) <= G.STATION_SIZE[0] / 2 + station_margin and abs(d.y - sy) <= G.STATION_SIZE[1] / 2 + station_margin:
        return "in the station"
    scan = getattr(d, "_scan", "")
    if scan == "wrist" and d.z_top < MIN_PHONE_TOP_M:
        return "too flat"
    if scan != "wrist":
        hx, hy = G.DROP_ZONE_SIZE[0] / 2 + margin, G.DROP_ZONE_SIZE[1] / 2 + margin
        for zx, zy, zyaw in zones.values():
            c, sn = math.cos(math.radians(zyaw)), math.sin(math.radians(zyaw))
            dx, dy = d.x - zx, d.y - zy
            if abs(c * dx + sn * dy) <= hx and abs(-sn * dx + c * dy) <= hy:
                return "overhead only, on a pad"
    return ""
