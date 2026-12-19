"""Live obstacles for the motion planner from the overhead point cloud (PLAN-v2 Area 5 step 6).

Before a transit the overhead camera's point cloud is fetched through Viam, put into the
world frame, and everything that is not the table, the pile, a drop pad or the arm itself is
clustered into axis-aligned boxes that ``ViamArm.world_state()`` adds to the tables and frame
it declares from the drawing. A bin left on the table, a stray phone, a hand: the planner
then routes the cup over or round it, as viam-motion-v2 showed for a declared block.

Steps, all in plain numpy (``~/env_viam`` has neither scipy nor OpenCV; scipy's labeller is
used when it is importable, the numpy one otherwise, and both give the same labels):
1. keep points between ``min_height_m`` and ``max_height_m`` above the table plane (the
   table is z = 0 in the world frame; the frame's rails and the arm's upper links are above
   the ceiling, the table and its texture noise below the floor);
2. drop points inside the exclusion zones: the pile square (the pick descends into it), each
   drop pad (the place descends onto its stack), the arm's base and a disc round the TCP
   (the cup and a held phone; the camera sees the arm too);
3. bin the rest into ``cell_m`` cells in the table plane, keep cells with at least
   ``min_cell_points`` points, and join the 8-connected cells into clusters;
4. each cluster with at least ``min_points`` points becomes a box from the table top to its
   highest point, widened by ``margin_m`` on every side (the task's 20 mm).

The point cloud arrives in the camera's frame (OpenCV convention: x right, y down, z
forward, metres) as the RealSense module and the sim module both serve it; the camera's
pose is a USD camera-to-world matrix (row-vector layout, as ``cell.perception_vision``
uses it, and as the sim module's ``meta`` command returns it; on hardware it comes from the
overhead calibration, ``cell.calibration``: ``T_world_usdcam``).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from cell import geometry as G

ARM_BASE_RADIUS_M = 0.20     # the 850's base and first link, seen from above
TCP_RADIUS_M = 0.14          # the cup, the wrist and a held phone (160 mm long, 80 from the TCP)
PILE_MARGIN_M = 0.05         # phones spill a little past the pile square
PAD_MARGIN_M = 0.03          # a stack is set down within this of the pad


@dataclass
class ObstacleSettings:
    table_z_m: float = 0.0
    min_height_m: float = 0.006       # viam-cam-v1 reads the table at +0.6 mm (sd 0.5) on the sim depth
    max_height_m: float = 0.35        # above this is the arm's upper links or the frame, both declared already
    cell_m: float = 0.02
    margin_m: float = 0.02
    min_cell_points: int = 2
    min_points: int = 12
    extent_m: float = 1.30            # the grid covers |x|, |y| <= extent (the two tables span 1.22 m each way)
    max_boxes: int = 32
    exclude_rects: Tuple[Tuple[float, float, float, float, float], ...] = ()   # (cx, cy, sx, sy, yaw_deg)
    exclude_circles: Tuple[Tuple[float, float, float], ...] = ()                # (cx, cy, r)


@dataclass
class ObstacleBox:
    """An axis-aligned box in the world frame, metres, centre and full size, margin included."""
    x: float
    y: float
    z: float
    sx: float
    sy: float
    sz: float
    n_points: int = 0
    z_top: float = 0.0                # the highest point seen, before the margin

    def contains_xy(self, x: float, y: float) -> bool:
        return abs(x - self.x) <= self.sx / 2 and abs(y - self.y) <= self.sy / 2


# ----- exclusion zones ---------------------------------------------------------

def pile_rect(centre=G.PILE_CENTRE, size: float = G.PILE_SIZE, margin: float = PILE_MARGIN_M):
    return (float(centre[0]), float(centre[1]), size + 2 * margin, size + 2 * margin, 0.0)


def pad_rects(zones: Optional[Dict[str, tuple]], size=G.DROP_ZONE_SIZE, margin: float = PAD_MARGIN_M):
    """One rectangle per drop zone: zones as cell.geometry.drop_zones gives them, name -> (x, y, yaw_deg)."""
    out = []
    for name, (zx, zy, zyaw) in (zones or {}).items():
        sz = G.zone_size(name) if size is G.DROP_ZONE_SIZE else size      # the reject area is larger than a brand pad
        out.append((float(zx), float(zy), sz[0] + 2 * margin, sz[1] + 2 * margin, float(zyaw)))
    return out


def static_exclusions(zones: Optional[Dict[str, tuple]] = None, pile: bool = True):
    rects = [pile_rect()] if pile else []
    rects += pad_rects(zones)
    return tuple(rects)


def arm_exclusions(tcp_xy_m: Optional[Sequence[float]] = None, base_r: float = ARM_BASE_RADIUS_M, tcp_r: float = TCP_RADIUS_M):
    circles = [(float(G.ARM_BASE[0]), float(G.ARM_BASE[1]), base_r)]
    if tcp_xy_m is not None:
        circles.append((float(tcp_xy_m[0]), float(tcp_xy_m[1]), tcp_r))
    return tuple(circles)


def in_rect(xy: np.ndarray, rect) -> np.ndarray:
    cx, cy, sx, sy, yaw = rect
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    dx, dy = xy[:, 0] - cx, xy[:, 1] - cy
    along = dx * c + dy * s
    across = -dx * s + dy * c
    return (np.abs(along) <= sx / 2) & (np.abs(across) <= sy / 2)


def in_circle(xy: np.ndarray, circle) -> np.ndarray:
    cx, cy, r = circle
    return (xy[:, 0] - cx) ** 2 + (xy[:, 1] - cy) ** 2 <= r * r


# ----- the cloud -----------------------------------------------------------------

def parse_pcd(data: bytes) -> np.ndarray:
    """Binary PCD -> (n, 3) float32 xyz, read through the header (FIELDS, SIZE, TYPE), so the sim
    module's and viam:camera:realsense's layout (x y z rgb, TYPE F F F U) both parse."""
    head, _, body = data.partition(b"DATA binary\n")
    h = dict(l.split(None, 1) for l in head.decode().splitlines() if " " in l)
    fields, sizes, types = h["FIELDS"].split(), h["SIZE"].split(), h["TYPE"].split()
    n = int(h["POINTS"])
    dtype = np.dtype([(f, f"<{ {'F': 'f', 'U': 'u', 'I': 'i'}[t] }{s}") for f, s, t in zip(fields, sizes, types)])
    pts = np.frombuffer(body, dtype=dtype, count=n)
    return np.stack([pts["x"], pts["y"], pts["z"]], axis=1).astype(np.float32)


def camera_to_world(pts_cv: np.ndarray, camera_world) -> np.ndarray:
    """Camera-frame points (OpenCV axes, metres) -> world through a USD camera-to-world matrix in
    row-vector layout (16 floats or 4x4): a USD camera looks down its -Z with +Y up, so
    (x, y, z)_cv = (x, -y, -z)_usd."""
    M = np.asarray(camera_world, dtype=np.float64).reshape(4, 4)
    p = np.empty((len(pts_cv), 4))
    p[:, 0] = pts_cv[:, 0]; p[:, 1] = -pts_cv[:, 1]; p[:, 2] = -pts_cv[:, 2]; p[:, 3] = 1.0
    return (p @ M)[:, :3]


# ----- labelling -------------------------------------------------------------------

def _label_numpy(occ: np.ndarray) -> np.ndarray:
    """8-connected components of a boolean grid, labels 1..k (0 is empty), plain numpy: every
    occupied cell starts with its own index and takes the smallest label among its neighbours
    until nothing changes. The grid is small (a 2.6 m table at 20 mm is 130 x 130 cells)."""
    H, W = occ.shape
    big = H * W + 1
    lab = np.where(occ, np.arange(1, H * W + 1).reshape(H, W), big)
    pad = np.full((H + 2, W + 2), big, dtype=lab.dtype)
    for _ in range(H * W + 1):
        pad[1:-1, 1:-1] = lab
        m = lab.copy()
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dy or dx:
                    np.minimum(m, pad[1 + dy:H + 1 + dy, 1 + dx:W + 1 + dx], out=m)
        m = np.where(occ, m, big)
        if np.array_equal(m, lab):
            break
        lab = m
    lab = np.where(occ, lab, 0)
    uniq, inv = np.unique(lab, return_inverse=True)     # consecutive labels; empty (0) takes index 0 when present
    out = inv.reshape(H, W).astype(np.int64)
    if len(uniq) and uniq[0] != 0:                      # every cell occupied: shift so 0 still means empty
        out = out + 1
    return out


def _label_scipy(occ: np.ndarray) -> np.ndarray:
    from scipy import ndimage
    lab, _ = ndimage.label(occ, structure=np.ones((3, 3), dtype=int))
    return lab


def label_cells(occ: np.ndarray, backend: Optional[str] = None) -> np.ndarray:
    """Labels 1..k for the 8-connected components of ``occ``; 0 for empty cells. ``backend``
    "numpy" or "scipy"; default scipy when importable."""
    if backend == "numpy":
        return _label_numpy(occ)
    if backend == "scipy":
        return _label_scipy(occ)
    try:
        return _label_scipy(occ)
    except ImportError:
        return _label_numpy(occ)


# ----- clustering ------------------------------------------------------------------

def filter_points(pts_world: np.ndarray, s: ObstacleSettings, extra_circles=()) -> np.ndarray:
    """The points that can be obstacles: above the table, below the ceiling, inside the grid
    and outside every exclusion zone."""
    z = pts_world[:, 2] - s.table_z_m
    keep = (z > s.min_height_m) & (z < s.max_height_m)
    keep &= (np.abs(pts_world[:, 0]) < s.extent_m) & (np.abs(pts_world[:, 1]) < s.extent_m)
    keep &= np.isfinite(pts_world).all(axis=1)
    xy = pts_world[:, :2]
    for rect in s.exclude_rects:
        keep &= ~in_rect(xy, rect)
    for circle in tuple(s.exclude_circles) + tuple(extra_circles):
        keep &= ~in_circle(xy, circle)
    return pts_world[keep]


def cluster_boxes(pts_world: np.ndarray, s: Optional[ObstacleSettings] = None, extra_circles=(),
                  backend: Optional[str] = None) -> List[ObstacleBox]:
    """World-frame points (n, 3) in metres -> obstacle boxes, largest first (by footprint)."""
    s = s or ObstacleSettings()
    pts = filter_points(np.asarray(pts_world, dtype=np.float64), s, extra_circles)
    if len(pts) == 0:
        return []
    n = int(round(2 * s.extent_m / s.cell_m))
    ix = np.floor((pts[:, 0] + s.extent_m) / s.cell_m).astype(int).clip(0, n - 1)
    iy = np.floor((pts[:, 1] + s.extent_m) / s.cell_m).astype(int).clip(0, n - 1)
    flat = iy * n + ix
    counts = np.bincount(flat, minlength=n * n)
    occ = (counts >= s.min_cell_points).reshape(n, n)
    labels = label_cells(occ, backend)
    point_label = labels.reshape(-1)[flat]
    boxes: List[ObstacleBox] = []
    for lab in range(1, int(labels.max()) + 1):
        sel = pts[point_label == lab]
        if len(sel) < s.min_points:
            continue
        lo, hi = sel.min(axis=0), sel.max(axis=0)
        z_top = float(hi[2])
        top = z_top + s.margin_m
        boxes.append(ObstacleBox(x=float((lo[0] + hi[0]) / 2), y=float((lo[1] + hi[1]) / 2), z=float((s.table_z_m + top) / 2),
                                 sx=float(hi[0] - lo[0] + 2 * s.margin_m), sy=float(hi[1] - lo[1] + 2 * s.margin_m),
                                 sz=float(top - s.table_z_m), n_points=int(len(sel)), z_top=z_top))
    boxes.sort(key=lambda b: -(b.sx * b.sy))
    return boxes[:s.max_boxes]


def viam_geometries(boxes: Sequence[ObstacleBox], prefix: str = "live"):
    """The boxes as Viam Geometry messages in millimetres, for a WorldState in the world frame."""
    from viam.proto.common import Geometry, RectangularPrism, Pose, Vector3
    out = []
    for i, b in enumerate(boxes):
        out.append(Geometry(center=Pose(x=b.x * 1000, y=b.y * 1000, z=b.z * 1000, o_z=1),
                            box=RectangularPrism(dims_mm=Vector3(x=b.sx * 1000, y=b.sy * 1000, z=b.sz * 1000)),
                            label=f"{prefix}{i}"))
    return out


def describe(boxes: Sequence[ObstacleBox]) -> str:
    if not boxes:
        return "no live obstacles"
    return "; ".join(f"({b.x * 1000:.0f}, {b.y * 1000:.0f}) {b.sx * 1000:.0f}x{b.sy * 1000:.0f}x{b.sz * 1000:.0f} mm, "
                     f"top {b.z_top * 1000:.0f}, {b.n_points} pts" for b in boxes)
