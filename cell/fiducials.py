"""AprilTag fiducials on the table: where they go, how a frame is checked against them (issue #142).

Why: six extrinsic calibrations (two overhead cameras, the wrist D405, the station camera) have to
agree to a few millimetres at the cup, and the pipe frame drifts (thermal, knocks). Tags glued to the
table turn the calibration from a bench event into a check on every frame: detect the tags a camera
sees, solve that camera's pose in the table frame from their known positions, compare with the pose
the loop uses, and report the difference as millimetres at the table.

CPU only (OpenCV's ArUco module reads the AprilTag 36h11 family; no extra package). No USD, no arm:
`check_frame` takes a colour image, the camera matrix and the nominal pose, so the same code runs on a
sim render (fiducials-v1.py, scenario-v1.py with FIDUCIALS=1) and on a real RealSense colour frame.

Frames. The table frame is the arm base frame of cell.geometry (origin at the arm centre mark on the
seam, x along the seam, y across it, z up, tabletop at z = 0). Poses are 4x4 camera-to-table in
OpenCV's camera convention (x right, y down, z forward), the same as cell.calibration
(nominal_overhead_camera). A tag lies printed face up; at yaw 0 its "up" edge points along +y, so seen
by a camera looking straight down with image columns along +x it reads upright. Corner order is the
ArUco one: top-left, top-right, bottom-right, bottom-left of the printed tag.

Layout (results/area-6-fiducials.md has the reasoning and the figure). Designed for the D455 pair at OVERHEAD_Z = 1.2 m
(owner decision of 2026-12-21, issue #162; cell.geometry still says 1.64 m until that issue's branch lands, so every pose here is
built from OVERHEAD_Z):
  ids 0 to 13, 130 mm, "overhead": three along each long table edge (y = +-0.98) and four on each short side
      (x = +-1.0, y = +-0.35 and +-0.65). A camera at 1.2 m sees 2.28 x 1.28 m, so the tags stand inside x = +-1.081 and
      |y| <= 1.061 and none is seen by both cameras (cam1 sees y > -0.18, cam2 y < 0.18); every one is more than 0.85 m
      from the arm base, so the arm's reach never covers it. cam1 sees ids 0 to 2 and 6 to 9, cam2 ids 3 to 5 and 10 to 13.
  ids 14 to 22, 50 mm, "wrist": three round the pile patch (they must be inside the arm's reach, since the D405 sees only
      about 0.66 x 0.37 m at its hover) and six on an arc at 0.90 m behind the pads. Too small for the overhead cameras,
      so the overhead solve never uses them.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from . import calibration as C
from . import geometry as G

import os

OVERHEAD_Z = float(os.environ.get("FIDUCIALS_CAMERA_Z", "1.2"))   # m above the table: the D455 pair's height (issue #162); the layout is designed for 1.2
FAMILY = "DICT_APRILTAG_36h11"
CELLS = 8                       # the 36h11 tag is 6 x 6 data cells inside a one-cell black border
QUIET_CELLS = 1                 # white margin round the printed tag, in cells (the plate is 10 x 10 cells)
TAG_Z = 0.0002                  # height of the printed face above the tabletop, m (a paper sticker is about 0.2 mm; measure the real one at camera day)

BIG_M = 0.130                   # overhead tags: black square edge, m (plate 162.5 mm with its white margin)
SMALL_M = 0.050                 # wrist tags
PAD_ARC_R = 0.90                # wrist tags behind the pads: beyond the 0.787 m pad corners, outside the 0.85 m reach
PAD_ARC_AZ_DEG = (200.0, 228.0, 256.0, 284.0, 312.0, 340.0)

# Thresholds on the table-level deviation (check_frame's table_mm).
DRIFT_MM = 3.0                  # flag: the camera is no longer where the loop thinks. Justification in results/area-6-fiducials.md
REFUSE_MM = 10.0                # proposed second threshold (not wired to anything: the loop is unchanged)
MIN_TAGS = 3                    # fewer than this and the check reports "too_few_tags" instead of a number
OUTLIER_PX = 2.0                # a tag whose corners miss the solve by more than this (rms px) is dropped and the pose re-solved


@dataclass(frozen=True)
class Tag:
    id: int
    x: float
    y: float
    yaw_deg: float
    size: float
    role: str                   # "overhead" or "wrist"

    def corners(self, z: Optional[float] = None) -> np.ndarray:
        """(4, 3) table-frame corners, top-left, top-right, bottom-right, bottom-left of the printed tag."""
        h = self.size / 2.0
        local = np.array([[-h, h], [h, h], [h, -h], [-h, -h]])
        c, s = math.cos(math.radians(self.yaw_deg)), math.sin(math.radians(self.yaw_deg))
        R = np.array([[c, -s], [s, c]])
        xy = local @ R.T + np.array([self.x, self.y])
        return np.column_stack([xy, np.full(4, TAG_Z if z is None else z)])

    @property
    def centre(self) -> np.ndarray:
        return np.array([self.x, self.y, TAG_Z])


def make_layout() -> Dict[int, Tag]:
    tags: List[Tag] = []
    # overhead: long edges (cam1 north, cam2 south), then the short sides
    for y in (+0.98, -0.98):
        for x in (-0.90, 0.0, +0.90):
            tags.append(Tag(len(tags), x, y, 0.0, BIG_M, "overhead"))
    for y in (+0.35, +0.65, -0.35, -0.65):       # ids 6 to 9 north (cam1), 10 to 13 south (cam2)
        for x in (-1.0, +1.0):
            tags.append(Tag(len(tags), x, y, 0.0, BIG_M, "overhead"))
    px, py = G.PILE_CENTRE
    for dx, dy in ((+0.25, 0.0), (-0.25, 0.0), (0.0, +0.25)):          # round the 0.36 m pile patch, 35 to 45 mm clear of it
        tags.append(Tag(len(tags), px + dx, py + dy, 0.0, SMALL_M, "wrist"))
    for az in PAD_ARC_AZ_DEG:
        a = math.radians(az)
        tags.append(Tag(len(tags), PAD_ARC_R * math.cos(a), PAD_ARC_R * math.sin(a), 0.0, SMALL_M, "wrist"))
    return {t.id: t for t in tags}


LAYOUT: Dict[int, Tag] = make_layout()
OVERHEAD_IDS = tuple(t.id for t in LAYOUT.values() if t.role == "overhead")
WRIST_IDS = tuple(t.id for t in LAYOUT.values() if t.role == "wrist")


# --- The fixture mask: the loop's detector ignores the tag plates ---------------------------------------------------
MASK_MARGIN_M = 0.04            # a detection whose centre is within this of a plate's edge may be the plate
MASK_MAX_Z_M = 0.004            # ... and flat: a plate is 0.2 mm of paper, the thinnest catalogue phone is several mm


def on_plate(x: float, y: float, layout: Optional[Dict[int, Tag]] = None, margin: float = MASK_MARGIN_M) -> Optional[int]:
    """The id of the tag whose plate (square, turned by its yaw) holds the table point (x, y) within `margin`, else None."""
    layout = LAYOUT if layout is None else layout
    for t in layout.values():
        c, s = math.cos(math.radians(t.yaw_deg)), math.sin(math.radians(t.yaw_deg))
        dx, dy = x - t.x, y - t.y
        u, v = c * dx + s * dy, -s * dx + c * dy
        if abs(u) <= t.size / 2 + margin and abs(v) <= t.size / 2 + margin:
            return t.id
    return None


def plate_mask(layout: Optional[Dict[int, Tag]] = None, margin: float = MASK_MARGIN_M, max_z: float = MASK_MAX_Z_M,
               on_drop=None, on_tall=None):
    """A `keep(det)` for cell.perception_detector.DetectorPerception: False for a detection that is a tag plate, True for
    everything else. The sim-side stand-in for a fixture mask: the plates are fixed and known (LAYOUT), the detector reads
    their black squares as phones (results/area-6-fiducials.md section 4). A detection is dropped only when its centre is
    on a plate (within `margin`) AND its top face is flat on the table (z_top <= `max_z`): a phone lying on or across a
    plate stands several mm proud, so it is kept and the loop still sees it. This is a perception filter on what the
    detector reports; it changes no motion, no pick order and no threshold. `on_drop(det, tag_id)` is called for each drop
    (a counter in the run's log); `on_tall(det, tag_id)` for each detection on a plate that was kept because it stands higher
    than `max_z` (a phone on the plate, or a plate whose height the noisy depth over-reads)."""
    def keep(det) -> bool:
        tid = on_plate(det.x, det.y, layout, margin)
        if tid is None:
            return True
        if det.z_top > max_z:
            if on_tall is not None:
                on_tall(det, tid)
            return True
        if on_drop is not None:
            on_drop(det, tid)
        return False
    return keep


def and_keep(*keeps):
    """The conjunction of `keep` callables, skipping None."""
    ks = [k for k in keeps if k is not None]
    return lambda det: all(k(det) for k in ks)


# --- Tag images (the sim texture and the sheet to print) ------------------------------------------------------------
def dictionary():
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, FAMILY))


def tag_plate(tag_id: int, px_per_cell: int = 24) -> np.ndarray:
    """Grey uint8 image of the tag with its white quiet margin: (CELLS + 2 * QUIET_CELLS) cells square."""
    tag = cv2.aruco.generateImageMarker(dictionary(), int(tag_id), CELLS * px_per_cell)
    pad = QUIET_CELLS * px_per_cell
    return cv2.copyMakeBorder(tag, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)


def plate_size_m(tag: Tag) -> float:
    return tag.size * (CELLS + 2 * QUIET_CELLS) / CELLS


# --- Detection ---------------------------------------------------------------------------------------------------
def _params(refine: bool = True):
    p = cv2.aruco.DetectorParameters()
    # SUBPIX, not APRILTAG: on rendered tags APRILTAG's corners sat (+0.36, +0.25) px off the projected truth (its own half-pixel
    # convention), SUBPIX (-0.13, -0.16) with half the scatter
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX if refine else cv2.aruco.CORNER_REFINE_NONE
    p.minMarkerPerimeterRate = 0.01          # a 50 mm wrist tag seen from the overhead is 80 px round on a 1280 px frame: 0.016 of the width
    p.adaptiveThreshWinSizeMin, p.adaptiveThreshWinSizeMax, p.adaptiveThreshWinSizeStep = 5, 53, 8
    return p


def to_grey(image: np.ndarray) -> np.ndarray:
    a = np.asarray(image)
    if a.ndim == 3:
        return cv2.cvtColor(np.ascontiguousarray(a[:, :, :3]).astype(np.uint8), cv2.COLOR_RGB2GRAY)
    return np.ascontiguousarray(a).astype(np.uint8)


def detect_tags(image: np.ndarray, ids: Optional[Iterable[int]] = None, refine: bool = True) -> Dict[int, np.ndarray]:
    """{tag id: (4, 2) float pixel corners} for the tags of the layout found in an RGB (or grey) image. A tag id
    that is not in the layout, or not in `ids`, is ignored (a misread elsewhere on the table must not enter the solve)."""
    det = cv2.aruco.ArucoDetector(dictionary(), _params(refine))
    corners, found, _ = det.detectMarkers(to_grey(image))
    keep = None if ids is None else set(int(i) for i in ids)
    out: Dict[int, np.ndarray] = {}
    if found is None:
        return out
    for c, i in zip(corners, found.ravel()):
        i = int(i)
        if i in LAYOUT and (keep is None or i in keep):
            out[i] = np.asarray(c, dtype=float).reshape(4, 2)
    return out


# --- Projection and the pose solve -------------------------------------------------------------------------------
def project(T_table_cam: np.ndarray, K: np.ndarray, points: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Pixels (N, 2) and depths (N,) of table-frame points for a camera at T_table_cam (camera to table, OpenCV axes)."""
    T = C.invert(np.asarray(T_table_cam, dtype=float))
    rvec, tvec = C.to_rvec_tvec(T)
    px, _ = cv2.projectPoints(np.asarray(points, dtype=float).reshape(-1, 3), rvec, tvec, np.asarray(K, dtype=float), None)
    pc = (T[:3, :3] @ np.asarray(points, dtype=float).reshape(-1, 3).T + T[:3, 3:4])
    return px.reshape(-1, 2), pc[2]


def expected_ids(T_table_cam, K, size=G.CAMERA_RES, ids: Optional[Iterable[int]] = None, margin_px: float = 8.0,
                 layout: Optional[Dict[int, Tag]] = None) -> List[int]:
    """Ids of the tags whose four corners project inside the image (with a margin) for this camera pose."""
    layout = LAYOUT if layout is None else layout
    W, H = size
    out = []
    for i in (layout if ids is None else ids):
        px, d = project(T_table_cam, K, layout[i].corners())
        if np.all(d > 0.05) and np.all(px[:, 0] > margin_px) and np.all(px[:, 0] < W - margin_px) \
                and np.all(px[:, 1] > margin_px) and np.all(px[:, 1] < H - margin_px):
            out.append(int(i))
    return out


@dataclass
class Solve:
    T_table_cam: np.ndarray
    used: List[int]
    dropped: List[int]
    reproj_rms_px: float
    reproj_max_px: float
    per_tag_px: Dict[int, float] = field(default_factory=dict)


def _pnp(obj, img, K, dist):
    ok, rvec, tvec = cv2.solvePnP(obj, img, K, dist, flags=cv2.SOLVEPNP_SQPNP)
    if not ok:
        raise ValueError("solvePnP failed")
    rvec, tvec = cv2.solvePnPRefineLM(obj, img, K, dist, rvec, tvec)
    return rvec, tvec


def solve_camera(detections: Dict[int, np.ndarray], K, dist=None, layout: Optional[Dict[int, Tag]] = None,
                 ids: Optional[Iterable[int]] = None, outlier_px: float = OUTLIER_PX) -> Solve:
    """Camera-to-table pose from the detected tags' corners. A tag whose corners miss the joint solve by more than
    `outlier_px` (rms) is dropped and the pose solved again, while at least three tags remain: a tag that was moved,
    misread or half covered then does not drag the pose. At least one tag is needed (four corners fix a pose, but
    badly: check_frame wants MIN_TAGS)."""
    layout = LAYOUT if layout is None else layout
    K = np.asarray(K, dtype=np.float64)
    dist = None if dist is None else np.asarray(dist, dtype=np.float64).reshape(-1)
    use = [i for i in sorted(detections) if i in layout and (ids is None or i in set(ids))]
    if not use:
        raise ValueError("no tags to solve from")
    dropped: List[int] = []
    while True:
        obj = np.vstack([layout[i].corners() for i in use]).astype(np.float64)
        img = np.vstack([detections[i] for i in use]).astype(np.float64)
        rvec, tvec = _pnp(obj, img, K, dist)
        proj, _ = cv2.projectPoints(obj, rvec, tvec, K, dist)
        err = np.linalg.norm(proj.reshape(-1, 2) - img, axis=1).reshape(len(use), 4)
        per_tag = np.sqrt((err ** 2).mean(axis=1))
        worst = int(np.argmax(per_tag))
        if per_tag[worst] > outlier_px and len(use) > 3:
            dropped.append(use.pop(worst))
            continue
        break
    T_table_cam = C.invert(C.from_rvec_tvec(rvec.reshape(3), tvec.reshape(3)))
    return Solve(T_table_cam, use, dropped, float(np.sqrt((err ** 2).mean())), float(err.max()),
                 {i: float(v) for i, v in zip(use, per_tag)})


def table_deviation_mm(T_a: np.ndarray, T_b: np.ndarray, K=None, size=G.CAMERA_RES, half_x: float = 0.8, half_y: float = 0.35) -> Tuple[float, float]:
    """(max, rms) in mm of how far a tabletop point is mislocated when a camera really at T_a is believed to be at T_b: the
    point is projected through T_a, the pixel is cast back through T_b onto the table. Probe points are a 5 x 3 grid
    under camera b, +-half_x along x and +-half_y across (the camera's working area: the pile patch under cam1, the
    pads under cam2). This is the number that matters to a pick. A 5 mm shift gives 5 mm; a tilt of 0.1 degree gives
    about 2.5 mm at 1.2 m, 0.5 degree about 10 mm."""
    K = overhead_K(87.0, size) if K is None else np.asarray(K, dtype=float)
    cx, cy = T_b[0, 3], T_b[1, 3]
    pts = np.array([[cx + dx, cy + dy, 0.0] for dy in np.linspace(-half_y, half_y, 3) for dx in np.linspace(-half_x, half_x, 5)])
    px, _ = project(T_a, K, pts)
    Kinv = np.linalg.inv(K)
    out = []
    for (u, v), p in zip(px, pts):
        d = T_b[:3, :3] @ (Kinv @ np.array([u, v, 1.0]))
        t = -T_b[2, 3] / d[2]
        out.append(np.linalg.norm(T_b[:3, 3] + t * d - p))
    dev = np.array(out) * 1000.0
    return float(dev.max()), float(np.sqrt((dev ** 2).mean()))


@dataclass
class FiducialReport:
    camera: str
    status: str                       # ok | drift | refuse | too_few_tags | bad_fit
    expected: List[int]
    seen: List[int]
    used: List[int]
    dropped: List[int]
    missing: List[int]
    reproj_rms_px: float = float("nan")
    reproj_max_px: float = float("nan")
    d_trans_mm: float = float("nan")      # the camera centre, solved against nominal
    d_rot_deg: float = float("nan")
    table_mm: float = float("nan")        # max over the image grid, on the tabletop
    table_rms_mm: float = float("nan")
    T_table_cam: Optional[np.ndarray] = None
    flags: List[str] = field(default_factory=list)

    @property
    def flagged(self) -> bool:
        return self.status != "ok"

    def line(self) -> str:
        n = f"{self.camera}: {self.status}, seen {len(self.seen)} of {len(self.expected)} expected {self.seen}"
        if self.dropped:
            n += f" (dropped {self.dropped})"
        if math.isnan(self.table_mm):
            return n
        return (f"{n}, reprojection {self.reproj_rms_px:.2f} px rms / {self.reproj_max_px:.2f} max, deviation at the table "
                f"{self.table_mm:.1f} mm max / {self.table_rms_mm:.1f} rms (camera {self.d_trans_mm:.1f} mm, {self.d_rot_deg:.2f} deg)")


def check_frame(image: np.ndarray, K, T_nominal: np.ndarray, camera: str = "cam", dist=None,
                ids: Optional[Iterable[int]] = None, drift_mm: float = DRIFT_MM, refuse_mm: float = REFUSE_MM,
                min_tags: int = MIN_TAGS, size: Optional[Tuple[int, int]] = None,
                probe: Tuple[float, float] = (0.8, 0.35)) -> FiducialReport:
    """The per-frame check: detect, solve, compare. `ids` limits the tags used (OVERHEAD_IDS for an overhead camera,
    WRIST_IDS for the wrist); `T_nominal` is the camera-to-table pose the loop uses. Never raises on a bad frame:
    too few tags is a status, not an error. `probe` is the half extent (x, y) in m of the table patch under the camera
    over which the deviation is measured (the overhead cameras' working area by default; the wrist's frame is
    about (0.3, 0.15))."""
    ids = tuple(OVERHEAD_IDS if ids is None else ids)
    h, w = np.asarray(image).shape[:2]
    size = (w, h) if size is None else size
    expected = expected_ids(T_nominal, K, size, ids)
    det = detect_tags(image, ids)
    seen = sorted(det)
    missing = [i for i in expected if i not in det]
    rep = FiducialReport(camera, "too_few_tags", expected, seen, [], [], missing)
    if len(seen) < min_tags:
        rep.flags.append(f"{len(seen)} tags seen, {min_tags} needed")
        return rep
    sol = solve_camera(det, K, dist, ids=ids)
    rep.used, rep.dropped, rep.reproj_rms_px, rep.reproj_max_px, rep.T_table_cam = sol.used, sol.dropped, sol.reproj_rms_px, sol.reproj_max_px, sol.T_table_cam
    rep.d_trans_mm = float(np.linalg.norm(sol.T_table_cam[:3, 3] - T_nominal[:3, 3]) * 1000.0)
    rep.d_rot_deg = float(C.rotation_angle_deg(T_nominal[:3, :3].T @ sol.T_table_cam[:3, :3]))
    rep.table_mm, rep.table_rms_mm = table_deviation_mm(sol.T_table_cam, T_nominal, K, size, *probe)
    if len(sol.used) < min_tags:
        rep.status = "too_few_tags"
        rep.flags.append(f"only {len(sol.used)} tags fit after dropping {sol.dropped}")
    elif rep.reproj_rms_px > OUTLIER_PX:
        rep.status = "bad_fit"
        rep.flags.append(f"reprojection {rep.reproj_rms_px:.2f} px")
    elif rep.table_mm > refuse_mm:
        rep.status = "refuse"
        rep.flags.append(f"{rep.table_mm:.1f} mm at the table, over {refuse_mm:g}")
    elif rep.table_mm > drift_mm:
        rep.status = "drift"
        rep.flags.append(f"{rep.table_mm:.1f} mm at the table, over {drift_mm:g}")
    else:
        rep.status = "ok"
    return rep


# --- Nominal poses and intrinsics -------------------------------------------------------------------------------
def overhead_K(hfov_deg: float, size=G.CAMERA_RES, principal=None) -> np.ndarray:
    """Pinhole matrix of a sim camera (square pixels). The principal point defaults to the pixel-centre convention,
    ((W - 1) / 2, (H - 1) / 2): against the Isaac render this solved the overhead cameras to 0.7 mm and 0.02 degree of the
    stage pose, where cell.calibration.camera_matrix_from_fov's (W / 2, H / 2) was 1.5 mm worse (fiducials-v1.py,
    results/area-6-fiducials.md). A real camera brings its own intrinsics (ppx, ppy)."""
    if principal is None:
        principal = ((size[0] - 1) / 2.0, (size[1] - 1) / 2.0)
    return C.camera_matrix_from_fov(size[0], size[1], hfov_deg, principal)[0]


def overhead_xyz(name: str, z: Optional[float] = None) -> Tuple[float, float, float]:
    """Position of an overhead camera: the pipe position of cell.geometry, at OVERHEAD_Z (not geometry's 1.64 m)."""
    x, y, _ = G.OVERHEAD_CAMERAS[name]
    return (x, y, OVERHEAD_Z if z is None else z)


def nominal_pose(name: str, z: Optional[float] = None) -> np.ndarray:
    """Design pose of an overhead camera (camera to table, OpenCV axes): straight down, image columns along +x, at OVERHEAD_Z."""
    return C.transform(C.rot_x(180.0), overhead_xyz(name, z))


def pose_from_usd(cam_to_world_row_major: np.ndarray) -> np.ndarray:
    """Camera-to-table, OpenCV axes, from a USD camera's camera-to-world matrix in USD's row-vector layout
    (cell.perception_vision.CameraModel.matrix(): world = [x y z 1] @ M)."""
    T_usd = np.asarray(cam_to_world_row_major, dtype=float).T          # column-vector layout, USD axes (x right, y up, looks down -z)
    return T_usd @ C.T_USD_FROM_CV


# --- Synthetic frames (tests, the layout figure) ------------------------------------------------------------------
def render_frame(T_table_cam: np.ndarray, K, size=G.CAMERA_RES, ids: Optional[Iterable[int]] = None, background: int = 150,
                 covered: Iterable[int] = (), noise_px: float = 0.0, seed: int = 0, supersample: int = 3,
                 layout: Optional[Dict[int, Tag]] = None) -> np.ndarray:
    """RGB uint8 image of the table with the tags as a pinhole camera at T_table_cam would see them (no lens
    distortion, no shading). `covered` ids are painted over with a dark patch (a phone lying on the tag).
    `noise_px` shifts every tag's rendered position by a random sub-pixel amount (a stand-in for corner noise)."""
    layout = LAYOUT if layout is None else layout
    W, H = size
    img = np.full((H, W), background, np.uint8)
    rng = np.random.default_rng(seed)
    K = np.asarray(K, dtype=float)
    S = float(supersample)
    for i in (layout if ids is None else ids):
        tag = layout[i]
        half = plate_size_m(tag) / 2.0
        plate = tag_plate(i, 32)
        n = plate.shape[0]
        # plate pixel -> table: the plate is square, centred on the tag, yaw about z, its top edge toward +y
        c, s = math.cos(math.radians(tag.yaw_deg)), math.sin(math.radians(tag.yaw_deg))
        pts_plate = np.array([[0, 0], [n, 0], [n, n], [0, n]], dtype=np.float64)
        local = np.array([[-half, half], [half, half], [half, -half], [-half, -half]])
        xy = local @ np.array([[c, -s], [s, c]]).T + np.array([tag.x, tag.y])
        world = np.column_stack([xy, np.full(4, TAG_Z)])
        px, d = project(T_table_cam, K, world)
        if np.any(d <= 0.05):
            continue
        if noise_px:
            px = px + rng.normal(0.0, noise_px, 2)
        x0, y0 = np.floor(px.min(axis=0)).astype(int) - 2
        x1, y1 = np.ceil(px.max(axis=0)).astype(int) + 2
        if x1 < 0 or y1 < 0 or x0 >= W or y0 >= H:
            continue
        # render supersampled into the local box, then shrink with area averaging
        # integer coordinates are pixel centres; the output pixel u covers S sub-pixels whose middle is S * u + (S - 1) / 2
        Hm = cv2.getPerspectiveTransform(pts_plate.astype(np.float32), ((px - [x0, y0]) * S + (S - 1) / 2).astype(np.float32))
        bw, bh = int((x1 - x0) * S), int((y1 - y0) * S)
        small = plate
        warped = cv2.warpPerspective(small, Hm, (bw, bh), flags=cv2.INTER_LINEAR,
                                     borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        mask = cv2.warpPerspective(np.full_like(small, 255), Hm, (bw, bh), flags=cv2.INTER_LINEAR,
                                   borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        warped = cv2.resize(warped, (x1 - x0, y1 - y0), interpolation=cv2.INTER_AREA)
        mask = cv2.resize(mask, (x1 - x0, y1 - y0), interpolation=cv2.INTER_AREA).astype(np.float32) / 255.0
        xs0, ys0 = max(x0, 0), max(y0, 0)
        xs1, ys1 = min(x1, W), min(y1, H)
        if xs1 <= xs0 or ys1 <= ys0:
            continue
        sub = (slice(ys0 - y0, ys1 - y0), slice(xs0 - x0, xs1 - x0))
        dst = img[ys0:ys1, xs0:xs1].astype(np.float32)
        img[ys0:ys1, xs0:xs1] = np.clip(dst * (1 - mask[sub]) + warped[sub].astype(np.float32) * mask[sub], 0, 255).astype(np.uint8)
    for i in covered:
        px, _ = project(T_table_cam, K, layout[i].corners())
        hull = cv2.convexHull(np.round(px).astype(np.int32))
        cv2.fillConvexPoly(img, hull, 25)
    return np.repeat(img[:, :, None], 3, axis=2)


# --- The check over a run ------------------------------------------------------------------------------------------
D455_HFOV_DEG = 87.0              # the overhead pair's field of view (owner decision 2026-12-20); the camera prims the check renders use it


class RunCheck:
    """The per-frame check collected over one run (scenario-v1.py with FIDUCIALS=1): `add` takes a colour frame of an
    overhead camera and the pose the loop uses for it, runs check_frame, keeps the report, and prints a RESULT line
    at once for a frame that is flagged. `summary_lines` and `as_dict` give the per-camera totals for the end of the run.
    It looks at frames; it never touches the arm or the loop."""

    def __init__(self, K, every: int = 5, log=print, drift_mm: float = DRIFT_MM, refuse_mm: float = REFUSE_MM):
        self.K, self.every, self.log, self.drift_mm, self.refuse_mm = K, max(1, int(every)), log, drift_mm, refuse_mm
        self.reports: Dict[str, List[FiducialReport]] = {}
        self.count = 0                # captures of the pile camera seen so far
        self.force = False            # check on the next capture whatever the count (the last frame of a run)

    def due(self) -> bool:
        """Called once per capture of the pile camera: true on the first, on every `every`-th, and when forced."""
        due = self.force or self.count % self.every == 0
        self.count += 1
        self.force = False
        return due

    def add(self, camera: str, image: np.ndarray, T_nominal: np.ndarray) -> FiducialReport:
        rep = check_frame(image, self.K, T_nominal, camera, drift_mm=self.drift_mm, refuse_mm=self.refuse_mm)
        self.reports.setdefault(camera, []).append(rep)
        if rep.flagged:
            self.log(f"RESULT fiducials flag h={OVERHEAD_Z:.2f} m at capture {self.count}: {rep.line()}; {'; '.join(rep.flags)}")
        return rep

    def as_dict(self) -> dict:
        out = {}
        for cam, reps in self.reports.items():
            solved = [r for r in reps if not math.isnan(r.table_mm)]
            status: Dict[str, int] = {}
            for r in reps:
                status[r.status] = status.get(r.status, 0) + 1
            out[cam] = {"checks": len(reps), "status": status,
                        "seen_min": min(len(r.seen) for r in reps), "seen_max": max(len(r.seen) for r in reps),
                        "expected": max(len(r.expected) for r in reps),
                        "worst_table_mm": max((r.table_mm for r in solved), default=None),
                        "mean_table_mm": float(np.mean([r.table_mm for r in solved])) if solved else None,
                        "worst_reproj_px": max((r.reproj_rms_px for r in solved), default=None),
                        "flags": sum(r.flagged for r in reps), "missing_ids": sorted({i for r in reps for i in r.missing}),
                        "drift_mm": self.drift_mm, "refuse_mm": self.refuse_mm}
        return out

    def summary_lines(self) -> List[str]:
        lines = []
        for cam, d in self.as_dict().items():
            worst = "no solve" if d["worst_table_mm"] is None else f"worst {d['worst_table_mm']:.1f} mm at the table (mean {d['mean_table_mm']:.1f})"
            lines.append(f"RESULT fiducials: h={OVERHEAD_Z:.2f} m {cam}: {d['checks']} checks, seen {d['seen_min']} to {d['seen_max']} of {d['expected']} tags, {worst}, "
                         f"reprojection worst {d['worst_reproj_px'] if d['worst_reproj_px'] is None else round(d['worst_reproj_px'], 2)} px, "
                         f"flags {d['flags']} of {d['checks']} ({', '.join(f'{k} {v}' for k, v in sorted(d['status'].items()))}) at drift {d['drift_mm']:g} mm / refuse {d['refuse_mm']:g} mm"
                         + (f"; never seen {d['missing_ids']}" if d["missing_ids"] else ""))
        return lines
