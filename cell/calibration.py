"""Camera calibration for the cell: ChArUco board, board pose detection, and the
two hand-eye solves the real cell needs (overhead camera to base, wrist camera
to flange). Pure numpy + OpenCV; nothing here touches Isaac Sim, so the same
code runs against the sim's renders and against RealSense captures.

Frames and notation
-------------------
A transform ``T_a_b`` is a 4x4 homogeneous matrix: the pose of frame ``b``
expressed in frame ``a``, so that ``p_a = T_a_b @ p_b``. "b-to-a transform" in
the docstrings means ``T_a_b``. Compose as ``T_a_c = T_a_b @ T_b_c``.

- ``base``: the arm's base frame, which is also the sim world frame of
  ``cell.geometry``: origin at the arm centre mark on the seam, x along the
  seam, z up, metres.
- ``flange``: the 850's tool flange (the xArm SDK's TCP with a zero tool
  offset): z out of the flange along the tool, x marked on the flange.
- ``cam``: the OpenCV camera frame: x right along image columns, y down along
  image rows, z forward along the optical axis. A USD / Isaac Sim camera looks
  down its local -z with y up; ``T_USD_FROM_CV`` (a 180 degree turn about x)
  converts: ``T_world_usdcam = T_world_cam @ T_USD_FROM_CV``.
- ``board``: the ChArUco board frame as OpenCV defines it: origin at the
  board's outer corner, x along the ``squares_x`` direction (page columns), y
  along ``squares_y`` (page rows, down the page), and z = x cross y, which
  points *into* the page: a camera that sees the board face-on with R = I has
  the board's z along its own optical axis. The printed face's outward normal
  is therefore ``-z_board``.

xArm SDK Cartesian poses are ``[x, y, z, roll, pitch, yaw]`` in millimetres and
degrees with ``R = Rz(yaw) @ Ry(pitch) @ Rx(roll)``: roll-pitch-yaw about the
fixed base axes X, then Y, then Z. Source: UFactory xArm User Manual,
"Cartesian coordinate system" (the TCP orientation is given as RPY rotations
about the fixed base axes), and ``xarm_python_sdk``'s euler helpers. A tool
pointing straight down with its x along base x is ``[.., 180, 0, 0]``, the
SDK's usual "tool down" pose, which is the check that fixes the convention.
Verify on the real arm by comparing ``get_position()`` with forward kinematics
from ``get_servo_angle()`` before trusting the hand-eye input.

Hand-eye bookkeeping (``cv2.calibrateRobotWorldHandEye``)
---------------------------------------------------------
OpenCV solves the robot-world/hand-eye problem for a camera on a gripper that
watches a fixed target: given per-pose ``world2cam`` (``T_cam_target``) and
``base2gripper`` (``T_gripper_base``), it returns the constants ``base2world``
(``T_target_base``) and ``gripper2cam`` (``T_cam_gripper``). The identity it
enforces is ``T_cam_target_i = T_cam_gripper @ T_gripper_base_i @ T_base_target``.

- Wrist camera (eye-in-hand): that is exactly our case. Feed
  ``T_cam_board_i`` and ``inv(T_base_flange_i)``; get ``T_board_base`` and
  ``T_cam_flange``; invert both for ``board-to-base`` and ``camera-to-flange``.
- Overhead camera (eye-to-hand, board carried by the arm): the identity is
  ``T_cam_board_i = T_cam_base @ T_base_flange_i @ T_flange_board``, the same
  shape with base and flange swapped. Feed ``T_cam_board_i`` and
  ``T_base_flange_i`` as "base2gripper"; the "gripper2cam" output is
  ``T_cam_base`` and the "base2world" output is ``T_board_flange``.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional, Sequence

import cv2
import numpy as np

from . import geometry as G

# ---------------------------------------------------------------------------
# 4x4 transform helpers
# ---------------------------------------------------------------------------

#: OpenCV camera (x right, y down, z forward) expressed in a USD camera frame
#: (x right, y up, looks down -z): a half turn about x.
T_USD_FROM_CV = np.array([[1, 0, 0, 0], [0, -1, 0, 0], [0, 0, -1, 0], [0, 0, 0, 1]], dtype=float)


def rot_x(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]], dtype=float)


def rot_y(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], dtype=float)


def rot_z(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=float)


def transform(R=None, t=None):
    """4x4 from a 3x3 rotation and a 3-vector translation (either may be None)."""
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = np.asarray(R, dtype=float).reshape(3, 3)
    if t is not None:
        T[:3, 3] = np.asarray(t, dtype=float).reshape(3)
    return T


def compose(*Ts):
    """T_a_z = T_a_b @ T_b_c @ ... in the order given."""
    out = np.eye(4)
    for T in Ts:
        out = out @ T
    return out


def invert(T):
    """Inverse of a rigid transform (uses R^T, exact and stable)."""
    R = T[:3, :3]
    t = T[:3, 3]
    Ti = np.eye(4)
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ t
    return Ti


def from_rvec_tvec(rvec, tvec):
    """OpenCV rotation vector + translation (as solvePnP returns them) to 4x4."""
    R, _ = cv2.Rodrigues(np.asarray(rvec, dtype=float).reshape(3, 1))
    return transform(R, np.asarray(tvec, dtype=float).reshape(3))


def to_rvec_tvec(T):
    rvec, _ = cv2.Rodrigues(np.ascontiguousarray(T[:3, :3]))
    return rvec.reshape(3), T[:3, 3].copy()


def rpy_to_matrix(roll_deg, pitch_deg, yaw_deg):
    """xArm convention: R = Rz(yaw) @ Ry(pitch) @ Rx(roll), degrees."""
    return rot_z(yaw_deg) @ rot_y(pitch_deg) @ rot_x(roll_deg)


def matrix_to_rpy(R):
    """Inverse of rpy_to_matrix, degrees. Pitch is taken in (-90, 90]; at the
    gimbal lock (|pitch| = 90) roll is set to 0 and yaw carries the rest."""
    R = np.asarray(R, dtype=float)
    sp = -R[2, 0]
    sp = max(-1.0, min(1.0, sp))
    pitch = math.asin(sp)
    if abs(math.cos(pitch)) > 1e-9:
        roll = math.atan2(R[2, 1], R[2, 2])
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:
        roll = 0.0
        yaw = math.atan2(-R[0, 1], R[1, 1]) if sp > 0 else math.atan2(R[0, 1], R[1, 1])
        if sp < 0:
            yaw = -yaw
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def xarm_pose_from_matrix(T_base_flange):
    """4x4 (metres) to the xArm SDK's [x, y, z, roll, pitch, yaw] (mm, degrees)."""
    t = T_base_flange[:3, 3] * 1000.0
    roll, pitch, yaw = matrix_to_rpy(T_base_flange[:3, :3])
    return [float(t[0]), float(t[1]), float(t[2]), roll, pitch, yaw]


def matrix_from_xarm_pose(pose):
    """xArm SDK [x, y, z, roll, pitch, yaw] (mm, degrees) to a 4x4 in metres."""
    x, y, z, roll, pitch, yaw = [float(v) for v in pose]
    return transform(rpy_to_matrix(roll, pitch, yaw), np.array([x, y, z]) / 1000.0)


def rotation_angle_deg(R):
    """Angle of a rotation matrix in degrees."""
    c = (np.trace(R) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def pose_error(T_est, T_true):
    """(translation error in metres, rotation error in degrees) between two poses."""
    dt = float(np.linalg.norm(T_est[:3, 3] - T_true[:3, 3]))
    dR = rotation_angle_deg(T_true[:3, :3].T @ T_est[:3, :3])
    return dt, dR


def average_rotation(Rs):
    """Chordal mean of rotation matrices (SVD projection of the sum)."""
    M = np.sum([np.asarray(R, dtype=float) for R in Rs], axis=0)
    U, _, Vt = np.linalg.svd(M)
    R = U @ Vt
    if np.linalg.det(R) < 0:
        U[:, -1] *= -1
        R = U @ Vt
    return R


def average_transform(Ts):
    Ts = [np.asarray(T, dtype=float) for T in Ts]
    return transform(average_rotation([T[:3, :3] for T in Ts]), np.mean([T[:3, 3] for T in Ts], axis=0))


def look_at_cv(eye, target, up=(0, 0, 1), roll_deg=0.0):
    """Camera-to-world (T_world_cam) for an OpenCV camera at `eye` whose optical
    axis (+z) points at `target`, image "up" (-y) as close to `up` as possible,
    then rolled by roll_deg about the optical axis."""
    eye = np.asarray(eye, dtype=float)
    z = np.asarray(target, dtype=float) - eye
    z /= np.linalg.norm(z)
    up = np.asarray(up, dtype=float)
    if abs(np.dot(up, z)) > 0.999:
        up = np.array([1.0, 0.0, 0.0])
    x = np.cross(-up, z)          # image x = (image up) x (forward) with up = -y
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    R = np.column_stack([x, y, z]) @ rot_z(roll_deg)
    return transform(R, eye)


# ---------------------------------------------------------------------------
# Camera intrinsics
# ---------------------------------------------------------------------------

def camera_matrix_from_fov(width, height, hfov_deg, principal_point=None):
    """Pinhole matrix for a sim camera with square pixels and a horizontal field
    of view of hfov_deg across `width` pixels. The principal point defaults to
    (width/2, height/2), Isaac Sim's convention; OpenCV's pixel-centre
    convention would put it half a pixel lower at ((width-1)/2, (height-1)/2),
    so check the sim camera's reported intrinsics before comparing to it."""
    fx = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    cx, cy = (width / 2.0, height / 2.0) if principal_point is None else principal_point
    K = np.array([[fx, 0.0, cx], [0.0, fx, cy], [0.0, 0.0, 1.0]], dtype=float)
    return K, np.zeros(5)


def hfov_deg_from_camera_matrix(K, width):
    return math.degrees(2.0 * math.atan((width / 2.0) / K[0, 0]))


def camera_matrix_from_realsense(intrinsics):
    """RealSense intrinsics (a dict with the fields of pyrealsense2's
    rs.intrinsics: width, height, fx, fy, ppx, ppy, coeffs, model) to an OpenCV
    (camera_matrix, dist_coeffs) pair. The RealSense coeffs order k1, k2, p1,
    p2, k3 is OpenCV's. The D435 colour stream reports "inverse Brown-Conrady"
    with all-zero coefficients, which is fine; non-zero inverse coefficients
    cannot be used as OpenCV distortion and raise."""
    d = dict(intrinsics)
    K = np.array([[float(d["fx"]), 0.0, float(d["ppx"])],
                  [0.0, float(d["fy"]), float(d["ppy"])],
                  [0.0, 0.0, 1.0]], dtype=float)
    coeffs = np.array(d.get("coeffs", [0.0] * 5), dtype=float).reshape(-1)
    model = str(d.get("model", "brown_conrady")).lower().replace(" ", "_").replace("-", "_")
    if "inverse" in model and np.any(coeffs != 0.0):
        raise ValueError("inverse Brown-Conrady coefficients are not OpenCV distortion; "
                         "undistort with librealsense first or use a stream with the direct model")
    if "kannala" in model or "ftheta" in model or "theta" in model:
        raise ValueError(f"fisheye model {model!r} not supported here")
    if coeffs.size < 5:
        coeffs = np.concatenate([coeffs, np.zeros(5 - coeffs.size)])
    return K, coeffs


# ---------------------------------------------------------------------------
# ChArUco board
# ---------------------------------------------------------------------------

A3_M = (0.420, 0.297)   # landscape A3 page, metres

_DICTS = {
    "DICT_4X4_50": cv2.aruco.DICT_4X4_50, "DICT_4X4_100": cv2.aruco.DICT_4X4_100,
    "DICT_5X5_50": cv2.aruco.DICT_5X5_50, "DICT_5X5_100": cv2.aruco.DICT_5X5_100,
    "DICT_5X5_250": cv2.aruco.DICT_5X5_250, "DICT_6X6_100": cv2.aruco.DICT_6X6_100,
    "DICT_6X6_250": cv2.aruco.DICT_6X6_250, "DICT_APRILTAG_36h11": cv2.aruco.DICT_APRILTAG_36h11,
}


def _dictionary(dictionary):
    if isinstance(dictionary, cv2.aruco.Dictionary):
        return dictionary, "custom"
    if isinstance(dictionary, str):
        return cv2.aruco.getPredefinedDictionary(_DICTS[dictionary]), dictionary
    name = next((k for k, v in _DICTS.items() if v == dictionary), str(dictionary))
    return cv2.aruco.getPredefinedDictionary(int(dictionary)), name


@dataclass
class CharucoSpec:
    """A ChArUco board plus a rendered page image and the mapping between them."""
    board: cv2.aruco.CharucoBoard
    image: np.ndarray                 # uint8 grey, the whole page, white margins
    squares_x: int
    squares_y: int
    square_m: float
    marker_m: float
    dictionary_name: str
    page_m: tuple                     # (width, height) of `image` in metres
    dpi: float
    H_px_from_board: np.ndarray       # 3x3: board-plane metres (x, y, 1) -> page pixels
    H_fit_rms_px: float               # residual of that fit on the chessboard corners

    @property
    def size_m(self):
        return self.squares_x * self.square_m, self.squares_y * self.square_m

    @property
    def centre_board(self):
        """Centre of the printed board in the board frame (metres)."""
        w, h = self.size_m
        return np.array([w / 2.0, h / 2.0, 0.0])

    def corners_board(self):
        """All chessboard (ChArUco) corners in the board frame, (N, 3) metres."""
        return np.asarray(self.board.getChessboardCorners(), dtype=float).reshape(-1, 3)

    def outline_board(self):
        """The four outer corners of the printed squares, (4, 3) metres."""
        w, h = self.size_m
        return np.array([[0, 0, 0], [w, 0, 0], [w, h, 0], [0, h, 0]], dtype=float)

    def save_png(self, path):
        """Write the page as a PNG carrying its DPI, for printing at 100 %."""
        from PIL import Image
        Image.fromarray(self.image).save(path, dpi=(self.dpi, self.dpi))
        return path

    def describe(self):
        w, h = self.size_m
        return (f"ChArUco {self.squares_x}x{self.squares_y}, square {self.square_m * 1000:.1f} mm, "
                f"marker {self.marker_m * 1000:.1f} mm, {self.dictionary_name}, printed area "
                f"{w * 1000:.0f} x {h * 1000:.0f} mm on a {self.page_m[0] * 1000:.0f} x "
                f"{self.page_m[1] * 1000:.0f} mm page at {self.dpi:.0f} dpi")


def make_charuco_board(squares_x=10, squares_y=7, square_m=0.040, marker_m=0.030,
                       dictionary="DICT_5X5_100", page_m=A3_M, dpi=300.0):
    """Build a ChArUco board and render it on a page.

    The default 10x7 board of 40 mm squares (400 x 280 mm) fits a landscape A3
    sheet with 10 mm margins; the markers are 30 mm so they read at the D435's
    0.56 px/mm from the tabletop (17 px) and comfortably from 0.8 m. Returns a
    CharucoSpec: `.board` for OpenCV, `.image` the page (uint8 grey) to print or
    to texture a plane of `page_m` in the sim, and `H_px_from_board`, the fitted
    homography from board-frame metres to page pixels, so a renderer can place
    the board frame on that plane (the page centre is not exactly the board
    centre: OpenCV centres the printed area to whole pixels).

    Print at 100 % and measure the squares; pass the measured length as
    square_m when detecting on the real cell.
    """
    dic, name = _dictionary(dictionary)
    if squares_x * square_m > page_m[0] or squares_y * square_m > page_m[1]:
        raise ValueError("board does not fit the page")
    board = cv2.aruco.CharucoBoard((int(squares_x), int(squares_y)), float(square_m), float(marker_m), dic)
    px_per_m = dpi / 0.0254
    W, H = int(round(page_m[0] * px_per_m)), int(round(page_m[1] * px_per_m))
    # Margin so that the printed area is at most the board's nominal size; OpenCV
    # then centres the board inside what is left to whole pixels.
    margin = int(math.floor(min((page_m[0] - squares_x * square_m), (page_m[1] - squares_y * square_m)) / 2 * px_per_m))
    image = board.generateImage((W, H), marginSize=max(margin, 0), borderBits=1)
    # Fit board metres -> page pixels on the flat render itself. The detector on
    # a clean, large render is accurate to a small fraction of a pixel, and the
    # fit over 54+ corners averages that down further.
    det = cv2.aruco.CharucoDetector(board)
    ch_corners, ch_ids, _, _ = det.detectBoard(image)
    if ch_corners is None or len(ch_corners) < 4:
        raise RuntimeError("could not detect the board on its own render")
    obj = np.asarray(board.getChessboardCorners(), dtype=float).reshape(-1, 3)[ch_ids.reshape(-1)]
    Hm, _ = cv2.findHomography(obj[:, :2].astype(np.float64), ch_corners.reshape(-1, 2).astype(np.float64), 0)
    proj = cv2.perspectiveTransform(obj[:, :2].reshape(-1, 1, 2), Hm).reshape(-1, 2)
    rms = float(np.sqrt(np.mean(np.sum((proj - ch_corners.reshape(-1, 2)) ** 2, axis=1))))
    return CharucoSpec(board=board, image=image, squares_x=int(squares_x), squares_y=int(squares_y),
                       square_m=float(square_m), marker_m=float(marker_m), dictionary_name=name,
                       page_m=(float(page_m[0]), float(page_m[1])), dpi=float(dpi),
                       H_px_from_board=Hm, H_fit_rms_px=rms)


# ---------------------------------------------------------------------------
# Detection and board pose
# ---------------------------------------------------------------------------

@dataclass
class BoardDetection:
    corners: np.ndarray                 # (N, 2) pixel coordinates of the ChArUco corners
    ids: np.ndarray                     # (N,) corner ids
    T_cam_board: Optional[np.ndarray]   # 4x4 board pose in the camera frame, or None
    reproj_rms_px: float = float("nan")
    marker_count: int = 0

    @property
    def ok(self):
        return self.T_cam_board is not None


def board_pose_from_points(obj_points, img_points, camera_matrix, dist_coeffs):
    """PnP for a planar target: IPPE for the initial pose, Levenberg-Marquardt
    to refine. Returns (T_cam_board, reprojection rms in px)."""
    obj = np.ascontiguousarray(np.asarray(obj_points, dtype=np.float64).reshape(-1, 3))
    img = np.ascontiguousarray(np.asarray(img_points, dtype=np.float64).reshape(-1, 2))
    K = np.asarray(camera_matrix, dtype=np.float64)
    dist = None if dist_coeffs is None else np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)
    ok, rvec, tvec = cv2.solvePnP(obj, img, K, dist, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        raise RuntimeError("solvePnP failed")
    rvec, tvec = cv2.solvePnPRefineLM(obj, img, K, dist, rvec, tvec)
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, dist)
    rms = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))
    return from_rvec_tvec(rvec, tvec), rms


def _small_marker_params():
    """Detector parameters for markers of 15 to 25 px: a finer adaptive-threshold window sweep,
    smaller markers allowed, more samples per bit cell."""
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    p.minMarkerPerimeterRate = 0.01
    p.adaptiveThreshWinSizeMin = 3
    p.adaptiveThreshWinSizeStep = 2
    p.perspectiveRemovePixelPerCell = 8
    return p


def _detect_once(cb, grey, params):
    detector = cv2.aruco.CharucoDetector(cb, cv2.aruco.CharucoParameters(), params)
    ch_corners, ch_ids, m_corners, m_ids = detector.detectBoard(grey)
    n_markers = 0 if m_ids is None else len(m_ids)
    if ch_corners is None or ch_ids is None or len(ch_ids) == 0:
        return np.zeros((0, 2)), np.zeros((0,), dtype=int), n_markers
    return ch_corners.reshape(-1, 2).astype(float), ch_ids.reshape(-1).astype(int), n_markers


def detect_board(image, camera_matrix, dist_coeffs, board, min_corners=6, upsample_if_fewer=None, upsample=2.0):
    """Find the ChArUco board in an image and return its corners, ids and pose.

    `board` is a CharucoSpec or a cv2.aruco.CharucoBoard. The image may be grey
    or BGR. The pose is None when fewer than `min_corners` corners are found or
    they are collinear. The board frame is OpenCV's (see the module docstring).

    Small boards: when the first pass finds fewer than `upsample_if_fewer`
    corners (default half the board's), a second pass runs on the image enlarged
    `upsample` times (cubic) with parameters for small markers, and the pass with
    more corners is kept, its corners mapped back to the original pixels with
    OpenCV's pixel-centre convention. A 30 mm marker 17 px across (the D435 at
    1.64 m, 1280x720) went from 10 to 47 corners on the sim's renders this way;
    the PnP always runs in the original camera matrix. Pass `upsample_if_fewer=0`
    to switch the second pass off.
    """
    cb = board.board if isinstance(board, CharucoSpec) else board
    grey = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    det_params = cv2.aruco.DetectorParameters()
    det_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    corners, ids, n_markers = _detect_once(cb, grey, det_params)
    n_all = len(np.asarray(cb.getChessboardCorners()).reshape(-1, 3))
    need = n_all // 2 if upsample_if_fewer is None else int(upsample_if_fewer)
    if len(ids) < need and upsample and upsample > 1.0:
        f = float(upsample)
        up = cv2.resize(grey, None, fx=f, fy=f, interpolation=cv2.INTER_CUBIC)
        c2, i2, m2 = _detect_once(cb, up, _small_marker_params())
        if len(i2) > len(ids):
            corners, ids, n_markers = (c2 + 0.5) / f - 0.5, i2, m2
    if len(ids) == 0:
        return BoardDetection(corners, ids, None, marker_count=n_markers)
    if len(ids) < min_corners or cb.checkCharucoCornersCollinear(ids.reshape(-1, 1).astype(np.int32)):
        return BoardDetection(corners, ids, None, marker_count=n_markers)
    obj = np.asarray(cb.getChessboardCorners(), dtype=float).reshape(-1, 3)[ids]
    T, rms = board_pose_from_points(obj, corners, camera_matrix, dist_coeffs)
    return BoardDetection(corners, ids, T, rms, n_markers)


def project_board(spec, T_cam_board, camera_matrix, dist_coeffs=None, points=None):
    """Pixel positions of the board's chessboard corners (or `points`, (N, 3) in
    the board frame) for a board at T_cam_board. Returns (N, 2) and (N,) depths."""
    pts = spec.corners_board() if points is None else np.asarray(points, dtype=float).reshape(-1, 3)
    rvec, tvec = to_rvec_tvec(T_cam_board)
    dist = None if dist_coeffs is None else np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)
    px, _ = cv2.projectPoints(pts, rvec, tvec, np.asarray(camera_matrix, dtype=np.float64), dist)
    depth = (T_cam_board[:3, :3] @ pts.T + T_cam_board[:3, 3:4])[2]
    return px.reshape(-1, 2), depth


def board_in_view(spec, T_cam_board, camera_matrix, image_size, margin_px=20, max_oblique_deg=60.0):
    """True when the whole printed board projects inside the image with a margin,
    lies in front of the camera, and is not viewed too obliquely."""
    px, depth = project_board(spec, T_cam_board, camera_matrix, None, spec.outline_board())
    if np.any(depth <= 0.05):
        return False
    w, h = image_size
    if np.any(px[:, 0] < margin_px) or np.any(px[:, 0] > w - margin_px) \
            or np.any(px[:, 1] < margin_px) or np.any(px[:, 1] > h - margin_px):
        return False
    normal_cam = T_cam_board[:3, 2]                          # board z (into the page) in camera frame
    centre_cam = T_cam_board[:3, :3] @ spec.centre_board + T_cam_board[:3, 3]
    view = centre_cam / np.linalg.norm(centre_cam)
    cos_ob = float(np.dot(normal_cam, view))                 # printed face towards the camera when > 0
    return cos_ob > math.cos(math.radians(max_oblique_deg))


def render_board_view(spec, T_cam_board, camera_matrix, image_size, background=110):
    """Render the page as a pinhole camera at T_cam_board would see it (no
    distortion): a homography from the page image, anti-aliased by shrinking
    the page first. Returns a uint8 grey image of `image_size` (w, h)."""
    K = np.asarray(camera_matrix, dtype=float)
    R, t = T_cam_board[:3, :3], T_cam_board[:3, 3]
    H_px_from_board = K @ np.column_stack([R[:, 0], R[:, 1], t])     # board metres (z = 0) -> image px
    H = H_px_from_board @ np.linalg.inv(spec.H_px_from_board)        # page px -> image px
    # Local scale at the board centre, to pre-shrink the page against aliasing.
    c = cv2.perspectiveTransform(np.array([[spec.centre_board[:2]]], dtype=np.float64), spec.H_px_from_board)[0, 0]
    def J(Hm, p):
        eps = 1.0
        q = cv2.perspectiveTransform(np.array([[p, p + [eps, 0], p + [0, eps]]], dtype=np.float64), Hm)[0]
        return np.column_stack([(q[1] - q[0]) / eps, (q[2] - q[0]) / eps])
    scale = math.sqrt(abs(np.linalg.det(J(H, c))))
    page = spec.image
    if scale < 0.9:
        s = scale / 0.9                      # leave a little oversampling for the final warp
        page = cv2.resize(page, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
        # shrunk px -> page px with OpenCV's pixel-centre convention: resize maps the centre of
        # shrunk pixel i' to source coordinate (i' + 0.5) / s - 0.5, not i' / s (a plain diagonal
        # scale left every rendered corner about half a pixel off, a bias the single-view PnP
        # turned into a board shift of the same sign for every view).
        S = np.array([[1 / s, 0.0, 0.5 / s - 0.5], [0.0, 1 / s, 0.5 / s - 0.5], [0.0, 0.0, 1.0]])
        H = H @ S
    return cv2.warpPerspective(page, H, tuple(int(v) for v in image_size), flags=cv2.INTER_LINEAR,
                               borderMode=cv2.BORDER_CONSTANT, borderValue=int(background))


# ---------------------------------------------------------------------------
# Hand-eye solves
# ---------------------------------------------------------------------------

_RW_METHODS = {"shah": cv2.CALIB_ROBOT_WORLD_HAND_EYE_SHAH, "li": cv2.CALIB_ROBOT_WORLD_HAND_EYE_LI}
_HE_METHODS = {"tsai": cv2.CALIB_HAND_EYE_TSAI, "park": cv2.CALIB_HAND_EYE_PARK,
               "horaud": cv2.CALIB_HAND_EYE_HORAUD, "andreff": cv2.CALIB_HAND_EYE_ANDREFF,
               "daniilidis": cv2.CALIB_HAND_EYE_DANIILIDIS}


@dataclass
class HandEyeResult:
    X: np.ndarray            # the camera transform: T_base_cam (overhead) or T_flange_cam (wrist)
    Y: np.ndarray            # the board transform: T_flange_board (overhead) or T_base_board (wrist)
    method: str
    n_poses: int
    residual_t_rms_m: float      # how well X, Y reproduce the measured board poses
    residual_rot_rms_deg: float
    per_pose_t_m: np.ndarray = field(default_factory=lambda: np.zeros(0))
    per_pose_rot_deg: np.ndarray = field(default_factory=lambda: np.zeros(0))
    reproj_rms_px: float = float("nan")   # set by refine_hand_eye


def _split(Ts):
    Ts = [np.asarray(T, dtype=np.float64) for T in Ts]
    return [np.ascontiguousarray(T[:3, :3]) for T in Ts], [np.ascontiguousarray(T[:3, 3].reshape(3, 1)) for T in Ts]


def _solve_eye_in_hand_form(T_cam_target, T_gripper_base, method):
    """Solve T_cam_target_i = X @ T_gripper_base_i @ Y for constants
    X = T_cam_gripper and Y = T_base_target. Returns (X, Y)."""
    if len(T_cam_target) != len(T_gripper_base):
        raise ValueError("pose lists differ in length")
    if len(T_cam_target) < 3:
        raise ValueError("need at least 3 poses (5 or more recommended)")
    R_w2c, t_w2c = _split(T_cam_target)
    R_b2g, t_b2g = _split(T_gripper_base)
    m = method.lower()
    if m in _RW_METHODS:
        R_b2w, t_b2w, R_g2c, t_g2c = cv2.calibrateRobotWorldHandEye(R_w2c, t_w2c, R_b2g, t_b2g, method=_RW_METHODS[m])
        X = transform(R_g2c, t_g2c)                 # T_cam_gripper
        Y = invert(transform(R_b2w, t_b2w))         # T_base_target
        return X, Y
    if m in _HE_METHODS:
        # calibrateHandEye wants gripper2base and target2cam, returns cam2gripper.
        T_base_gripper = [invert(T) for T in T_gripper_base]
        R_g2b, t_g2b = _split(T_base_gripper)
        R_c2g, t_c2g = cv2.calibrateHandEye(R_g2b, t_g2b, R_w2c, t_w2c, method=_HE_METHODS[m])
        X = invert(transform(R_c2g, t_c2g))         # T_cam_gripper
        # Y from each pose given X, then averaged.
        Y = average_transform([invert(X @ Tg) @ Tc for Tc, Tg in zip(T_cam_target, T_gripper_base)])
        return X, Y
    raise ValueError(f"unknown method {method!r}; use one of {list(_RW_METHODS) + list(_HE_METHODS)}")


def _residuals(T_cam_target, T_gripper_base, X, Y):
    dts, dRs = [], []
    for Tc, Tg in zip(T_cam_target, T_gripper_base):
        dt, dR = pose_error(X @ Tg @ Y, Tc)
        dts.append(dt)
        dRs.append(dR)
    dts, dRs = np.array(dts), np.array(dRs)
    return float(np.sqrt(np.mean(dts ** 2))), float(np.sqrt(np.mean(dRs ** 2))), dts, dRs


def solve_overhead_camera(flange_poses_in_base, board_poses_in_camera, method="shah"):
    """Eye-to-hand: a fixed camera watches a board carried on the flange.

    flange_poses_in_base: list of T_base_flange (from the arm, converted with
    matrix_from_xarm_pose); board_poses_in_camera: list of T_cam_board from
    detect_board, one per flange pose, same order. Returns a HandEyeResult with
    X = camera-to-base (T_base_cam) and Y = board-to-flange (T_flange_board).
    Identity solved: T_cam_board_i = T_cam_base @ T_base_flange_i @ T_flange_board.
    """
    Tc = [np.asarray(T, dtype=float) for T in board_poses_in_camera]
    Tf = [np.asarray(T, dtype=float) for T in flange_poses_in_base]
    T_cam_base, T_flange_board = _solve_eye_in_hand_form(Tc, Tf, method)
    t_rms, r_rms, dts, dRs = _residuals(Tc, Tf, T_cam_base, T_flange_board)
    return HandEyeResult(invert(T_cam_base), T_flange_board, method, len(Tc), t_rms, r_rms, dts, dRs)


def solve_wrist_camera(flange_poses_in_base, board_poses_in_camera, method="shah"):
    """Eye-in-hand: the camera on the flange watches a board fixed on the table.

    Same inputs as solve_overhead_camera. Returns a HandEyeResult with
    X = camera-to-flange (T_flange_cam) and Y = board-to-base (T_base_board).
    Identity solved: T_cam_board_i = T_cam_flange @ T_flange_base_i @ T_base_board.
    """
    Tc = [np.asarray(T, dtype=float) for T in board_poses_in_camera]
    Tfb = [invert(np.asarray(T, dtype=float)) for T in flange_poses_in_base]
    T_cam_flange, T_base_board = _solve_eye_in_hand_form(Tc, Tfb, method)
    t_rms, r_rms, dts, dRs = _residuals(Tc, Tfb, T_cam_flange, T_base_board)
    return HandEyeResult(invert(T_cam_flange), T_base_board, method, len(Tc), t_rms, r_rms, dts, dRs)


def _observations(detections, spec):
    """(obj_points (N,3), img_points (N,2)) per view from BoardDetections or (corners, ids) pairs."""
    allc = spec.corners_board()
    out = []
    for d in detections:
        corners, ids = (d.corners, d.ids) if isinstance(d, BoardDetection) else d
        ids = np.asarray(ids).reshape(-1).astype(int)
        out.append((allc[ids], np.asarray(corners, dtype=float).reshape(-1, 2)))
    return out


def refine_hand_eye(kind, flange_poses_in_base, detections, spec, camera_matrix, dist_coeffs, X0, Y0,
                    method_name="refined"):
    """Polish a closed-form hand-eye answer by minimising the reprojection error
    of every detected corner over the 12 parameters of X and Y (local
    perturbations about X0, Y0, so a half-turn camera pose is no problem).

    kind "overhead": X = T_base_cam, Y = T_flange_board,
        T_cam_board_i = inv(X) @ T_base_flange_i @ Y.
    kind "wrist":    X = T_flange_cam, Y = T_base_board,
        T_cam_board_i = inv(T_base_flange_i @ X) @ Y.
    detections: BoardDetection per pose (or (corners, ids) pairs), same order as
    flange_poses_in_base. Returns a HandEyeResult; its residual_* fields compare
    the refined X, Y with per-view PnP poses and reproj_rms_px is the final rms.
    """
    from scipy.optimize import least_squares

    Tf = [np.asarray(T, dtype=float) for T in flange_poses_in_base]
    obs = _observations(detections, spec)
    if len(Tf) != len(obs):
        raise ValueError("pose and detection lists differ in length")
    K = np.asarray(camera_matrix, dtype=np.float64)
    dist = None if dist_coeffs is None else np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)

    def unpack(p):
        X = X0 @ transform(cv2.Rodrigues(p[0:3])[0], p[3:6])
        Y = Y0 @ transform(cv2.Rodrigues(p[6:9])[0], p[9:12])
        return X, Y

    def cam_board(X, Y, T):
        if kind == "overhead":
            return invert(X) @ T @ Y
        if kind == "wrist":
            return invert(T @ X) @ Y
        raise ValueError("kind must be 'overhead' or 'wrist'")

    def residuals(p):
        X, Y = unpack(p)
        out = []
        for T, (o, i) in zip(Tf, obs):
            rvec, tvec = to_rvec_tvec(cam_board(X, Y, T))
            proj, _ = cv2.projectPoints(o, rvec, tvec, K, dist)
            out.append((proj.reshape(-1, 2) - i).ravel())
        return np.concatenate(out)

    sol = least_squares(residuals, np.zeros(12), method="lm", xtol=1e-12, ftol=1e-12, max_nfev=2000)
    X, Y = unpack(sol.x)
    rms = float(np.sqrt(np.mean(sol.fun ** 2)))
    Tcb = [board_pose_from_points(o, i, K, dist)[0] for o, i in obs]
    if kind == "overhead":
        t_rms, r_rms, dts, dRs = _residuals(Tcb, Tf, invert(X), Y)
    else:
        t_rms, r_rms, dts, dRs = _residuals(Tcb, [invert(T) for T in Tf], invert(X), Y)
    return HandEyeResult(X, Y, method_name, len(Tf), t_rms, r_rms, dts, dRs, rms)


# ---------------------------------------------------------------------------
# A fixed camera from a board at known places on the table (no arm)
# ---------------------------------------------------------------------------

@dataclass
class TableCameraResult:
    """Camera-to-base of a fixed camera from a board laid at measured places on the table
    (docs/camera-day.md section 7). ``X`` is the per-placement average, ``X_refined`` the
    joint reprojection fit of every corner of every placement; ``per_placement_*`` are each
    placement's single-view answer against the average."""
    X: np.ndarray                      # T_base_cam from average_transform over the placements
    X_refined: np.ndarray              # T_base_cam minimising the reprojection error over all corners
    n_placements: int
    per_placement_X: list              # T_base_cam from each placement alone
    per_placement_t_mm: np.ndarray     # distance of each single-view answer from X, mm
    per_placement_rot_deg: np.ndarray  # and its rotation, degrees
    reproj_rms_px: float               # of X_refined over every corner
    reproj_rms_px_avg: float           # of X (the plain average) over the same corners


def solve_table_camera(board_poses_in_base, detections, spec, camera_matrix, dist_coeffs, refine=True):
    """A fixed camera from a board lying at known places. ``board_poses_in_base``: T_base_board
    per placement (``nominal_board_on_table`` with the measured centre and yaw; the printed
    face's height above the tabletop goes in its z); ``detections``: the BoardDetection of
    that placement (its ``T_cam_board`` from PnP, corners and ids). Each placement alone gives
    T_base_cam_i = T_base_board_i @ inv(T_cam_board_i); the answer is their ``average_transform``,
    and with ``refine`` the camera pose that minimises the reprojection error of every detected
    corner through the tape-measured board poses (6 parameters; scipy least_squares)."""
    Tb = [np.asarray(T, dtype=float) for T in board_poses_in_base]
    if len(Tb) != len(detections):
        raise ValueError("pose and detection lists differ in length")
    if not Tb:
        raise ValueError("no placements")
    per = [T @ invert(d.T_cam_board) for T, d in zip(Tb, detections)]
    X = average_transform(per)
    dts = np.array([pose_error(P, X)[0] * 1000.0 for P in per])
    dRs = np.array([pose_error(P, X)[1] for P in per])
    K = np.asarray(camera_matrix, dtype=np.float64)
    dist = None if dist_coeffs is None else np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)
    obs = _observations(detections, spec)

    def residuals_for(Xc):
        out = []
        for T, (o, i) in zip(Tb, obs):
            rvec, tvec = to_rvec_tvec(invert(Xc) @ T)
            proj, _ = cv2.projectPoints(o, rvec, tvec, K, dist)
            out.append((proj.reshape(-1, 2) - i).ravel())
        return np.concatenate(out)

    rms_avg = float(np.sqrt(np.mean(residuals_for(X) ** 2)))
    X_ref, rms_ref = X, rms_avg
    if refine:
        from scipy.optimize import least_squares

        def unpack(p):
            return X @ transform(cv2.Rodrigues(p[0:3])[0], p[3:6])

        sol = least_squares(lambda p: residuals_for(unpack(p)), np.zeros(6), method="lm", xtol=1e-12, ftol=1e-12, max_nfev=2000)
        X_ref = unpack(sol.x)
        rms_ref = float(np.sqrt(np.mean(sol.fun ** 2)))
    return TableCameraResult(X, X_ref, len(Tb), per, dts, dRs, rms_ref, rms_avg)


# ---------------------------------------------------------------------------
# Nominal transforms of the cell and pose planning
# ---------------------------------------------------------------------------

def nominal_overhead_camera(name="cam1"):
    """Design pose of an overhead D435 in the base frame (T_base_cam): straight
    down, image columns along the seam (x), so image rows run along -y."""
    x, y, z = G.OVERHEAD_CAMERAS[name]
    return transform(rot_x(180.0), [x, y, z])


def nominal_wrist_camera(offset=None, yaw_deg=None, stack=None):
    """Design pose of the wrist D405 (T_flange_cam, OpenCV camera axes): looking
    along the tool (camera z = flange z). From the tool stack (cell.tools,
    issue #168): `stack` a name or a ToolStack, None the STACK environment
    variable (default "legacy": 60 mm along flange x, image x along flange x).
    The real cell's design is stack "stand": a D435 on the UFACTORY camera
    stand, depth origin at cell.geometry.WRIST_CAMERA_OFFSET (67.5, -17.5, 23.8 mm
    plus the F/T sensor's height), image x along flange +y (yaw 90 deg).
    `offset` (m) and `yaw_deg` override the stack's values."""
    from cell import tools as T
    st = stack if isinstance(stack, T.ToolStack) else T.get_stack(stack)
    R = st.camera_rotation() if yaw_deg is None else rot_z(float(yaw_deg))
    return transform(R, st.camera_offset if offset is None else offset)


def nominal_board_on_flange(spec, standoff_m=0.010):
    """Board plate on the flange, printed face away from the arm (outward normal
    -z_board along +z_flange, board x along flange x), board centre on the
    flange axis, `standoff_m` out along the flange z (T_flange_board)."""
    R = rot_x(180.0)
    t = np.array([0.0, 0.0, standoff_m]) - R @ spec.centre_board
    return transform(R, t)


def nominal_board_on_table(spec, centre_xy=(0.55, 0.0), yaw_deg=0.0):
    """Board lying on the tabletop, printed face up (outward normal -z_board
    along +z_base), board x along base x turned by yaw_deg, centred at
    centre_xy (T_base_board)."""
    R = rot_z(yaw_deg) @ rot_x(180.0)
    t = np.array([centre_xy[0], centre_xy[1], 0.0]) - R @ spec.centre_board
    return transform(R, t)


def _golden_sequence(n, cycle):
    """Deterministic, well spread (azimuth, radius fraction, tilt fraction, roll)
    tuples: azimuth by the golden angle, the radius fraction sweeping 0..1 every
    `cycle` items (so the first `cycle` accepted poses already span the disc)."""
    ga = 137.50776405
    out = []
    for i in range(n):
        out.append((i * ga % 360.0, math.sqrt(((i % cycle) + 0.5) / cycle), ((i * 7) % 5) / 4.0, (i * 73.0) % 360.0))
    return out


def plan_calibration_poses(kind, spec, camera_matrix, image_size=G.CAMERA_RES, n=15, *,
                           T_base_cam=None, T_flange_board=None, T_base_board=None, T_flange_cam=None,
                           reach_m=G.ARM_REACH - 0.05, min_z_m=0.15, heights_m=None, radius_m=None,
                           tilt_deg=25.0, margin_px=80, candidates=600):
    """A starting list of flange poses (T_base_flange, 4x4 metres) for a hand-eye run.

    kind="overhead": the board rides on the flange (T_flange_board, default
    nominal_board_on_flange) and must stay in view of the fixed camera
    T_base_cam (default cam1's design pose). The flange points roughly up, tilted
    by up to tilt_deg in spread directions, rolled about its axis in steps, at
    heights heights_m (default 0.45 to 0.80 m) under the camera, spread over a
    disc of radius_m (default 0.30 m) around the point below the camera.

    kind="wrist": the camera on the flange (T_flange_cam, default nominal) looks
    at a board on the table (T_base_board, default nominal_board_on_table) from
    distances heights_m (default 0.30 to 0.55 m) above its centre, tilted up to
    tilt_deg off vertical, rolled in steps about the optical axis.

    Every pose is checked: the flange within reach_m of the base and above
    min_z_m, and the whole board inside the image with margin_px to spare (the
    default 80 px absorbs design transforms a few degrees and centimetres off
    the truth). Reach is a sphere test only; the arm's joint limits and
    self-collision are for the sim's IK to confirm. Returns a list of up to n poses.
    """
    w, h = image_size
    seq = _golden_sequence(candidates, max(int(n), 1))
    poses = []
    if kind == "overhead":
        T_base_cam = nominal_overhead_camera() if T_base_cam is None else T_base_cam
        T_flange_board = nominal_board_on_flange(spec) if T_flange_board is None else T_flange_board
        heights = (0.45, 0.80) if heights_m is None else heights_m
        radius = 0.30 if radius_m is None else radius_m
        below = T_base_cam[:3, 3].copy()
        T_cam_base = invert(T_base_cam)
        for az, rf, tf, roll in seq:
            p = np.array([below[0] + radius * rf * math.cos(math.radians(az)),
                          below[1] + radius * rf * math.sin(math.radians(az)),
                          heights[0] + (heights[1] - heights[0]) * ((tf * 3 + rf) % 1.0)])
            # flange z up, tilted towards the point below the camera plus a spread
            tilt = tilt_deg * (0.4 + 0.6 * tf)
            tilt_dir = az + 180.0 + 35.0 * math.sin(math.radians(roll))   # mostly back towards the axis
            R = rot_z(tilt_dir) @ rot_y(tilt) @ rot_z(-tilt_dir) @ rot_z(roll)
            Tf = transform(R, p)
            if np.linalg.norm(p) > reach_m or p[2] < min_z_m:
                continue
            T_cam_board = T_cam_base @ Tf @ T_flange_board
            if board_in_view(spec, T_cam_board, camera_matrix, (w, h), margin_px=margin_px):
                poses.append(Tf)
            if len(poses) >= n:
                break
    elif kind == "wrist":
        T_flange_cam = nominal_wrist_camera() if T_flange_cam is None else T_flange_cam
        T_base_board = nominal_board_on_table(spec) if T_base_board is None else T_base_board
        heights = (0.30, 0.55) if heights_m is None else heights_m
        radius = 0.25 if radius_m is None else radius_m
        centre = T_base_board[:3, :3] @ spec.centre_board + T_base_board[:3, 3]
        T_cam_flange = invert(T_flange_cam)
        for az, rf, tf, roll in seq:
            dist = heights[0] + (heights[1] - heights[0]) * ((tf * 3 + rf) % 1.0)
            tilt = math.radians(tilt_deg * rf)
            eye = centre + dist * np.array([math.sin(tilt) * math.cos(math.radians(az)),
                                            math.sin(tilt) * math.sin(math.radians(az)),
                                            math.cos(tilt)])
            T_base_cam = look_at_cv(eye, centre, up=(1, 0, 0), roll_deg=roll)
            Tf = T_base_cam @ T_cam_flange
            p = Tf[:3, 3]
            if np.linalg.norm(p) > reach_m or p[2] < min_z_m:
                continue
            T_cam_board = invert(T_base_cam) @ T_base_board
            if board_in_view(spec, T_cam_board, camera_matrix, (w, h), margin_px=margin_px):
                poses.append(Tf)
            if len(poses) >= n:
                break
    else:
        raise ValueError("kind must be 'overhead' or 'wrist'")
    return poses


def rotation_spread_deg(poses):
    """Largest relative rotation between any two poses, degrees. Hand-eye needs
    this well above zero with at least two distinct axes; 30 deg or more is comfortable."""
    best = 0.0
    for i in range(len(poses)):
        for j in range(i + 1, len(poses)):
            best = max(best, rotation_angle_deg(poses[i][:3, :3].T @ poses[j][:3, :3]))
    return best
