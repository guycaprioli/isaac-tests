"""Tilt-aware picking: the tool pose along a phone's face normal, and a seal-vs-tilt model.

Pure numpy, no pxr, so the tests and the planning code import it anywhere.
(results/area-4-tilt-pick.md; the loop does not use it yet: the loop change
waits for area-4-force-setdown to merge, see the spec in that file.)

Conventions
- World frame: z up, metres for points, degrees for angles.
- SDK pose angles: roll, pitch, yaw in degrees, fixed axes, R = Rz(yaw) Ry(pitch) Rx(roll)
  (column vectors), as cell/arm_sim.set_position and the xArm SDK take them. The tool
  axis (TCP z) is R's third column; the loop's vertical tool is roll 180, pitch 0.
- A phone's face is described by its tilt (deg from horizontal), its tilt direction
  (deg about world z from +x: the horizontal direction the outward face normal leans
  toward, i.e. the face's low side) and its yaw (the long axis about z, as Detection.yaw_deg).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence, Tuple

import numpy as np


# ----- rotations -----------------------------------------------------------------------
def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """SDK roll/pitch/yaw (deg) as a 3x3 column-vector rotation Rz Ry Rx."""
    return _rz(math.radians(yaw)) @ _ry(math.radians(pitch)) @ _rx(math.radians(roll))


def matrix_to_rpy(R: np.ndarray) -> Tuple[float, float, float]:
    """Inverse of rpy_to_matrix (deg); same branch as cell.arm_sim.gf_to_rpy."""
    pitch = -math.asin(max(-1.0, min(1.0, R[2, 0])))
    if abs(math.cos(pitch)) > 1e-6:
        roll = math.atan2(R[2, 1], R[2, 2])
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:
        roll = 0.0
        yaw = math.atan2(-R[0, 1], R[1, 1])
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def _rot_between(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Smallest rotation taking unit vector a onto unit vector b (Rodrigues)."""
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    v = np.cross(a, b)
    c = float(np.dot(a, b))
    if np.linalg.norm(v) < 1e-12:
        if c > 0:
            return np.eye(3)
        # half turn about any axis normal to a
        axis = np.cross(a, [1.0, 0, 0]) if abs(a[0]) < 0.9 else np.cross(a, [0, 1.0, 0])
        axis /= np.linalg.norm(axis)
        return 2 * np.outer(axis, axis) - np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K * (1.0 / (1.0 + c))


# ----- face geometry -----------------------------------------------------------------------
def face_normal(tilt_deg: float, tilt_dir_deg: float) -> np.ndarray:
    """Outward unit normal of a face tilted `tilt_deg` from level, leaning toward `tilt_dir_deg`."""
    t, d = math.radians(tilt_deg), math.radians(tilt_dir_deg)
    return np.array([math.sin(t) * math.cos(d), math.sin(t) * math.sin(d), math.cos(t)])


def tilt_of_normal(n: Sequence[float]) -> Tuple[float, float]:
    """(tilt_deg, tilt_dir_deg) of an outward normal (flipped up if it points down)."""
    n = np.asarray(n, dtype=float)
    n = n / np.linalg.norm(n)
    if n[2] < 0:
        n = -n
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, n[2]))))
    d = math.degrees(math.atan2(n[1], n[0])) if tilt > 1e-9 else 0.0
    return tilt, d


def tool_down_rpy(yaw_deg: float) -> Tuple[float, float, float]:
    """The loop's vertical tool: roll 180, pitch 0, the given yaw."""
    return 180.0, 0.0, float(yaw_deg)


def tool_rpy_for_normal(tilt_deg: float, tilt_dir_deg: float, yaw_deg: float) -> Tuple[float, float, float]:
    """SDK roll/pitch/yaw putting the tool axis (TCP z) along the inward face normal (into the
    face), with the same yaw about that axis as the vertical tool would have: the vertical tool
    pose at `yaw_deg` tipped by the smallest rotation that takes straight down onto -normal.
    At tilt 0 this is tool_down_rpy(yaw_deg) (up to the roll/yaw branch: compare matrices)."""
    R_down = rpy_to_matrix(*tool_down_rpy(yaw_deg))
    n = face_normal(tilt_deg, tilt_dir_deg)
    R_tip = _rot_between(np.array([0.0, 0.0, -1.0]), -n)
    return matrix_to_rpy(R_tip @ R_down)


def tool_axis(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """World direction of the TCP z axis (the way the cup points)."""
    return rpy_to_matrix(roll, pitch, yaw)[:, 2]


def angle_between_deg(a: Sequence[float], b: Sequence[float]) -> float:
    a, b = np.asarray(a, float), np.asarray(b, float)
    c = float(np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b)))
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


@dataclass
class TiltedPick:
    tool_tilt_deg: float          # how far the tool is tipped from vertical
    residual_deg: float           # angle left between the cup axis and the face normal
    rpy: Tuple[float, float, float]
    contact_mm: Tuple[float, float, float]    # TCP at the face (the cup lip on the face)
    approach_mm: Tuple[float, float, float]   # TCP `standoff` back along the tool axis


def tilted_pick(x_m: float, y_m: float, z_top_m: float, tilt_deg: float, tilt_dir_deg: float, yaw_deg: float,
                standoff_m: float = 0.05, max_tool_tilt_deg: float = 90.0) -> TiltedPick:
    """Pick pose for a phone whose face centre is at (x, y, z_top) (metres): the tool tipped
    toward the face normal by min(tilt, max_tool_tilt_deg) (partial alignment when capped),
    the TCP on the face centre, and the approach point `standoff_m` back along the tool axis
    (the straight line the cup comes in on). Positions returned in mm, SDK style."""
    t_tool = max(0.0, min(float(tilt_deg), float(max_tool_tilt_deg)))
    rpy = tool_rpy_for_normal(t_tool, tilt_dir_deg, yaw_deg)
    axis = tool_axis(*rpy)                    # points into the face
    c = np.array([x_m, y_m, z_top_m])
    a = c - standoff_m * axis
    return TiltedPick(t_tool, float(tilt_deg) - t_tool, rpy,
                      tuple(float(v) * 1000 for v in c), tuple(float(v) * 1000 for v in a))


# ----- seal vs tilt -----------------------------------------------------------------------
# A stiff single cup (the xArm kit's DP-30 in the centre port; results/area-4-tilt-pick.md
# step 2). The lip has to close a wedge gap of D * tan(residual) across its diameter D.
# Below SEAL_FULL_DEG the lip travel takes it up and the cup seals as on a level face;
# between SEAL_FULL_DEG and SEAL_NONE_DEG the sealed share of the rim falls and so does the
# pull-off; at SEAL_NONE_DEG and above no seal forms. ASSUMED values, to be measured on the
# real cup (arm day): lip travel 2.5 mm full seal, 5.5 mm none, on a 30 mm cup.
CUP_DIAMETER_MM = 30.0
LIP_TRAVEL_FULL_MM = 2.5
LIP_TRAVEL_NONE_MM = 5.5
SEAL_FULL_DEG = math.degrees(math.atan(LIP_TRAVEL_FULL_MM / CUP_DIAMETER_MM))   # 4.76
SEAL_NONE_DEG = math.degrees(math.atan(LIP_TRAVEL_NONE_MM / CUP_DIAMETER_MM))   # 10.39


def seal_fraction(residual_deg: float, full_deg: float = SEAL_FULL_DEG, none_deg: float = SEAL_NONE_DEG) -> float:
    """Share of the level-face pull-off left at this residual angle: 1 up to full_deg, then
    cos^2 of the way to none_deg (smooth at both ends), 0 from none_deg on."""
    r = abs(float(residual_deg))
    if r <= full_deg:
        return 1.0
    if r >= none_deg:
        return 0.0
    s = (r - full_deg) / (none_deg - full_deg)
    return math.cos(0.5 * math.pi * s) ** 2


def pull_off_n(residual_deg: float, level_pull_off_n: float = 40.0, **kw) -> float:
    return level_pull_off_n * seal_fraction(residual_deg, **kw)


def seal_limit_deg(need_n: float, level_pull_off_n: float = 40.0, full_deg: float = SEAL_FULL_DEG,
                   none_deg: float = SEAL_NONE_DEG) -> float:
    """Largest residual whose pull-off still covers `need_n` (the carry load times a margin)."""
    f = need_n / level_pull_off_n
    if f >= 1.0:
        return full_deg
    if f <= 0.0:
        return none_deg
    s = 2.0 / math.pi * math.acos(math.sqrt(f))
    return full_deg + s * (none_deg - full_deg)
