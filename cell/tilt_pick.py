"""Tilt-aware picking: the tool pose along a phone's face normal, and a seal-vs-tilt model.

Pure numpy, no pxr, so the tests and the planning code import it anywhere.
(results/area-4-tilt-pick.md for the study, results/area-4-tilt-pick-loop.md for the loop that uses
`plan_tilt` below: issue #21, surface alignment by default.)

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
from typing import Optional, Sequence, Tuple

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


# ----- the loop's plan (issue #21) ---------------------------------------------------------
JOINT_LIMITS_DEG = ((-360.0, 360.0), (-132.0, 132.0), (-242.0, 3.5), (-360.0, 360.0), (-124.0, 124.0), (-360.0, 360.0))   # cell.arm.JOINT_LIMITS_850_DEG
CODE_NO_IK = -2       # cell.arm.CODE_NOT_READY: the backend has no inverse kinematics


@dataclass
class TiltPlan:
    """What the loop does with a tilted face. `tool_tilt_deg` 0 with `deferred` False: the vertical descend
    (the face is under the threshold, or no tilt was reachable and the residual is small enough)."""
    face_tilt_deg: float
    tilt_dir_deg: float
    tool_tilt_deg: float = 0.0
    residual_deg: float = 0.0
    yaw_deg: float = 0.0                          # the vertical tool's yaw this pose is tipped from (the re-level yaw)
    rpy: Tuple[float, float, float] = (180.0, 0.0, 0.0)
    hover_mm: Tuple[float, float, float] = (0.0, 0.0, 0.0)     # TCP on the tool axis at hover height
    contact_mm: Tuple[float, float, float] = (0.0, 0.0, 0.0)   # TCP `approach_mm` back from the face centre along the axis
    axis: Tuple[float, float, float] = (0.0, 0.0, -1.0)        # the tool axis (into the face)
    deferred: bool = False
    ik_checked: bool = False                      # False: the backend has no IK, the pose was taken unchecked
    yaws_tried: int = 0
    reach_tilt_deg: float = 0.0                   # the largest tool tilt the IK accepted (deferred plans keep it for the last-item try)
    reach: Optional["TiltPlan"] = None            # deferred: the pose at reach_tilt_deg, for the last-item try
    note: str = ""

    @property
    def tilted(self) -> bool:
        return not self.deferred and self.tool_tilt_deg > 0.0


def _wrap(a: float) -> float:
    return (float(a) + 180.0) % 360.0 - 180.0


def _within(q, margin_deg, limits=JOINT_LIMITS_DEG) -> bool:
    return all(lo + margin_deg <= float(a) <= hi - margin_deg for a, (lo, hi) in zip(q, limits))


def pose_for(x_m, y_m, z_top_m, tilt_dir_deg, tool_tilt_deg, yaw_deg, hover_m, approach_m):
    """(rpy, axis, hover point m, contact point m) for the tool tipped `tool_tilt_deg` toward the face normal
    at yaw `yaw_deg`: contact `approach_m` back from the face centre along the axis, hover where the axis line
    through the contact point reaches `hover_m` height (so hover -> contact is one straight line along the axis)."""
    rpy = tool_rpy_for_normal(tool_tilt_deg, tilt_dir_deg, yaw_deg)
    ax = tool_axis(*rpy)
    c = np.array([x_m, y_m, z_top_m]) - approach_m * ax
    up = max(0.0, hover_m - c[2]) / max(1e-6, -ax[2])
    h = c - up * ax
    return rpy, ax, h, c


def plan_tilt(arm, x_m: float, y_m: float, z_top_m: float, tilt_deg: float, tilt_dir_deg: float, cur_yaw_deg: float,
              hover_mm: float = 150.0, approach_mm: float = 2.0, tool_max_deg: float = 20.0, residual_max_deg: float = 8.5,
              step_deg: float = 5.0, n_yaw: int = 12, margin_deg: float = 2.0, wrist_margin_deg: float = 10.0) -> TiltPlan:
    """The tool pose for a face tilted `tilt_deg` toward `tilt_dir_deg` (its outward normal's lean), centre (x, y,
    z_top) m: the tool tipped by the largest tilt <= min(tilt, tool_max_deg) the arm's IK accepts at both the hover
    point and the contact point with every joint `margin_deg` inside the 850's limits, trying lower tilts in
    `step_deg` steps down to tilt - residual_max_deg. Per tilt, `n_yaw` tool yaws (the cup is round: any yaw
    picks the same; 30 deg apart from the present one) are asked of the IK and the one kept is away from the
    wrist singularity (|J5| >= wrist_margin_deg) first, then the least joint travel from the present joints; a
    yaw whose straight line hover -> contact would turn joint 4 or 6 by more than a quarter turn is refused.
    Deferred when nothing down to that lower bound is reachable and the bound is above 0 (the residual would
    exceed residual_max_deg); a reachable 0 is the vertical descend. A backend with no IK (the fake arm, a dry
    run) gets the first yaw unchecked (ik_checked False): the reach map (results/area-4-tilt-pick.md) found every
    pose over the pile reachable to 40 deg."""
    plan = TiltPlan(face_tilt_deg=float(tilt_deg), tilt_dir_deg=float(tilt_dir_deg))
    want = max(0.0, min(float(tilt_deg), float(tool_max_deg)))
    floor = max(0.0, float(tilt_deg) - float(residual_max_deg))
    levels = []
    t = want
    while t > floor + 1e-9:
        levels.append(t)
        t -= step_deg
    if floor <= want + 1e-9:
        levels.append(floor)
    try:
        c, cur = arm.get_servo_angle()
        cur = list(cur[:6]) if c == 0 and cur is not None and len(cur) >= 6 else None
    except Exception:
        cur = None
    from cell.arm import nearest_branch, wrist_half_turn
    yaws = [_wrap(cur_yaw_deg + k * 360.0 / max(1, n_yaw)) for k in range(max(1, n_yaw))]
    best_any = None
    for lvl in levels:
        if lvl < 0.5:                                  # vertical: the loop's own descend
            plan.tool_tilt_deg, plan.residual_deg, plan.yaw_deg = 0.0, float(tilt_deg), float(cur_yaw_deg)
            plan.note = "vertical" if want < 0.5 else f"no tilt reachable above {lvl:.1f} deg: vertical"
            plan.reach_tilt_deg = 0.0
            return plan
        scored = []
        for yaw in yaws:
            rpy, ax, h, cpt = pose_for(x_m, y_m, z_top_m, tilt_dir_deg, lvl, yaw, hover_mm / 1000.0, approach_mm / 1000.0)
            plan.yaws_tried += 1
            code_h, q_h = arm.inverse_kinematics(*(float(v) * 1000 for v in h), *rpy)
            if code_h == CODE_NO_IK and q_h is None:
                scored = [((0, 0.0), yaw, rpy, ax, h, cpt, False)]
                break
            if code_h != 0 or q_h is None:
                continue
            code_c, q_c = arm.inverse_kinematics(*(float(v) * 1000 for v in cpt), *rpy)
            if code_c != 0 or q_c is None:
                continue
            q_h = nearest_branch(q_h[:6], cur) if cur is not None else np.asarray(q_h[:6], float)
            q_c = nearest_branch(q_c[:6], q_h, allow_flip=False)
            if not (_within(q_h, margin_deg) and _within(q_c, margin_deg)) or wrist_half_turn(q_h, q_c):
                continue
            travel = float(np.max(np.abs(np.asarray(q_h) - np.asarray(cur)))) if cur is not None else 0.0
            scored.append(((abs(float(q_h[4])) < wrist_margin_deg, travel), yaw, rpy, ax, h, cpt, True))
        if scored:
            scored.sort(key=lambda r: r[0])
            _, yaw, rpy, ax, h, cpt, checked = scored[0]
            p = TiltPlan(face_tilt_deg=float(tilt_deg), tilt_dir_deg=float(tilt_dir_deg), tool_tilt_deg=float(lvl),
                         residual_deg=float(tilt_deg) - float(lvl), yaw_deg=float(yaw), rpy=tuple(float(v) for v in rpy),
                         hover_mm=tuple(float(v) * 1000 for v in h), contact_mm=tuple(float(v) * 1000 for v in cpt),
                         axis=tuple(float(v) for v in ax), ik_checked=checked, yaws_tried=plan.yaws_tried, reach_tilt_deg=float(lvl))
            p.note = (f"{len(scored)} of {n_yaw} yaws reachable" if checked else "no IK on this backend: pose unchecked")
            return p
    # Nothing reachable down to the floor: defer; keep the best reachable pose below it for the last-item try.
    t = want
    while t >= floor - 1e-9:                       # the coarse grid from the cap down, below the floor
        t -= step_deg
    while t > 0.5 and best_any is None:
        sub = plan_tilt(arm, x_m, y_m, z_top_m, t, tilt_dir_deg, cur_yaw_deg, hover_mm, approach_mm, t, 0.0, step_deg, n_yaw,
                        margin_deg, wrist_margin_deg)
        if not sub.deferred and sub.tool_tilt_deg > 0:
            best_any = sub
        t -= step_deg
    plan.deferred = True
    plan.residual_deg = float(tilt_deg) - (best_any.tool_tilt_deg if best_any else 0.0)
    plan.reach_tilt_deg = best_any.tool_tilt_deg if best_any else 0.0
    if best_any is not None:
        best_any.face_tilt_deg, best_any.residual_deg = float(tilt_deg), float(tilt_deg) - best_any.tool_tilt_deg
    plan.reach = best_any
    plan.note = (f"tool reaches {plan.reach_tilt_deg:.0f} deg (cap {tool_max_deg:.0f}), residual {plan.residual_deg:.0f} deg over "
                 f"{residual_max_deg:.1f}")
    return plan
