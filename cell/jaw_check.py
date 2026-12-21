"""Where fingers cannot go (issue #167, FMEA rows E10 to E12): the geometric pre-check of a jaw pick on a point cloud.

A jaw tool turns its jaws across the phone, opens to the width plus a side clearance and comes down until the pad
bottoms sit 1 mm over the phone's bottom face (cell.tools.jaw_approach_z). It needs, on each long edge, a slot the pad
can descend into: along the edge, the pad's width plus a margin centred on the grip; out from the edge, the side
clearance plus the pad's thickness plus a margin; in height, everything above the grip bottom (the pad, then the finger
up to the body). Above the pads the gripper body (sim: a 70 x 45 mm palm, cell/arm_sim.py) hangs from the pad height
plus 10 mm up; nothing may stand inside its footprint above that.

`jaw_access` reads a cloud (world points, metres: the wrist camera's at the hover, or a cloud sampled from the truth for
scoring) and says, per long edge, how many points it has at all (an empty strip was not seen: the tool's own shadow,
FMEA E12), how many block the pad, how far out the nearest blocker sits and how high the highest stands; and whether
anything stands under the body. The verdict refuses on a blocked side or body with the reason in words. An unseen
side is reported; whether it refuses is the caller's policy (`unseen="refuse"` or "allow").

Pure numpy, no simulator.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional, Sequence, Tuple

import numpy as np

from cell import tools as T

# The sim's gripper body (cell/arm_sim.py SimArm._build_tool: a 70 x 45 mm palm across x the jaw axis and y; its
# lower face the pad height plus 10 mm over the pad bottoms). ESTIMATE for both UFACTORY jaw tools: neither publishes
# the body's footprint in text; measure it on arm day and replace.
BODY_XY_M = (0.070, 0.045)
BODY_GAP_M = 0.010


@dataclass(frozen=True)
class SideAccess:
    side: int                   # +1 / -1: which long edge, along the phone's across axis (its long axis turned +90 deg is +1)
    n_points: int               # cloud points in the strip at any height (0: not seen)
    n_block: int                # points in the strip above the grip bottom plus the height tolerance
    gap_mm: float               # the nearest blocker's distance out from the edge (inf: none)
    top_mm: float               # the highest blocker over the grip bottom (0: none)
    seen: bool
    blocked: bool


@dataclass(frozen=True)
class JawAccess:
    ok: bool
    reason: str                 # "" when ok; else "edge +1 blocked ...", "body ...", "edge -1 not seen ..."
    kind: str                   # "ok", "edge", "body", "unseen"
    sides: Tuple[SideAccess, ...]
    body_block: int
    grip_z_m: float
    strip_mm: Tuple[float, float, float]      # (along, out from the edge from, to): the slot each pad needs
    unseen_sides: int = 0

    @property
    def min_gap_mm(self) -> float:
        return min((s.gap_mm for s in self.sides), default=float("inf"))


def jaw_access(points: np.ndarray, centre_xy: Sequence[float], yaw_deg: float, width_m: float, z_top_m: float,
               thickness_m: float, spec: T.ToolSpec, clearance_mm: Optional[float] = None, along_margin_m: float = 0.005,
               out_margin_m: float = 0.002, edge_tol_m: float = 0.0015, z_tol_m: float = 0.002, min_block: int = 6,
               min_seen: int = 8, unseen: str = "allow", body_xy_m: Tuple[float, float] = BODY_XY_M,
               body_gap_m: float = BODY_GAP_M, body_margin_m: float = 0.005, tool_yaw_deg: Optional[float] = None) -> JawAccess:
    """The pre-check of a jaw pick of the phone at `centre_xy` (m), long axis at `yaw_deg`, `width_m` wide, its top face
    at `z_top_m` and `thickness_m` thick, against `points` (N x 3, world m).

    The strip of each long edge runs `pad_width / 2 + along_margin` either way along the edge from the centre and from
    `edge_tol` (the phone's own edge points and the depth noise) to `clearance + pad thickness + out_margin` out from it.
    A point in a strip blocks when it stands more than `z_tol` over the grip bottom (cell.tools.jaw_approach_z: the
    phone's bottom plus 1 mm; what the phone lies on stays under it). A side blocks with `min_block` or more blockers;
    a side with fewer than `min_seen` points at any height was not seen. The body: points inside its footprint (turned
    with the jaws, plus `body_margin`) above its lower face (the pad height plus `body_gap` over the grip bottom).

    Everything is placed in the tool frame at `tool_yaw_deg` (the SDK yaw of the pick; None: the phone's yaw plus 90,
    the first jaw candidate): x the jaw axis (across the phone), y the tool's y, which for a tool pointing down (roll 180)
    lies along (sin yaw, -cos yaw). A spec with `body_box` (the real BIO: the body beyond one end of the phone) and
    `finger_bar` (its finger bars beside the long edges beyond the pads) uses those instead of the centred palm."""
    if spec.kind != "jaws":
        raise ValueError(f"{spec.name} is not a jaw tool")
    P = np.asarray(points, dtype=float).reshape(-1, 3)
    c = (spec.side_clearance_mm if clearance_mm is None else float(clearance_mm)) / 1000.0
    grip_z = T.jaw_approach_z(z_top_m, thickness_m, spec)
    psi = math.radians((yaw_deg + 90.0) if tool_yaw_deg is None else tool_yaw_deg)
    dx, dy = P[:, 0] - float(centre_xy[0]), P[:, 1] - float(centre_xy[1])
    across = dx * math.cos(psi) + dy * math.sin(psi)          # the tool's x, the jaw axis
    along = dx * math.sin(psi) - dy * math.cos(psi)           # the tool's y (pointing down: roll 180)
    half_w = width_m / 2.0
    half_along = spec.pad_width / 2.0 + along_margin_m
    out0, out1 = edge_tol_m, c + spec.pad_thickness + out_margin_m
    above = P[:, 2] > grip_z + z_tol_m
    sides = []
    bar = None
    if spec.finger_bar:
        by0, by1, bz0 = (float(v) for v in spec.finger_bar)
        bar = (along >= by0) & (along <= by1) & (P[:, 2] > grip_z + bz0)
    for side in (1, -1):
        out = side * across - half_w
        in_out = (out >= out0) & (out <= out1)
        strip = (np.abs(along) <= half_along) & in_out
        blk = strip & above
        if bar is not None:
            blk = blk | (in_out & bar)
        n_pts, n_blk = int(strip.sum()), int(blk.sum())
        gap = float(out[blk].min() * 1000.0) if n_blk else float("inf")
        top = float((P[blk, 2].max() - grip_z) * 1000.0) if n_blk else 0.0
        seen = n_pts >= min_seen
        sides.append(SideAccess(side, n_pts, n_blk, gap, top, seen, n_blk >= min_block))
    # the body, in the tool frame: its x is the jaw axis (`across`)
    if spec.body_box:
        x0, x1, y0, y1, z0 = (float(v) for v in spec.body_box)
        m = body_margin_m
        body_z = grip_z + z0
        body = (across >= x0 - m) & (across <= x1 + m) & (along >= y0 - m) & (along <= y1 + m) & (P[:, 2] > body_z)
    else:
        bx, by = body_xy_m[0] / 2.0 + body_margin_m, body_xy_m[1] / 2.0 + body_margin_m
        body_z = grip_z + spec.pad_height + body_gap_m
        body = (np.abs(across) <= bx) & (np.abs(along) <= by) & (P[:, 2] > body_z)
    n_body = int(body.sum())
    strip_mm = (2000.0 * half_along, 1000.0 * out0, 1000.0 * out1)
    unseen_n = sum(1 for s in sides if not s.seen)
    blocked = [s for s in sides if s.blocked]
    if blocked:
        s = min(blocked, key=lambda q: q.gap_mm)
        why = (f"edge {s.side:+d} blocked: {s.n_block} points up to {s.top_mm:.0f} mm over the grip bottom, the nearest "
               f"{s.gap_mm:.1f} mm out (the pad needs {strip_mm[2]:.0f} mm)")
        return JawAccess(False, why, "edge", tuple(sides), n_body, grip_z, strip_mm, unseen_n)
    if n_body >= min_block:
        hi = float((P[body, 2].max() - body_z) * 1000.0)
        why = f"body: {n_body} points inside its footprint, up to {hi:.0f} mm over its lower face"
        return JawAccess(False, why, "body", tuple(sides), n_body, grip_z, strip_mm, unseen_n)
    if unseen_n and unseen == "refuse":
        s = next(q for q in sides if not q.seen)
        why = f"edge {s.side:+d} not seen: {s.n_points} points in its strip (under {min_seen})"
        return JawAccess(False, why, "unseen", tuple(sides), n_body, grip_z, strip_mm, unseen_n)
    return JawAccess(True, "", "ok", tuple(sides), n_body, grip_z, strip_mm, unseen_n)


# ----- truth clouds for scoring (scenario-v1.py) --------------------------------------------------------------------
def box_surface_points(centre, axes, half, step_m: float = 0.002) -> np.ndarray:
    """Points on the surface of an oriented box (centre (3,), axes 3 x 3 rows of unit vectors, half extents (3,)),
    about `step_m` apart: the cloud an ideal camera would see from every side. For scoring only."""
    centre = np.asarray(centre, dtype=float)
    A = np.asarray(axes, dtype=float).reshape(3, 3)
    h = np.asarray(half, dtype=float)
    out = []
    for k in range(3):
        i, j = [q for q in range(3) if q != k]
        ni, nj = max(2, int(math.ceil(2 * h[i] / step_m)) + 1), max(2, int(math.ceil(2 * h[j] / step_m)) + 1)
        u, v = np.meshgrid(np.linspace(-h[i], h[i], ni), np.linspace(-h[j], h[j], nj))
        u, v = u.ravel(), v.ravel()
        for sgn in (1.0, -1.0):
            out.append(centre + np.outer(u, A[i]) + np.outer(v, A[j]) + sgn * h[k] * A[k])
    return np.vstack(out)


def table_points(centre_xy, radius_m: float = 0.09, step_m: float = 0.003, z: float = 0.0) -> np.ndarray:
    """A square of table points round a centre (what the camera sees between phones)."""
    xs = np.arange(-radius_m, radius_m + 1e-9, step_m)
    u, v = np.meshgrid(xs, xs)
    return np.column_stack([u.ravel() + centre_xy[0], v.ravel() + centre_xy[1], np.full(u.size, z)])
