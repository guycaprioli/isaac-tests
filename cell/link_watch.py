"""How high the arm gets: a per-frame watch of every link's highest point, and a ceiling check on planned transits.

PLAN.md "Overhead layout": the owner wants the overhead cameras at 1.2 m, but the build rule keeps the camera
underside at or above 1.50 m (G.CAMERA_MIN_UNDERSIDE_Z) because the 850 reaches about 1.42 m straight up. Before a
mount is lowered, the arm's routine poses over a whole sort are measured against the lower ceiling (LinkWatch, from
the link prims in the stage) and every planned joint-space transit is checked before it runs (CeilingCheck, by
forward kinematics on the planned joint solution). The check only detects and reports: the real planner constraint
belongs to the SDK / Viam side.

Pure numpy except the from_usd / points_from_usd helpers (pxr, imported inside them), so the check is unit-tested on
a synthetic chain.
"""
from __future__ import annotations

import linecache
import math
import sys
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

CAMERA_BODY_M = 0.030          # D435 body 25 mm deep plus 5 mm for the clamp plate / cover: the underside under the 1.2 m lens reference
QUAD_XY = ((0.55, 0.457), (-0.55, 0.457), (0.55, -0.457), (-0.55, -0.457))   # the quad's four cameras (PLAN.md, view-fusion-v2)
UNDER_CAMERA_R_M = 0.10        # a point within this horizontal distance of a camera centre is "under the camera" (body 90 x 25 mm plus margin)


# --- rigid transforms (column-vector 4x4) ---------------------------------------------------------------------------
def quat_matrix(w: float, x: float, y: float, z: float) -> np.ndarray:
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def rt(R=None, p=(0.0, 0.0, 0.0)) -> np.ndarray:
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    T[:3, 3] = p
    return T


def axis_rotation(axis: Sequence[float], q: float) -> np.ndarray:
    a = np.asarray(axis, dtype=float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return rt(np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K)


@dataclass
class Joint:
    """A revolute joint: child = parent @ T0 @ R(axis, q) @ inv(T1). T0 is the joint frame in the parent link,
    T1 the joint frame in the child link (USD physics localPos/Rot 0 and 1). `dof` indexes the joint vector."""
    name: str
    parent: str
    child: str
    T0: np.ndarray
    T1: np.ndarray
    axis: Tuple[float, float, float]
    dof: int


@dataclass
class ChainFK:
    """Forward kinematics of a serial chain plus each part's hull points in its link's frame.
    parts: part name -> (link name, N x 3 points in that link's frame)."""
    root: str
    root_world: np.ndarray
    joints: List[Joint]
    parts: Dict[str, Tuple[str, np.ndarray]] = field(default_factory=dict)

    def link_transforms(self, q_rad: Sequence[float]) -> Dict[str, np.ndarray]:
        T = {self.root: self.root_world}
        pending = list(self.joints)
        while pending:                                   # parents before children, whatever order the joints came in
            done = [j for j in pending if j.parent in T]
            if not done:
                raise ValueError(f"chain broken at {[j.name for j in pending]}")
            for j in done:
                T[j.child] = T[j.parent] @ j.T0 @ axis_rotation(j.axis, float(q_rad[j.dof])) @ np.linalg.inv(j.T1)
                pending.remove(j)
        return T

    def part_tops(self, q_rad: Sequence[float]) -> Dict[str, Tuple[float, np.ndarray]]:
        """part -> (highest z, the highest point's world xyz) at joints q (rad)."""
        T = self.link_transforms(q_rad)
        out = {}
        for name, (link, pts) in self.parts.items():
            if link not in T or len(pts) == 0:
                continue
            w = pts @ T[link][:3, :3].T + T[link][:3, 3]
            i = int(np.argmax(w[:, 2]))
            out[name] = (float(w[i, 2]), w[i])
        return out

    def path_max(self, q0_rad, q1_rad, step_rad: float = math.radians(2.0)):
        """Highest point over the straight joint-space path q0 -> q1 (the controller's and SimArm's joint move):
        (z, part, fraction of the path, xyz), sampled every step_rad of the largest joint's travel."""
        q0, q1 = np.asarray(q0_rad, dtype=float), np.asarray(q1_rad, dtype=float)
        n = max(2, int(math.ceil(float(np.max(np.abs(q1 - q0))) / step_rad)) + 1)
        best = (-math.inf, None, 0.0, None)
        for s in np.linspace(0.0, 1.0, n):
            for part, (z, p) in self.part_tops(q0 + (q1 - q0) * s).items():
                if z > best[0]:
                    best = (z, part, float(s), p)
        return best


# --- the ceiling check on planned transits ---------------------------------------------------------------------------
class CeilingCrossing(Exception):
    """A planned transit would take a part of the arm over the ceiling (CeilingCheck with raise_on_cross)."""


class CeilingCheck:
    """Callable(q0_deg, q1_deg) for SimArm.transit_checks: checks the planned joint path against `ceiling_z_m` by
    forward kinematics before it runs. Logs a RESULT line per crossing (and raises CeilingCrossing when
    raise_on_cross); keeps counts and the highest planned point for the summary."""

    def __init__(self, fk: ChainFK, ceiling_z_m: float, log: Callable[[str], None] = print, raise_on_cross: bool = False,
                 label_fn: Optional[Callable[[], str]] = None):
        self.fk, self.ceiling, self.log, self.raise_on_cross = fk, float(ceiling_z_m), log, raise_on_cross
        self.label_fn = label_fn or (lambda: phase_from_stack())
        self.checked = self.crossings = 0
        self.highest = (-math.inf, None, None, None)      # z, part, label, xyz
        self.events: List[dict] = []
        self.by_label: Dict[str, float] = {}               # phase -> highest planned point over its transits

    def __call__(self, q0_deg, q1_deg):
        z, part, frac, p = self.fk.path_max(np.radians(q0_deg), np.radians(q1_deg))
        self.checked += 1
        label = self.label_fn()
        if z > self.by_label.get(label, -math.inf):
            self.by_label[label] = z
            self.log(f"RESULT ceiling high: {label} {part} {z:.3f} m, transit {self.checked}")   # a new maximum for this phase: survives a crashed run
        if z > self.highest[0]:
            self.highest = (z, part, label, None if p is None else tuple(round(float(v), 3) for v in p))
        if z > self.ceiling:
            self.crossings += 1
            ev = {"transit": self.checked, "part": part, "z": z, "frac": frac, "xyz": None if p is None else [round(float(v), 3) for v in p],
                  "label": label, "q1_deg": [round(float(v), 1) for v in q1_deg]}
            self.events.append(ev)
            msg = (f"RESULT ceiling: transit {self.checked} ({label}) would take {part} to {z:.3f} m, {1000 * (z - self.ceiling):.0f} mm over "
                   f"the {self.ceiling:.3f} m ceiling, at {frac:.0%} of the path, point ({p[0]:.2f}, {p[1]:.2f}); target joints {ev['q1_deg']}")
            self.log(msg)
            if self.raise_on_cross:
                raise CeilingCrossing(msg)

    def summary(self) -> str:
        z, part, label, p = self.highest
        top = "none" if part is None else f"{part} {z:.3f} m ({label}) at {p}, {1000 * (self.ceiling - z):.0f} mm under the ceiling"
        return (f"ceiling check: {self.checked} planned joint transits checked against {self.ceiling:.3f} m, {self.crossings} would cross; "
                f"highest planned point {top}")


def install_ceiling(arm, ceiling_z_m: float, log=print, raise_on_cross: bool = False) -> Optional[CeilingCheck]:
    """Hook a CeilingCheck into an arm that offers transit_checks and link_fk() (SimArm). Returns it, or None (logged)
    when the backend cannot check (no forward kinematics: the fake arm, a real arm through the SDK)."""
    existing = getattr(arm, "ceiling_check", None)
    if existing is not None:
        return existing
    if not hasattr(arm, "transit_checks") or not hasattr(arm, "link_fk"):
        log(f"RESULT ceiling: {type(arm).__name__} has no forward kinematics for the check; ceiling {ceiling_z_m:.3f} m not checked")
        return None
    chk = CeilingCheck(arm.link_fk(), ceiling_z_m, log=log, raise_on_cross=raise_on_cross)
    arm.transit_checks.append(chk)
    arm.ceiling_check = chk
    return chk


# --- which phase of the loop a motion belongs to ---------------------------------------------------------------------
def classify_frames(frames: Sequence[Tuple[str, str, str]]) -> str:
    """frames: (function name, file name, source line) innermost first. The phase of the loop the arm motion
    called from there belongs to: pre-scan, clean-up scan, clean-up pick, transit to pile, pick, carry, place,
    station detour, park, unit set-back, visibility check, or other."""
    names = [f[0] for f in frames]
    if "top_face_visibility" in names:
        return "visibility check"
    if any(n == "__call__" and "topness" in fn for n, fn, _ in frames):
        return "pre-scan"
    cleanup = "_cleanup_pass" in names
    if cleanup and "_pick_and_place" not in names:
        return "clean-up scan"
    pre = "clean-up " if cleanup else ""
    for n, fn, line in frames:
        if n == "descend":
            return pre + "pick"
        if n == "_pick_and_place":
            if "park_mm" in line:
                return pre + "park"
            if "hx * 1000" in line:
                return pre + "station detour"
            if "fx * 1000" in line:
                return pre + "unit set-back"
            if "place_z" in line:
                return pre + "place"
            if "zx * 1000" in line:
                return pre + ("carry" if "transit=True" in line else "place")
            if "px * 1000" in line:
                return pre + ("transit to pile" if "transit=True" in line else "pick")
            return pre + "pick/place other"
        if n == "sort_pile":
            return pre + ("park" if "park_mm" in line else "loop other")
    return "other"


def phase_from_stack(skip: int = 1, depth: int = 40) -> str:
    frames, f = [], sys._getframe(skip)
    while f is not None and len(frames) < depth:
        co = f.f_code
        frames.append((co.co_name, co.co_filename, linecache.getline(co.co_filename, f.f_lineno)))
        f = f.f_back
    return classify_frames(frames)


# --- the per-frame watch ---------------------------------------------------------------------------------------------
def near_camera(x: float, y: float, cams=QUAD_XY) -> Tuple[float, Tuple[float, float]]:
    """(horizontal distance to the nearest camera, that camera's xy)."""
    d = [(math.hypot(x - cx, y - cy), (cx, cy)) for cx, cy in cams]
    return min(d)


class LinkWatch:
    """Per-frame record of each part's highest point. `tops()` returns part -> (z from hull points, xyz, z of the
    stage's world bound box or None); `label()` the current phase; `extra()` a dict kept with each maximum (joints,
    flange). Keeps per part the maximum and its context, and every frame where a part is above `report_z_m`."""

    def __init__(self, tops: Callable[[], Dict[str, tuple]], label: Callable[[], str], extra: Callable[[], dict] = lambda: {},
                 report_z_m: float = 1.0, t_fn: Callable[[], float] = lambda: 0.0, keep_high: int = 20000):
        self.tops_fn, self.label_fn, self.extra_fn, self.report_z, self.t_fn = tops, label, extra, report_z_m, t_fn
        self.label = "start"
        self.frames = 0
        self.max: Dict[str, dict] = {}
        self.box_max: Dict[str, float] = {}
        self.high: List[tuple] = []          # (t, part, x, y, z, label)
        self.keep_high = keep_high
        self.by_label: Dict[str, float] = {}

    def set_label(self, label: str):
        self.label = label

    def tick(self):
        self.frames += 1
        tops = self.tops_fn()
        t = self.t_fn()
        for part, (z, p, zbox) in tops.items():
            if zbox is not None and zbox > self.box_max.get(part, -math.inf):
                self.box_max[part] = zbox
            if z > self.max.get(part, {}).get("z", -math.inf):
                self.max[part] = {"z": z, "xyz": [round(float(v), 3) for v in p], "label": self.label, "t": round(t, 2), **self.extra_fn()}
            if z > self.by_label.get(self.label, -math.inf):
                self.by_label[self.label] = z
            if z > self.report_z and len(self.high) < self.keep_high:
                self.high.append((t, part, float(p[0]), float(p[1]), z, self.label))

    def overall(self) -> Tuple[str, dict]:
        part = max(self.max, key=lambda k: self.max[k]["z"])
        return part, self.max[part]

    def high_summary(self, cams=QUAD_XY, under_r: float = UNDER_CAMERA_R_M) -> dict:
        """Where the arm is when above report_z: per part and phase the frames, the xy box of the highest points and
        the closest approach to a camera's xy (and the z there)."""
        out = {"frames_above": len({h[0] for h in self.high}), "report_z_m": self.report_z, "groups": {}}
        closest = None
        for t, part, x, y, z, lab in self.high:
            g = out["groups"].setdefault(f"{part} / {lab}", {"n": 0, "x": [x, x], "y": [y, y], "z_max": z})
            g["n"] += 1
            g["x"] = [min(g["x"][0], x), max(g["x"][1], x)]
            g["y"] = [min(g["y"][0], y), max(g["y"][1], y)]
            g["z_max"] = max(g["z_max"], z)
            d, c = near_camera(x, y, cams)
            if closest is None or d < closest["d"]:
                closest = {"d": d, "camera": c, "part": part, "xyz": (round(x, 3), round(y, 3), round(z, 3)), "label": lab}
        out["closest_to_camera"] = closest
        out["under_a_camera"] = bool(closest is not None and closest["d"] < under_r)
        return out


# --- USD helpers (pxr inside) ----------------------------------------------------------------------------------------
def _np_row_matrix(m) -> np.ndarray:
    """A Gf.Matrix4d (row-vector layout) as a column-vector numpy 4x4."""
    return np.array([[m[i][j] for j in range(4)] for i in range(4)], dtype=float).T


def hull_points(pts: np.ndarray) -> np.ndarray:
    """The convex hull's vertices (the highest point of any pose is one of them); all points when the hull fails."""
    pts = np.unique(np.round(np.asarray(pts, dtype=float), 4), axis=0)
    if len(pts) < 8:
        return pts
    try:
        from scipy.spatial import ConvexHull
        return pts[ConvexHull(pts).vertices]
    except Exception:
        return pts


def points_from_usd(stage, root_path: str, frame_path: str, exclude: Sequence[str] = ()) -> np.ndarray:
    """Hull points of the visible geometry under root_path (minus the exclude subtrees), in frame_path's frame:
    mesh vertices, and the 8 corners of the bound of any other gprim (cubes and cylinders of the tool)."""
    from pxr import Usd, UsdGeom
    tc = Usd.TimeCode.Default()
    frame_inv = UsdGeom.Xformable(stage.GetPrimAtPath(frame_path)).ComputeLocalToWorldTransform(tc).GetInverse()
    cache = UsdGeom.BBoxCache(tc, [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    pts = []
    root = stage.GetPrimAtPath(root_path)
    for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
        path = str(prim.GetPath())
        if any(path == e or path.startswith(e + "/") for e in exclude):
            continue
        if not prim.IsA(UsdGeom.Gprim):
            continue
        img = UsdGeom.Imageable(prim)
        if img.ComputeVisibility(tc) == UsdGeom.Tokens.invisible or img.ComputePurpose() in (UsdGeom.Tokens.guide, UsdGeom.Tokens.proxy):
            continue
        rel = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(tc) * frame_inv     # prim -> frame (row-vector)
        R = _np_row_matrix(rel)
        if prim.IsA(UsdGeom.Mesh):
            p = UsdGeom.Mesh(prim).GetPointsAttr().Get(tc)
            if p is None or len(p) == 0:
                continue
            p = np.asarray(p, dtype=float)
        else:
            rng = cache.ComputeUntransformedBound(prim).GetRange()
            lo, hi = rng.GetMin(), rng.GetMax()
            p = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])], dtype=float)
        pts.append(hull_points(p @ R[:3, :3].T + R[:3, 3]))
    return hull_points(np.vstack(pts)) if pts else np.zeros((0, 3))


def fk_from_usd(stage, robot_path: str, dof_names: Sequence[str], parts: Dict[str, Tuple[str, str, Sequence[str]]]) -> ChainFK:
    """ChainFK from the robot's UsdPhysics revolute joints (body0 -> body1, localPos/Rot 0 and 1, axis), the root link's
    world pose from the stage, and parts: name -> (link path, geometry root path, exclude subtrees)."""
    from pxr import Usd, UsdGeom, UsdPhysics
    joints, children = [], set()
    for prim in Usd.PrimRange(stage.GetPrimAtPath(robot_path)):
        if not prim.IsA(UsdPhysics.RevoluteJoint):
            continue
        j = UsdPhysics.RevoluteJoint(prim)
        b0, b1 = j.GetBody0Rel().GetTargets(), j.GetBody1Rel().GetTargets()
        name = prim.GetName()
        if not b0 or not b1 or name not in dof_names:
            continue

        def frame(pos, rot):
            q = rot if rot is not None else None
            R = quat_matrix(q.GetReal(), *q.GetImaginary()) if q is not None else np.eye(3)
            return rt(R, tuple(pos) if pos is not None else (0, 0, 0))
        T0 = frame(j.GetLocalPos0Attr().Get(), j.GetLocalRot0Attr().Get())
        T1 = frame(j.GetLocalPos1Attr().Get(), j.GetLocalRot1Attr().Get())
        axis = {"X": (1.0, 0.0, 0.0), "Y": (0.0, 1.0, 0.0), "Z": (0.0, 0.0, 1.0)}[str(j.GetAxisAttr().Get())]
        joints.append(Joint(name, str(b0[0]), str(b1[0]), T0, T1, axis, list(dof_names).index(name)))
        children.add(str(b1[0]))
    roots = {j.parent for j in joints} - children
    if len(roots) != 1:
        raise ValueError(f"expected one root link, found {roots}")
    root = roots.pop()
    root_world = _np_row_matrix(UsdGeom.Xformable(stage.GetPrimAtPath(root)).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
    fk = ChainFK(root, root_world, joints)
    for name, (link, geom_root, exclude) in parts.items():
        fk.parts[name] = (link, points_from_usd(stage, geom_root, link, exclude))
    return fk


def stage_link_transforms(stage, links: Sequence[str]) -> Dict[str, np.ndarray]:
    from pxr import Usd, UsdGeom
    tc = Usd.TimeCode.Default()
    return {l: _np_row_matrix(UsdGeom.Xformable(stage.GetPrimAtPath(l)).ComputeLocalToWorldTransform(tc)) for l in links}


def stage_tops(stage, fk: ChainFK, box_paths: Optional[Dict[str, str]] = None):
    """A LinkWatch tops function on the live stage: each part's hull points through its link's world transform as the
    stage has it now, and the z of the world bound box of box_paths[part] (UsdGeom.BBoxCache, conservative)."""
    from pxr import Usd, UsdGeom
    links = sorted({l for l, _ in fk.parts.values()})
    tc = Usd.TimeCode.Default()
    box_prims = {k: stage.GetPrimAtPath(p) for k, p in (box_paths or {}).items()}

    def tops():
        T = stage_link_transforms(stage, links)
        cache = UsdGeom.BBoxCache(tc, [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
        out = {}
        for name, (link, pts) in fk.parts.items():
            if len(pts) == 0:
                continue
            w = pts @ T[link][:3, :3].T + T[link][:3, 3]
            i = int(np.argmax(w[:, 2]))
            zb = None
            if name in box_prims:
                zb = float(cache.ComputeWorldBound(box_prims[name]).ComputeAlignedRange().GetMax()[2])
            out[name] = (float(w[i, 2]), w[i], zb)
        return out
    return tops
