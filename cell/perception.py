"""Perception for the sorting loop: where the phones are and what they are.

Two implementations behind one shape so the sorting program does not change
when vision arrives:

- GroundTruthPerception reads the stage (Phase 2): exact poses and the model
  label the phone assets carry. It is what lets the manipulation side be built
  and measured first.
- A vision implementation (Phase 3) will take the overhead images and the
  wrist image and fill the same Detection records.

Units: metres and degrees in the arm's base frame (sim world frame).
"""
from __future__ import annotations

import logging
import math
from dataclasses import dataclass, field
from typing import List, Optional

try:
    from pxr import Gf, Usd, UsdGeom
except ImportError:                      # the detector path runs in a venv without USD; only GroundTruthPerception needs it
    Gf = Usd = UsdGeom = None


@dataclass
class Detection:
    path: str                 # stage path of the phone (ground truth) or a made-up id (vision)
    model: Optional[str]      # model name, None when unknown
    x: float                  # centre, m
    y: float
    z_top: float              # height of the top face at the phone's centre, m (the cup's landing height)
    z_centre: float
    yaw_deg: float            # long axis direction, degrees about z
    face_up: Optional[bool]   # None when unknown
    length: float = 0.15      # m
    width: float = 0.075
    thickness: float = 0.008
    tilt_deg: float = 0.0     # how far the top face is from horizontal
    covered: bool = False     # another phone lies on it
    confidence: float = 1.0
    z_max: float = 0.0        # highest point of the phone (a corner when tilted)
    brand: Optional[str] = None             # one of cell.geometry.BRAND_ZONES[:-1], None when unknown
    brand_confidence: Optional[float] = None   # the brand classifier's calibrated probability; None = not scored
    brand_probs: Optional[list] = None      # one calibrated probability vector per view seen so far (cell.brand.fuse input)
    brand_views: Optional[list] = None      # the camera names those vectors came from, in order
    wrist_seen: Optional[bool] = None       # the wrist camera found the face at the hover (None: not looked)
    wrist_shift_mm: float = 0.0             # how far the wrist's centre sat from the overhead's (the phone moved?)
    face_from_seed: bool = False            # the wrist found under 50 face points and used the 20-point seed patch instead
    wrist_split_applied: bool = False       # the wrist split re-centred the pick on the piece under the cup (a coplanar neighbour was in reach)
    wrist_neighbour: Optional[tuple] = None # (x, y) of the nearest coplanar neighbour's visible centre when the split applied
    wrist_seam_straddle: bool = False       # the cup at the pick point would have straddled a seam with a neighbour
    wrist_pick_shift_mm: float = 0.0        # how far the pick point was moved into the kept piece off that seam
    wrist_width: Optional[float] = None     # the wrist face's width and length (1st-99th percentile extents, m) at the hover (issue #167)
    wrist_length: Optional[float] = None
    tilt_dir_deg: Optional[float] = None    # the direction (deg about z from +x) the top face's outward normal leans toward (its low side);
                                            # None: unknown (the loop then descends vertically). From the wrist plane fit at the hover, the
                                            # overhead's face fit as the fallback (issue #21; cell.tilt_pick.tilt_of_normal)
    # The frame this detection came from (issue #135): set from the frame source's `last_meta` (cell/frames_real.py);
    # None on the sim path (RigFrames has no metadata) and for saved frames.
    capture_time_ns: Optional[int] = None    # sensor capture time on the host wall clock (time.time_ns())
    camera_serial: Optional[str] = None
    frame_number: Optional[int] = None
    calibration_id: Optional[str] = None    # the calibration file name and hash the CameraModel came from

    def stamp(self, meta: Optional[dict]) -> "Detection":
        """Copy the frame's capture time, camera serial, frame number and calibration id from a frame source's
        `last_meta` (issue #135); no-op for None."""
        if meta:
            self.capture_time_ns = meta.get("capture_time_ns")
            self.camera_serial = meta.get("serial")
            self.frame_number = meta.get("frame_number")
            self.calibration_id = meta.get("calibration_id")
        return self

    def pick_point(self):
        """Where the cup should land: the centre of the top face."""
        return self.x, self.y, self.z_top


RANK_TOL_M = 0.004          # overhead heights of two touching phones closer than this do not say which is on top (D435 noise)
UNDER_FLAG = 0.08           # a phone this much under (weighted overlap fraction) is not offered while a free-looking one is


def _clip(subject, clip):
    """Sutherland-Hodgman: the polygon `subject` clipped by the convex polygon `clip` (both counter-clockwise lists of (x, y))."""
    out = list(subject)
    for i in range(len(clip)):
        a, b = clip[i], clip[(i + 1) % len(clip)]
        inp, out = out, []
        if not inp:
            break
        def inside(p):
            return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) >= 0
        def cross(p, q):
            dx1, dy1, dx2, dy2 = q[0] - p[0], q[1] - p[1], b[0] - a[0], b[1] - a[1]
            den = dx1 * dy2 - dy1 * dx2
            t = 0.0 if abs(den) < 1e-12 else ((a[0] - p[0]) * dy2 - (a[1] - p[1]) * dx2) / den
            return (p[0] + t * dx1, p[1] + t * dy1)
        prev = inp[-1]
        for cur in inp:
            if inside(cur):
                if not inside(prev):
                    out.append(cross(prev, cur))
                out.append(cur)
            elif inside(prev):
                out.append(cross(prev, cur))
            prev = cur
    return out


def _area(poly) -> float:
    return 0.5 * abs(sum(poly[i][0] * poly[(i + 1) % len(poly)][1] - poly[(i + 1) % len(poly)][0] * poly[i][1] for i in range(len(poly))))


def overlap_fraction(a: "Detection", b: "Detection") -> float:
    """The share of a's footprint (a rectangle of its length, width and yaw) that lies under b's footprint."""
    pa, pb = _corners(a), _corners(b)
    inter = _clip(pa, pb)
    return _area(inter) / max(_area(pa), 1e-9) if len(inter) >= 3 else 0.0


def under_score(d: "Detection", dets, tol: float = RANK_TOL_M) -> float:
    """How much of d lies under the others, from the overhead alone and only relative between touching neighbours:
    each neighbour that overlaps d counts its overlap fraction when its top is higher than d's by more than `tol`,
    half of it when the two are within `tol` (the noisy overhead cannot say which is on top), nothing when it is lower."""
    total = 0.0
    for o in dets:
        if o is d or math.hypot(o.x - d.x, o.y - d.y) > (d.length + o.length) / 2:
            continue
        f = overlap_fraction(d, o)
        if f <= 0.0:
            continue
        dz = o.z_top - d.z_top
        total += f if dz > tol else (0.5 * f if dz >= -tol else 0.0)
    return total


class Perception:
    def find_phones(self) -> List[Detection]:
        raise NotImplementedError

    RANK_BY_TOPNESS = True    # False: the old order (height alone), for before/after runs (env TOPNESS=0 in scenario-v1.py)
    # The tilt part of the rank. With the tilted approach (issue #21, SortSettings.tilt_approach, the default) a phone goes
    # behind the others only when the loop would defer it: tilted more than DEFER_TILT_DEG (the tool cap plus the stiff
    # cup's working residual, 20 + 8.5). sort_pile sets DEFER_TILT_DEG from its settings, None with the approach off: then
    # the old rule, FLAT_ENOUGH_DEG (10). The real cup seals vertically only to about 4.8 deg (results/area-4-tilt-pick.md
    # step 2), so the old 10 was never this cup's limit; it is kept as the switched-off behaviour.
    FLAT_ENOUGH_DEG = 10.0
    DEFER_TILT_DEG: Optional[float] = 28.5

    @classmethod
    def tilt_ranked_last(cls, d) -> bool:
        lim = cls.DEFER_TILT_DEG if cls.DEFER_TILT_DEG is not None else cls.FLAT_ENOUGH_DEG
        return d.tilt_deg > lim

    def pick_order(self) -> List[Detection]:
        """Phones in the order to pick them: uncovered ones only; the ones a vertical
        cup can take (flat enough) before tilted ones; highest first among those.
        When every phone looks covered (a vision verdict, never true of a real pile:
        the top phone is free), fall back to the covered ones highest first, so the loop
        tries the most likely top phone instead of stalling."""
        found = self.find_phones()
        free = [d for d in found if not d.covered]
        if not free and found:
            return sorted(found, key=lambda d: (-round(d.z_top, 3), d.tilt_deg))
        # Relative topness before any hover: a phone with another's footprint over it (the overhead's own heights, only
        # compared between touching neighbours) goes behind the phones that look free, however high its own top reads.
        under = {id(d): (under_score(d, found) if self.RANK_BY_TOPNESS else 0.0) for d in free}
        return sorted(free, key=lambda d: (Perception.tilt_ranked_last(d), under[id(d)] >= UNDER_FLAG, -round(d.z_top, 3), d.tilt_deg))


_WARNED_BRAND_LOOKUP = False


def brand_of_model(model_name: Optional[str]) -> Optional[str]:
    """The brand a stand-in model belongs to, from cell.phones (the eight original
    stand-ins carry no brand and count as "other"), else from cell.catalogue when
    it exists, else None (nothing is known about that name)."""
    if not model_name:
        return None
    try:
        from cell import phones as P
        return getattr(P.get_model(model_name), "brand", "other")
    except (KeyError, ImportError):
        pass
    try:
        from cell import catalogue as C
    except ImportError as exc:
        global _WARNED_BRAND_LOOKUP
        if not _WARNED_BRAND_LOOKUP:
            _WARNED_BRAND_LOOKUP = True
            logging.getLogger(__name__).warning("brand_of_model(%r): cell.catalogue does not import (%s); brand is None "
                                                "(further lookups are not logged)", model_name, exc)
        return None
    by_name = getattr(C, "MODEL_BY_NAME", None) or {m.name: m for m in getattr(C, "MODELS", ())}
    m = by_name.get(model_name)
    return None if m is None else getattr(m, "brand", "other")


class GroundTruthPerception(Perception):
    """Reads the phones spawned under `prefix` straight from the stage."""

    def __init__(self, stage: Usd.Stage, prefix: str = "/World/phones", table_z: float = 0.0):
        self.stage, self.prefix, self.table_z = stage, prefix, table_z

    def _phone_prims(self):
        root = self.stage.GetPrimAtPath(self.prefix)
        if not root:
            return []
        return [p for p in root.GetChildren() if p.GetAttribute("phone:model")]

    def find_phones(self) -> List[Detection]:
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
        dets = []
        for prim in self._phone_prims():
            m = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            t = m.ExtractTranslation()
            R = m.ExtractRotationMatrix()
            xaxis = Gf.Vec3d(1, 0, 0) * R
            zaxis = Gf.Vec3d(0, 0, 1) * R
            size = prim.GetAttribute("phone:size").Get() if prim.GetAttribute("phone:size") else None
            L, W, T = (float(size[0]), float(size[1]), float(size[2])) if size else (0.15, 0.075, 0.008)
            rng = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            face_up_attr = prim.GetAttribute("phone:faceUp")
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, abs(zaxis[2])))))
            up = 1.0 if zaxis[2] >= 0 else -1.0          # the top face's outward normal
            tilt_dir = math.degrees(math.atan2(up * zaxis[1], up * zaxis[0])) if tilt > 1e-6 else 0.0
            model = prim.GetAttribute("phone:model").Get()
            brand_attr = prim.GetAttribute("phone:brand")
            brand = brand_attr.Get() if brand_attr else None      # an asset may carry its brand outright
            dets.append(Detection(
                path=str(prim.GetPath()), model=model, brand=brand or brand_of_model(model),
                x=t[0], y=t[1], z_top=t[2] - self.table_z + (T / 2) * abs(zaxis[2]), z_centre=t[2] - self.table_z,
                z_max=rng.GetMax()[2] - self.table_z,
                yaw_deg=math.degrees(math.atan2(xaxis[1], xaxis[0])) % 180.0,
                face_up=(zaxis[2] > 0) if face_up_attr is None else bool(zaxis[2] > 0),
                length=L, width=W, thickness=T, tilt_deg=tilt, tilt_dir_deg=tilt_dir,
            ))
        # covered: another phone's footprint overlaps mine and its centre is higher
        for d in dets:
            for o in dets:
                if o is d or o.z_centre <= d.z_centre + 0.003:
                    continue
                if math.hypot(o.x - d.x, o.y - d.y) < (d.length + o.length) / 2 * 0.9:
                    if _rects_overlap(d, o):
                        d.covered = True
                        break
        return dets

    def classify(self, det: Detection) -> Optional[str]:
        return det.model


def _corners(d: Detection):
    c, s = math.cos(math.radians(d.yaw_deg)), math.sin(math.radians(d.yaw_deg))
    hl, hw = d.length / 2, d.width / 2
    return [(d.x + c * px - s * py, d.y + s * px + c * py) for px, py in ((-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw))]


def _rects_overlap(a: Detection, b: Detection) -> bool:
    pa, pb = _corners(a), _corners(b)
    for poly in (pa, pb):
        for i in range(4):
            (x0, y0), (x1, y1) = poly[i], poly[(i + 1) % 4]
            nx, ny = y0 - y1, x1 - x0
            qa = [nx * px + ny * py for px, py in pa]
            qb = [nx * px + ny * py for px, py in pb]
            if max(qa) < min(qb) or max(qb) < min(qa):
                return False
    return True
