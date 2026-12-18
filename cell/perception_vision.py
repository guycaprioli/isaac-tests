"""Perception from camera images: the geometry half of the vision path.

The overhead camera locates: instance masks (for now the simulator's own
segmentation, standing in for a detector) plus the depth image give each
phone's centre, long-axis yaw, footprint and top height in the base frame
through the camera's intrinsics and pose. The wrist camera inspects: a plane
fitted to its depth image at the hover gives the face height and tilt the
pick needs. Both fill the same Detection records as GroundTruthPerception,
so the sorting loop does not change. What is still synthetic: the masks and
the model label come from the simulator; a detector replaces the masks later.
The brand is no longer synthetic: with a cell.brand.BrandClassifier attached,
each detection carries the brand read from its overhead crop, WristBrandRefiner
adds the wrist crop at the hover, and StationView adds the underside seen from
the station's up-looking camera; the three are fused as a product of experts.
Depth is the renderer's exact depth unless asked otherwise: WristDepthRefiner
(depth_noise="D405") and cell.perception_detector.RigFrames (depth_noise="D435")
put cell.depth_noise.realsense_like on the live depth before any fit, which is
how sort-v5.py runs with DEPTH_NOISE=realsense.
"""
from __future__ import annotations

import logging
import math
from typing import Dict, List, Optional

import numpy as np

try:
    from pxr import Gf, Usd, UsdGeom
except ImportError:                      # saved-frame work in a venv without USD: CameraModel.from_intrinsics still works
    Gf = Usd = UsdGeom = None

from cell import geometry as G
from cell.perception import Detection, Perception


class CameraModel:
    """Pinhole model of a camera: intrinsics plus a camera-to-world matrix in USD's row-vector
    layout (translation in the last row). Built from a USD camera prim (16:9 sensor, horizontal
    field of view, pose read from the stage), from a fixed Gf matrix, or from plain intrinsics
    and a 4x4 list, which needs no USD at all (saved frames, another venv)."""

    def __init__(self, stage, path: str, hfov_deg: float, res=G.CAMERA_RES):
        self.stage, self.path = stage, path
        self.W, self.H = res
        self.f = (self.W / 2) / math.tan(math.radians(hfov_deg) / 2)
        self.fx = self.fy = self.f
        self.cx, self.cy = (self.W - 1) / 2, (self.H - 1) / 2
        self._fixed: Optional[np.ndarray] = None

    @classmethod
    def from_matrix(cls, matrix, hfov_deg: float, res=G.CAMERA_RES) -> "CameraModel":
        """The same model with a fixed camera-to-world matrix instead of a prim on a stage (tests,
        or a pose that came from somewhere other than USD)."""
        model = cls(None, None, hfov_deg, res)
        model._fixed = _as_np4(matrix)
        return model

    @classmethod
    def from_intrinsics(cls, fx, fy, cx, cy, world_matrix, res=G.CAMERA_RES) -> "CameraModel":
        """Intrinsics in pixels and the camera-to-world matrix (a 4x4 array or 16 floats, row-vector
        layout as dataset-v1.py writes it)."""
        model = cls(None, None, 90.0, res)
        model.fx, model.fy, model.cx, model.cy = float(fx), float(fy), float(cx), float(cy)
        model.f = model.fx
        model._fixed = _as_np4(world_matrix)
        return model

    def matrix(self) -> np.ndarray:
        """Camera-to-world, 4x4 numpy, row-vector layout: world = [x y z 1] @ M."""
        if self._fixed is not None:
            return self._fixed
        M = UsdGeom.Xformable(self.stage.GetPrimAtPath(self.path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        return _as_np4(M)

    def world_matrix(self):
        """The same as a Gf.Matrix4d, for callers that use USD's API on it."""
        M = self.matrix()
        return Gf.Matrix4d(*[float(v) for v in M.ravel()]) if Gf is not None else M

    def position(self) -> np.ndarray:
        return self.matrix()[3, :3].copy()

    def world_to_pixel(self, xyz):
        """World point -> (u, v, depth along the optical axis); None if behind the camera."""
        p = np.array([float(xyz[0]), float(xyz[1]), float(xyz[2]), 1.0]) @ np.linalg.inv(self.matrix())
        depth = -p[2]
        if depth <= 0:
            return None
        return self.cx + p[0] / depth * self.fx, self.cy - p[1] / depth * self.fy, depth

    def pixels_to_world(self, u, v, depth) -> np.ndarray:
        """Pixel columns u, rows v (row 0 at the top) and depth along the optical axis (m) to
        world points. USD cameras look down -Z with +Y up in the image."""
        u, v, depth = (np.asarray(a, dtype=float) for a in (u, v, depth))
        u, v, depth = np.broadcast_arrays(u, v, depth)
        xc = (u - self.cx) / self.fx * depth
        yc = -(v - self.cy) / self.fy * depth
        zc = -depth
        pts = np.stack([xc, yc, zc, np.ones_like(xc)], axis=-1)
        world = pts @ self.matrix()
        return world[..., :3]


def _as_np4(m) -> np.ndarray:
    """A Gf.Matrix4d, a 4x4 array or 16 floats (row-major, row-vector layout) -> 4x4 numpy copy."""
    if Gf is not None and isinstance(m, Gf.Matrix4d):
        return np.array([[m[i][j] for j in range(4)] for i in range(4)], dtype=float)
    a = np.array(m, dtype=float)
    return a.reshape(4, 4).copy()


class FaceGeometry:
    """What a set of top-face points says about a phone: footprint centre and long-axis yaw
    (mask_pose), extents, the face plane (centroid, unit normal), the face height at the
    footprint centre above table_z, and the tilt of the face from level."""

    def __init__(self, centre, yaw_deg, length, width, plane_centre, normal, z_top, tilt_deg):
        self.centre, self.yaw_deg, self.length, self.width = centre, yaw_deg, length, width
        self.plane_centre, self.normal, self.z_top, self.tilt_deg = plane_centre, normal, z_top, tilt_deg

    def height_at(self, x, y, table_z=0.0):
        """The face plane evaluated at (x, y), above table_z."""
        c, n = self.plane_centre, self.normal
        return c[2] - (n[0] * (x - c[0]) + n[1] * (y - c[1])) / n[2] - table_z


def face_geometry(pts: np.ndarray, table_z: float = 0.0, plane_points: Optional[np.ndarray] = None) -> FaceGeometry:
    """Pose of a phone from the world points of its visible top face. The visible top face is
    most of the mask: a plane through its upper part (or through `plane_points` when the caller
    has a better face set), evaluated at the footprint centre, gives the face height there (not
    the high corner of a tilted phone)."""
    c_xy, yaw, length, width = mask_pose(pts[:, :2])
    hi = plane_points if plane_points is not None else pts[pts[:, 2] >= np.percentile(pts[:, 2], 40)]
    centre_pts, normal = fit_plane(hi) if len(hi) >= 20 else (pts.mean(axis=0), np.array([0, 0, 1.0]))
    if abs(normal[2]) < 1e-6:
        normal = np.array([0, 0, 1.0])
    face = FaceGeometry(c_xy, yaw, length, width, centre_pts, normal, 0.0,
                        math.degrees(math.acos(max(-1.0, min(1.0, normal[2])))))
    face.z_top = float(face.height_at(c_xy[0], c_xy[1], table_z))
    return face


def fit_plane(points: np.ndarray):
    """Least-squares plane through points: (centroid, unit normal with z >= 0)."""
    c = points.mean(axis=0)
    u, s, vt = np.linalg.svd(points - c, full_matrices=False)
    n = vt[-1]
    if n[2] < 0:
        n = -n
    return c, n


def mask_pose(points_xy: np.ndarray):
    """Centre, long-axis yaw (deg, 0..180) and extents (m) of a set of footprint points."""
    c = points_xy.mean(axis=0)
    cov = np.cov((points_xy - c).T)
    w, v = np.linalg.eigh(cov)
    major = v[:, np.argmax(w)]
    yaw = math.degrees(math.atan2(major[1], major[0])) % 180.0
    R = np.array([[math.cos(math.radians(yaw)), math.sin(math.radians(yaw))],
                  [-math.sin(math.radians(yaw)), math.cos(math.radians(yaw))]])
    local = (points_xy - c) @ R.T
    length = float(np.percentile(local[:, 0], 98) - np.percentile(local[:, 0], 2))
    width = float(np.percentile(local[:, 1], 98) - np.percentile(local[:, 1], 2))
    return c, yaw, length, width


class SegmentationPerception(Perception):
    """Phones from the overhead camera's instance masks and depth. `rig` is a cell.build.CameraRig
    whose overhead camera has 'rgb', 'distance_to_image_plane' and 'instance_segmentation'
    (and optionally 'semantic_segmentation') annotators; `step` advances the simulation."""

    def __init__(self, stage, rig, step, camera_name=G.PILE_CAMERA, hfov_deg=G.D435_HFOV_DEG,
                 min_pixels: int = 150, table_z: float = 0.0, brand_classifier=None):
        self.stage, self.rig, self.step = stage, rig, step
        self.cam_name = camera_name
        self.model = CameraModel(stage, rig_path(rig, camera_name), hfov_deg)
        self.min_pixels, self.table_z = min_pixels, table_z
        self.last_capture = None
        self.models_seen: Dict[str, str] = {}
        self.brand_classifier = brand_classifier     # cell.brand.BrandClassifier; None keeps the brand unset

    def capture(self):
        self.last_capture = self.rig.capture(self.step, [self.cam_name])[self.cam_name]
        return self.last_capture

    def find_phones(self) -> List[Detection]:
        data = self.capture()
        depth = np.asarray(data["distance_to_image_plane"], dtype=float)
        seg = data["instance_segmentation"]
        ids = np.asarray(seg["data"])
        labels = {int(k): str(v) for k, v in seg["info"].get("idToLabels", {}).items()}
        sem = data.get("semantic_segmentation")
        model_of_pixel = None
        if sem is not None:
            sem_ids = np.asarray(sem["data"])
            sem_labels = {int(k): v for k, v in sem["info"].get("idToLabels", {}).items()}
            model_of_pixel = (sem_ids, sem_labels)
        dets = []
        boxes = []                                   # (x, y, w, h) of each detection's mask, for the brand crop
        for sid, label in labels.items():
            if "/World/phones/" not in label:
                continue
            mask = ids == sid
            n = int(mask.sum())
            if n < self.min_pixels:
                continue
            v, u = np.nonzero(mask)
            boxes.append((int(u.min()), int(v.min()), int(u.max() - u.min() + 1), int(v.max() - v.min() + 1)))
            pts = self.model.pixels_to_world(u, v, depth[mask])
            face = face_geometry(pts, self.table_z)
            c_xy, yaw, length, width, top, tilt = face.centre, face.yaw_deg, face.length, face.width, face.z_top, face.tilt_deg
            # Covered: another phone's pixels inside this one's image box sit higher than its face.
            v0, v1, u0, u1 = v.min(), v.max() + 1, u.min(), u.max() + 1
            box_ids = ids[v0:v1, u0:u1]
            box_depth = depth[v0:v1, u0:u1]
            vv, uu = np.mgrid[v0:v1, u0:u1]
            other = (box_ids != sid)
            other &= np.isin(box_ids, [k for k, lab in labels.items() if "/World/phones/" in lab and k != sid])
            higher = 0
            if other.any():
                opts = self.model.pixels_to_world(uu[other], vv[other], box_depth[other])
                higher = int(np.sum(opts[:, 2] - self.table_z > top + 0.003))
            expected = G.PHONE_SIZE[0] * G.PHONE_SIZE[1]
            covered = higher > 0.03 * n or (length * width) < 0.75 * expected
            model = None
            if model_of_pixel is not None:
                sem_ids, sem_labels = model_of_pixel
                vals, counts = np.unique(sem_ids[mask], return_counts=True)
                lab = sem_labels.get(int(vals[np.argmax(counts)]), {})
                model = lab.get("model") if isinstance(lab, dict) else None
            dets.append(Detection(
                path=label, model=model, x=float(c_xy[0]), y=float(c_xy[1]), z_top=float(top),
                z_centre=float(top - G.PHONE_SIZE[2] / 2), yaw_deg=float(yaw), face_up=None,
                length=length, width=width, thickness=G.PHONE_SIZE[2], tilt_deg=float(tilt),
                covered=bool(covered), confidence=1.0))
        if self.brand_classifier is not None and dets:
            brand_from_crops(self.brand_classifier, np.asarray(data["rgb"]), dets, boxes, self.cam_name)
        return dets

    def _expected_pixels(self, top_z):
        cam_z = self.model.position()[2]
        scale = self.model.f / max(cam_z - top_z, 0.1)                  # px per metre at that height
        return G.PHONE_SIZE[0] * G.PHONE_SIZE[1] * scale * scale

    def classify(self, det: Detection) -> Optional[str]:
        return det.model


class WristDepthRefiner:
    """At the hover over a phone, fit a plane to the wrist camera's central depth patch:
    face height and tilt at the pick point, in the base frame.

    `depth_noise` names a cell.depth_noise profile ("D405") applied to every capture, so the
    refiner runs at the real camera's noise. With `check_covered` the points inside the face's
    footprint that stand more than `cover_height` above the face plane are counted, and the
    detection is marked covered when they are more than `cover_fraction` of the footprint (a
    phone lying across it) or when more than `cover_near_fraction` of the points within
    `cover_near_mm` of the pick centre stand above it (something under the cup). A neighbour's
    corner resting on the far rim is neither: the cup lands on the centre and lifts the phone
    from under it (sort-v5 did, results/area-3-perception.md). The loop treats covered as
    "not this phone yet". The detection's
    wrist_seen says whether a face was found at all (False: no detection at the hover) and
    wrist_shift_mm how far the wrist's centre sat from the overhead's (the phone moved)."""

    def __init__(self, stage, rig, step, camera_name="wrist", hfov_deg=G.D405_HFOV_DEG, patch_px: int = 120,
                 depth_noise: str = "none", seed: int = 0, check_covered: bool = True,
                 cover_height: float = 0.003, cover_fraction: float = 0.15, cover_near_mm: float = 40.0,
                 cover_near_fraction: float = 0.02, model: Optional[CameraModel] = None, source=None):
        """`model` and `source` (a callable returning {"distance_to_image_plane": depth_m, ...})
        replace the stage and rig for a camera outside USD (tests, a Viam camera later)."""
        self.rig, self.step, self.cam_name = rig, step, camera_name
        self.model = model if model is not None else CameraModel(stage, rig_path(rig, camera_name), hfov_deg)
        self.source = source
        self.patch = patch_px
        self.depth_noise, self.rng = depth_noise, np.random.default_rng(seed)
        self.check_covered, self.cover_height, self.cover_fraction = check_covered, cover_height, cover_fraction
        self.cover_near_m, self.cover_near_fraction = cover_near_mm / 1000.0, cover_near_fraction
        self.captures = 0
        self.last_reason = ""
        self.last_cover = (0, 0, 0, 0)      # (above, inside, above near the centre, near the centre)

    def capture(self):
        data = dict(self.source() if self.source is not None else self.rig.capture(self.step, [self.cam_name])[self.cam_name])
        self.captures += 1
        if self.depth_noise not in (None, "none"):
            from cell.depth_noise import realsense_like
            data["distance_to_image_plane"] = realsense_like(np.asarray(data["distance_to_image_plane"], dtype=float),
                                                             self.depth_noise, self.rng)
        return data

    def _not_seen(self, det: Detection, reason: str) -> Detection:
        det.wrist_seen = False
        self.last_reason = reason
        return det

    def refine(self, det: Detection, table_z: float = 0.0, data=None) -> Detection:
        """The wrist camera sits 60 mm off the tool axis, so the phone is not at the image
        centre: start from where the overhead estimate of its centre projects, fit the face
        plane there, then take every point on that plane within the phone's half-diagonal of
        the estimate for the centre, and read height and tilt from the plane. `data` is a
        capture of this camera already taken (shared with the brand refiner); else one is taken."""
        data = self.capture() if data is None else data
        depth = np.asarray(data["distance_to_image_plane"], dtype=float)
        H, W = depth.shape[:2]
        proj = self.model.world_to_pixel((det.x, det.y, det.z_top + table_z))
        if proj is None:
            return self._not_seen(det, "estimate behind the camera")
        pu, pv = int(round(proj[0])), int(round(proj[1]))
        r = self.patch // 2
        v, u = np.mgrid[max(0, pv - r):min(H, pv + r), max(0, pu - r):min(W, pu + r)]
        d = depth[v, u]
        good = np.isfinite(d) & (d > 0.05) & (d < 1.0)
        if good.sum() < 50:
            return self._not_seen(det, f"{int(good.sum())} valid depth pixels in the patch")
        patch = self.model.pixels_to_world(u[good], v[good], d[good])
        # The tool stalk runs through this view and ends at the cup over the phone: anything well
        # above the overhead height estimate is tool or arm, not phone.
        expect = det.z_top + table_z
        patch = patch[np.abs(patch[:, 2] - expect) < 0.02]
        if len(patch) < 20:
            return self._not_seen(det, f"{len(patch)} patch points within 20 mm of the expected height")
        top = np.percentile(patch[:, 2], 85)
        seed = patch[patch[:, 2] > top - 0.004]
        if len(seed) < 20:
            return self._not_seen(det, f"{len(seed)} points on the top face")
        c0, n0 = fit_plane(seed)
        # the whole visible face: every point near that plane, near the estimate
        vv, uu = np.mgrid[0:H, 0:W]
        step = 3
        vv, uu, dd = vv[::step, ::step], uu[::step, ::step], depth[::step, ::step]
        ok = np.isfinite(dd) & (dd > 0.05) & (dd < 1.0)
        allp = self.model.pixels_to_world(uu[ok], vv[ok], dd[ok])
        allp = allp[np.abs(allp[:, 2] - expect) < 0.03]
        dist_plane = np.abs((allp - c0) @ n0)
        near = (dist_plane < 0.003) & (np.hypot(allp[:, 0] - det.x, allp[:, 1] - det.y) < 0.09)
        face = allp[near]
        from_seed = len(face) < 50
        if from_seed:
            logging.getLogger(__name__).debug("wrist face: %d plane points (under 50), using the %d-point seed", len(face), len(seed))
            face = seed
        c, n = fit_plane(face)
        # The cup hides the middle of the face, so the mean of the visible points is lopsided;
        # the midpoint of the face's extents along its own axes is not.
        _, yaw, _, _ = mask_pose(face[:, :2])
        ca, sa = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        along = face[:, 0] * ca + face[:, 1] * sa
        across = -face[:, 0] * sa + face[:, 1] * ca
        mid_a = (np.percentile(along, 1) + np.percentile(along, 99)) / 2
        mid_c = (np.percentile(across, 1) + np.percentile(across, 99)) / 2
        cx, cy = float(mid_a * ca - mid_c * sa), float(mid_a * sa + mid_c * ca)
        z_at_centre = c[2] - (n[0] * (cx - c[0]) + n[1] * (cy - c[1])) / max(n[2], 1e-6)
        if z_at_centre - table_z < 0.004:
            # The face found is the table (nothing stands where the overhead said): no phone here.
            return self._not_seen(det, f"the face at the hover is the table ({1000 * (z_at_centre - table_z):.1f} mm)")
        det.yaw_deg = float(yaw)
        # Height and tilt come from the wrist; the centre only if the overhead estimate is
        # clearly wrong (the phone moved, or was partly hidden): the cup's shadow limits the
        # wrist centre to a few millimetres, the overhead on an uncovered phone is within one.
        det.wrist_shift_mm = 1000.0 * math.hypot(cx - det.x, cy - det.y)
        if det.covered or det.wrist_shift_mm > 10.0:
            det.x, det.y = cx, cy
        det.z_top = float(z_at_centre - table_z)
        det.tilt_deg = float(math.degrees(math.acos(max(-1.0, min(1.0, n[2])))))
        det.confidence = min(1.0, len(face) / 2000.0)
        det.wrist_seen = True
        det.face_from_seed = bool(from_seed)
        self.last_reason = ""
        if self.check_covered:
            # Something on the face: points inside the footprint (the face's own extents along its
            # axes, so a neighbour beside the phone does not count) that stand above the face plane
            # by more than cover_height; the stalk and the cup are far above the expect window.
            half_a = (np.percentile(along, 99) - np.percentile(along, 1)) / 2 + 0.003
            half_c = (np.percentile(across, 99) - np.percentile(across, 1)) / 2 + 0.003
            all_along = allp[:, 0] * ca + allp[:, 1] * sa - mid_a
            all_across = -allp[:, 0] * sa + allp[:, 1] * ca - mid_c
            inside = (np.abs(all_along) <= half_a) & (np.abs(all_across) <= half_c)
            height = (allp - c) @ n
            above = inside & (height > self.cover_height)
            n_above, n_inside = int(above.sum()), int(inside.sum())
            near = inside & (np.hypot(all_along, all_across) < self.cover_near_m)
            n_near, n_near_above = int(near.sum()), int((near & above).sum())
            det.covered = n_inside > 0 and (n_above > self.cover_fraction * n_inside
                                            or (n_near > 0 and n_near_above > self.cover_near_fraction * n_near))
            self.last_cover = (n_above, n_inside, n_near_above, n_near)
        return det

    def held_phone(self, tcp_mm, thickness: float = G.PHONE_SIZE[2], table_z: float = 0.0, data=None) -> Optional[Detection]:
        """The phone hanging under the cup, seen by the wrist camera after the grip or the lift:
        the top face is the flat set of points just under the cup tip (the TCP), within the
        cup's reach in x and y. Returns a Detection whose z_top is that face's height (so the
        loop's hang measurement, cup tip minus phone top, needs no simulator oracle), or None
        when nothing hangs there."""
        data = self.capture() if data is None else data
        depth = np.asarray(data["distance_to_image_plane"], dtype=float)
        H, W = depth.shape[:2]
        tx, ty, tz = (float(v) / 1000.0 for v in tcp_mm[:3])
        step = 2
        vv, uu = np.mgrid[0:H:step, 0:W:step]
        dd = depth[::step, ::step]
        ok = np.isfinite(dd) & (dd > 0.05) & (dd < 1.0)
        pts = self.model.pixels_to_world(uu[ok], vv[ok], dd[ok])
        near = (np.hypot(pts[:, 0] - tx, pts[:, 1] - ty) < 0.06) & (pts[:, 2] < tz - 0.0005) & (pts[:, 2] > tz - 0.030)
        cand = pts[near]
        if len(cand) < 30:
            return None
        top = np.percentile(cand[:, 2], 90)
        face = cand[np.abs(cand[:, 2] - top) < 0.002]
        if len(face) < 30:
            return None
        z_top = float(np.median(face[:, 2]))
        return Detection(path="held", model=None, x=tx, y=ty, z_top=z_top - table_z, z_centre=z_top - table_z - thickness / 2,
                         yaw_deg=0.0, face_up=None, thickness=thickness, confidence=min(1.0, len(face) / 500.0))


def brand_from_crops(classifier, rgb: np.ndarray, dets: List[Detection], boxes, view_name: str,
                     replace: bool = False) -> None:
    """Classify each detection's crop (its (x, y, w, h) in `rgb`) and record the view on the
    detection: brand_probs gains the vector, brand and brand_confidence become the fused
    answer over every view so far. A box cut by the image border is skipped (classify-v1
    trained on uncut phones only). With `replace`, earlier views are dropped first."""
    from cell import brand as BR
    H, W = rgb.shape[:2]
    keep, crops = [], []
    for det, box in zip(dets, boxes):
        if box is None or BR.touches_border(box, W, H):
            continue
        crop = BR.crop_from(rgb, box)
        if crop is None:
            continue
        keep.append(det); crops.append(crop)
    if not crops:
        return
    probs = classifier.probabilities(crops)
    for det, p in zip(keep, probs):
        if replace or det.brand_probs is None:
            det.brand_probs, det.brand_views = [], []
        det.brand_probs.append([float(v) for v in p])
        det.brand_views.append(view_name)
        brand, conf, fused = classifier.fuse(det.brand_probs, view_names=det.brand_views)
        # Below the threshold the name is "screen" when the views saw the screen face, else the
        # argmax (for the log); the confidence is what sends the phone to the unknown bin
        # (cell.sorting.brand_zone_of).
        det.brand = BR.label(brand, fused, det.brand_probs, classifier.brands)
        det.brand_confidence = conf


def footprint_box(model: CameraModel, x: float, y: float, z: float, yaw_deg: float, length: float, width: float):
    """(x, y, w, h) in pixels of a phone's rectangle at height z seen by `model`; None if any
    corner is behind the camera."""
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    hl, hw = length / 2, width / 2
    us, vs = [], []
    for dx, dy in ((-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw)):
        proj = model.world_to_pixel((x + dx * c - dy * s, y + dx * s + dy * c, z))
        if proj is None:
            return None
        us.append(proj[0]); vs.append(proj[1])
    return (min(us), min(vs), max(us) - min(us), max(vs) - min(vs))


class WristBrandRefiner:
    """At the hover, the wrist camera's RGB crop of the phone (its footprint projected through
    the camera model) is classified and fused with the overhead view."""

    def __init__(self, stage, rig, step, classifier, camera_name="wrist", hfov_deg=G.D405_HFOV_DEG, table_z: float = 0.0):
        self.rig, self.step, self.cam_name, self.classifier = rig, step, camera_name, classifier
        self.model = CameraModel(stage, rig_path(rig, camera_name), hfov_deg)
        self.table_z = table_z
        self.last_box = None

    def capture(self):
        return self.rig.capture(self.step, [self.cam_name])[self.cam_name]

    def refine_brand_from_wrist(self, det: Detection, data=None) -> Detection:
        data = self.capture() if data is None else data
        rgb = np.asarray(data["rgb"])
        box = footprint_box(self.model, det.x, det.y, det.z_top + self.table_z, det.yaw_deg, det.length, det.width)
        self.last_box = box
        if box is not None:
            brand_from_crops(self.classifier, rgb, [det], [box], self.cam_name)
        return det


class StationView:
    """The under-view station's camera: one frame of the held phone's underside, cropped by
    the known hover geometry (the TCP pose and the phone's size and yaw), classified and
    fused with the views so far. `view(det, pose)` is the sorting loop's station_view
    callback; pose carries x, y, z_bottom (m) and yaw_deg of the held phone."""

    def __init__(self, stage, rig, step, classifier, camera_name="station", hfov_deg=G.STATION_CAMERA_HFOV_DEG,
                 save_dir: Optional[str] = None, tag: str = "station"):
        self.rig, self.step, self.cam_name, self.classifier = rig, step, camera_name, classifier
        self.model = CameraModel(stage, rig_path(rig, camera_name), hfov_deg)
        self.save_dir, self.tag, self.saved = save_dir, tag, 0
        self.last_box, self.last_probs = None, None

    def capture(self):
        return self.rig.capture(self.step, [self.cam_name])[self.cam_name]

    def view(self, det: Detection, pose: dict, data=None) -> Detection:
        data = self.capture() if data is None else data
        rgb = np.asarray(data["rgb"])
        box = footprint_box(self.model, pose["x"], pose["y"], pose["z_bottom"], pose["yaw_deg"], det.length, det.width)
        self.last_box = box
        n_before = len(det.brand_probs or [])
        if box is not None:
            brand_from_crops(self.classifier, rgb, [det], [box], self.cam_name)
        self.last_probs = det.brand_probs[-1] if det.brand_probs and len(det.brand_probs) > n_before else None
        if self.save_dir is not None and self.saved < 6 and rgb.size:
            from PIL import Image, ImageDraw
            img = Image.fromarray(rgb[:, :, :3])
            if box is not None:
                from cell import brand as BR
                ImageDraw.Draw(img).rectangle(BR.crop_box(box, img.width, img.height), outline=(255, 0, 0), width=2)
            img.save(f"{self.save_dir}/{self.tag}-{self.saved}.png")
            self.saved += 1
        return det


def rig_path(rig, name):
    return rig.paths[name]
