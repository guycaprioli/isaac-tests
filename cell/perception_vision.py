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
import os
import math
from typing import Dict, List, Optional

import numpy as np

try:
    from pxr import Gf, Usd, UsdGeom
except ImportError:                      # saved-frame work in a venv without USD: CameraModel.from_intrinsics still works
    Gf = Usd = UsdGeom = None

from cell import geometry as G
from cell.perception import Detection, Perception
from cell.tilt_pick import tilt_of_normal as _tilt_of_normal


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

    def __init__(self, stage, rig, step, camera_name=G.PILE_CAMERA, hfov_deg=G.OVERHEAD_HFOV_DEG,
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
                tilt_dir_deg=(None if getattr(face, "normal", None) is None else float(_tilt_of_normal(face.normal)[1])),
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


def _face_frame(face: np.ndarray) -> dict:
    """A face's plane and footprint frame: plane (c, n), long-axis yaw with its cosine and sine,
    the half-extents along and across (1st to 99th percentile), the extents' midpoint (mid_a,
    mid_c in the face's axes; cx, cy in the world). The cup hides part of the face, so the mean
    of the visible points is lopsided; the midpoint of the extents is not."""
    c, n = fit_plane(face)
    _, yaw, _, _ = mask_pose(face[:, :2])
    ca, sa = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    along = face[:, 0] * ca + face[:, 1] * sa
    across = -face[:, 0] * sa + face[:, 1] * ca
    a0, a1 = np.percentile(along, 1), np.percentile(along, 99)
    c0_, c1_ = np.percentile(across, 1), np.percentile(across, 99)
    mid_a, mid_c = (a0 + a1) / 2, (c0_ + c1_) / 2
    return {"c": c, "n": n, "yaw": float(yaw), "ca": ca, "sa": sa, "along": along, "across": across,
            "mid_a": float(mid_a), "mid_c": float(mid_c), "half_a": float((a1 - a0) / 2), "half_c": float((c1_ - c0_) / 2),
            "cx": float(mid_a * ca - mid_c * sa), "cy": float(mid_a * sa + mid_c * ca)}


def _same_phone_across_a_blind_gap(model: CameraModel, kept: np.ndarray, piece: np.ndarray, depth: np.ndarray, expect: float,
                                   min_gap: float = 0.008, max_gap: float = 0.08, samples: int = 7) -> bool:
    """Whether `piece` is a strip of the kept phone's face that the tool hides a band of: the two
    together fit one phone's footprint, the piece lies in line with the kept piece along one of
    its axes, there is a gap between them (touching pieces are two phones that a cut parted) and
    that gap is blind: the depth along the segment between their nearest points shows the tool
    (far above the face) or nothing, never the table or another face."""
    from cell.perception_cloud import PHONE_MAX_LENGTH, PHONE_MAX_WIDTH, min_rect
    kf = _face_frame(kept)
    ca, sa = kf["ca"], kf["sa"]
    along = piece[:, 0] * ca + piece[:, 1] * sa - kf["mid_a"]
    across = -piece[:, 0] * sa + piece[:, 1] * ca - kf["mid_c"]
    in_lane_along = np.percentile(np.abs(across), 90) <= kf["half_c"] + 0.004
    in_lane_across = np.percentile(np.abs(along), 90) <= kf["half_a"] + 0.004
    if not (in_lane_along or in_lane_across):
        return False
    both = np.vstack([kept[:, :2], piece[:, :2]])
    (long, short), _, _ = min_rect(both[np.random.default_rng(0).choice(len(both), min(len(both), 1500), replace=False)])
    if long > 1.1 * PHONE_MAX_LENGTH or short > 1.1 * PHONE_MAX_WIDTH:
        return False
    rng = np.random.default_rng(1)
    A = kept[rng.choice(len(kept), min(len(kept), 500), replace=False)]
    B = piece[rng.choice(len(piece), min(len(piece), 500), replace=False)]
    dm = np.hypot(A[:, None, 0] - B[None, :, 0], A[:, None, 1] - B[None, :, 1])
    i, j = np.unravel_index(np.argmin(dm), dm.shape)
    gap = float(dm[i, j])
    if gap < min_gap or gap > max_gap:
        return False
    pa, pb = A[i], B[j]
    H, W = depth.shape[:2]
    blind = 0
    for t in np.linspace(0.15, 0.85, samples):
        x, y = pa[0] + t * (pb[0] - pa[0]), pa[1] + t * (pb[1] - pa[1])
        z = kf["c"][2] - (kf["n"][0] * (x - kf["c"][0]) + kf["n"][1] * (y - kf["c"][1])) / max(kf["n"][2], 1e-6)
        proj = model.world_to_pixel((x, y, z))
        if proj is None:
            blind += 1
            continue
        u, v = int(round(proj[0])), int(round(proj[1]))
        if not (0 <= u < W and 0 <= v < H):
            blind += 1
            continue
        d = depth[v, u]
        if not np.isfinite(d) or d <= 0.05:
            blind += 1
            continue
        if model.pixels_to_world(u, v, d)[2] > expect + 0.03:
            blind += 1                                           # the stalk or the cup
    return blind >= samples - 2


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
    wrist_shift_mm how far the wrist's centre sat from the overhead's (the phone moved).

    `split` (PLAN-v2 Area 3 step 5 at the wrist): the face the plain fit gathers is every point
    on the face plane within 90 mm of the aim, so a coplanar touching neighbour (which the
    overhead at D435 noise cannot tell from the target, and may have boxed with it) pulls the
    centre and the yaw. With split on, the region round the aim goes through the point-cloud
    split of cell.perception_cloud on the wrist depth (D405, under a millimetre at the hover,
    where the height grid tells the pieces apart): the pieces coplanar with the face plane are
    found, the one under the aimed point is kept (a strip of it the tool stalk hides is merged
    back across the blind gap), and when another coplanar piece lies within the plain face's
    reach, or the plain face is bigger than any phone, the pick is re-centred on the kept piece
    (wrist_split_applied, the nearest neighbour's centre in wrist_neighbour). If the cup's
    footprint at the pick point would still straddle a seam (a neighbour's points within
    `cup_radius_mm`), wrist_seam_straddle is set and the pick point moves up to `seam_shift_mm`
    into the kept piece along its long axis (across it when the seam runs along that axis),
    wrist_pick_shift_mm saying how far. A phone alone takes the plain path, unchanged."""

    def __init__(self, stage, rig, step, camera_name="wrist", hfov_deg=G.D405_HFOV_DEG, patch_px: int = 120,
                 depth_noise: str = "none", seed: int = 0, check_covered: bool = True,
                 cover_height: float = 0.003, cover_fraction: float = 0.15, cover_near_mm: float = 40.0,
                 cover_near_fraction: float = 0.02, model: Optional[CameraModel] = None, source=None,
                 split: bool = False, split_reach_m: float = 0.17, split_step: int = 2,
                 cup_radius_mm: float = 15.0, seam_shift_mm: float = 15.0, split_settings=None):
        """`model` and `source` (a callable returning {"distance_to_image_plane": depth_m, ...})
        replace the stage and rig for a camera outside USD (tests, a Viam camera later)."""
        self.rig, self.step, self.cam_name = rig, step, camera_name
        self.model = model if model is not None else CameraModel(stage, rig_path(rig, camera_name), hfov_deg)
        self.source = source
        self.patch = patch_px
        self.depth_noise, self.rng = depth_noise, np.random.default_rng(seed)
        self.check_covered, self.cover_height, self.cover_fraction = check_covered, cover_height, cover_fraction
        self.cover_near_m, self.cover_near_fraction = cover_near_mm / 1000.0, cover_near_fraction
        self.split, self.split_reach_m, self.split_step = split, split_reach_m, max(1, int(split_step))
        self.cup_radius_m, self.seam_shift_m = cup_radius_mm / 1000.0, seam_shift_mm / 1000.0
        self.split_settings = split_settings
        self.captures = 0
        self.out_of_frame = 0               # looks skipped because the estimate projects outside the image
        self.last_reason = ""
        self.last_cover = (0, 0, 0, 0)      # (above, inside, above near the centre, near the centre)
        self.last_split: dict = {}          # what the split saw on the last refine (see _split_faces)
        self.splits, self.split_looks, self.split_ms = 0, 0, 0.0
        self.last_hover: dict = {}          # the face at the last hover look: height, yaw, extents, the split's neighbours (held_unit)
        self.last_unit = None               # the last held_unit measurement (cell.unit_check.HeldUnit)
        self.last_cloud = None              # the points round the face at the last hover look (issue #167: the jaw pre-check)

    def capture(self):
        data = dict(self.source() if self.source is not None else self.rig.capture(self.step, [self.cam_name])[self.cam_name])
        self.captures += 1
        if self.depth_noise not in (None, "none"):
            from cell.depth_noise import realsense_like
            data["distance_to_image_plane"] = realsense_like(np.asarray(data["distance_to_image_plane"], dtype=float),
                                                             self.depth_noise, self.rng)
        return data

    COVER_SIGMAS = 3.0               # the cover height is at least this many sigma of the depth noise at the face's range

    def effective_cover_height(self, range_m: float) -> float:
        """`cover_height`, raised to COVER_SIGMAS times the depth noise's sigma at `range_m` (the noise model's own
        sigma plus its smooth field, 1.12 x): at four times the RealSense noise the face itself scatters past 3 mm
        and every phone read as covered (noise_x4: 26 of 26 hovers)."""
        if self.depth_noise in (None, "none"):
            return self.cover_height
        from cell.depth_noise import sigma
        return max(self.cover_height, self.COVER_SIGMAS * 1.12 * float(sigma(range_m, self.depth_noise)))

    def _not_seen(self, det: Detection, reason: str) -> Detection:
        det.wrist_seen = False
        self.last_reason = reason
        return det

    def refine(self, det: Detection, table_z: float = 0.0, data=None, split: Optional[bool] = None) -> Detection:
        """The wrist camera sits 60 mm off the tool axis, so the phone is not at the image
        centre: start from where the overhead estimate of its centre projects, fit the face
        plane there, then take every point on that plane within the phone's half-diagonal of
        the estimate for the centre, and read height and tilt from the plane. `data` is a
        capture of this camera already taken (shared with the brand refiner); else one is taken.
        `split` overrides the refiner's own split setting for this look."""
        data = self.capture() if data is None else data
        depth = np.asarray(data["distance_to_image_plane"], dtype=float)
        H, W = depth.shape[:2]
        use_split = self.split if split is None else bool(split)
        det.wrist_split_applied, det.wrist_neighbour, det.wrist_seam_straddle, det.wrist_pick_shift_mm = False, None, False, 0.0
        self.last_split = {}
        self.last_cloud = None
        proj = self.model.world_to_pixel((det.x, det.y, det.z_top + table_z))
        if proj is None:
            return self._not_seen(det, "estimate behind the camera")
        pu, pv = int(round(proj[0])), int(round(proj[1]))
        r = self.patch // 2
        pv0, pv1, pu0, pu1 = max(0, pv - r), min(H, pv + r), max(0, pu - r), min(W, pu + r)
        if pv1 <= pv0 or pu1 <= pu0:
            # the estimate projects outside the wrist image (a phone spilled past the pile, off the
            # table edge): nothing to read, and np.mgrid would get a negative size
            self.out_of_frame += 1
            if self.out_of_frame == 1:
                logging.getLogger(__name__).warning("RESULT   wrist: estimate outside the image at pixel (%d, %d), skipped "
                                                    "(counted in out_of_frame; further skips are not logged)", pu, pv)
                print(f"RESULT   wrist: estimate outside the image at pixel ({pu}, {pv}), skipped "
                      "(counted in out_of_frame; further skips are not logged)", flush=True)
            return self._not_seen(det, f"estimate outside the wrist image (pixel {pu}, {pv})")
        v, u = np.mgrid[pv0:pv1, pu0:pu1]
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
        frame = _face_frame(face)
        applied, info = False, {}
        if use_split:
            info = self._split_faces(depth, data.get("rgb"), det, expect, table_z, c0, n0, frame)
            self.last_split = info
            self.split_looks += 1
            self.split_ms += info.get("ms", 0.0)
            applied = bool(info.get("applied"))
            if applied:
                self.splits += 1
                face = info["face"]
                frame = _face_frame(face)
        c, n, yaw, ca, sa = frame["c"], frame["n"], frame["yaw"], frame["ca"], frame["sa"]
        mid_a, mid_c, cx, cy = frame["mid_a"], frame["mid_c"], frame["cx"], frame["cy"]
        z_at_centre = c[2] - (n[0] * (cx - c[0]) + n[1] * (cy - c[1])) / max(n[2], 1e-6)
        if z_at_centre - table_z < 0.004:
            # The face found is the table (nothing stands where the overhead said): no phone here.
            return self._not_seen(det, f"the face at the hover is the table ({1000 * (z_at_centre - table_z):.1f} mm)")
        det.yaw_deg = float(yaw)
        # Height and tilt come from the wrist; the centre only if the overhead estimate is
        # clearly wrong (the phone moved, or was partly hidden) or the split re-centred the pick
        # on the piece under the cup: the cup's shadow limits the wrist centre to a few
        # millimetres, the overhead on an uncovered phone is within one.
        det.wrist_shift_mm = 1000.0 * math.hypot(cx - det.x, cy - det.y)
        if det.covered or det.wrist_shift_mm > 10.0 or applied:
            det.x, det.y = cx, cy
        det.z_top = float(z_at_centre - table_z)
        det.tilt_deg = float(math.degrees(math.acos(max(-1.0, min(1.0, n[2])))))
        from cell.tilt_pick import tilt_of_normal
        det.tilt_dir_deg = float(tilt_of_normal(n)[1])          # the lean of the plane fit's normal (issue #21)
        det.confidence = min(1.0, len(face) / 2000.0)
        det.wrist_seen = True
        det.wrist_camera_xy = (float(self.model.position()[0]), float(self.model.position()[1]))   # which side of the cup the camera is on
        # issue #167: the jaws open for this width. The extents are the 1st to 99th percentiles of the face points, which
        # cover 98 % of a uniform spread: divided by 0.98 they are the edge-to-edge size (a flat 70 mm phone reads 68.5 mm
        # raw, 69.9 corrected, tests/test_perception_vision.py). The length is shortened by the tool's shadow as well.
        det.wrist_width, det.wrist_length = float(2 * frame["half_c"] / 0.98), float(2 * frame["half_a"] / 0.98)
        det.face_from_seed = bool(from_seed)
        self.last_reason = ""
        if applied:
            det.wrist_split_applied = True
            det.wrist_neighbour = info.get("neighbour")
            straddle, clearance, shift = self._seam_check(info["neighbour_pts"], frame)
            info.update(straddle=straddle, clearance_mm=1000.0 * clearance, shift_mm=1000.0 * math.hypot(*shift))
            det.wrist_seam_straddle = bool(straddle)
            if straddle and (shift[0] or shift[1]):
                det.x, det.y = det.x + shift[0], det.y + shift[1]
                det.z_top = float(c[2] - (n[0] * (det.x - c[0]) + n[1] * (det.y - c[1])) / max(n[2], 1e-6) - table_z)
                det.wrist_pick_shift_mm = 1000.0 * math.hypot(*shift)
        # The unit's thickness (cell.unit_check, scenario stuck_pair): the step from the face down to
        # what it lies on, just outside its edges. The loop compares it after the lift, when it knows
        # what came up; a face more than 30 mm above everything round it reads None.
        from cell.unit_check import edge_step_thickness
        det.wrist_unit_thickness = edge_step_thickness(allp, frame)
        # issue #167: the cloud round the face for the jaw pre-check (cell.jaw_check): every sampled point from the table up
        # to 60 mm over the face; the tool hangs higher than that at the hover (pads from the 150 mm hover up, faces under 90 mm)
        self.last_cloud = self._cloud_near(depth, expect, table_z)
        self.last_hover = {"z_top": det.z_top + table_z, "neighbour_pts": [np.asarray(p) for p in info.get("neighbour_pts", [])] if applied else [],
                           "yaw_deg": det.yaw_deg, "length": 2 * frame["half_a"], "width": 2 * frame["half_c"]}
        if self.check_covered:
            # Something on the face: points inside the footprint (the face's own extents along its
            # axes, so a neighbour beside the phone does not count) that stand above the face plane
            # by more than cover_height; the stalk and the cup are far above the expect window.
            half_a, half_c = frame["half_a"] + 0.003, frame["half_c"] + 0.003
            all_along = allp[:, 0] * ca + allp[:, 1] * sa - mid_a
            all_across = -allp[:, 0] * sa + allp[:, 1] * ca - mid_c
            inside = (np.abs(all_along) <= half_a) & (np.abs(all_across) <= half_c)
            height = (allp - c) @ n
            above = inside & (height > self.effective_cover_height(float(np.median(d[good]))))
            n_above, n_inside = int(above.sum()), int(inside.sum())
            near = inside & (np.hypot(all_along, all_across) < self.cover_near_m)
            n_near, n_near_above = int(near.sum()), int((near & above).sum())
            det.covered = n_inside > 0 and (n_above > self.cover_fraction * n_inside
                                            or (n_near > 0 and n_near_above > self.cover_near_fraction * n_near))
            self.last_cover = (n_above, n_inside, n_near_above, n_near)
        return det

    def _cloud_near(self, depth, expect: float, table_z: float, step: int = 2, above_m: float = 0.06):
        H, W = depth.shape[:2]
        vv, uu = np.mgrid[0:H:step, 0:W:step]
        dd = depth[::step, ::step]
        ok = np.isfinite(dd) & (dd > 0.05) & (dd < 1.0)
        pts = self.model.pixels_to_world(uu[ok], vv[ok], dd[ok])
        return pts[(pts[:, 2] > table_z - 0.01) & (pts[:, 2] < expect + above_m)]

    # --- the split at the wrist -------------------------------------------------------------
    def _split_faces(self, depth, rgb, det: Detection, expect: float, table_z: float, c0, n0, frame) -> dict:
        """The region round the aim through cell.perception_cloud.split_points; the pieces
        coplanar with the face plane; the piece under the aimed point, with the strips of it the
        tool hides merged back; the coplanar neighbours in the plain face's reach. Returns a dict
        (applied, face, neighbour, neighbour_pts, pieces, reason, ms, ...)."""
        import time
        from cell.perception_cloud import CloudSettings, PHONE_MIN_AREA, face_is_oversize, split_points
        t0 = time.time()
        H, W = depth.shape[:2]
        proj = self.model.world_to_pixel((det.x, det.y, expect))
        pu, pv, dist = proj
        px_per_m = self.model.f / max(dist, 0.05)
        r = int(self.split_reach_m * px_per_m)
        u0, u1 = max(0, int(pu) - r), min(W, int(pu) + r + 1)
        v0, v1 = max(0, int(pv) - r), min(H, int(pv) + r + 1)
        if v1 <= v0 or u1 <= u0:
            return {"applied": False, "reason": "aim outside the image", "ms": 0.0}
        st = self.split_step
        vv, uu = np.mgrid[v0:v1:st, u0:u1:st]
        d = depth[v0:v1:st, u0:u1:st]
        valid = np.isfinite(d) & (d > 0.05) & (d < 1.0)
        pts = self.model.pixels_to_world(uu, vv, np.where(valid, d, 1.0))
        # the stalk, the cup and anything far above the face are not candidates; what lies below
        # (the table, lower phones) stays, so a cell on the face is told from one beside it
        valid &= ~(pts[..., 2] > expect + 0.03)
        rgb_sub = None if rgb is None else np.asarray(rgb)[v0:v1:st, u0:u1:st, :3]
        settings = self.split_settings or CloudSettings()
        if expect - table_z > 0.10 and settings.max_height < expect - table_z + 0.05:
            # a face in a tall pile (issues #114, #161): the "higher is the arm" cut follows the face (at or below 0.10 m as before)
            from dataclasses import replace
            settings = replace(settings, max_height=expect - table_z + 0.05)
        res = split_points(pts, valid, rgb_sub, table_z, settings, prior_xy=(det.x, det.y))
        info = {"region": (u0, u1, v0, v1), "candidates": len(res.candidates), "cuts": res.cuts, "notes": res.notes,
                "applied": False, "reason": "", "coplanar": 0, "merged": 0, "neighbours": 0, "pieces": []}
        # Every candidate: how much of it lies on the face plane found at the aim (the plane comes
        # from a narrow top band of the patch, so a tilted face agrees to 5 mm, not 3), and how
        # close it comes to the aimed point.
        aim = (det.x, det.y)
        pieces = []
        for cand in res.candidates:
            P = pts[cand.mask]
            if len(P) < 10:
                continue
            pieces.append({"pts": P, "area": float(cand.area), "z": float(cand.z),
                           "frac": float(np.mean(np.abs((P - c0) @ n0) < 0.005)),
                           "gap": float(np.min(np.hypot(P[:, 0] - aim[0], P[:, 1] - aim[1]))),
                           "pix": np.column_stack([vv[cand.mask], uu[cand.mask]])})      # image rows and columns, for scoring
        info["coplanar"] = sum(1 for p in pieces if p["frac"] >= 0.5)
        # The piece under the aimed point: a phone-sized piece near the expected height that the
        # aim falls on (within 5 mm); failing that (the cup's shadow is a hole), one within 30 mm
        # that lies on the face plane. The plane from the patch is not trusted to pick it: on two
        # tilted phones meeting at a ridge its top band can be the neighbour's.
        under = [p for p in pieces if p["area"] >= 0.25 * PHONE_MIN_AREA and abs(p["z"] - (expect - table_z)) < 0.02
                 and (p["gap"] < 0.005 or (p["gap"] < 0.03 and p["frac"] >= 0.5))]
        if not under:
            info.update(reason="no piece of phone size under the aim", ms=1000 * (time.time() - t0),
                        pieces=[(_face_frame(p["pts"])["cx"], _face_frame(p["pts"])["cy"], p["area"], False, p["frac"], p["z"], p["pix"]) for p in pieces])
            return info
        kept = min(under, key=lambda p: (p["gap"] >= 0.005, p["gap"] if p["gap"] >= 0.005 else -p["frac"], -p["area"]))
        others = [p for p in pieces if p is not kept]
        # a strip of the kept phone beyond the band the tool hides is put back
        merged, changed = 0, True
        while changed:
            changed = False
            for p in list(others):
                if p["frac"] >= 0.5 and _same_phone_across_a_blind_gap(self.model, kept["pts"], p["pts"], depth, expect):
                    kept = dict(kept, pts=np.vstack([kept["pts"], p["pts"]]), area=kept["area"] + p["area"],
                                pix=np.vstack([kept["pix"], p["pix"]]))
                    others = [q for q in others if q is not p]
                    merged += 1
                    changed = True
        kf = _face_frame(kept["pts"])
        # in reach: a piece with points on the kept piece's plane within 90 mm of the aim, which the
        # plain face would have swallowed (a coplanar touching neighbour)
        near = []
        for p in others:
            on_plane = np.abs((p["pts"] - kf["c"]) @ kf["n"]) < 0.003
            in_disc = np.hypot(p["pts"][:, 0] - aim[0], p["pts"][:, 1] - aim[1]) < 0.09
            if int((on_plane & in_disc).sum()) >= 10:
                near.append(p)
        oversize = face_is_oversize(2 * frame["half_a"], 2 * frame["half_c"])
        # (x, y, area, kept, fraction on the face plane, height, image pixels) per piece, for the logs and the scoring scripts
        info["pieces"] = [(kf["cx"], kf["cy"], kept["area"], True, kept["frac"], kept["z"], kept["pix"])]
        centres = []
        for p in others:
            pf = _face_frame(p["pts"])
            centres.append((pf["cx"], pf["cy"]))
            info["pieces"].append((pf["cx"], pf["cy"], p["area"], False, p["frac"], p["z"], p["pix"]))
        info.update(merged=merged, neighbours=len(near), oversize_face=bool(oversize),
                    kept_area_cm2=1e4 * kept["area"], kept_size_mm=(2000 * kf["half_a"], 2000 * kf["half_c"]))
        if not near and not oversize:
            info.update(reason="one phone under the cup", ms=1000 * (time.time() - t0))
            return info
        nearest = min(near, key=lambda p: p["gap"]) if near else None
        info.update(applied=True, face=kept["pts"], neighbour_pts=[p["pts"] for p in near],
                    neighbour=None if nearest is None else next(c for c, p in zip(centres, others) if p is nearest),
                    reason="oversize face" if not near else f"{len(near)} coplanar neighbour(s) in reach",
                    ms=1000 * (time.time() - t0))
        return info

    def _seam_check(self, neighbour_pts, frame):
        """Whether the cup at the pick point (the kept piece's centre) would straddle a seam: a
        coplanar neighbour's points within cup_radius of it (what lies higher is the covered
        check's business, what lies lower is clear of the cup). Returns (straddle, clearance_m, (dx, dy)): the
        move that takes the pick up to seam_shift into the kept piece along its long axis, or
        across it when the seam runs along that axis, bounded so the cup stays on the piece;
        (0, 0) when no move helps."""
        cx, cy = frame["cx"], frame["cy"]
        if not neighbour_pts:
            return False, float("inf"), (0.0, 0.0)
        npts = np.vstack(neighbour_pts)
        dists = np.hypot(npts[:, 0] - cx, npts[:, 1] - cy)
        clearance = float(dists.min())
        if clearance >= self.cup_radius_m:
            return False, clearance, (0.0, 0.0)
        ca, sa = frame["ca"], frame["sa"]
        axes = [(ca, sa, frame["half_a"]), (-sa, ca, frame["half_c"])]          # along, then across
        best = (clearance, (0.0, 0.0))
        for ax, ay, half in axes:
            room = max(0.0, half - self.cup_radius_m)                           # the cup must stay on the piece
            step = min(self.seam_shift_m, room)
            if step <= 0.0:
                continue
            seam = npts[np.argmin(dists)]
            sign = 1.0 if (cx - seam[0]) * ax + (cy - seam[1]) * ay >= 0 else -1.0
            px, py = cx + sign * step * ax, cy + sign * step * ay
            cl = float(np.hypot(npts[:, 0] - px, npts[:, 1] - py).min())
            if cl > best[0] + 0.002:
                best = (cl, (sign * step * ax, sign * step * ay))
                break                                                           # along the long axis when it helps
        return True, clearance, best[1]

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

    def held_unit(self, tcp_mm, data=None, table_z: float = 0.0, min_lift_m: float = 0.03, yaw_search_deg: float = 15.0):
        """What the wrist sees of the unit on the cup after the lift (cell.unit_check.HeldUnit).

        The face: a plane fitted to the top band of the points just under the cup tip, then every
        point within 2 mm of that plane and 0.25 m of the TCP (a held phone keeps the tilt it was
        gripped at, so a flat height band would cut a strip out of a tilted face). Its extents: the
        width is the smallest across-extent over yaws within `yaw_search_deg` of the hover's yaw
        (the rectangle's own axis gives the smallest; a few degrees off adds length x sin), the
        length along that yaw; `clipped` when the face touches the image border, the extents then
        a lower bound. Whether the coplanar neighbour the split found at the hover came up too: its
        points' x, y are looked up in this frame on the held face's plane; at least a third of those
        in view seen on that plane (5 mm) means it hangs on the cup, the rest seen 20 mm or more below
        it means it stayed (None when fewer than 15 are in view, or the lift is under `min_lift_m`).
        The thickness is the hover's (Detection.wrist_unit_thickness), filled in by the loop. None
        when nothing hangs under the cup."""
        from cell import unit_check as UC
        from cell.unit_check import HeldUnit
        self.last_unit = None
        data = self.capture() if data is None else data
        depth = np.asarray(data["distance_to_image_plane"], dtype=float)
        H, W = depth.shape[:2]
        tx, ty, tz = (float(v) / 1000.0 for v in tcp_mm[:3])
        step = 2
        vv, uu = np.mgrid[0:H:step, 0:W:step]
        dd = depth[::step, ::step]
        ok = np.isfinite(dd) & (dd > 0.03) & (dd < 1.0)
        pts = self.model.pixels_to_world(uu[ok], vv[ok], dd[ok])
        pu, pv = uu[ok], vv[ok]
        r = np.hypot(pts[:, 0] - tx, pts[:, 1] - ty)
        near = (r < 0.06) & (pts[:, 2] < tz - 0.0005) & (pts[:, 2] > tz - 0.030)
        if near.sum() < 30:
            return None
        top = float(np.percentile(pts[near, 2], 90))
        seed = pts[near & (np.abs(pts[:, 2] - top) < 0.003)]
        if len(seed) < 30:
            return None
        c, n = fit_plane(seed)
        face = (np.abs((pts - c) @ n) < 0.002) & (r < 0.25)
        if face.sum() < 30:
            return None
        stray = 0
        connected = os.environ.get("UNIT_FACE_CONNECTED", "1") != "0"   # UC.FACE_CONNECTED_ENV, a literal for cell/env_switches.py
        if connected:
            # issue #158 (FMEA S1): only the on-plane region connected to the points under the cup is the face; a tilted
            # plane, or one at the height of a pile top or a stack, also crosses other surfaces within 0.25 m
            # the seed: on-plane points next to the cup (35 mm is inside every phone's half width around a TCP on its face;
            # wider would take a surface just past a narrow face's edge as part of it)
            seed_r = max(0.035, float(r[face].min()) + 0.010)
            conn = UC.connected_face(pts[:, :2], face, face & (r < seed_r), (tx, ty))
            if conn.sum() >= 30:
                stray = int(face.sum() - conn.sum())
                face = conn
        hv = self.last_hover or {}
        F = pts[face]
        dx, dy = F[:, 0] - tx, F[:, 1] - ty
        best = None
        y0 = float(hv.get("yaw_deg", 0.0))
        # issue #158 (FMEA S1): every yaw, 2 deg apart (a phone can turn on the cup); the old search kept within yaw_search_deg
        for dyaw in (np.arange(-90.0, 90.0, 2.0) if connected else np.arange(-yaw_search_deg, yaw_search_deg + 0.1, 1.0)):
            a = math.radians(y0 + dyaw)
            across = -dx * math.sin(a) + dy * math.cos(a)
            w = float(np.percentile(across, 99.5) - np.percentile(across, 0.5))
            if best is None or w < best[0]:
                best = (w, a)
        width, a = best
        along = dx * math.cos(a) + dy * math.sin(a)
        length = float(np.percentile(along, 99.5) - np.percentile(along, 0.5))
        across = -dx * math.sin(a) + dy * math.cos(a)
        ma = (np.percentile(along, 99.5) + np.percentile(along, 0.5)) / 2
        mc = (np.percentile(across, 99.5) + np.percentile(across, 0.5)) / 2
        centre = (float(ma * math.cos(a) - mc * math.sin(a)), float(ma * math.sin(a) + mc * math.cos(a)))
        b = 2 * step
        clipped = bool(np.any((pu[face] < b) | (pu[face] >= W - b) | (pv[face] < b) | (pv[face] >= H - b)))
        co = None
        z_face_at = lambda x, y: c[2] - (n[0] * (x - c[0]) + n[1] * (y - c[1])) / max(n[2], 1e-6)   # noqa: E731
        lift = z_face_at(tx, ty) - (hv.get("z_top", z_face_at(tx, ty)) + table_z)
        if hv.get("neighbour_pts") and lift > min_lift_m:
            npts = np.vstack(hv["neighbour_pts"])[::4]
            up, stay = 0, 0
            for x, y, _ in npts:
                zp = z_face_at(x, y)
                pr = self.model.world_to_pixel((x, y, zp))
                if pr is None:
                    continue
                u, v = int(round(pr[0])), int(round(pr[1]))
                if not (0 <= u < W and 0 <= v < H) or not np.isfinite(depth[v, u]) or depth[v, u] <= 0.03:
                    continue
                seen = self.model.pixels_to_world(u, v, depth[v, u])
                if abs(float(seen[2]) - zp) < 0.005:
                    up += 1
                elif float(seen[2]) < zp - 0.02:
                    stay += 1
            if up + stay >= 15:
                co = up >= (up + stay) / 3
        self.last_unit = HeldUnit(length_m=length, width_m=width, clipped=clipped, co_lifted=co, centre_dx=centre[0], centre_dy=centre[1],
                                  stray_face_pts=stray)
        return self.last_unit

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
