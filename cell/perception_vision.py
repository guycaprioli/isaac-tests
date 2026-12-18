"""Perception from camera images: the geometry half of the vision path.

The overhead camera locates: instance masks (for now the simulator's own
segmentation, standing in for a detector) plus the depth image give each
phone's centre, long-axis yaw, footprint and top height in the base frame
through the camera's intrinsics and pose. The wrist camera inspects: a plane
fitted to its depth image at the hover gives the face height and tilt the
pick needs. Both fill the same Detection records as GroundTruthPerception,
so the sorting loop does not change. What is still synthetic: the masks and
the model label come from the simulator; a detector and classifier replace
those two calls later.
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional

import numpy as np
from pxr import Gf, Usd, UsdGeom

from cell import geometry as G
from cell.perception import Detection, Perception


class CameraModel:
    """Pinhole model of a USD camera: 16:9 sensor, horizontal field of view, pose read from the stage."""

    def __init__(self, stage, path: str, hfov_deg: float, res=G.CAMERA_RES):
        self.stage, self.path = stage, path
        self.W, self.H = res
        self.f = (self.W / 2) / math.tan(math.radians(hfov_deg) / 2)
        self.cx, self.cy = (self.W - 1) / 2, (self.H - 1) / 2
        self._fixed_matrix: Optional[Gf.Matrix4d] = None

    @classmethod
    def from_matrix(cls, matrix: Gf.Matrix4d, hfov_deg: float, res=G.CAMERA_RES) -> "CameraModel":
        """The same model with a fixed camera-to-world matrix instead of a prim on a stage (tests,
        or a pose that came from somewhere other than USD)."""
        model = cls(None, None, hfov_deg, res)
        model._fixed_matrix = Gf.Matrix4d(matrix)
        return model

    def world_matrix(self) -> Gf.Matrix4d:
        if self._fixed_matrix is not None:
            return self._fixed_matrix
        return UsdGeom.Xformable(self.stage.GetPrimAtPath(self.path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())

    def world_to_pixel(self, xyz):
        """World point -> (u, v, depth along the optical axis); None if behind the camera."""
        M = self.world_matrix().GetInverse()
        pc = M.Transform(Gf.Vec3d(float(xyz[0]), float(xyz[1]), float(xyz[2])))
        depth = -pc[2]
        if depth <= 0:
            return None
        return self.cx + pc[0] / depth * self.f, self.cy - pc[1] / depth * self.f, depth

    def pixels_to_world(self, u, v, depth) -> np.ndarray:
        """Pixel columns u, rows v (row 0 at the top) and depth along the optical axis (m) to
        world points. USD cameras look down -Z with +Y up in the image."""
        u, v, depth = (np.asarray(a, dtype=float) for a in (u, v, depth))
        xc = (u - self.cx) / self.f * depth
        yc = -(v - self.cy) / self.f * depth
        zc = -depth
        M = self.world_matrix()
        pts = np.stack([xc, yc, zc, np.ones_like(xc)], axis=-1)
        Mn = np.array([[M[i][j] for j in range(4)] for i in range(4)])     # row-vector layout
        world = pts @ Mn
        return world[..., :3]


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
                 min_pixels: int = 150, table_z: float = 0.0):
        self.stage, self.rig, self.step = stage, rig, step
        self.cam_name = camera_name
        self.model = CameraModel(stage, rig_path(rig, camera_name), hfov_deg)
        self.min_pixels, self.table_z = min_pixels, table_z
        self.last_capture = None
        self.models_seen: Dict[str, str] = {}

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
        for sid, label in labels.items():
            if "/World/phones/" not in label:
                continue
            mask = ids == sid
            n = int(mask.sum())
            if n < self.min_pixels:
                continue
            v, u = np.nonzero(mask)
            pts = self.model.pixels_to_world(u, v, depth[mask])
            c_xy, yaw, length, width = mask_pose(pts[:, :2])
            # The visible top face is most of the mask: a plane through it, evaluated at the
            # footprint centre, gives the face height there (not the high corner of a tilted phone).
            hi = pts[pts[:, 2] >= np.percentile(pts[:, 2], 40)]
            centre_pts, normal = fit_plane(hi) if len(hi) >= 20 else (pts.mean(axis=0), np.array([0, 0, 1.0]))
            if abs(normal[2]) < 1e-6:
                normal = np.array([0, 0, 1.0])
            top = centre_pts[2] - (normal[0] * (c_xy[0] - centre_pts[0]) + normal[1] * (c_xy[1] - centre_pts[1])) / normal[2] - self.table_z
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, normal[2]))))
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
        return dets

    def _expected_pixels(self, top_z):
        cam_z = self.model.world_matrix().ExtractTranslation()[2]
        scale = self.model.f / max(cam_z - top_z, 0.1)                  # px per metre at that height
        return G.PHONE_SIZE[0] * G.PHONE_SIZE[1] * scale * scale

    def classify(self, det: Detection) -> Optional[str]:
        return det.model


class WristDepthRefiner:
    """At the hover over a phone, fit a plane to the wrist camera's central depth patch:
    face height and tilt at the pick point, in the base frame."""

    def __init__(self, stage, rig, step, camera_name="wrist", hfov_deg=G.D405_HFOV_DEG, patch_px: int = 120):
        self.rig, self.step, self.cam_name = rig, step, camera_name
        self.model = CameraModel(stage, rig_path(rig, camera_name), hfov_deg)
        self.patch = patch_px

    def refine(self, det: Detection, table_z: float = 0.0) -> Detection:
        """The wrist camera sits 60 mm off the tool axis, so the phone is not at the image
        centre: start from where the overhead estimate of its centre projects, fit the face
        plane there, then take every point on that plane within the phone's half-diagonal of
        the estimate for the centre, and read height and tilt from the plane."""
        data = self.rig.capture(self.step, [self.cam_name])[self.cam_name]
        depth = np.asarray(data["distance_to_image_plane"], dtype=float)
        H, W = depth.shape[:2]
        proj = self.model.world_to_pixel((det.x, det.y, det.z_top + table_z))
        if proj is None:
            return det
        pu, pv = int(round(proj[0])), int(round(proj[1]))
        r = self.patch // 2
        v, u = np.mgrid[max(0, pv - r):min(H, pv + r), max(0, pu - r):min(W, pu + r)]
        d = depth[v, u]
        good = np.isfinite(d) & (d > 0.05) & (d < 1.0)
        if good.sum() < 50:
            return det
        patch = self.model.pixels_to_world(u[good], v[good], d[good])
        # The tool stalk runs through this view and ends at the cup over the phone: anything well
        # above the overhead height estimate is tool or arm, not phone.
        expect = det.z_top + table_z
        patch = patch[np.abs(patch[:, 2] - expect) < 0.02]
        if len(patch) < 20:
            return det
        top = np.percentile(patch[:, 2], 85)
        seed = patch[patch[:, 2] > top - 0.004]
        if len(seed) < 20:
            return det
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
        if len(face) < 50:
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
        det.yaw_deg = float(yaw)
        z_at_centre = c[2] - (n[0] * (cx - c[0]) + n[1] * (cy - c[1])) / max(n[2], 1e-6)
        # Height and tilt come from the wrist; the centre only if the overhead estimate is
        # clearly wrong (the phone moved, or was partly hidden): the cup's shadow limits the
        # wrist centre to a few millimetres, the overhead on an uncovered phone is within one.
        if det.covered or math.hypot(cx - det.x, cy - det.y) > 0.010:
            det.x, det.y = cx, cy
        det.z_top = float(z_at_centre - table_z)
        det.tilt_deg = float(math.degrees(math.acos(max(-1.0, min(1.0, n[2])))))
        det.confidence = min(1.0, len(face) / 2000.0)
        return det


def rig_path(rig, name):
    return rig.paths[name]
