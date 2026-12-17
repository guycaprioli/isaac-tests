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

    def world_matrix(self) -> Gf.Matrix4d:
        return UsdGeom.Xformable(self.stage.GetPrimAtPath(self.path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())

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
            top = np.percentile(pts[:, 2], 90) - self.table_z           # the exposed top face
            face = pts[pts[:, 2] - self.table_z > top - 0.004]
            c_xy, yaw, length, width = mask_pose(pts[:, :2])
            centre_pts, normal = fit_plane(face) if len(face) >= 20 else (pts.mean(axis=0), np.array([0, 0, 1.0]))
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, normal[2]))))
            # A phone seen smaller than its footprint is partly hidden: something lies on it.
            expected = G.PHONE_SIZE[0] * G.PHONE_SIZE[1]
            covered = (length * width) < 0.75 * expected or n < 0.6 * self._expected_pixels(top)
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
        data = self.rig.capture(self.step, [self.cam_name])[self.cam_name]
        depth = np.asarray(data["distance_to_image_plane"], dtype=float)
        H, W = depth.shape[:2]
        r = self.patch // 2
        v, u = np.mgrid[H // 2 - r:H // 2 + r, W // 2 - r:W // 2 + r]
        d = depth[v, u]
        good = np.isfinite(d) & (d > 0.05) & (d < 1.0)
        pts = self.model.pixels_to_world(u[good], v[good], d[good])
        if len(pts) < 50:
            return det
        # keep the highest surface in the patch (the phone, not the table beside it)
        z = pts[:, 2]
        top = np.percentile(z, 90)
        face = pts[z > top - 0.004]
        c, n = fit_plane(face)
        det.z_top = float(c[2] - table_z + 0.0)
        det.tilt_deg = float(math.degrees(math.acos(max(-1.0, min(1.0, n[2])))))
        det.x, det.y = float(c[0]), float(c[1])
        det.confidence = min(1.0, len(face) / 2000.0)
        return det


def rig_path(rig, name):
    return rig.paths[name]
