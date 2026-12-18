"""A Viam vision service, isaac:vision:yolo, running the Phase 3 detector (an Ultralytics
YOLO checkpoint) on a Viam camera. Attributes: "camera_name" (a camera on the same machine,
declared as a dependency), "weights" (path to the .pt), "conf" (default 0.25), "imgsz"
(default 1280), "device" ("0" for the first GPU, "cpu"). Serves get_detections (on an image),
get_detections_from_camera, and get_object_point_clouds: for each detection the depth pixels
inside its box that stand above the box's own background (the table seen round the edge of the
box) become one point cloud in the camera frame (metres, x right, y down, z forward) with a box
geometry at its centroid in millimetres, labelled with the class. Runs under ~/env_gputest.
"""
import asyncio, io, struct, time
from typing import Any, List, Mapping, Optional, Sequence, Tuple

import numpy as np
from PIL import Image

from viam.components.camera import Camera
from viam.media.video import CameraMimeType, ViamImage
from viam.module.module import Module
from viam.proto.app.robot import ServiceConfig
from viam.proto.common import GeometriesInFrame, Geometry, PointCloudObject, Pose, RectangularPrism, ResourceName, Vector3
from viam.proto.service.vision import Classification, Detection, Detection3D, GetPropertiesResponse
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.services.vision import CaptureAllResult, Vision
from viam.utils import struct_to_dict


def decode_depth(raw: bytes) -> np.ndarray:
    """Viam raw depth (image/vnd.viam.dep) -> uint16 (H, W) in the units the camera used (mm here)."""
    assert raw[:8] == b"DEPTHMAP", raw[:8]
    w, h = struct.unpack(">QQ", raw[8:24])
    return np.frombuffer(raw[24:24 + w * h * 2], dtype=">u2").reshape(h, w).astype(np.uint16)


class YoloVision(Vision, EasyResource):
    MODEL = "isaac:vision:yolo"

    def __init__(self, name: str):
        super().__init__(name)
        self.camera_name = ""
        self.camera = None
        self.model = None
        self.conf, self.imgsz, self.device = 0.25, 1280, "0"
        self.calls = 0

    @classmethod
    def new(cls, config: ServiceConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        self = cls(config.name)
        self.reconfigure(config, dependencies)
        return self

    @classmethod
    def validate_config(cls, config: ServiceConfig) -> Tuple[Sequence[str], Sequence[str]]:
        attrs = struct_to_dict(config.attributes)
        for key in ("camera_name", "weights"):
            if not attrs.get(key):
                raise ValueError(f"isaac:vision:yolo needs '{key}'")
        return [str(attrs["camera_name"])], []

    def reconfigure(self, config: ServiceConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self.camera_name = str(attrs["camera_name"])
        self.camera = dependencies[Camera.get_resource_name(self.camera_name)]
        self.conf = float(attrs.get("conf", 0.25)); self.imgsz = int(attrs.get("imgsz", 1280))
        self.device = str(attrs.get("device", "0"))
        from ultralytics import YOLO
        import torch
        if self.device != "cpu" and not torch.cuda.is_available():
            self.device = "cpu"
        self.model = YOLO(str(attrs["weights"]))
        self.model.predict(np.zeros((64, 64, 3), dtype=np.uint8), imgsz=64, device=self.device, verbose=False)   # warm up

    # ----- helpers -------------------------------------------------------------
    def _detect(self, rgb: np.ndarray) -> List[Detection]:
        res = self.model.predict(rgb, imgsz=self.imgsz, conf=self.conf, device=self.device, verbose=False)[0]
        h, w = rgb.shape[:2]
        out = []
        for b, c, s in zip(res.boxes.xyxy.cpu().numpy(), res.boxes.cls.cpu().numpy(), res.boxes.conf.cpu().numpy()):
            x0, y0, x1, y1 = (float(v) for v in b)
            out.append(Detection(x_min=int(x0), y_min=int(y0), x_max=int(x1), y_max=int(y1), confidence=float(s),
                                 class_name=str(self.model.names[int(c)]),
                                 x_min_normalized=x0 / w, y_min_normalized=y0 / h, x_max_normalized=x1 / w, y_max_normalized=y1 / h))
        self.calls += 1
        return out

    async def _camera(self, name: Optional[str]):
        if not name or name == self.camera_name:
            return self.camera
        raise ValueError(f"camera {name!r} is not this service's camera ({self.camera_name}); configure another service for it")

    async def _frames(self, cam):
        imgs, _ = await cam.get_images(filter_source_names=["color", "depth"])
        colour = next(i for i in imgs if i.name == "color")
        depth = next((i for i in imgs if i.name == "depth"), None)
        rgb = np.array(Image.open(io.BytesIO(colour.data)).convert("RGB"))
        return rgb, (decode_depth(depth.data) if depth is not None else None), ViamImage(colour.data, colour.mime_type)

    # ----- the vision API ------------------------------------------------------
    async def get_detections(self, image: ViamImage, *, extra=None, timeout=None) -> List[Detection]:
        rgb = np.array(Image.open(io.BytesIO(image.data)).convert("RGB"))
        return self._detect(rgb)

    async def get_detections_from_camera(self, camera_name: str, *, extra=None, timeout=None) -> List[Detection]:
        cam = await self._camera(camera_name)
        rgb, _, _ = await self._frames(cam)
        return self._detect(rgb)

    async def get_object_point_clouds(self, camera_name: str, *, extra=None, timeout=None) -> List[PointCloudObject]:
        cam = await self._camera(camera_name)
        rgb, depth, _ = await self._frames(cam)
        if depth is None:
            return []
        props = await cam.get_properties()
        K = props.intrinsic_parameters
        dets = self._detect(rgb)
        objects = []
        for d in dets:
            x0, y0, x1, y1 = max(0, d.x_min), max(0, d.y_min), min(depth.shape[1], d.x_max + 1), min(depth.shape[0], d.y_max + 1)
            box = depth[y0:y1, x0:x1].astype(np.float32) / 1000.0
            if box.size < 20:
                continue
            ring = np.concatenate([box[0, :], box[-1, :], box[:, 0], box[:, -1]])
            ring = ring[ring > 0]
            background = float(np.median(ring)) if len(ring) else float(np.max(box))
            v, u = np.mgrid[y0:y1, x0:x1]
            keep = (box > 0.01) & (box < background - 0.004)
            if keep.sum() < 10:
                continue
            z = box[keep]
            x = (u[keep] - K.center_x_px) / K.focal_x_px * z
            y = (v[keep] - K.center_y_px) / K.focal_y_px * z
            pts = np.stack([x, y, z], axis=1).astype("<f4")
            header = (f"VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {len(pts)}\nHEIGHT 1\n"
                      f"VIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(pts)}\nDATA binary\n").encode()
            c = pts.mean(axis=0) * 1000.0
            dims = (pts.max(axis=0) - pts.min(axis=0)) * 1000.0
            geom = Geometry(center=Pose(x=float(c[0]), y=float(c[1]), z=float(c[2]), o_z=1.0),
                            box=RectangularPrism(dims_mm=Vector3(x=float(dims[0]), y=float(dims[1]), z=float(max(dims[2], 1.0)))),
                            label=f"{d.class_name} {d.confidence:.2f}")
            objects.append(PointCloudObject(point_cloud=header + pts.tobytes(),
                                            geometries=GeometriesInFrame(reference_frame=self.camera_name, geometries=[geom])))
        return objects

    async def capture_all_from_camera(self, camera_name: str, return_image: bool = False, return_classifications: bool = False,
                                      return_detections: bool = False, return_object_point_clouds: bool = False,
                                      return_detections_3d: bool = False, *, extra=None, timeout=None) -> CaptureAllResult:
        cam = await self._camera(camera_name)
        rgb, depth, img = await self._frames(cam)
        res = CaptureAllResult()
        if return_image:
            res.image = img
        if return_detections:
            res.detections = self._detect(rgb)
        if return_object_point_clouds:
            res.objects = await self.get_object_point_clouds(camera_name)
        return res

    async def get_classifications(self, image, count, *, extra=None, timeout=None) -> List[Classification]:
        raise NotImplementedError("isaac:vision:yolo is a detector")

    async def get_classifications_from_camera(self, camera_name, count, *, extra=None, timeout=None) -> List[Classification]:
        raise NotImplementedError("isaac:vision:yolo is a detector")

    async def get_detections_3d(self, camera_name, *, extra=None, timeout=None) -> List[Detection3D]:
        raise NotImplementedError("use get_object_point_clouds")

    async def get_properties(self, *, extra=None, timeout=None) -> GetPropertiesResponse:
        return GetPropertiesResponse(classifications_supported=False, detections_supported=True,
                                     object_point_clouds_supported=True, default_camera=self.camera_name, detections_3d_supported=False)

    async def do_command(self, command: Mapping[str, Any], *, timeout=None, **kwargs) -> Mapping[str, Any]:
        return {"calls": self.calls, "names": list(self.model.names.values()) if self.model else []}


if __name__ == "__main__":
    asyncio.run(Module.run_from_registry())
