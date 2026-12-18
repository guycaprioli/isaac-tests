"""A Viam camera component model, isaac:camera:sim, that serves frames an Isaac Sim process
publishes to an exchange directory (viam-cam-pub-v1.py): colour.png, depth.png (16-bit mm) and
meta.json (intrinsics, camera pose). Attributes: "dir" (the camera's exchange folder),
optional "max_age_s" (a frame older than this is refused, default 5), optional "sensors" (a list
of "color" and/or "depth", default both, as on viam:camera:realsense; the real module's other
attributes, serial_number, width_px, height_px and align_color_depth, are accepted and ignored so
a RealSense stanza works here with only the model changed).

Drop-in for viam:camera:realsense (0.23.0): get_images returns source "color" as JPEG
(image/jpeg) and source "depth" as Viam raw depth (image/vnd.viam.dep: "DEPTHMAP", width and
height as big-endian uint64, then big-endian uint16 millimetres, the C++ SDK's encode_depth_map
layout); get_point_cloud builds a binary PCD with FIELDS x y z rgb (TYPE F F F U, metres, rgb
packed 0xRRGGBB) from depth, colour and intrinsics in the camera frame (x right, y down,
z forward); get_properties carries the intrinsics and supports_pcd.
"""
import asyncio, io, json, os, struct, time
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np
from PIL import Image

from viam.components.camera import Camera
from viam.media.video import CameraMimeType, NamedImage, ViamImage
from viam.module.module import Module
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName, ResponseMetadata
from viam.proto.component.camera import DistortionParameters, GetPropertiesResponse, IntrinsicParameters
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.utils import struct_to_dict


class SimCamera(Camera, EasyResource):
    MODEL = "isaac:camera:sim"

    def __init__(self, name: str):
        super().__init__(name)
        self.dir = ""
        self.max_age_s = 5.0
        self.sensors = ["color", "depth"]
        self.served = 0

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        self = cls(config.name)
        self.reconfigure(config, dependencies)
        return self

    @classmethod
    def validate_config(cls, config: ComponentConfig) -> Sequence[str]:
        attrs = struct_to_dict(config.attributes)
        if not attrs.get("dir"):
            raise ValueError("isaac:camera:sim needs a 'dir' attribute: the camera's exchange folder")
        return []

    def reconfigure(self, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]):
        attrs = struct_to_dict(config.attributes)
        self.dir = os.path.expanduser(str(attrs["dir"]))
        self.max_age_s = float(attrs.get("max_age_s", 5.0))
        sensors = attrs.get("sensors") or ["color", "depth"]
        if not isinstance(sensors, list) or not set(sensors) <= {"color", "depth"} or not sensors:
            raise ValueError("isaac:camera:sim: 'sensors' must be a list of \"color\" and/or \"depth\"")
        self.sensors = [str(s) for s in sensors]

    # ----- the exchange -----------------------------------------------------
    def _meta(self) -> Dict[str, Any]:
        with open(os.path.join(self.dir, "meta.json")) as fh:
            meta = json.load(fh)
        age = time.time() - float(meta.get("time", 0))
        if age > self.max_age_s:
            raise RuntimeError(f"{self.name}: last frame is {age:.1f} s old; is the Isaac publisher running?")
        return meta

    def _colour_rgb(self) -> Image.Image:
        return Image.open(os.path.join(self.dir, "colour.png")).convert("RGB")

    def _colour_jpeg(self) -> bytes:
        # The real module encodes with turbojpeg at quality 75, 4:2:0.
        buf = io.BytesIO()
        self._colour_rgb().save(buf, format="JPEG", quality=75, subsampling=2)
        return buf.getvalue()

    def _depth_mm(self) -> np.ndarray:
        return np.array(Image.open(os.path.join(self.dir, "depth.png")), dtype=np.uint16)

    # ----- the camera API ------------------------------------------------------
    async def get_images(self, *, filter_source_names: Optional[Sequence[str]] = None, extra=None, timeout=None,
                         **kwargs) -> Tuple[Sequence[NamedImage], ResponseMetadata]:
        meta = self._meta()
        out: List[NamedImage] = []
        # As on the real module: a source is returned only if it is in `sensors` and in the filter.
        want = set(self.sensors) & set(filter_source_names or self.sensors)
        if "color" in want:
            out.append(NamedImage("color", self._colour_jpeg(), CameraMimeType.JPEG))
        if "depth" in want:
            d = self._depth_mm()
            h, w = d.shape
            raw = b"DEPTHMAP" + struct.pack(">QQ", w, h) + d.astype(">u2").tobytes()
            out.append(NamedImage("depth", raw, CameraMimeType.VIAM_RAW_DEPTH))
        self.served += 1
        md = ResponseMetadata()
        md.captured_at.FromNanoseconds(int(float(meta["time"]) * 1e9))
        return out, md

    async def get_point_cloud(self, *, extra=None, timeout=None, **kwargs) -> Tuple[bytes, str]:
        meta = self._meta()
        d = self._depth_mm().astype(np.float32) / 1000.0
        h, w = d.shape
        step = int((extra or {}).get("step", 2))          # every 2nd pixel: 230k points at 1280x720
        v, u = np.mgrid[0:h:step, 0:w:step]
        z = d[::step, ::step]
        ok = (z > 0.01) & (z < 10.0)
        x = (u[ok] - meta["cx"]) / meta["fx"] * z[ok]
        y = (v[ok] - meta["cy"]) / meta["fy"] * z[ok]
        # Same layout as viam:camera:realsense: x y z as float32 metres, rgb as uint32 0xRRGGBB
        # (16 bytes per point, little-endian), colour taken at the same pixel.
        rgb = np.asarray(self._colour_rgb(), dtype=np.uint32)[::step, ::step][ok]
        packed = (rgb[:, 0] << 16) | (rgb[:, 1] << 8) | rgb[:, 2]
        pts = np.empty(len(packed), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<u4")])
        pts["x"], pts["y"], pts["z"], pts["rgb"] = x, y, z[ok], packed
        header = (f"VERSION .7\nFIELDS x y z rgb\nSIZE 4 4 4 4\nTYPE F F F U\nCOUNT 1 1 1 1\nWIDTH {len(pts)}\n"
                  f"HEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(pts)}\nDATA binary\n").encode()
        self.served += 1
        return header + pts.tobytes(), CameraMimeType.PCD

    async def get_properties(self, *, timeout=None, **kwargs) -> GetPropertiesResponse:
        meta = self._meta()
        return GetPropertiesResponse(
            supports_pcd=True,
            intrinsic_parameters=IntrinsicParameters(width_px=int(meta["width"]), height_px=int(meta["height"]),
                                                     focal_x_px=float(meta["fx"]), focal_y_px=float(meta["fy"]),
                                                     center_x_px=float(meta["cx"]), center_y_px=float(meta["cy"])),
            distortion_parameters=DistortionParameters(model="", parameters=[]),
            mime_types=[CameraMimeType.JPEG, CameraMimeType.VIAM_RAW_DEPTH, CameraMimeType.PCD])

    async def do_command(self, command: Mapping[str, Any], *, timeout=None, **kwargs) -> Mapping[str, Any]:
        if "meta" in command:
            return self._meta()
        if "served" in command:
            return {"served": self.served}
        return {}


if __name__ == "__main__":
    asyncio.run(Module.run_from_registry())
