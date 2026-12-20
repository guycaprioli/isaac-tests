import asyncio
import runpy
from types import MethodType, SimpleNamespace as NS
from unittest.mock import AsyncMock

import numpy as np


def test_combined_vision_response_uses_one_frame():
    service = runpy.run_path("viam/sim_vision/vision_yolo.py")["YoloVision"]
    intrinsics = NS(focal_x_px=200, focal_y_px=200, center_x_px=10, center_y_px=10)
    camera = NS(get_properties=AsyncMock(return_value=NS(intrinsic_parameters=intrinsics)))
    instance = NS(camera_name="cam1", camera=camera)
    instance._camera = MethodType(service._camera, instance)
    instance.get_object_point_clouds = MethodType(service.get_object_point_clouds, instance)
    depth = np.full((24, 24), 1000, np.uint16)
    depth[7:15, 7:15] = 920
    instance._frames = AsyncMock(side_effect=[
        ("first", depth, "image-first"),
        ("second", depth, "image-second"),
    ])
    instance._detect = lambda frame: [
        NS(x_min=2, x_max=20, y_min=2, y_max=20, class_name=frame, confidence=0.90)
    ]
    response = asyncio.run(service.capture_all_from_camera(
        instance, "cam1", return_image=True, return_detections=True,
        return_object_point_clouds=True,
    ))
    actual = (
        response.image,
        response.detections[0].class_name,
        response.objects[0].geometries.geometries[0].label.split()[0],
        instance._frames.await_count,
    )
    assert actual == ("image-first", "first", "first", 1)
