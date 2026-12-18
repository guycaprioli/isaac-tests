"""First frames from a real RealSense through viam-server's realsense module (docs/camera-day.md
step 4.5 and 6.1, before the table checks of viam-cam-v1.py): for each camera named, read
get_properties (the colour intrinsics and distortion, saved as calib/<serial>-intrinsics.json
when SAVE_DIR is set), fetch get_images (colour JPEG, depth as Viam's raw depth map), report
sizes, value ranges and timing, and save one colour and one depth PNG. Run with ~/env_viam.

    VIAM_ADDR=127.0.0.1:8081 CAMS=cam1 SAVE_DIR=results/area-6-hardware ~/env_viam/bin/python viam-realsense-v1.py
Environment: VIAM_ADDR (default 127.0.0.1:8080), CAMS (comma list, default cam1,cam2), SAVE_DIR
(where the PNGs and the intrinsics JSON go; default none), N_FRAMES (timing loop, default 5).
"""
import asyncio
import io
import json
import os
import struct
import time

import numpy as np
from PIL import Image
from viam.components.camera import Camera
from viam.robot.client import RobotClient
from viam.rpc.dial import DialOptions

ADDR = os.environ.get("VIAM_ADDR", "127.0.0.1:8080")
CAMS = [c for c in os.environ.get("CAMS", "cam1,cam2").split(",") if c]
SAVE_DIR = os.environ.get("SAVE_DIR")
N_FRAMES = int(os.environ.get("N_FRAMES", "5"))


def say(msg):
    print("RESULT " + msg, flush=True)


def parse_depth(raw: bytes):
    """Viam raw depth: b'DEPTHMAP', width and height as big-endian uint64, then big-endian uint16 mm."""
    assert raw[:8] == b"DEPTHMAP", raw[:12]
    w, h = struct.unpack(">QQ", raw[8:24])
    return np.frombuffer(raw[24:24 + w * h * 2], dtype=">u2").reshape(h, w).astype(np.uint16)


async def probe(robot, name):
    cam = Camera.from_robot(robot, name)
    t = time.perf_counter()
    props = await cam.get_properties()
    t_props = (time.perf_counter() - t) * 1000
    K = props.intrinsic_parameters
    D = props.distortion_parameters
    intr = {"width": K.width_px, "height": K.height_px, "fx": K.focal_x_px, "fy": K.focal_y_px, "ppx": K.center_x_px, "ppy": K.center_y_px,
            "model": D.model, "coeffs": list(D.parameters), "supports_pcd": props.supports_pcd,
            "mime_types": list(getattr(props, "mime_types", []) or []), "frame_rate": getattr(props, "frame_rate", None)}
    say(f"{name} get_properties ({t_props:.0f} ms): {K.width_px}x{K.height_px}, fx {K.focal_x_px:.2f} fy {K.focal_y_px:.2f}, "
        f"pp ({K.center_x_px:.2f}, {K.center_y_px:.2f}), distortion {D.model!r} {[round(v, 5) for v in D.parameters]}, "
        f"pcd {props.supports_pcd}, frame rate {intr['frame_rate']}")
    hfov = 2 * np.degrees(np.arctan((K.width_px / 2) / K.focal_x_px)) if K.focal_x_px else float("nan")
    say(f"{name} horizontal field of view from fx: {hfov:.2f} deg (D435 colour design 69.4 at 1280 px: fx 924)")
    if SAVE_DIR:
        os.makedirs(SAVE_DIR, exist_ok=True)
        serial = os.environ.get(f"SERIAL_{name}", os.environ.get("SERIAL", name))
        p = os.path.join(SAVE_DIR, f"{serial}-intrinsics.json")
        json.dump(intr, open(p, "w"), indent=1)
        say(f"{name} intrinsics written to {p}")
    times = []
    imgs = meta = None
    for i in range(N_FRAMES):
        t = time.perf_counter()
        imgs, meta = await cam.get_images()
        times.append((time.perf_counter() - t) * 1000)
    say(f"{name} get_images x{N_FRAMES}: {min(times):.0f} to {max(times):.0f} ms, median {float(np.median(times)):.0f} ms; "
        f"sources {[(im.name, str(im.mime_type), len(im.data)) for im in imgs]}")
    for im in imgs:
        mt = str(im.mime_type)
        if "jpeg" in mt or "png" in mt:
            pil = Image.open(io.BytesIO(im.data))
            arr = np.asarray(pil.convert("RGB"))
            grey = arr.mean(axis=2)
            say(f"{name} {im.name}: {pil.size[0]}x{pil.size[1]} {pil.mode}, mean {grey.mean():.1f}, std {grey.std():.1f}, "
                f"pixels at 255 {(arr.max(axis=2) == 255).mean() * 100:.2f} percent")
            if SAVE_DIR:
                pil.save(os.path.join(SAVE_DIR, f"{name}-color.png"))
        elif "dep" in mt or im.data[:8] == b"DEPTHMAP":
            d = parse_depth(im.data)
            valid = d[d > 0]
            say(f"{name} {im.name}: {d.shape[1]}x{d.shape[0]} uint16 mm, holes {(d == 0).mean() * 100:.1f} percent, "
                f"range {valid.min() if valid.size else 0} to {valid.max() if valid.size else 0} mm, median {int(np.median(valid)) if valid.size else 0} mm")
            if SAVE_DIR:
                Image.fromarray(d).save(os.path.join(SAVE_DIR, f"{name}-depth.png"))
        else:
            say(f"{name} {im.name}: {mt}, {len(im.data)} bytes (not decoded)")
    if props.supports_pcd:
        try:
            t = time.perf_counter()
            pcd, mime = await cam.get_point_cloud()
            say(f"{name} get_point_cloud: {len(pcd)} bytes {mime} in {(time.perf_counter() - t) * 1000:.0f} ms")
        except Exception as exc:
            say(f"{name} get_point_cloud failed: {exc}")


async def main():
    opts = RobotClient.Options(dial_options=DialOptions(insecure=True, disable_webrtc=True, timeout=10), refresh_interval=0)
    robot = await RobotClient.at_address(ADDR, opts)
    try:
        names = [f"{n.subtype}/{n.name}" for n in robot.resource_names]
        say(f"{ADDR} resources: {names}")
        for name in CAMS:
            if f"camera/{name}" not in names:
                say(f"{name}: not in the machine's resources (not built: no device, wrong serial or mode)")
                continue
            try:
                await probe(robot, name)
            except Exception as exc:
                say(f"{name} failed: {type(exc).__name__}: {str(exc)[:300]}")
    finally:
        await robot.close()
    say("done.")


if __name__ == "__main__":
    asyncio.run(main())
