"""Viam camera module probe: fetch colour, depth and a point cloud from cam1 and wrist through the
Viam SDK, time them, and check the point cloud against the cell: in world coordinates the table
top is z = 0 and the phones sit 8 to 30 mm above it. Needs viam-server on cell-local-cameras.json
and viam-cam-pub-v1.py (or v2) publishing. ~/env_viam/bin/python viam-cam-v1.py
CAMS=cam1,wrist (default) names the cameras; CAMS=station fetches the station camera (v2 publisher
with STATION=1), which looks up from the table, so its world check finds no table points."""
import asyncio, io, os, struct, time, math
import numpy as np
from PIL import Image
from viam.robot.client import RobotClient
from viam.rpc.dial import DialOptions
from viam.components.camera import Camera


def parse_pcd(data: bytes):
    """Binary PCD -> (n, 3) float32 xyz, read through the header (FIELDS/SIZE/TYPE), so both the
    sim module's and viam:camera:realsense's layout (x y z rgb, TYPE F F F U) parse."""
    head, _, body = data.partition(b"DATA binary\n")
    h = dict(l.split(None, 1) for l in head.decode().splitlines() if " " in l)
    fields, sizes, types = h["FIELDS"].split(), h["SIZE"].split(), h["TYPE"].split()
    n = int(h["POINTS"])
    dtype = np.dtype([(f, f"<{ {'F': 'f', 'U': 'u', 'I': 'i'}[t] }{s}") for f, s, t in zip(fields, sizes, types)])
    pts = np.frombuffer(body, dtype=dtype, count=n)
    return np.stack([pts["x"], pts["y"], pts["z"]], axis=1).astype(np.float32)


def parse_depth(raw: bytes):
    assert raw[:8] == b"DEPTHMAP", raw[:8]
    w, h = struct.unpack(">QQ", raw[8:24])
    return np.frombuffer(raw[24:24 + w * h * 2], dtype=">u2").reshape(h, w)


async def main():
    opts = RobotClient.Options(dial_options=DialOptions(insecure=True, disable_webrtc=True), refresh_interval=0)
    robot = await RobotClient.at_address(os.environ.get("VIAM_ADDR", "127.0.0.1:8080"), opts)
    print(f"RESULT resources: {[f'{n.subtype}/{n.name}' for n in robot.resource_names]}", flush=True)
    for name in os.environ.get("CAMS", "cam1,wrist").split(","):
        cam = Camera.from_robot(robot, name)
        props = await cam.get_properties()
        K = props.intrinsic_parameters
        meta = await cam.do_command({"meta": True})
        t = time.perf_counter(); only, _ = await cam.get_images(filter_source_names=["color"]); t_img = (time.perf_counter() - t) * 1000
        pil = Image.open(io.BytesIO(only[0].data))
        t = time.perf_counter(); imgs, md = await cam.get_images(); t_imgs = (time.perf_counter() - t) * 1000
        depth = next(parse_depth(i.data) for i in imgs if i.name == "depth")
        t = time.perf_counter(); pcd, mime = await cam.get_point_cloud(); t_pcd = (time.perf_counter() - t) * 1000
        pts = parse_pcd(pcd)
        # camera frame (x right, y down, z forward) -> world through the USD camera matrix:
        # a USD camera looks down its -Z with +Y up, so (x, y, z)_cv = (x, -y, -z)_usd
        M = np.array(meta["camera_world_usd_rowvector"]).reshape(4, 4)        # row-vector layout
        p_usd = np.stack([pts[:, 0], -pts[:, 1], -pts[:, 2], np.ones(len(pts))], axis=1)
        world = p_usd @ M
        z = world[:, 2]
        table = z[np.abs(z) < 0.004]
        above = z[(z > 0.006) & (z < 0.05)]
        print(f"RESULT {name}: {K.width_px}x{K.height_px} f {K.focal_x_px:.1f}px; image {pil.size} {pil.mode} in {t_img:.0f} ms; "
              f"colour+depth in {t_imgs:.0f} ms (depth {depth.shape}, {depth[depth > 0].min()}..{depth.max()} mm); "
              f"point cloud {len(pts)} pts in {t_pcd:.0f} ms ({len(pcd) / 1e6:.1f} MB); frame age {time.time() - meta['time']:.2f} s", flush=True)
        if len(table):
            print(f"RESULT {name} world check: table points {len(table)} ({100 * len(table) / len(z):.0f}%) at z {table.mean() * 1000:+.1f} mm "
                  f"(sd {table.std() * 1000:.1f}); {len(above)} points 6 to 50 mm up (phones); z range {z.min() * 1000:.0f}..{z.max() * 1000:.0f} mm", flush=True)
        else:
            cam_pos = M[3, :3]
            print(f"RESULT {name} world check: no table points (camera at ({cam_pos[0] * 1000:.0f}, {cam_pos[1] * 1000:.0f}, {cam_pos[2] * 1000:.0f}) mm); "
                  f"{len(pts)} points, world z {np.percentile(z, 5) * 1000:.0f}..{np.percentile(z, 95) * 1000:.0f} mm (5th to 95th), "
                  f"depth {depth[depth > 0].min()}..{depth.max()} mm", flush=True)
        ts = []
        for _ in range(10):
            t = time.perf_counter(); await cam.get_images(filter_source_names=["color"]); ts.append((time.perf_counter() - t) * 1000)
        print(f"RESULT {name}: colour image median {sorted(ts)[5]:.0f} ms over 10 ({1000 / sorted(ts)[5]:.1f} per s)", flush=True)
    await robot.close()
    print("RESULT done.", flush=True)

asyncio.run(main())
