"""Viam vision service probe: the Phase 3 detector behind isaac:vision:yolo on the sim cameras.
Detections from cam1 and wrist are matched (IoU 0.5) to the truth boxes the publisher attaches
to each frame; object point clouds are put into the world through the camera pose and compared
with the truth phone positions and face heights. ~/env_viam/bin/python viam-vision-v1.py"""
import asyncio, time, math
import numpy as np
from viam.robot.client import RobotClient
from viam.rpc.dial import DialOptions
from viam.components.camera import Camera
from viam.services.vision import VisionClient


def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0


def parse_pcd(data: bytes):
    """Binary PCD -> (n, 3) float32 xyz through the header, so x y z and x y z rgb layouts both parse."""
    head, _, body = data.partition(b"DATA binary\n")
    h = dict(l.split(None, 1) for l in head.decode().splitlines() if " " in l)
    fields, sizes, types = h["FIELDS"].split(), h["SIZE"].split(), h["TYPE"].split()
    n = int(h["POINTS"])
    dtype = np.dtype([(f, f"<{ {'F': 'f', 'U': 'u', 'I': 'i'}[t] }{s}") for f, s, t in zip(fields, sizes, types)])
    pts = np.frombuffer(body, dtype=dtype, count=n)
    return np.stack([pts["x"], pts["y"], pts["z"]], axis=1).astype(np.float32)


async def main():
    opts = RobotClient.Options(dial_options=DialOptions(insecure=True, disable_webrtc=True), refresh_interval=0)
    robot = await RobotClient.at_address("127.0.0.1:8080", opts)
    print(f"RESULT resources: {sorted(f'{n.subtype}/{n.name}' for n in robot.resource_names)}", flush=True)
    for cam_name, svc_name in (("cam1", "yolo"), ("wrist", "yolo-wrist")):
        cam = Camera.from_robot(robot, cam_name)
        vis = VisionClient.from_robot(robot, svc_name)
        props = await vis.get_properties()
        meta = await cam.do_command({"meta": True})
        truth = meta.get("truth", [])
        t = time.perf_counter(); dets = await vis.get_detections_from_camera(cam_name); t_det = (time.perf_counter() - t) * 1000
        ts = []
        for _ in range(5):
            t = time.perf_counter(); await vis.get_detections_from_camera(cam_name); ts.append((time.perf_counter() - t) * 1000)
        boxes = [(d.x_min, d.y_min, d.x_max, d.y_max, d.class_name, d.confidence) for d in dets]
        found = right = 0; unmatched = len(boxes)
        for tr in truth:
            best = max(boxes, key=lambda b: iou(b[:4], tr["box"]), default=None)
            if best is not None and iou(best[:4], tr["box"]) >= 0.5:
                found += 1; unmatched -= 1
                right += int(best[4] == tr["model"])
        uncovered = [tr for tr in truth if not tr["covered"]]
        unc_found = sum(1 for tr in uncovered if any(iou(b[:4], tr["box"]) >= 0.5 for b in boxes))
        print(f"RESULT {svc_name} on {cam_name}: detections supported {props.detections_supported}, point clouds {props.object_point_clouds_supported}; "
              f"{len(dets)} detections in {t_det:.0f} ms first, {sorted(ts)[2]:.0f} ms median after; truth {len(truth)} phones: "
              f"{found} found (IoU 0.5), model right {right}, uncovered {unc_found} of {len(uncovered)}, extra boxes {max(0, unmatched)}", flush=True)
        t = time.perf_counter(); objs = await vis.get_object_point_clouds(cam_name); t_pc = (time.perf_counter() - t) * 1000
        M = np.array(meta["camera_world_usd_rowvector"]).reshape(4, 4)
        errs = []
        for o in objs:
            pts = parse_pcd(o.point_cloud)
            p_usd = np.stack([pts[:, 0], -pts[:, 1], -pts[:, 2], np.ones(len(pts))], axis=1)
            world = p_usd @ M
            c = world[:, :3].mean(axis=0); top = np.percentile(world[:, 2], 90)
            label = o.geometries.geometries[0].label if o.geometries.geometries else "?"
            near = min(truth, key=lambda tr: math.hypot(tr["x"] - c[0], tr["y"] - c[1]), default=None)
            if near is not None:
                errs.append((math.hypot(near["x"] - c[0], near["y"] - c[1]) * 1000, (top - near["z_top"]) * 1000, len(pts), label, near["model"]))
        if errs:
            xy = [e[0] for e in errs]; dz = [e[1] for e in errs]
            print(f"RESULT {svc_name} object point clouds: {len(objs)} objects in {t_pc:.0f} ms, {int(np.median([e[2] for e in errs]))} points median; "
                  f"centroid to nearest truth phone {np.mean(xy):.1f} mm mean (max {np.max(xy):.1f}), top height error {np.mean(dz):+.1f} mm mean (sd {np.std(dz):.1f}); "
                  f"labels {[e[3] + '->' + e[4] for e in errs[:4]]}", flush=True)
        else:
            print(f"RESULT {svc_name} object point clouds: {len(objs)} objects in {t_pc:.0f} ms", flush=True)
    await robot.close()
    print("RESULT done.", flush=True)

asyncio.run(main())
