"""Drop-in check of the sim camera module against viam:camera:realsense's wire format (PLAN-v2
Area 5 step 4). Against a viam-server (VIAM_ADDR, default 127.0.0.1:8080) that serves
  cam1        isaac:camera:sim, sensors color and depth
  cam1-depth  isaac:camera:sim on the same exchange folder, sensors ["depth"]
  depth-crop  rdk:builtin:transform, source cam1-depth, one crop step
  color-crop  rdk:builtin:transform, source cam1, the same crop
it checks: the source names and mime types of get_images (color as image/jpeg, depth as
image/vnd.viam.dep); the raw depth decoded by the Viam Python SDK's own ViamImage.bytes_to_depth_array
against our parser; the depth decoded by viam-server's Go transform camera (crop keeps values, so
the crop must equal the source region exactly); the point cloud header (FIELDS x y z rgb) and its
rgb and z against the colour and depth images. ~/env_viam/bin/python viam-cam-v2.py"""
import asyncio, io, os, struct, time
import numpy as np
from PIL import Image
from viam.robot.client import RobotClient
from viam.rpc.dial import DialOptions
from viam.components.camera import Camera
from viam.media.video import CameraMimeType, ViamImage

CROP = dict(x_min_px=300, y_min_px=200, x_max_px=700, y_max_px=500)      # the crop in the configs


def parse_depth(raw: bytes):
    assert raw[:8] == b"DEPTHMAP", raw[:8]
    w, h = struct.unpack(">QQ", raw[8:24])
    return np.frombuffer(raw[24:24 + w * h * 2], dtype=">u2").reshape(h, w).astype(np.uint16)


def parse_pcd(data: bytes):
    head, _, body = data.partition(b"DATA binary\n")
    h = dict(l.split(None, 1) for l in head.decode().splitlines() if " " in l)
    fields, sizes, types = h["FIELDS"].split(), h["SIZE"].split(), h["TYPE"].split()
    dtype = np.dtype([(f, f"<{ {'F': 'f', 'U': 'u', 'I': 'i'}[t] }{s}") for f, s, t in zip(fields, sizes, types)])
    return h, np.frombuffer(body, dtype=dtype, count=int(h["POINTS"]))


def decode_any(img) -> np.ndarray:
    """Whatever a Viam camera hands back, as an array: raw depth -> uint16 (h, w), else PIL."""
    if img.mime_type == CameraMimeType.VIAM_RAW_DEPTH:
        return parse_depth(img.data)
    pil = Image.open(io.BytesIO(img.data))
    return np.array(pil)


async def main():
    opts = RobotClient.Options(dial_options=DialOptions(insecure=True, disable_webrtc=True), refresh_interval=0)
    robot = await RobotClient.at_address(os.environ.get("VIAM_ADDR", "127.0.0.1:8080"), opts)
    print(f"RESULT resources: {sorted(f'{n.subtype}/{n.name}' for n in robot.resource_names)}", flush=True)
    cam = Camera.from_robot(robot, "cam1")

    # 1. source names and mime types, as the real module serves them
    t = time.perf_counter(); imgs, md = await cam.get_images(); t_imgs = (time.perf_counter() - t) * 1000
    by_name = {i.name: i for i in imgs}
    print(f"RESULT cam1 get_images: {[(i.name, str(i.mime_type), len(i.data)) for i in imgs]} in {t_imgs:.0f} ms", flush=True)
    ok_names = set(by_name) == {"color", "depth"}
    ok_mimes = by_name["color"].mime_type == CameraMimeType.JPEG and by_name["depth"].mime_type == CameraMimeType.VIAM_RAW_DEPTH
    colour = np.array(Image.open(io.BytesIO(by_name["color"].data)).convert("RGB"))
    print(f"RESULT cam1 names {'ok' if ok_names else 'WRONG'}, mimes {'ok' if ok_mimes else 'WRONG'}; colour decodes to {colour.shape}", flush=True)
    only, _ = await cam.get_images(filter_source_names=["depth"])
    print(f"RESULT cam1 filter ['depth'] -> {[i.name for i in only]}", flush=True)

    # 2. the Python SDK's own decoder of image/vnd.viam.dep against our parser
    depth = parse_depth(by_name["depth"].data)
    t = time.perf_counter(); sdk_rows = ViamImage(by_name["depth"].data, CameraMimeType.VIAM_RAW_DEPTH).bytes_to_depth_array(); t_sdk = (time.perf_counter() - t) * 1000
    sdk = np.array(sdk_rows, dtype=np.uint16)
    print(f"RESULT SDK bytes_to_depth_array: shape {sdk.shape} vs ours {depth.shape}, identical {bool(sdk.shape == depth.shape and np.array_equal(sdk, depth))}, "
          f"{t_sdk:.0f} ms (pure Python); depth {depth[depth > 0].min()}..{depth.max()} mm", flush=True)

    # 3. viam-server's Go side: the transform camera decodes the depth, crops it, re-encodes it
    y0, y1, x0, x1 = CROP["y_min_px"], CROP["y_max_px"], CROP["x_min_px"], CROP["x_max_px"]
    for name, src, src_name in (("depth-crop", depth, "depth"), ("color-crop", colour, "color")):
        try:
            tc = Camera.from_robot(robot, name)
            t = time.perf_counter(); timgs, _ = await tc.get_images(); t_t = (time.perf_counter() - t) * 1000
            desc = [(i.name, str(i.mime_type), len(i.data)) for i in timgs]
            arr = decode_any(timgs[0])
            ref = src[y0:y1, x0:x1]
            if arr.shape[:2] == ref.shape[:2]:
                a, r = arr.astype(np.int64), ref.astype(np.int64)
                if a.ndim == 3 and a.shape[2] == 4: a = a[:, :, :3]
                note = ""
                if a.ndim == 3 and r.ndim == 2:
                    # RDK serves every transform output as JPEG (videoSource.Images -> MimeTypeJPEG); a
                    # DepthMap (Gray16) goes through Go's YCbCr encoder, so each pixel is about depth >> 8.
                    a, r, note = a.mean(axis=2).round().astype(np.int64), r >> 8, " (depth re-encoded as JPEG: compared with depth >> 8)"
                if a.ndim == 3 and r.ndim == 3: r = r[:, :, :a.shape[2]]
                d = np.abs(a - r)
                print(f"RESULT {name}: {desc} in {t_t:.0f} ms; decoded {arr.shape} {arr.dtype}; vs source {src_name}[{y0}:{y1}, {x0}:{x1}]: "
                      f"max |diff| {d.max()}, equal {100 * (d == 0).mean():.1f}% of values{note}", flush=True)
            else:
                print(f"RESULT {name}: {desc} in {t_t:.0f} ms; decoded {arr.shape} {arr.dtype}, expected {ref.shape} (crop size differs)", flush=True)
        except Exception as e:                                        # noqa: BLE001
            print(f"RESULT {name}: FAILED {type(e).__name__}: {str(e)[:300]}", flush=True)

    # 3b. viam-server's Go side projecting our depth bytes with our intrinsics: the transform camera's
    # NextPointCloud decodes the source image as a DepthMap and runs depthadapter.ToPointCloud with the
    # PinholeCameraIntrinsics taken from the source's get_properties. depth-id is a full-frame crop.
    props = await cam.get_properties(); K = props.intrinsic_parameters
    try:
        tid = Camera.from_robot(robot, "depth-id")
        t = time.perf_counter(); gpcd, gmime = await tid.get_point_cloud(); t_g = (time.perf_counter() - t) * 1000
        gh, gp = parse_pcd(gpcd)
        for scale, unit in ((1.0, "mm"), (1000.0, "m")):
            z = gp["z"] * scale
            if np.median(z) > 100:                                   # the scale that gives millimetres
                break
        u = np.rint(gp["x"] * scale / z * K.focal_x_px + K.center_x_px).astype(int)
        v = np.rint(gp["y"] * scale / z * K.focal_y_px + K.center_y_px).astype(int)
        inside = (u >= 0) & (u < depth.shape[1]) & (v >= 0) & (v < depth.shape[0])
        dz = np.abs(np.rint(z[inside]) - depth[v[inside], u[inside]].astype(float))
        print(f"RESULT depth-id Go point cloud: {gmime}, FIELDS '{gh['FIELDS']}' TYPE '{gh['TYPE']}', {len(gp)} points ({len(gpcd) / 1e6:.1f} MB) in {t_g:.0f} ms, "
              f"coordinates in {unit}; {100 * inside.mean():.1f}% reproject inside the image, z equal to the depth pixel (within 0.5 mm) for "
              f"{100 * (dz <= 0.5).mean():.1f}% of them, |dz| max {dz.max():.1f} mm; nonzero depth pixels {int((depth > 0).sum())}", flush=True)
    except Exception as e:                                            # noqa: BLE001
        print(f"RESULT depth-id Go point cloud: FAILED {type(e).__name__}: {str(e)[:300]}", flush=True)

    # 4. point cloud layout against the real module's (x y z rgb, F F F U)
    t = time.perf_counter(); pcd, mime = await cam.get_point_cloud(); t_pcd = (time.perf_counter() - t) * 1000
    h, pts = parse_pcd(pcd)
    print(f"RESULT cam1 point cloud: {mime}, FIELDS '{h['FIELDS']}' TYPE '{h['TYPE']}' SIZE '{h['SIZE']}', {len(pts)} points, {len(pcd) / 1e6:.1f} MB in {t_pcd:.0f} ms", flush=True)
    if "rgb" in pts.dtype.names:
        props = await cam.get_properties(); K = props.intrinsic_parameters
        u = np.rint(pts["x"] / pts["z"] * K.focal_x_px + K.center_x_px).astype(int).clip(0, depth.shape[1] - 1)
        v = np.rint(pts["y"] / pts["z"] * K.focal_y_px + K.center_y_px).astype(int).clip(0, depth.shape[0] - 1)
        z_mm = np.rint(pts["z"] * 1000).astype(int)
        dz = np.abs(z_mm - depth[v, u].astype(int))
        r, g, b = (pts["rgb"] >> 16) & 255, (pts["rgb"] >> 8) & 255, pts["rgb"] & 255
        drgb = np.abs(np.stack([r, g, b], 1).astype(int) - colour[v, u].astype(int)).max(1)
        print(f"RESULT cam1 point cloud vs images: z within 1 mm of the depth pixel for {100 * (dz <= 1).mean():.1f}% of points; "
              f"rgb within 8 of the JPEG colour for {100 * (drgb <= 8).mean():.1f}% (median |diff| {np.median(drgb):.0f}); "
              f"mime_types {[str(m) for m in props.mime_types]}", flush=True)
    await robot.close()
    print("RESULT done.", flush=True)

asyncio.run(main())
