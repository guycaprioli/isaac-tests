"""Check the real RealSense cameras as mounted: for every camera, the USB link, the mode it will
stream, and from one depth frame the surface it looks at: height above it, the camera's roll and
pitch from the plane normal, the pixels per millimetre at that height, and depth validity. Run it
after mounting a camera on the boom and again after moving it. ~/env_viam/bin/python camera-check-v1.py
(holds ~/.cell-locks/camera while streaming). MODE=1280x720@6 (default on USB 2; 1280x720@15 or @30
on USB 3) SAVE=1 writes frames under data/real/check/<serial>/.
"""
import os, sys, time, json, math
import numpy as np
import pyrealsense2 as rs

MODE = os.environ.get("MODE", "")
SAVE = os.environ.get("SAVE", "0") == "1"
LOCK = os.path.expanduser("~/.cell-locks/camera")


def take_lock():
    for _ in range(240):
        try:
            os.mkdir(LOCK); open(os.path.join(LOCK, "owner"), "w").write(f"camera-check-v1 {time.strftime('%FT%T')}\n"); return
        except FileExistsError:
            time.sleep(30)
    raise SystemExit("camera lock held for two hours; giving up")


def plane_from_depth(z_m, fx, fy, cx, cy):
    h, w = z_m.shape
    v, u = np.mgrid[0:h:4, 0:w:4]; z = z_m[::4, ::4]
    ok = (z > 0.2) & (z < 4.0)
    x = (u[ok] - cx) / fx * z[ok]; y = (v[ok] - cy) / fy * z[ok]; zz = z[ok]
    P = np.stack([x, y, zz], 1)
    # RANSAC plane: the dominant surface (table or floor)
    # The surface of interest is the table or floor: the farthest large plane roughly facing the
    # camera, not an amp or a desk top that happens to fill more pixels. Score planes by size among
    # those within 25 deg of facing the camera, then prefer the farthest of the big ones.
    rng = np.random.default_rng(0); planes = []
    for _ in range(300):
        s = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0]); nn = np.linalg.norm(n)
        if nn < 1e-9: continue
        n /= nn; d = -n @ s[0]
        if n[2] > 0: n, d = -n, -d
        if abs(n[2]) < math.cos(math.radians(25)): continue
        inl = np.abs(P @ n + d) < 0.01
        planes.append((inl.sum(), abs(d), n, d, inl))
    big = max(c for c, *_ in planes)
    cand = [pl for pl in planes if pl[0] >= 0.5 * big]           # the large planes
    cand.sort(key=lambda pl: -pl[1])                              # farthest first
    _, _, n, d, inl = cand[0]
    Q = P[inl]; c = Q.mean(0); U, S, Vt = np.linalg.svd(Q - c); n = Vt[2]
    if n[2] > 0: n = -n                       # normal toward the camera (camera looks along +z)
    dist = abs(n @ c)                          # height of the camera above the plane along the normal
    tilt = math.degrees(math.acos(min(1.0, abs(n[2]))))
    roll = math.degrees(math.atan2(n[0], -n[2])); pitch = math.degrees(math.atan2(n[1], -n[2]))
    resid = np.std(Q @ n + (-n @ c)) * 1000
    return dist, tilt, roll, pitch, resid, inl.mean()


ctx = rs.context(); devs = list(ctx.query_devices())
ONLY = [v for v in os.environ.get("SERIALS", "").split(",") if v]     # SERIALS=a,b checks only those cameras
if ONLY:
    devs = [d for d in devs if d.get_info(rs.camera_info.serial_number) in ONLY]
print(f"RESULT {len(devs)} RealSense camera(s)", flush=True)
take_lock()
try:
    for dev in devs:
        serial = dev.get_info(rs.camera_info.serial_number); usb = dev.get_info(rs.camera_info.usb_type_descriptor)
        fw = dev.get_info(rs.camera_info.firmware_version); name = dev.get_info(rs.camera_info.name)
        if MODE:
            wh, fps = MODE.split("@"); w, h = (int(v) for v in wh.split("x")); fps = int(fps)
        else:
            # pick from what this camera offers (a D405 has other modes than a D435): the largest colour
            # frame up to 1280 x 720 that depth also offers, at the lowest fps on USB 2 or 15 on USB 3
            modes = {}
            for sensor in dev.query_sensors():
                for pr in sensor.get_stream_profiles():
                    if pr.is_video_stream_profile() and pr.stream_type() in (rs.stream.color, rs.stream.depth):
                        vp = pr.as_video_stream_profile()
                        modes.setdefault((vp.width(), vp.height()), {}).setdefault(pr.stream_type(), set()).add(pr.fps())
            cands = [(wh, fs) for wh, fs in modes.items() if rs.stream.color in fs and rs.stream.depth in fs and wh[0] <= 1280]
            cands.sort(key=lambda t: -t[0][0] * t[0][1])
            (w, h), fs = cands[0]
            common = sorted(fs[rs.stream.color] & fs[rs.stream.depth]) or [min(fs[rs.stream.depth])]
            fps = common[0] if usb.startswith("2") else (15 if 15 in common else common[-1])
        pipe = rs.pipeline(); cfg = rs.config(); cfg.enable_device(serial)
        cfg.enable_stream(rs.stream.color, w, h, rs.format.rgb8, fps); cfg.enable_stream(rs.stream.depth, w, h, rs.format.z16, fps)
        try:
            prof = pipe.start(cfg)
        except Exception as exc:
            busy = "busy" in str(exc).lower()
            print(f"RESULT {serial}: {name} fw {fw} USB {usb}: cannot start {w}x{h}@{fps}: {str(exc)[:100]}"
                  + (" (another process holds this camera: a viam-server with the RealSense module, or a capture; stop it or wait)" if busy else ""), flush=True); continue
        align = rs.align(rs.stream.color); t0 = time.time(); n = 0
        while time.time() - t0 < 3:
            fs = pipe.wait_for_frames(10000); n += 1
        fs = align.process(fs)
        c = np.asanyarray(fs.get_color_frame().get_data()); z = np.asanyarray(fs.get_depth_frame().get_data()).astype(float) * prof.get_device().first_depth_sensor().get_depth_scale()
        intr = fs.get_color_frame().profile.as_video_stream_profile().get_intrinsics()
        dist, tilt, roll, pitch, resid, frac = plane_from_depth(z, intr.fx, intr.fy, intr.ppx, intr.ppy)
        px_per_mm = intr.fx / (dist * 1000)
        print(f"RESULT {serial}: {name} fw {fw} USB {usb}, {w}x{h}@{fps} ({n / 3:.1f} fps seen); surface {dist * 1000:.0f} mm below the camera, "
              f"tilt {tilt:.1f} deg (roll {roll:+.1f}, pitch {pitch:+.1f}), plane residual {resid:.1f} mm over {100 * frac:.0f}% of pixels; "
              f"{px_per_mm:.2f} px/mm (a 150 mm phone = {150 * px_per_mm:.0f} px); depth valid {100 * (z > 0).mean():.0f}%; colour mean {c.mean():.0f}", flush=True)
        if SAVE:
            from PIL import Image
            out = f"data/real/check/{serial}"; os.makedirs(out, exist_ok=True)
            Image.fromarray(c).save(f"{out}/colour.png"); Image.fromarray((z * 1000).clip(0, 65535).astype(np.uint16)).save(f"{out}/depth.png")
            json.dump({"serial": serial, "fw": fw, "usb": usb, "mode": [w, h, fps], "fx": intr.fx, "fy": intr.fy, "cx": intr.ppx, "cy": intr.ppy,
                       "height_mm": dist * 1000, "tilt_deg": tilt, "roll_deg": roll, "pitch_deg": pitch, "time": time.time()}, open(f"{out}/meta.json", "w"), indent=1)
        pipe.stop()
finally:
    import shutil; shutil.rmtree(LOCK, ignore_errors=True)
print("RESULT done.", flush=True)
