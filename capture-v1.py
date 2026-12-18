"""Capture aligned colour and depth from the real RealSense D435 into the lot layout of
docs/camera-day.md section 9 (the folders label-v1.py and phones-v3.py read). Runs in
~/env_viam (pyrealsense2, numpy, PIL; no cv2 there). Holds the camera lock
(~/.cell-locks/camera, cell/locks.py) for the whole call, because another session may be
testing the camera through Viam.

    python capture-v1.py --lot apple --arr 3 --lighting room          one pile capture
    python capture-v1.py --lot apple --arr 3 --lighting room --every 10 --count 6
                                                                      a series while someone shuffles
    python capture-v1.py --texture iphone_11 --face back              a texture capture
    python capture-v1.py --probe                                      a frame to stdout only (what is under the camera)

Folders (the date is today unless --date is given; --root defaults to <repo>/data/real, which
git ignores):
    pile:     <root>/<date>/<lot>/<arr>_<lighting>/cam1.png, cam1-depth.png, meta.json
    texture:  <root>/<date>/textures/<model>/<face>_<n>/cam1.png, cam1-depth.png, meta.json
cam1.png is the colour frame; cam1-depth.png is 16-bit PNG in millimetres aligned to the colour
frame (so the colour intrinsics in meta.json apply to both). meta.json carries the serial,
firmware, USB level, the mode streamed, the colour intrinsics (fx, fy, cx, cy, model,
coefficients), the depth scale, the exposure and gain reported, the time, and the lot brand,
arrangement and lighting (keys `lot_brand`, `arrangement`, `lighting`, `serials`,
`intrinsics` per camera, as cell.labelling reads them) or the model and face.

Mode: --width/--height/--fps ask for a mode; the default list tries 1280x720 at 6 (the best
depth mode on the camera's USB 2 link, results/hardware-log.md), then 848x480 at 6, then
640x480 at 15, and reports which one streamed. Exposure: the stream runs for --settle seconds
(auto-exposure needs a dozen frames) before --frames frames are taken; the colour is the last
frame, the depth the per-pixel median of the valid readings over the frames (holes left where
no frame had a value).
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from cell import locks  # noqa: E402

DEFAULT_ROOT = os.path.join(HERE, "data", "real")
MODES = [(1280, 720, 6), (848, 480, 6), (640, 480, 15), (640, 480, 30)]
CAM = "cam1"


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    what = ap.add_mutually_exclusive_group(required=True)
    what.add_argument("--lot", help="lot brand (apple, samsung, google, motorola, other, mixed) for a pile capture")
    what.add_argument("--texture", metavar="MODEL", help="model name for a texture capture (catalogue name or real_<n>)")
    what.add_argument("--probe", action="store_true", help="take one frame, print what the depth sees, save nothing")
    ap.add_argument("--arr", type=int, default=1, help="arrangement number of a pile capture")
    ap.add_argument("--lighting", default="room", help="lighting name of a pile capture (room, cover, bars, half)")
    ap.add_argument("--held-out", action="store_true", help="mark the lot held out (the mixed acceptance lot)")
    ap.add_argument("--face", choices=("screen", "back"), default="back", help="which face is up in a texture capture")
    ap.add_argument("--every", type=float, default=0.0, help="seconds between captures of a series (0: one capture)")
    ap.add_argument("--count", type=int, default=0, help="captures in a series (0: until Ctrl-C)")
    ap.add_argument("--root", default=DEFAULT_ROOT)
    ap.add_argument("--date", default=dt.date.today().isoformat())
    ap.add_argument("--cam", default=CAM, help="frame name (cam1 is the pile camera's name in the lot layout)")
    ap.add_argument("--serial", default=None, help="camera serial to open (default: the first D4xx found)")
    ap.add_argument("--width", type=int, default=0)
    ap.add_argument("--height", type=int, default=0)
    ap.add_argument("--fps", type=int, default=0)
    ap.add_argument("--settle", type=float, default=3.0, help="seconds of streaming before the first capture")
    ap.add_argument("--frames", type=int, default=5, help="frames per capture; depth is their per-pixel median")
    ap.add_argument("--no-lock", action="store_true", help="do not take the camera lock (tests only)")
    return ap.parse_args(argv)


# ----- the camera ----------------------------------------------------------------------

class Camera:
    """One D435 streaming colour and depth at a mode, depth aligned to colour."""

    def __init__(self, serial=None, modes=MODES):
        import pyrealsense2 as rs
        self.rs = rs
        self.ctx = rs.context()
        devs = [d for d in self.ctx.query_devices() if serial is None or d.get_info(rs.camera_info.serial_number) == serial]
        if not devs:
            raise RuntimeError("no RealSense device found" + (f" with serial {serial}" if serial else ""))
        self.dev = devs[0]
        info = rs.camera_info
        self.serial = self.dev.get_info(info.serial_number)
        self.firmware = self.dev.get_info(info.firmware_version)
        self.name = self.dev.get_info(info.name)
        self.usb = self.dev.get_info(info.usb_type_descriptor) if self.dev.supports(info.usb_type_descriptor) else "?"
        self.pipe = None
        self.mode = None
        self.modes = list(modes)

    def start(self):
        rs = self.rs
        last_err = None
        for w, h, fps in self.modes:
            cfg = rs.config()
            cfg.enable_device(self.serial)
            cfg.enable_stream(rs.stream.depth, w, h, rs.format.z16, fps)
            cfg.enable_stream(rs.stream.color, w, h, rs.format.rgb8, fps)
            pipe = rs.pipeline(self.ctx)
            try:
                profile = pipe.start(cfg)
            except Exception as e:                       # the mode is not offered on this link
                last_err = e
                continue
            self.pipe, self.profile, self.mode = pipe, profile, (w, h, fps)
            break
        if self.pipe is None:
            raise RuntimeError(f"no mode of {self.modes} started: {last_err}")
        self.align = rs.align(rs.stream.color)
        self.depth_scale = float(self.profile.get_device().first_depth_sensor().get_depth_scale())
        cs = self.profile.get_stream(rs.stream.color).as_video_stream_profile()
        i = cs.get_intrinsics()
        self.intrinsics = {"width": i.width, "height": i.height, "fx": i.fx, "fy": i.fy, "cx": i.ppx, "cy": i.ppy,
                           "model": str(i.model), "coeffs": [float(c) for c in i.coeffs]}
        ds = self.profile.get_stream(rs.stream.depth).as_video_stream_profile()
        d = ds.get_intrinsics()
        self.depth_intrinsics = {"width": d.width, "height": d.height, "fx": d.fx, "fy": d.fy, "cx": d.ppx, "cy": d.ppy}
        return self.mode

    def stop(self):
        if self.pipe is not None:
            self.pipe.stop()
            self.pipe = None

    def _frameset(self, timeout_ms=5000):
        return self.align.process(self.pipe.wait_for_frames(timeout_ms))

    def exposure(self):
        """Colour exposure (us) and gain, and the depth exposure, as the sensors report them."""
        rs = self.rs
        out = {}
        for s in self.dev.query_sensors():
            tag = "colour" if "RGB" in s.get_info(rs.camera_info.name) else "depth"
            for opt, key in ((rs.option.exposure, "exposure"), (rs.option.gain, "gain"), (rs.option.enable_auto_exposure, "auto")):
                try:
                    if s.supports(opt):
                        out[f"{tag}_{key}"] = float(s.get_option(opt))
                except Exception:
                    pass
        return out

    def settle(self, seconds):
        """Stream for `seconds`; returns the frames seen (the achieved rate is frames / seconds)."""
        t0 = time.time()
        n = 0
        while time.time() - t0 < seconds:
            self._frameset()
            n += 1
        return n

    def capture(self, frames=5):
        """(rgb uint8 HxWx3, depth_mm uint16 HxW, stats): colour of the last frame, depth the
        per-pixel median of the valid readings over `frames` aligned frames."""
        depths, rgb = [], None
        for _ in range(max(1, frames)):
            fs = self._frameset()
            d = fs.get_depth_frame()
            c = fs.get_color_frame()
            if not d or not c:
                continue
            depths.append(np.asanyarray(d.get_data()).astype(np.float32) * self.depth_scale * 1000.0)
            rgb = np.asanyarray(c.get_data()).copy()
        if rgb is None or not depths:
            raise RuntimeError("no aligned frame received")
        stack = np.stack(depths)
        valid = stack > 0
        masked = np.where(valid, stack, np.nan)
        with np.errstate(all="ignore"):
            med = np.nanmedian(masked, axis=0)
        depth = np.where(np.isfinite(med), np.round(med), 0).astype(np.uint16)
        stats = depth_stats(depth)
        stats["frames"] = len(depths)
        return rgb, depth, stats


def depth_stats(depth_mm):
    """Coverage and a few depths of a depth image in mm (what the camera is looking at)."""
    valid = depth_mm > 0
    h, w = depth_mm.shape
    cen = depth_mm[h // 2 - 20:h // 2 + 20, w // 2 - 20:w // 2 + 20]
    cen = cen[cen > 0]
    vals = depth_mm[valid]
    return {"coverage": float(valid.mean()),
            "centre_mm": float(np.median(cen)) if cen.size else None,
            "p10_mm": float(np.percentile(vals, 10)) if vals.size else None,
            "p50_mm": float(np.percentile(vals, 50)) if vals.size else None,
            "p90_mm": float(np.percentile(vals, 90)) if vals.size else None}


# ----- the folders ---------------------------------------------------------------------

def capture_dir(args, index=0):
    """The folder of one capture under the lot layout; a series numbers the arrangement up."""
    if args.texture:
        base = os.path.join(args.root, args.date, "textures", args.texture)
        n = 1
        while os.path.exists(os.path.join(base, f"{args.face}_{n}")):
            n += 1
        return os.path.join(base, f"{args.face}_{n}")
    return os.path.join(args.root, args.date, args.lot, f"{args.arr + index}_{args.lighting}")


def write_png(path, array):
    from PIL import Image
    img = Image.fromarray(array)
    img.save(path, optimize=False, compress_level=3)


def save_capture(folder, cam_name, camera, rgb, depth, stats, args, index=0):
    os.makedirs(folder, exist_ok=True)
    write_png(os.path.join(folder, f"{cam_name}.png"), rgb)
    write_png(os.path.join(folder, f"{cam_name}-depth.png"), depth)
    now = dt.datetime.now().astimezone()
    meta = {"kind": "texture" if args.texture else "pile",
            "serial": camera.serial, "firmware": camera.firmware, "device": camera.name, "usb": camera.usb,
            "serials": {cam_name: camera.serial},
            "mode": {"colour": list(camera.mode), "depth": list(camera.mode)},
            "intrinsics": {cam_name: camera.intrinsics}, "depth_intrinsics": {cam_name: camera.depth_intrinsics},
            "aligned_to": "colour", "depth_unit": "mm", "depth_scale": camera.depth_scale,
            "exposure": camera.exposure(), "depth": stats,
            "time": now.isoformat(timespec="seconds"), "epoch": time.time(),
            "settle_s": args.settle, "frames": args.frames, "script": "capture-v1.py"}
    if args.texture:
        meta.update({"model": args.texture, "face": args.face})
    else:
        meta.update({"lot_brand": args.lot, "arrangement": args.arr + index, "lighting": args.lighting, "held_out": bool(args.held_out)})
    with open(os.path.join(folder, "meta.json"), "w") as fh:
        json.dump(meta, fh, indent=1)
    return meta


def main(argv=None):
    args = parse_args(argv)
    modes = [(args.width, args.height, args.fps)] + MODES if args.width and args.height and args.fps else MODES
    lock = locks.hold("camera", "capture-v1") if not args.no_lock else _nolock()
    with lock:
        cam = Camera(args.serial, modes)
        w, h, fps = cam.start()
        try:
            print(f"RESULT camera: {cam.name} serial {cam.serial} firmware {cam.firmware} usb {cam.usb}; mode {w}x{h} at {fps} fps, "
                  f"depth scale {cam.depth_scale * 1000:.3f} mm; colour fx {cam.intrinsics['fx']:.1f} fy {cam.intrinsics['fy']:.1f} "
                  f"cx {cam.intrinsics['cx']:.1f} cy {cam.intrinsics['cy']:.1f}", flush=True)
            n = cam.settle(args.settle)
            print(f"RESULT settle: {n} frames in {args.settle:.1f} s ({n / max(args.settle, 1e-6):.1f} fps); exposure {cam.exposure()}", flush=True)
            count = 0
            while True:
                rgb, depth, stats = cam.capture(args.frames)
                line = (f"depth coverage {100 * stats['coverage']:.1f}%, centre {stats['centre_mm']} mm, "
                        f"p10/p50/p90 {stats['p10_mm']}/{stats['p50_mm']}/{stats['p90_mm']} mm over {stats['frames']} frames")
                if args.probe:
                    print(f"RESULT probe: {line}", flush=True)
                    break
                folder = capture_dir(args, count)
                save_capture(folder, args.cam, cam, rgb, depth, stats, args, count)
                print(f"RESULT capture {count + 1}: {os.path.relpath(folder, HERE)}: {line}", flush=True)
                count += 1
                if args.every <= 0 or (args.count and count >= args.count):
                    break
                time.sleep(args.every)
        except KeyboardInterrupt:
            print("RESULT series stopped", flush=True)
        finally:
            cam.stop()
    print("RESULT done.", flush=True)


class _nolock:
    def __enter__(self):
        return None

    def __exit__(self, *a):
        return False


if __name__ == "__main__":
    main()
