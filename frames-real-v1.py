"""Live check of cell/frames_real.py against the RealSense cameras on agent1 (issue #135). Runs in ~/env_viam
(pyrealsense2 2.59.2) under the camera lock, which it does not take itself:

    scripts/with-camera-lock.sh frames-real-v1 ~/env_viam/bin/python frames-real-v1.py 2>&1 | tee logs/frames-real-v1.log

What it does, with RESULT lines:
1. Lists the connected RealSense devices (serial, name, firmware, USB, port) and checks them against the profile
   (default profiles/cell-profile-cameras-standin-v1.json): the V1 and V2 refusals on the real device list.
2. Per camera of the profile that is connected, alone: opens it through RealFrames as a probe (require_motion_end
   False: no arm moves, so the V15 motion gate is off and every frame's checks.motion_gate says so; allow_uncalibrated: no
   calibration file exists yet, so the model is the device's intrinsics with an identity pose; the calibration
   refusal is shown first), takes FRAMES frames, and reports the delivered frame rate (frame numbers over capture
   times), the call rate, the receipt latency (host time minus capture time), the module's own per-frame overhead
   (checks, crop, depth conversion and metadata), the stale gate on live frames (motion_ended(now), then a frame:
   how many queued frames were refused and how long after the motion end the accepted frame was captured), and
   writes the last frame's last_meta to logs/frames-real-v1-<name>-meta.json.
3. Manual exposure on each camera (EXPOSURE=1, default on): colour 10000 us / gain 64 and depth 8500 us / gain 16
   (the D405 shares one sensor: 8500 us / 16 for both), read back, and the frames' metadata exposure against the set
   value: this settles the colour exposure units (100 us steps on the D435's RGB sensor) from the device itself.
4. Depth filters (FILTERS=1, default on) on the first overhead camera: spatial + temporal + hole filling, to show the
   chain runs and is recorded; not a choice of filters (that is bench work, #147).
5. All cameras streaming at once (ALL=1, default on): delivered rate per camera over ALL_S seconds.
Environment: PROFILE, FRAMES (60), EXPOSURE, FILTERS, ALL, ALL_S (10).

    OFFLINE=1 python frames-real-v1.py        no camera, no lock: the module's per-frame overhead on the fake backend
                                              at the bench-day modes (D455 1280x800 cropped to 1280x720, D405 640x480),
                                              FRAMES frames each, against the time of the frame copy alone
"""
import json
import os
import statistics
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from cell import frames_real as F  # noqa: E402

PROFILE = os.environ.get("PROFILE", os.path.join(HERE, "profiles", "cell-profile-cameras-standin-v1.json"))
N = int(os.environ.get("FRAMES", "60"))
DO_EXPOSURE = os.environ.get("EXPOSURE", "1") == "1"
DO_FILTERS = os.environ.get("FILTERS", "1") == "1"
DO_ALL = os.environ.get("ALL", "1") == "1"
ALL_S = float(os.environ.get("ALL_S", "10"))
LOGS = os.path.join(HERE, "logs")


def say(msg):
    print("RESULT " + msg, flush=True)


def pct(xs, p):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(round(p / 100 * (len(xs) - 1))))]


def delivered_fps(metas):
    if len(metas) < 2:
        return float("nan")
    a, b = metas[0], metas[-1]
    dt = (b["colour_time_ns"] - a["colour_time_ns"]) / 1e9
    return (b["frame_number"] - a["frame_number"]) / dt if dt > 0 else float("nan")


def run_camera(spec, backend, devices, tag=""):
    f = F.RealFrames(spec, backend, F.DEFAULT_CALIB_DIR, flange_pose=(lambda: np.eye(4)) if spec.role == "wrist" else None,
                     allow_uncalibrated=True, devices=devices, require_motion_end=False)   # a probe: no arm (V15)
    t_open = time.perf_counter()
    f.open()
    say(f"{spec.name}{tag} {spec.serial}: opened in {time.perf_counter() - t_open:.2f} s (with {spec.warmup_frames} warm-up "
        f"frames), {f.info.get('name')}, fw {f.info.get('firmware')}, USB {f.info.get('usb')}, depth scale "
        f"{f.info.get('depth_scale')}, shared sensor {f.info.get('shared_sensor')}, intrinsics {json.dumps(f.info.get('intrinsics'))}")
    say(f"{spec.name}{tag} settings read back: {json.dumps(f.info.get('settings'))}")
    metas, calls = [], []
    try:
        for _ in range(N):
            t0 = time.perf_counter()
            f()
            calls.append((time.perf_counter() - t0) * 1000)
            metas.append(f.last_meta)
        lat = [m["latency_ms"] for m in metas]
        ck = list(f.check_ms)[-N:]
        say(f"{spec.name}{tag}: {N} frames, delivered {delivered_fps(metas):.2f} fps (frame numbers over capture times), "
            f"call median {statistics.median(calls):.1f} ms (p95 {pct(calls, 95):.1f}); receipt latency median "
            f"{statistics.median(lat):.1f} ms (min {min(lat):.1f}, p95 {pct(lat, 95):.1f}, max {max(lat):.1f}); module "
            f"overhead per frame median {statistics.median(ck):.2f} ms (p95 {pct(ck, 95):.2f}, max {max(ck):.2f}); "
            f"time domain {metas[-1]['time_domain']}; refusals {f.counts}")
        exp = [(m["colour"].get("exposure_us"), m["colour"].get("gain"), (m["depth"] or {}).get("exposure_us"),
                (m["depth"] or {}).get("gain")) for m in metas[-3:]]
        say(f"{spec.name}{tag}: last frames' metadata (colour exposure_us, gain, depth exposure_us, gain): {exp}")
        light = metas[-1]["light"]
        say(f"{spec.name}{tag}: light: saturated fraction {light['saturated_fraction']:.4f}, mean {light['mean']:.1f}")
        # the stale gate on live frames: everything queued before now must be refused
        gate = []
        for _ in range(10):
            time.sleep(0.2)                     # let the queue fill as it would during a motion
            t_end = time.time_ns()
            f.motion_ended(t_end)
            f()
            m = f.last_meta
            gate.append((m["checks"]["stale_retries"], (m["capture_time_ns"] - t_end) / 1e6))
        say(f"{spec.name}{tag}: stale gate, 10 x (motion_ended(now) after 0.2 s idle, then a frame): refused queued frames "
            f"per call {[g[0] for g in gate]}, accepted frame captured {[round(g[1], 1) for g in gate]} ms after the motion "
            f"end (all >= 0: {all(g[1] >= 0 for g in gate)})")
        f.motion_ended(None)
        f.not_before_ns = None
        path = os.path.join(LOGS, f"frames-real-v1-{spec.name}{tag.replace(' ', '-')}-meta.json")
        json.dump(metas[-1], open(path, "w"), indent=1)
        say(f"{spec.name}{tag}: last_meta -> {os.path.relpath(path, HERE)}")
        return metas[-1], f.counts
    finally:
        f.close()


def offline():
    import tempfile
    prof = F.load_profile(os.path.join(HERE, "profiles", "cell-profile-cameras-v1.json"))
    for name in ("cam1", "wrist", "station"):
        spec = F.CameraSpec(**{**prof.cameras[name].__dict__})
        spec.warmup_frames = 2
        src = F.fake_frame_source(spec.width, spec.height, depth=spec.depth)
        be = F.FakeBackend({spec.serial: {"name": "Intel RealSense " + spec.model, "usb": "3.2"}}, {spec.serial: src})
        f = F.RealFrames(spec, be, tempfile.mkdtemp(), flange_pose=lambda: np.eye(4), allow_uncalibrated=True)
        f.open()
        f.motion_ended(0)
        for _ in range(N):
            f()
        ck = list(f.check_ms)
        raw = src()
        t0 = time.perf_counter()
        for _ in range(N):
            raw.rgb.copy()
            if raw.depth is not None:
                raw.depth.copy()
        copy_ms = (time.perf_counter() - t0) * 1000 / N
        say(f"offline {name} {spec.width}x{spec.height}{' crop ' + str(spec.crop) if spec.crop else ''}"
            f"{' colour only' if not spec.depth else ''}: module overhead per frame median {statistics.median(ck):.2f} ms "
            f"(p95 {pct(ck, 95):.2f}, max {max(ck):.2f}) over {N} frames; a plain copy of the frame's arrays "
            f"{copy_ms:.2f} ms for scale; last_meta {len(json.dumps(f.last_meta))} bytes as JSON")


def main():
    if os.environ.get("OFFLINE") == "1":
        offline()
        return
    os.makedirs(LOGS, exist_ok=True)
    held = os.path.join(os.path.expanduser("~"), ".cell-locks", "camera", "owner")
    if not os.path.exists(held):
        raise SystemExit("run me under scripts/with-camera-lock.sh (the camera lock is not held)")
    say(f"camera lock: {open(held).read().strip()}")
    prof = F.load_profile(PROFILE)
    backend = F.RealSenseBackend()
    say(f"pyrealsense2 {backend.version}; profile {os.path.relpath(PROFILE, HERE)} sha256 {prof.sha256[:12]}")
    devices = backend.devices()
    for sn, d in devices.items():
        say(f"device {sn}: {d}")
    try:
        F.check_devices(prof, devices)
        say("rig check (V1, V2): every profile camera connected, nothing unexpected")
    except F.FrameRefused as exc:
        say(f"rig check refused: {exc}")
    # the calibration refusal on a real camera: no calib/table-frame-<serial>.json exists yet
    first = next(iter(prof.cameras.values()))
    try:
        F.RealFrames(first, backend, F.DEFAULT_CALIB_DIR, devices=devices,
                     flange_pose=(lambda: np.eye(4)) if first.role == "wrist" else None).open()
        say(f"{first.name}: opened with a calibration file")
    except F.FrameRefused as exc:
        say(f"{first.name} without allow_uncalibrated: refused as designed: {exc}")
    present = [s for s in prof.cameras.values() if s.serial in devices]
    for spec in present:
        try:
            run_camera(spec, backend, devices)
        except F.FrameRefused as exc:
            say(f"{spec.name}: refused: {exc}")
    if DO_EXPOSURE:
        for spec in present:
            s = F.CameraSpec(**{**spec.__dict__})
            if s.model == "D405":
                s.colour = F.SensorSettings(exposure_us=8500, gain=16)
                s.depth_settings = F.SensorSettings(exposure_us=8500, gain=16)
            else:
                s.colour = F.SensorSettings(exposure_us=10000, gain=64)
                s.depth_settings = F.SensorSettings(exposure_us=8500, gain=16)
            try:
                run_camera(s, backend, devices, tag=" manual")
            except F.FrameRefused as exc:
                say(f"{spec.name} manual: refused: {exc}")
    if DO_FILTERS:
        over = [s for s in present if s.role == "overhead"][:1]
        for spec in over:
            s = F.CameraSpec(**{**spec.__dict__})
            s.filters = {"spatial": {"filter_magnitude": 2, "filter_smooth_alpha": 0.5, "filter_smooth_delta": 20},
                         "temporal": {"filter_smooth_alpha": 0.4, "filter_smooth_delta": 20},
                         "hole_filling": {"holes_fill": 1}}
            try:
                run_camera(s, backend, devices, tag=" filters")
            except F.FrameRefused as exc:
                say(f"{spec.name} filters: refused: {exc}")
    if DO_ALL and len(present) > 1:
        cams = F.CameraSet()
        try:
            for spec in present:
                cams[spec.name] = F.RealFrames(spec, backend, F.DEFAULT_CALIB_DIR, devices=devices, allow_uncalibrated=True,
                                               require_motion_end=False,
                                               flange_pose=(lambda: np.eye(4)) if spec.role == "wrist" else None).open()
            metas = {n: [] for n in cams}
            t_end = time.time() + ALL_S
            while time.time() < t_end:
                for n, c in cams.items():
                    c()
                    metas[n].append(c.last_meta)
            for n, ms in metas.items():
                say(f"all at once: {n} delivered {delivered_fps(ms):.2f} fps over {ALL_S:.0f} s ({len(ms)} frames taken, "
                    f"refusals {cams[n].counts}), latency median {statistics.median(m['latency_ms'] for m in ms):.1f} ms")
        except F.FrameRefused as exc:
            say(f"all at once: refused: {exc}")
        finally:
            cams.close()
    say("frames-real-v1 done")


if __name__ == "__main__":
    main()
