"""cell/frames_real.py (issue #135, with #110, #111, #147, #136) on a fake device layer: no pyrealsense2, no
camera. Every refusal of FMEA section V that the module raises has a test here, plus the frames contract
(rgb, depth_m, CameraModel, name), the stable last_meta keys the recorder (#140) reads, and the Detection stamp.
    python -m pytest tests/test_frames_real.py -q
"""
import json
import math
import os
import sys
import time

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from cell import frames_real as F  # noqa: E402
from cell.frames_real import (CameraSpec, FakeBackend, FrameRefused, RawFrame, RealFrames,  # noqa: E402
                              fake_frame_source, load_calibration, load_profile, open_cameras)

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SN1, SN2, SNW = "111111111111", "222222222222", "333333333333"
D455 = {"name": "Intel RealSense D455", "firmware": "5.16.0.1", "usb": "3.2", "port": "/dev/video0"}
D405 = {"name": "Intel RealSense D405", "firmware": "5.15.1.55", "usb": "3.2", "port": "/dev/video6"}
W, H = 64, 48            # small frames: the checks do not depend on the size


def profile_dict(**over):
    cams = {
        "cam1": {"role": "overhead", "serial": SN1, "model": "D455", "width": W, "height": H, "fps": 30,
                 "min_usb": 3.0, "warmup_frames": 2},
        "cam2": {"role": "overhead", "serial": SN2, "model": "D455", "width": W, "height": H, "fps": 30,
                 "min_usb": 3.0, "warmup_frames": 2},
        "wrist": {"role": "wrist", "serial": SNW, "model": "D405", "width": W, "height": H, "fps": 30,
                  "warmup_frames": 2},
    }
    for name, d in over.items():
        cams[name] = {**cams.get(name, {}), **d}
    return {"cameras": cams}


def fx_of(w):
    return w / (2 * math.tan(math.radians(87.0) / 2))       # what FakeStream reports


def write_calib(folder, serial, size=(W, H), rms=0.2, T_base_cam=None, T_flange_cam=None, K=None, file_serial=None,
                **extra):
    K = K if K is not None else [[fx_of(size[0]), 0, (size[0] - 1) / 2], [0, fx_of(size[0]), (size[1] - 1) / 2], [0, 0, 1]]
    d = {"serial": file_serial or serial, "K": K, "dist": [0, 0, 0, 0, 0], "image_size": list(size), "reproj_rms_px": rms}
    if T_base_cam is not None:
        d["T_base_cam"] = np.asarray(T_base_cam).tolist()
    if T_flange_cam is not None:
        d["T_flange_cam"] = np.asarray(T_flange_cam).tolist()
    d.update(extra)
    p = os.path.join(str(folder), f"table-frame-{serial}.json")
    json.dump(d, open(p, "w"))
    return p


def looking_down(z=1.2):
    """T_base_cam of a camera at height z looking straight down (OpenCV frame: x along base x, y along -y)."""
    T = np.eye(4)
    T[:3, :3] = np.diag([1.0, -1.0, -1.0])
    T[2, 3] = z
    return T


@pytest.fixture
def calib(tmp_path):
    write_calib(tmp_path, SN1, T_base_cam=looking_down())
    write_calib(tmp_path, SN2, T_base_cam=looking_down())
    write_calib(tmp_path, SNW, T_flange_cam=np.eye(4))
    return str(tmp_path)


def backend(sources=None, devices=None, info=None):
    devices = devices if devices is not None else {SN1: D455, SN2: D455, SNW: D405}
    sources = sources or {}
    streams = {sn: sources.get(sn) or fake_frame_source(W, H, seed=i, colour=(40 * (i + 1),) * 3)
               for i, sn in enumerate(devices)}
    return FakeBackend(devices, streams, info)


class ReadyFrames(RealFrames):
    """RealFrames as the loop will drive it: a motion end reported right after open() (at time 0, so it passes every
    fake frame), so tests of other checks are not stopped by the V15 motion gate. Tests of V5 and V15 call
    motion_ended / motion_started themselves."""

    def open(self):
        super().open()
        self.motion_ended(0)
        return self


def frames_for(name, calib, prof=None, be=None, ready=True, **kw):
    prof = load_profile(prof or profile_dict())
    prof.calibration_dir = calib
    be = be or backend()
    spec = prof.cameras[name]
    if spec.role == "wrist":
        kw.setdefault("flange_pose", lambda: np.eye(4))
    return (ReadyFrames if ready else RealFrames)(spec, be, calib, **kw)


class Script:
    """A frame source that replays given RawFrames, then fresh ones."""

    def __init__(self, frames, then=None):
        self.frames, self.then = list(frames), then or fake_frame_source(W, H, first_number=10_000, seed=9)

    def __call__(self):
        return self.frames.pop(0) if self.frames else self.then()


def raw(n, t_ns, value=100, domain=F.GLOBAL_TIME, depth_mm=1000, rgb=None):
    rgb = rgb if rgb is not None else np.full((H, W, 3), value, dtype=np.uint8)
    rgb = rgb.copy()
    rgb[0, 0, 0] = n % 256          # frames differ unless a test wants them equal
    return RawFrame(rgb, np.full((H, W), depth_mm, dtype=np.uint16), n, n, t_ns, t_ns, domain, t_ns + 15_000_000,
                    {"exposure_us": 10000.0, "gain": 64.0}, {"exposure_us": 8500.0, "gain": 16.0})


# --- the profile ---------------------------------------------------------------------------------------------
def test_example_profiles_load_and_name_the_bench_day_roles():
    prof = load_profile(os.path.join(REPO, "profiles", "cell-profile-cameras-v1.json"))
    roles = {n: (c.role, c.model) for n, c in prof.cameras.items()}
    assert roles == {"cam1": ("overhead", "D455"), "cam2": ("overhead", "D455"), "wrist": ("wrist", "D435"),
                     "station": ("station", "D405")}
    assert prof.cameras["cam1"].out_size == (1280, 720) and prof.cameras["cam1"].height == 800
    assert prof.cameras["wrist"].out_size == (848, 480)
    assert prof.cameras["station"].depth is False and prof.sha256 and len(prof.sha256) == 64
    standin = load_profile(os.path.join(REPO, "profiles", "cell-profile-cameras-standin-v1.json"))
    assert {c.serial for c in standin.cameras.values()} == {"244222072115", "243322071016", "261122272404"}


# --- V17: stream modes -----------------------------------------------------------------------------------------
def test_colour_and_depth_have_their_own_modes(tmp_path):
    bench = load_profile(os.path.join(REPO, "profiles", "cell-profile-cameras-v1.json"))
    cam1 = bench.cameras["cam1"]
    assert (cam1.width, cam1.height) == (1280, 800) and cam1.depth_mode == (1280, 720) and cam1.out_size == (1280, 720)
    assert bench.cameras["wrist"].depth_mode == (848, 480) and bench.cameras["station"].depth_mode is None
    # on the fake: colour 64x56, depth 64x48 asked separately and read back; output cropped to 64x48
    prof = load_profile(profile_dict(cam1={"height": 56, "depth_width": W, "depth_height": H, "crop": [W, H]}))
    write_calib(tmp_path, SN1, size=(W, H), T_base_cam=looking_down(), K=[[fx_of(W), 0, (W - 1) / 2],
                                                                          [0, fx_of(W), (56 - 1) / 2 - 4], [0, 0, 1]])
    be = backend({SN1: fake_frame_source(W, 56)})
    f = ReadyFrames(prof.cameras["cam1"], be, str(tmp_path)).open()
    rgb, depth, _, _ = f()
    mode = f.last_meta["mode"]
    assert (mode["width"], mode["height"], mode["depth_width"], mode["depth_height"]) == (W, 56, W, H)
    assert mode["streams"] == {"colour": [W, 56, 30], "depth": [W, H, 30]}
    assert rgb.shape == (H, W, 3) and depth.shape == (H, W)
    for bad in ({"depth_width": 10}, {"depth": False, "depth_width": 10, "depth_height": 10}):
        with pytest.raises(ValueError, match="depth"):
            load_profile(profile_dict(cam1=bad))


def test_a_stream_mode_that_reads_back_different_is_refused(calib):
    be = backend(info={SN1: {"streams": {"colour": [W, H, 30], "depth": [W, H, 15]}}})
    with pytest.raises(FrameRefused) as e:
        frames_for("cam1", calib, be=be).open()
    assert e.value.code == "camera_mode" and e.value.row == "V17" and "depth" in str(e.value)
    assert be.opened == [SN1]


# --- V16: depth units ------------------------------------------------------------------------------------------
@pytest.mark.parametrize("scale", [None, 0.0])
def test_a_depth_camera_without_a_depth_scale_is_refused(calib, scale):
    with pytest.raises(FrameRefused) as e:
        frames_for("wrist", calib, be=backend(info={SNW: {"depth_scale": scale}})).open()
    assert e.value.code == "depth_scale" and e.value.row == "V16"
    f = frames_for("wrist", calib, be=backend(info={SNW: {"depth_scale": 0.0001}})).open()
    _, depth_m, _, _ = f()
    assert f.last_meta["depth_scale"] == 0.0001 and float(depth_m.mean()) == pytest.approx(0.12, abs=0.001)


@pytest.mark.parametrize("over,msg", [
    ({"cam2": {"serial": SN1}}, "named twice"),
    ({"cam1": {"role": "pile"}}, "role"),
    ({"cam1": {"serial": "abc"}}, "serial"),
    ({"cam1": {"filters": {"median": {}}}}, "unknown filters"),
    ({"cam1": {"crop": [2000, 10]}}, "crop"),
    ({"cam1": {"colour": {"exposure_us": -1}}}, "exposure_us"),
    ({"cam1": {"colour": {"iso": 100}}}, "unknown settings"),
    ({"cam1": {"exposure": 100}}, "unknown keys"),
])
def test_bad_profiles_are_refused(over, msg):
    with pytest.raises(ValueError, match=msg):
        load_profile(profile_dict(**over))


def test_importing_the_module_does_not_import_pyrealsense2_or_opencv():
    import subprocess
    code = ("import sys; sys.path.insert(0, %r); import cell.frames_real; "
            "print('pyrealsense2' in sys.modules, 'cv2' in sys.modules)" % REPO)
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True).stdout.split()
    assert out == ["False", "False"]


# --- V1, V2, V3: which camera ---------------------------------------------------------------------------------
def test_cameras_are_found_by_serial_not_device_order(calib):
    # the backend lists the devices in the opposite order; each name still gets its own serial's frames
    devices = {SNW: D405, SN2: D455, SN1: D455}
    srcs = {SN1: fake_frame_source(W, H, colour=(10, 10, 10)), SN2: fake_frame_source(W, H, colour=(200, 200, 200)),
            SNW: fake_frame_source(W, H, colour=(90, 90, 90))}
    prof = load_profile(profile_dict())
    prof.calibration_dir = calib
    cams = open_cameras(prof, backend(srcs, devices), flange_pose=lambda: np.eye(4))
    cams.motion_ended(0)
    assert list(cams) == ["cam1", "cam2", "wrist"]
    assert abs(float(cams["cam1"]()[0].mean()) - 10) < 3
    assert abs(float(cams["cam2"]()[0].mean()) - 200) < 3
    assert cams["cam1"].last_meta["serial"] == SN1 and cams["cam2"].last_meta["serial"] == SN2
    cams.close()


def test_a_missing_camera_refuses_to_start(calib):
    prof = load_profile(profile_dict())
    prof.calibration_dir = calib
    with pytest.raises(FrameRefused) as e:
        open_cameras(prof, backend(devices={SN1: D455, SNW: D405}), flange_pose=lambda: np.eye(4))
    assert e.value.code == "camera_missing" and e.value.row == "V1" and SN2 in str(e.value)
    with pytest.raises(FrameRefused) as e:
        frames_for("cam2", calib, be=backend(devices={SN1: D455})).open()
    assert e.value.code == "camera_missing"


def test_an_unexpected_camera_refuses_unless_the_profile_ignores_it(calib):
    extra = {SN1: D455, SN2: D455, SNW: D405, "999999999999": {"name": "Intel RealSense D435", "usb": "3.2"}}
    prof = load_profile(profile_dict())
    prof.calibration_dir = calib
    with pytest.raises(FrameRefused) as e:
        open_cameras(prof, backend(devices=extra), flange_pose=lambda: np.eye(4))
    assert e.value.code == "camera_unexpected" and "999999999999" in str(e.value)
    prof.unexpected_devices = "ignore"
    cams = open_cameras(prof, backend(devices=extra), flange_pose=lambda: np.eye(4))
    assert set(cams) == {"cam1", "cam2", "wrist"}


def test_a_device_of_another_model_is_refused(calib):
    be = backend(devices={SN1: {**D455, "name": "Intel RealSense D435"}, SN2: D455, SNW: D405})
    with pytest.raises(FrameRefused) as e:
        frames_for("cam1", calib, be=be).open()
    assert e.value.code == "camera_model" and "D435" in str(e.value)


def test_a_stream_from_another_serial_is_refused(calib):
    be = backend(info={SN1: {"serial": SN2}})
    with pytest.raises(FrameRefused) as e:
        frames_for("cam1", calib, be=be).open()
    assert e.value.code == "camera_serial"


def test_a_usb2_link_is_refused():
    be = backend(devices={SN1: {**D455, "usb": "2.1"}, SN2: D455, SNW: D405})
    with pytest.raises(FrameRefused) as e:
        frames_for("cam1", "/nonexistent", be=be).open()
    assert e.value.code == "usb_link" and e.value.row == "V3"


def test_a_failed_open_closes_the_ones_already_opened(calib):
    be = backend(devices={SN1: D455, SN2: {**D455, "usb": "2.0"}, SNW: D405})
    opened = []
    real_open = be.open

    def spy(spec):
        s = real_open(spec)
        opened.append(s)
        return s
    be.open = spy
    prof = load_profile(profile_dict())
    prof.calibration_dir = calib
    with pytest.raises(FrameRefused):
        open_cameras(prof, be, flange_pose=lambda: np.eye(4))
    assert opened and all(s.closed for s in opened)


# --- V4: the clock ---------------------------------------------------------------------------------------------
def test_frames_not_on_global_time_are_refused_at_start(calib):
    t = time.time_ns()
    be = backend({SN1: Script([raw(1, t, domain="hardware_clock")])})
    with pytest.raises(FrameRefused) as e:
        frames_for("cam1", calib, be=be).open()
    assert e.value.code == "time_domain" and e.value.row == "V4"


# --- V9: calibration (#136) --------------------------------------------------------------------------------------
def test_calibration_missing_serial_rms_size_intrinsics_and_kind(tmp_path):
    prof = load_profile(profile_dict())
    spec = prof.cameras["cam1"]
    dev = {"fx": fx_of(W), "fy": fx_of(W), "ppx": (W - 1) / 2, "ppy": (H - 1) / 2, "coeffs": [0] * 5}

    def code(**kw):
        write_calib(tmp_path, SN1, **kw)
        with pytest.raises(FrameRefused) as e:
            load_calibration(spec, str(tmp_path), dev)
        return e.value.code

    with pytest.raises(FrameRefused) as e:
        load_calibration(spec, str(tmp_path), dev)
    assert e.value.code == "calibration_missing"
    assert code(T_base_cam=looking_down(), file_serial=SN2) == "calibration_serial"
    assert code(T_base_cam=looking_down(), rms=0.51) == "calibration_rms"
    assert code(T_base_cam=looking_down(), rms=None) == "calibration_rms"
    assert code(T_base_cam=looking_down(), size=(W * 2, H * 2)) == "calibration_size"
    K = [[fx_of(W) + 1.5, 0, (W - 1) / 2], [0, fx_of(W), (H - 1) / 2], [0, 0, 1]]
    assert code(T_base_cam=looking_down(), K=K) == "calibration_intrinsics"
    assert code(T_flange_cam=np.eye(4)) == "calibration_kind"         # an overhead camera needs T_base_cam
    write_calib(tmp_path, SN1, T_base_cam=looking_down(), rms=0.5)
    cal = load_calibration(spec, str(tmp_path), dev)
    assert cal.kind == "fixed" and cal.rms_px == 0.5 and cal.calibration_id.startswith(f"table-frame-{SN1}.json@")
    wspec = prof.cameras["wrist"]
    write_calib(tmp_path, SNW, T_base_cam=looking_down())
    with pytest.raises(FrameRefused) as e:
        load_calibration(wspec, str(tmp_path))
    assert e.value.code == "calibration_kind"                         # the wrist needs T_flange_cam


def test_open_refuses_a_missing_calibration_unless_uncalibrated_is_allowed(tmp_path):
    with pytest.raises(FrameRefused) as e:
        frames_for("cam1", str(tmp_path)).open()
    assert e.value.code == "calibration_missing"
    f = frames_for("cam1", str(tmp_path), allow_uncalibrated=True).open()
    f()
    assert f.last_meta["calibration_id"] == f"device-intrinsics-{SN1}"


def test_the_model_comes_from_the_file_at_the_stream_resolution(calib):
    f = frames_for("cam1", calib).open()
    rgb, depth, model, name = f()
    assert (model.W, model.H) == (W, H) and name == "cam1"
    assert model.fx == pytest.approx(fx_of(W))
    # straight down from 1.2 m: the image centre at depth 1.2 is the base origin, image +u along base +x
    c = model.pixels_to_world((W - 1) / 2, (H - 1) / 2, 1.2)
    assert np.allclose(c, [0, 0, 0], atol=1e-9)
    right = model.pixels_to_world((W - 1) / 2 + 10, (H - 1) / 2, 1.2)
    assert right[0] > 0 and abs(right[1]) < 1e-9


def test_the_usd_convention_matches_cell_calibration():
    C = pytest.importorskip("cell.calibration")
    assert np.allclose(F.T_USD_FROM_CV, C.T_USD_FROM_CV)
    pose = [412.0, -33.0, 287.0, 178.0, -4.0, 31.0]
    assert np.allclose(F.flange_from_xarm_pose(pose), C.matrix_from_xarm_pose(pose), atol=1e-12)


def test_the_wrist_pose_follows_the_flange_read_after_the_frame(calib):
    poses = {"T": np.eye(4)}
    f = frames_for("wrist", calib, flange_pose=lambda: poses["T"]).open()
    _, _, model, _ = f()
    p0 = model.position().copy()
    T = np.eye(4)
    T[:3, 3] = (0.40, 0.10, 0.30)
    poses["T"] = T
    _, _, model2, _ = f()
    assert model2 is model                           # one model object, its pose updated per frame
    assert np.allclose(model.position() - p0, (0.40, 0.10, 0.30))
    assert f.last_meta["flange_pose"] == T.tolist()


def test_distortion_displacement():
    K = np.array([[600.0, 0, 319.5], [0, 600.0, 239.5], [0, 0, 1]])
    assert F.distortion_px(K, [0] * 5, (640, 480)) == 0.0
    d = F.distortion_px(K, [-0.05, 0.0, 0.0, 0.0, 0.0], (640, 480))
    r2 = (320 / 600) ** 2 + (240 / 600) ** 2
    assert d == pytest.approx(0.05 * r2 * math.hypot(320, 240), rel=0.02)


# --- the frames contract and last_meta -------------------------------------------------------------------------
def test_frames_contract_depth_in_metres_and_stable_meta_keys(calib):
    f = frames_for("cam1", calib).open()
    rgb, depth, model, name = f()
    assert rgb.shape == (H, W, 3) and rgb.dtype == np.uint8
    assert depth.shape == (H, W) and depth.dtype == np.float64
    assert float(np.median(depth)) == pytest.approx(1.2, abs=0.003)     # 1200 mm at the fake's 0.001 m per unit
    m = f.last_meta
    assert tuple(m) == F.META_KEYS                 # the recorder (#140) and the cell page (#188) read these
    assert m["format"] == F.FORMAT and m["serial"] == SN1 and m["role"] == "overhead"
    assert isinstance(m["capture_time_ns"], int) and m["time_domain"] == "global_time"
    assert m["latency_ms"] == pytest.approx(20.0)
    for block in ("colour", "depth"):
        assert {"exposure_us", "gain", "set"} <= set(m[block])
    assert m["depth_scale"] == 0.001 and m["firmware"] == "5.16.0.1" and m["usb"] == {"type": "3.2", "port": "/dev/video0"}
    assert m["intrinsics"]["calibration_id"] == m["calibration_id"]
    assert set(m["filters"]) == set(F.FILTER_ORDER) and all(v is None for v in m["filters"].values())
    assert m["light"]["saturated_fraction"] == 0.0 and m["checks"]["stale_retries"] == 0
    json.dumps(m)                                  # the recorder writes it as JSON


def test_capture_time_is_the_older_of_colour_and_depth(calib):
    t = time.time_ns()
    r = raw(100, t)
    r.depth_time_ns = t - 5_000_000
    f = frames_for("cam1", calib, be=backend({SN1: Script([raw(1, t - 10**9), raw(2, t - 10**9 + 1), r])})).open()
    f()
    assert f.last_meta["capture_time_ns"] == t - 5_000_000 and f.last_meta["colour_time_ns"] == t


def test_crop_takes_the_centre_and_shifts_the_principal_point(tmp_path):
    over = {"cam1": {"width": 64, "height": 56, "crop": [64, 48]}}
    prof = load_profile(profile_dict(**over))
    # the calibration is of the cropped frame: the device's ppy (55/2) minus the 4-row offset
    write_calib(tmp_path, SN1, size=(64, 48), T_base_cam=looking_down(),
                K=[[fx_of(64), 0, 31.5], [0, fx_of(64), 27.5 - 4], [0, 0, 1]])
    rgb_full = np.zeros((56, 64, 3), dtype=np.uint8)
    rgb_full[4:52] = 77
    t = time.time_ns()
    frames = [RawFrame(rgb_full.copy(), np.full((56, 64), 900, np.uint16), n, n, t + n, t + n, F.GLOBAL_TIME, t + n,
                       {}, {}) for n in range(1, 6)]
    for i, fr in enumerate(frames):
        fr.rgb[0, 0, 0] = i
    be = FakeBackend({SN1: D455, SN2: D455, SNW: D405}, {SN1: Script(frames)})
    f = ReadyFrames(prof.cameras["cam1"], be, str(tmp_path)).open()
    rgb, depth, model, _ = f()
    assert rgb.shape == (48, 64, 3) and depth.shape == (48, 64) and (rgb == 77).all()
    assert (model.W, model.H) == (64, 48) and model.cy == pytest.approx(23.5)


def test_a_colour_only_camera_returns_no_depth(tmp_path):
    prof = load_profile(profile_dict(station={"role": "station", "serial": "444444444444", "model": "D405", "width": W,
                                              "height": H, "fps": 30, "depth": False, "calibration": "device",
                                              "warmup_frames": 1}))
    be = FakeBackend({"444444444444": D405}, {"444444444444": fake_frame_source(W, H, depth=False)})
    f = ReadyFrames(prof.cameras["station"], be, str(tmp_path)).open()
    rgb, depth, model, name = f()
    assert depth is None and rgb.shape == (H, W, 3) and f.last_meta["depth"] is None
    assert f.last_meta["calibration_id"] == "device-intrinsics-444444444444"


def test_intrinsics_only_calibration_is_refused_for_the_overhead(tmp_path):
    prof = load_profile(profile_dict(cam1={"calibration": "device"}))
    with pytest.raises(FrameRefused) as e:
        RealFrames(prof.cameras["cam1"], backend(), str(tmp_path)).open()
    assert e.value.code == "calibration_kind"


# --- V5: stale frames (#110) -------------------------------------------------------------------------------------
def test_a_frame_from_before_the_motion_end_is_discarded_and_a_fresh_one_taken(calib):
    t = time.time_ns()
    old = [raw(n, t - 10**9 + n) for n in range(1, 4)]          # warm-up 2 + one buffered frame from before
    fresh = raw(50, t + 80_000_000)          # past the default settle (two frame periods at 30 fps, 66.7 ms)
    f = frames_for("cam1", calib, be=backend({SN1: Script(old + [fresh])})).open()
    f.motion_ended(t)
    f()
    assert f.last_meta["frame_number"] == 50 and f.last_meta["checks"]["stale_retries"] == 1
    assert f.counts["stale"] == 1


def test_settle_time_counts_after_the_motion_end(calib):
    t = time.time_ns()
    prof = profile_dict(cam1={"settle_ms": 100})
    frames = [raw(1, t - 10**9), raw(2, t - 10**9 + 1), raw(3, t + 50_000_000), raw(4, t + 120_000_000)]
    f = frames_for("cam1", calib, prof=prof, be=backend({SN1: Script(frames)})).open()
    f.motion_ended(t)
    f()
    assert f.last_meta["frame_number"] == 4 and f.last_meta["checks"]["stale_retries"] == 1


def test_stale_frames_past_the_retries_stop_with_frame_stale(calib):
    t = time.time_ns()
    frames = [raw(n, t - 10**9 + n) for n in range(1, 20)]
    prof = profile_dict(cam1={"stale_retries": 3})
    f = frames_for("cam1", calib, prof=prof, be=backend({SN1: Script(frames)})).open()
    f.motion_ended(t)
    with pytest.raises(FrameRefused) as e:
        f()
    assert e.value.code == "frame_stale" and e.value.row == "V5" and f.counts["stale"] == 4


def test_the_probe_flag_turns_the_motion_gate_off_and_says_so(calib):
    t = time.time_ns()
    f = frames_for("cam1", calib, ready=False, require_motion_end=False,
                   be=backend({SN1: Script([raw(n, t - 10**9 + n) for n in range(1, 5)])})).open()
    f()
    assert f.last_meta["checks"]["not_before_ns"] is None and f.last_meta["checks"]["motion_gate"] is False


# --- V15: no frame without a known motion end ------------------------------------------------------------------
def test_no_frame_before_the_first_motion_end(calib):
    f = frames_for("wrist", calib, ready=False).open()
    with pytest.raises(FrameRefused) as e:
        f()
    assert e.value.code == "motion_unknown" and e.value.row == "V15"
    f.motion_ended()
    f()
    assert f.last_meta["checks"]["motion_gate"] is True
    f.close()
    f.open()                                       # motions count from each open()
    with pytest.raises(FrameRefused):
        f()


def test_no_frame_while_a_motion_is_in_progress(calib):
    f = frames_for("cam1", calib).open()
    f()
    f.motion_started()
    with pytest.raises(FrameRefused) as e:
        f()
    assert e.value.code == "motion_unknown" and "has not ended" in str(e.value)
    f.motion_ended(0)
    f()


def test_camera_set_passes_motion_start_and_end_on(calib):
    prof = load_profile(profile_dict())
    prof.calibration_dir = calib
    cams = open_cameras(prof, backend(), flange_pose=lambda: np.eye(4))
    with pytest.raises(FrameRefused):
        cams["cam1"]()
    cams.motion_started()
    assert all(c.moving for c in cams.values())
    cams.motion_ended(0)
    assert not any(c.moving for c in cams.values())
    cams["cam1"]()
    cams.close()


def test_settle_must_cover_a_frame_period_plus_the_exposure():
    prof = load_profile(profile_dict())
    assert prof.cameras["cam1"].settle_ms == pytest.approx(2000 / 30)          # default: two periods (auto exposure)
    with pytest.raises(ValueError, match="settle_ms 0"):
        load_profile(profile_dict(cam1={"settle_ms": 0}))
    manual = {"colour": {"exposure_us": 20000}, "depth_settings": {"exposure_us": 8000}}
    assert load_profile(profile_dict(cam1=manual)).cameras["cam1"].settle_ms == pytest.approx(1000 / 30 + 20)
    with pytest.raises(ValueError, match="stale gate"):
        load_profile(profile_dict(cam1=dict(manual, settle_ms=50)))
    bench = load_profile(os.path.join(REPO, "profiles", "cell-profile-cameras-v1.json"))
    assert all(c.settle_ms >= c.min_settle_ms for c in bench.cameras.values())


# --- V6: frozen frames -------------------------------------------------------------------------------------------
def test_the_same_frame_number_twice_is_refused_then_recovers(calib):
    t = time.time_ns()
    frames = [raw(1, t), raw(2, t + 1), raw(3, t + 2), raw(3, t + 3), raw(4, t + 4)]
    f = frames_for("cam1", calib, be=backend({SN1: Script(frames)})).open()
    f()
    assert f.last_meta["frame_number"] == 3
    f()
    assert f.last_meta["frame_number"] == 4 and f.last_meta["checks"]["frozen_retries"] == 1


def test_a_frozen_sequence_stops_with_frame_frozen(calib):
    t = time.time_ns()
    frames = [raw(1, t), raw(2, t + 1), raw(3, t + 2)] + [raw(3, t + 3 + i) for i in range(5)]
    f = frames_for("cam1", calib, be=backend({SN1: Script(frames)})).open()
    f()
    with pytest.raises(FrameRefused) as e:
        f()
    assert e.value.code == "frame_frozen" and e.value.row == "V6"


def test_an_identical_image_under_a_new_frame_number_is_frozen(calib):
    t = time.time_ns()
    img = np.full((H, W, 3), 90, np.uint8)
    same = [RawFrame(img.copy(), np.full((H, W), 1000, np.uint16), n, n, t + n, t + n, F.GLOBAL_TIME, t + n, {}, {})
            for n in range(1, 8)]
    f = frames_for("cam1", calib, be=backend({SN1: Script(same)})).open()
    f()
    with pytest.raises(FrameRefused) as e:
        f()
    assert e.value.code == "frame_frozen" and "same image" in str(e.value)


# --- V8: light (#111) --------------------------------------------------------------------------------------------
def test_saturation_is_recorded_and_refused_only_past_a_profile_limit(calib):
    t = time.time_ns()

    def blown(n):
        r = raw(n, t + n, value=100)
        r.rgb[: H // 4] = 255                       # a quarter of the frame blown out
        r.rgb[0, 0, 0] = n % 256
        return r
    f = frames_for("cam1", calib, be=backend({SN1: Script([blown(n) for n in range(1, 10)])})).open()
    f()
    assert f.last_meta["light"]["saturated_fraction"] == pytest.approx(0.25, abs=0.02)
    prof = profile_dict(cam1={"max_saturated_fraction": 0.05})
    f = frames_for("cam1", calib, prof=prof, be=backend({SN1: Script([blown(n) for n in range(1, 10)])})).open()
    with pytest.raises(FrameRefused) as e:
        f()
    assert e.value.code == "frame_light" and e.value.row == "V8" and f.counts["light"] == 2


def test_grey_patch_drift_is_refused(calib):
    t = time.time_ns()
    prof = profile_dict(cam1={"grey_patch": {"box": [0, 0, 8, 8], "mean": 128, "tol": 10}})
    ok = [raw(n, t + n, value=128) for n in range(1, 4)]
    dark = [raw(n, t + n, value=60) for n in range(4, 9)]
    f = frames_for("cam1", calib, prof=prof, be=backend({SN1: Script(ok + dark)})).open()
    f()
    assert f.last_meta["light"]["grey_patch_mean"] == pytest.approx(128, abs=2)
    with pytest.raises(FrameRefused) as e:
        f()
    assert e.value.code == "frame_light" and "grey patch" in str(e.value)


# --- V7, V12: exposure and gain read back (#111) -----------------------------------------------------------------
def test_manual_settings_are_checked_against_the_readback(calib):
    prof = profile_dict(cam1={"colour": {"exposure_us": 10000, "gain": 64}})
    f = frames_for("cam1", calib, prof=prof).open()
    f()
    assert f.last_meta["colour"]["set"]["exposure_read"] * 100 == 10000
    bad = {"settings": {"colour": {"auto_exposure": True, "exposure_unit_us": 100.0}, "depth": {}}}
    with pytest.raises(FrameRefused) as e:
        frames_for("cam1", calib, prof=prof, be=backend(info={SN1: bad})).open()
    assert e.value.code == "camera_settings" and "auto-exposure" in str(e.value)
    off = {"settings": {"colour": {"auto_exposure": False, "exposure_unit_us": 100.0, "exposure_read": 80.0,
                                   "gain_read": 64.0}, "depth": {}}}
    with pytest.raises(FrameRefused) as e:
        frames_for("cam1", calib, prof=prof, be=backend(info={SN1: off})).open()
    assert e.value.code == "camera_settings" and "8000" in str(e.value)


# --- V13: timeout ------------------------------------------------------------------------------------------------
def test_a_timeout_is_a_named_stop(calib):
    t = time.time_ns()
    state = {"n": 0}

    def src():
        state["n"] += 1
        if state["n"] > 3:
            raise FrameRefused("frame_timeout", "no frame in 2000 ms", "cam1")
        return raw(state["n"], t + state["n"])
    f = frames_for("cam1", calib, be=backend({SN1: src})).open()
    f()
    with pytest.raises(FrameRefused) as e:
        f()
    assert e.value.code == "frame_timeout" and e.value.row == "V13" and f.counts["timeout"] == 1


def test_unknown_refusal_codes_are_a_programming_error():
    with pytest.raises(ValueError):
        FrameRefused("bad_code", "x")


# --- the loop's side: Detection stamp, WristDepthRefiner source, CameraSet ---------------------------------------
def test_detections_carry_capture_time_serial_frame_and_calibration(tmp_path):
    pytest.importorskip("cv2")                       # the detector path needs OpenCV (absent in ~/env_viam)
    from cell.perception_detector import Box, DetectorPerception
    w, h = 640, 480                                  # at 1.2 m a 150 x 75 mm phone is about 42 x 21 px here
    write_calib(tmp_path, SN1, size=(w, h), T_base_cam=looking_down())
    u0, v0, u1, v1 = 299, 229, 341, 250

    class OneBox:
        def boxes(self, rgb=None, key=None):
            return [Box(u0 - 3, v0 - 3, u1 + 3, v1 + 3, 0.9)]
    t = time.time_ns()

    def phone_frame(n):
        rgb = np.full((h, w, 3), 200, np.uint8)
        rgb[v0:v1, u0:u1] = 30
        rgb[0, 0, 0] = n
        dep = np.full((h, w), 1200, np.uint16)
        dep[v0:v1, u0:u1] = 1192                    # 8 mm proud of the table
        return RawFrame(rgb, dep, n, n, t + n, t + n, F.GLOBAL_TIME, t + n, {}, {})
    prof = profile_dict(cam1={"width": w, "height": h})
    f = frames_for("cam1", str(tmp_path), prof=prof, be=backend({SN1: Script([phone_frame(n) for n in range(1, 10)])})).open()
    per = DetectorPerception(OneBox(), frames=f)
    dets = per.find_phones()
    assert len(dets) == 1, per.last
    d = dets[0]
    assert d.capture_time_ns == f.last_meta["capture_time_ns"] and d.camera_serial == SN1
    assert d.frame_number == f.last_meta["frame_number"] and d.calibration_id == f.last_meta["calibration_id"]
    assert abs(d.x) < 0.01 and abs(d.y) < 0.01 and d.z_top == pytest.approx(0.008, abs=0.0015)


def test_sim_frames_without_meta_leave_detections_unstamped():
    from cell.perception import Detection
    d = Detection("p", None, 0, 0, 0, 0, 0, None).stamp(None)
    assert d.capture_time_ns is None and d.camera_serial is None


def test_capture_gives_the_wrist_refiner_its_source_dict(calib):
    f = frames_for("wrist", calib).open()
    data = f.capture()
    assert set(data) == {"rgb", "distance_to_image_plane", "meta"}
    assert data["distance_to_image_plane"].shape == (H, W) and data["meta"]["role"] == "wrist"


def test_camera_set_passes_the_motion_end_to_every_camera(calib):
    prof = load_profile(profile_dict())
    prof.calibration_dir = calib
    cams = open_cameras(prof, backend(), flange_pose=lambda: np.eye(4))
    cams.motion_ended(123)
    assert all(c.not_before_ns == 123 for c in cams.values())
    cams.close()
    assert all(c.stream is None for c in cams.values())


def test_per_frame_overhead_at_1280x720_is_small(calib, tmp_path):
    """The checks plus the depth conversion at the D455's mode, on the fake: recorded in results (area-6)."""
    prof = profile_dict(cam1={"width": 1280, "height": 720, "warmup_frames": 1})
    write_calib(tmp_path, SN1, size=(1280, 720), T_base_cam=looking_down())
    be = backend({SN1: fake_frame_source(1280, 720)})
    f = frames_for("cam1", str(tmp_path), prof=prof, be=be).open()
    for _ in range(10):
        f()
    ms = sorted(f.check_ms)
    assert ms[len(ms) // 2] < 50.0                  # generous bound for CI runners; the measured value goes in results
