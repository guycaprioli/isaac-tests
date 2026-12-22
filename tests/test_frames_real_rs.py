"""cell/frames_real.py's RealSense processing path (filters, alignment, frame numbers, timestamps, metadata) on
frames from a librealsense software device: real pyrealsense2 code, no camera. Skips where pyrealsense2 is absent
(CI, ~/env_mujoco); runs in ~/env_viam:
    ~/env_viam/bin/python -m pytest tests/test_frames_real_rs.py -q -p no:cacheprovider
The acquisition half (pipeline, device options) needs a camera: frames-real-v1.py under the camera lock.
"""
import os
import sys
import time

import numpy as np
import pytest

rs = pytest.importorskip("pyrealsense2")
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from cell import frames_real as F  # noqa: E402

W, H, FPS = 640, 480, 30


def software_camera():
    """A software device with a depth and a colour sensor, same intrinsics, identity extrinsics, and a syncer."""
    sd = rs.software_device()

    def intr():
        i = rs.intrinsics()
        i.width, i.height, i.fx, i.fy, i.ppx, i.ppy = W, H, 400.0, 400.0, (W - 1) / 2, (H - 1) / 2
        i.model, i.coeffs = rs.distortion.brown_conrady, [0.0] * 5
        return i

    def stream(sensor, kind, uid, bpp, fmt):
        vs = rs.video_stream()
        vs.type, vs.index, vs.uid, vs.width, vs.height, vs.fps, vs.bpp, vs.fmt = kind, 0, uid, W, H, FPS, bpp, fmt
        vs.intrinsics = intr()
        return sensor.add_video_stream(vs)
    ds = sd.add_sensor("Stereo Module")
    dp = stream(ds, rs.stream.depth, 0, 2, rs.format.z16)
    ds.add_read_only_option(rs.option.depth_units, 0.001)
    cs = sd.add_sensor("RGB Camera")
    cp = stream(cs, rs.stream.color, 1, 3, rs.format.rgb8)
    ext = rs.extrinsics()
    ext.rotation, ext.translation = [1, 0, 0, 0, 1, 0, 0, 0, 1], [0, 0, 0]
    dp.register_extrinsics_to(cp, ext)
    sd.create_matcher(rs.matchers.default)
    sync = rs.syncer()
    ds.open(dp)
    cs.open(cp)
    ds.start(sync)
    cs.start(sync)
    return sd, (ds, dp), (cs, cp), sync


def framesets(n, depth, rgb, t0_ms, domain=None):
    sd, (ds, dp), (cs, cp), sync = software_camera()
    domain = domain or rs.timestamp_domain.global_time
    out = []
    for k in range(1, n + 1):
        for sensor, prof, pixels, bpp in ((ds, dp, depth, 2), (cs, cp, rgb, 3)):
            f = rs.software_video_frame()
            f.pixels, f.bpp, f.stride, f.timestamp, f.domain, f.frame_number = pixels, bpp, W * bpp, t0_ms + k * 33.3, domain, k
            f.profile = prof.as_video_stream_profile()
            sensor.on_video_frame(f)
        time.sleep(0.01)
        while True:
            ok, fs = sync.try_wait_for_frames(50)
            if not ok:
                break
            fs.keep()
            if fs.size() == 2:
                out.append(fs)
    return out, (sd, ds, cs, sync)


def stream_for(filters=None):
    spec = F.CameraSpec(name="wrist", role="wrist", serial="123456789012", model="D405", width=W, height=H, fps=FPS,
                        filters=filters or {})
    st = object.__new__(F.RealSenseStream)
    st.rs, st.spec = rs, spec
    st.filters, st.filter_record = st._build_filters()
    st.align = rs.align(rs.stream.color)
    st.settings = {"colour": {"exposure_unit_us": 1.0}, "depth": {}}
    return st


def scene():
    depth = np.full((H, W), 1200, np.uint16)
    depth[200:280, 280:360] = 1190            # an 80 x 80 px patch 10 mm proud of the table
    rgb = np.full((H, W, 3), 120, np.uint8)
    return depth, rgb


def test_processing_gives_aligned_frames_numbers_and_global_time():
    depth, rgb = scene()
    t0 = time.time() * 1000
    sets, keep = framesets(6, depth, rgb, t0)
    assert len(sets) >= 4
    st = stream_for()
    prev = None
    for fs in sets:
        raw = st.process(fs, time.time_ns())
        assert raw.rgb.shape == (H, W, 3) and raw.depth.shape == (H, W) and raw.depth.dtype == np.uint16
        assert raw.time_domain == F.GLOBAL_TIME and raw.frame_number == raw.depth_frame_number
        assert abs(raw.colour_time_ns / 1e6 - (t0 + raw.frame_number * 33.3)) < 0.01
        assert int(raw.depth[240, 320]) == 1190 and int(raw.depth[10, 10]) == 1200
        assert prev is None or raw.frame_number > prev
        prev = raw.frame_number
        assert set(raw.colour_meta) == {"exposure_us", "gain"}      # software frames carry no metadata: None


def test_a_hardware_clock_frame_is_reported_as_such():
    depth, rgb = scene()
    sets, keep = framesets(6, depth, rgb, time.time() * 1000, domain=rs.timestamp_domain.hardware_clock)
    assert sets, "the syncer matched no hardware-clock frames"
    raw = stream_for().process(sets[-1], time.time_ns())
    assert raw.time_domain == "hardware_clock"           # RealFrames refuses it (V4)


def test_the_filter_chain_runs_on_framesets_and_is_recorded():
    depth, rgb = scene()
    filters = {"decimation": {"filter_magnitude": 2}, "spatial": {"filter_magnitude": 2},
               "temporal": {"filter_smooth_alpha": 0.4}, "hole_filling": {"holes_fill": 1}}
    st = stream_for(filters)
    assert [k for k, _ in st.filters] == ["decimation", "to_disparity", "spatial", "temporal", "to_depth", "hole_filling"]
    assert st.filter_record["decimation"] == {"filter_magnitude": 2.0}
    sets, keep = framesets(5, depth, rgb, time.time() * 1000)
    raw = st.process(sets[-1], time.time_ns())
    assert raw.depth.shape == (H, W)                   # aligned back to the colour frame after decimation
    # results/area-6-realsense-frames.md: on these synthetic frames the spatial filter (magnitude 2, default alpha and
    # delta) reads the 10 mm patch about 2 mm proud; temporal, hole filling and decimation alone leave it at 10 mm.
    assert 1185 <= int(raw.depth[240, 320]) <= 1200


def test_a_bad_filter_option_is_refused():
    with pytest.raises(F.FrameRefused) as e:
        stream_for({"spatial": {"no_such_option": 1}})
    assert e.value.code == "camera_settings"
