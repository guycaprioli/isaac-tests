"""Stack height on a drop pad from overhead depth (cell.pad_height): synthetic depth of box phones rendered by
cell.pad_height.render_depth, with the D435 noise model of cell.depth_noise."""
import math
import time

import numpy as np
import pytest

from cell import geometry as G
from cell import pad_height as PH
from cell.depth_noise import realsense_like

PADS = G.legacy_pad_layout()     # brand name -> its first pad (apple-1, ...): the single-pad names these tests were written with
CAM164 = PH.PadCamera.looking_down(0.0, -G.CAMERA_PIPE_Y, 1.64, G.D435_HFOV_DEG)
CAM120 = PH.PadCamera.looking_down(0.0, -G.CAMERA_PIPE_Y, 1.20, G.D435_DEPTH_HFOV_DEG)
SIZE = (0.15, 0.075)


def stack(pad, thicknesses, rng=None, offsets=None, tilts=None, yaw_sd=3.0, xy_sd=0.004, pads=None):
    """Boxes stacked on a pad; each one's bottom at the top of the one below (at its centre). Returns (boxes, top)."""
    x, y, yaw = (pads or PADS)[pad]
    rng = rng or np.random.default_rng(0)
    boxes, z = [], 0.0
    a = math.radians(yaw)
    for i, t in enumerate(thicknesses):
        du, dv = (offsets[i] if offsets else (rng.normal(0, xy_sd), rng.normal(0, xy_sd)))
        roll, pitch = (tilts[i] if tilts else (0.0, 0.0))
        R = PH.box_rotation(yaw + rng.normal(0, yaw_sd), roll, pitch)
        c = (x + du * math.cos(a) - dv * math.sin(a), y + du * math.sin(a) + dv * math.cos(a), z + t / 2)
        boxes.append((c, R, (SIZE[0], SIZE[1], t)))
        z += t
    return boxes, z


def top_corner(box):
    c, R, s = box
    corners = np.array([[sx, sy, sz] for sx in (-.5, .5) for sy in (-.5, .5) for sz in (-.5, .5)]) * np.asarray(s)
    return float((corners @ np.asarray(R).T + np.asarray(c))[:, 2].max())


def measure(boxes, pad, cam=CAM164, seed=0, profile="D435", expected=None, extra=None):
    est = PH.PadHeightEstimator({"cam": cam}, PADS)
    depth = PH.render_depth(cam, list(boxes) + list(extra or []))
    if profile:
        depth = realsense_like(depth, profile, np.random.default_rng(seed))
    est.update({"cam": depth})
    return est.measure(pad, expected)


def test_exact_depth_gives_the_exact_top():
    boxes, top = stack("samsung", [0.008, 0.009, 0.0077], yaw_sd=0.0, xy_sd=0.0)
    r = measure(boxes, "samsung", profile=None)
    assert r.method == "plane" and r.confidence > 0.9
    assert abs(r.top_m - top) < 0.0008 and r.tilt_deg < 0.5


@pytest.mark.parametrize("cam,tol", [(CAM164, 0.005), (CAM120, 0.003)])
def test_flat_stack_with_d435_noise(cam, tol):
    errs = []
    for seed in range(6):
        boxes, top = stack("google", [0.0083] * 5, np.random.default_rng(seed))
        r = measure(boxes, "google", cam, seed)
        assert r.method == "plane" and r.ok()
        errs.append(r.top_m - top)
    assert np.max(np.abs(errs)) < tol
    assert abs(np.mean(errs)) < tol / 2


def test_empty_pad_reads_the_table():
    for seed in range(5):
        r = measure([], list(PADS)[seed], CAM120, seed)
        assert r.method == "empty" and r.top_m == 0.0 and r.ok()
        # at 1.64 m the D435 ripple can raise a phone-sized patch of bare table by a few mm: never more than a phone
        r = measure([], list(PADS)[seed], CAM164, seed)
        assert r.ok() and r.top_m < 0.012


def test_single_phone():
    boxes, top = stack("motorola", [0.0069])
    r = measure(boxes, "motorola", seed=3)
    assert r.method == "plane" and abs(r.top_m - top) < 0.004


def test_tilted_top_phone():
    # the top phone rests 8 deg about its wide axis (one end up on something): the plane gets the tilt and the
    # highest point
    boxes, _ = stack("other", [0.008, 0.008], tilts=[(0, 0), (0, 8.0)], offsets=[(0, 0), (0, 0)])
    c, R, s = boxes[1]
    boxes[1] = ((c[0], c[1], c[2] + 0.011), R, s)            # lifted so its low end sits on the phone below
    true_max = top_corner(boxes[1])
    r = measure(boxes, "other", CAM120, seed=1)
    assert r.method == "plane"
    assert 5.0 < r.tilt_deg < 11.0
    assert r.top_max_m > true_max - 0.004
    assert abs(r.top_max_m - true_max) < 0.006


def test_offset_phone_hanging_over_the_pad_edge():
    # the top phone 45 mm along the long side: it hangs over the pad's end; the top is still the top phone
    boxes, top = stack("samsung", [0.008, 0.008, 0.008], offsets=[(0, 0), (0.0, 0.0), (0.045, 0.0)])
    r = measure(boxes, "samsung", seed=2)
    assert r.method == "plane" and abs(r.top_m - top) < 0.004


def test_two_phones_side_by_side_reads_the_higher():
    x, y, yaw = PADS["google"]
    a = math.radians(yaw)
    ey = np.array([-math.sin(a), math.cos(a)])
    R = PH.box_rotation(yaw)
    low = ((x - 0.04 * ey[0], y - 0.04 * ey[1], 0.004), R, (0.15, 0.075, 0.008))
    hi1 = ((x + 0.04 * ey[0], y + 0.04 * ey[1], 0.004), R, (0.15, 0.075, 0.008))
    hi2 = ((x + 0.04 * ey[0], y + 0.04 * ey[1], 0.0125), R, (0.15, 0.075, 0.009))
    r = measure([low, hi1, hi2], "google", CAM120, seed=4)
    assert r.method == "plane" and abs(r.top_m - 0.017) < 0.004


def test_side_by_side_at_one_height_is_one_plane():
    x, y, yaw = PADS["apple"]
    a = math.radians(yaw)
    ey = np.array([-math.sin(a), math.cos(a)])
    R = PH.box_rotation(yaw)
    boxes = [((x + s * 0.04 * ey[0], y + s * 0.04 * ey[1], 0.004), R, (0.15, 0.075, 0.008)) for s in (-1, 1)]
    r = measure(boxes, "apple", seed=5)
    assert r.method == "plane" and abs(r.top_m - 0.008) < 0.004 and r.top_area_m2 > 0.008


def test_occluded_pad_gives_no_height():
    # a carried phone and a forearm-sized block 0.4 m over the pad hide most of it
    x, y, yaw = PADS["motorola"]
    boxes, _ = stack("motorola", [0.008, 0.008])
    block = ((x, y, 0.40), PH.box_rotation(yaw), (0.30, 0.20, 0.05))
    r = measure(boxes, "motorola", seed=6, extra=[block])
    assert r.top_m is None and r.method == "occluded" and r.confidence == 0.0 and not r.ok()


def test_partial_occlusion_lowers_confidence():
    x, y, yaw = PADS["motorola"]
    boxes, top = stack("motorola", [0.008, 0.008])
    clear = measure(boxes, "motorola", seed=7)
    a = math.radians(yaw)
    block = ((x + 0.09 * math.cos(a), y + 0.09 * math.sin(a), 0.40), PH.box_rotation(yaw), (0.06, 0.20, 0.03))
    part = measure(boxes, "motorola", seed=7, extra=[block])
    assert part.top_m is not None and part.confidence < clear.confidence
    assert abs(part.top_m - top) < 0.005


def test_expected_top_far_off_is_flagged():
    boxes, top = stack("apple", [0.008] * 3)
    r = measure(boxes, "apple", seed=8, expected=top + 0.06)
    assert r.method == "implausible" and r.confidence <= 0.25
    r = measure(boxes, "apple", seed=8, expected=top + 0.01)
    assert r.method == "plane"


def test_pad_outside_the_view_is_not_measured():
    cam = PH.PadCamera.looking_down(0.0, +G.CAMERA_PIPE_Y, 1.0, G.D435_HFOV_DEG)   # a low cam1: the pads are out of view
    est = PH.PadHeightEstimator({"cam1": cam}, PADS)
    est.update({"cam1": PH.render_depth(cam, [])})
    r = est.measure("unknown")
    assert r.top_m is None and r.method == "no_points"


def test_fused_cloud_input():
    boxes, top = stack("samsung", [0.008] * 3)
    depth = realsense_like(PH.render_depth(CAM120, boxes), "D435", np.random.default_rng(9))
    pts, _ = CAM120.backproject(depth)
    est = PH.PadHeightEstimator({}, PADS)
    r = est.measure_points("samsung", pts, sigma_m=0.006)
    assert r.method == "plane" and abs(r.top_m - top) < 0.004
    assert est.measure_points("apple", pts).method == "empty"


def test_two_cameras_fuse():
    boxes, top = stack("unknown", [0.008] * 4)
    cam1 = PH.PadCamera.looking_down(0.0, +G.CAMERA_PIPE_Y, 1.64, G.D435_DEPTH_HFOV_DEG)
    est = PH.PadHeightEstimator({"cam2": CAM164, "cam1": cam1}, PADS)
    rng = np.random.default_rng(10)
    frames = {n: realsense_like(PH.render_depth(c, boxes), "D435", rng) for n, c in (("cam2", CAM164), ("cam1", cam1))}
    est.update(frames)
    r = est.measure("unknown")
    one = PH.PadHeightEstimator({"cam2": CAM164}, PADS)
    one.update({"cam2": frames["cam2"]})
    assert r.n_points >= one.measure("unknown").n_points
    assert abs(r.top_m - top) < 0.004


def test_measure_all_is_fast_and_complete():
    boxes = []
    tops = {}
    for k, pad in enumerate(PADS):
        b, t = stack(pad, [0.008] * k, np.random.default_rng(k))
        boxes += b
        tops[pad] = t
    est = PH.PadHeightEstimator({"cam2": CAM120}, PADS)
    est.update({"cam2": realsense_like(PH.render_depth(CAM120, boxes), "D435", np.random.default_rng(11))})
    out, dt = PH.timed_measure_all(est)
    assert set(out) == set(PADS)
    for pad, r in out.items():
        assert r.top_m is not None and abs(r.top_m - tops[pad]) < 0.004, (pad, r)
    assert dt < 1.0


def test_stack_top_fn_hook():
    boxes, top = stack("google", [0.008] * 3)
    frames = {"cam": realsense_like(PH.render_depth(CAM120, boxes), "D435", np.random.default_rng(12))}
    est = PH.PadHeightEstimator({"cam": CAM120}, PADS)
    fn = PH.stack_top_fn(est, frames_fn=lambda: frames)
    v = fn("google")
    assert v is not None and top - 0.002 < v < top + 0.012          # the highest point: at or a little over the centre top
    assert fn("apple") == 0.0
    centre = PH.stack_top_fn(est, use="top")("google")
    assert abs(centre - top) < 0.003
    # refused when occluded
    x, y, yaw = PADS["google"]
    block = ((x, y, 0.40), PH.box_rotation(yaw), (0.30, 0.20, 0.05))
    hidden = {"cam": realsense_like(PH.render_depth(CAM120, boxes + [block]), "D435", np.random.default_rng(13))}
    assert PH.stack_top_fn(est, frames_fn=lambda: hidden)("google") is None



def test_default_pads_are_the_18_brand_pads_with_their_own_footprint():
    """With no pads given the estimator watches the three-per-brand layout (18 pads, no reject area) at PAD_SIZE."""
    est = PH.PadHeightEstimator({"cam2": CAM120})
    assert len(est.pads) == 18 and G.REJECT_ZONE not in est.pads
    assert est.size_of("apple-2") == tuple(G.PAD_SIZE) and est.size_of("apple") == tuple(G.DROP_ZONE_SIZE)
    boxes, tops = [], {}
    for k, pad in enumerate(est.pads):
        b, t = stack(pad, [0.008] * (k % 4), np.random.default_rng(k), pads=est.pads)
        boxes += b
        tops[pad] = t
    est.update({"cam2": realsense_like(PH.render_depth(CAM120, boxes), "D435", np.random.default_rng(21))})
    out = est.measure_all()
    seen = {p: r for p, r in out.items() if r.top_m is not None}
    assert len(seen) == 18, sorted(set(est.pads) - set(seen))
    for pad, r in seen.items():
        assert abs(r.top_m - tops[pad]) < 0.004, (pad, r)
