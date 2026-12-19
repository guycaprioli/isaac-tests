"""DetectorPerception (cell/perception_detector.py) on synthetic depth, without a model or
a stage: an overhead camera looking straight down at a flat table, phones as flat
rectangles at known poses and heights, boxes drawn round them as a detector would (a few
pixels loose). Run in the Isaac venv (USD is not needed, pytest is):
    source ~/env_isaacsim/bin/activate && python -m pytest tests/test_perception_detector.py -q
"""
import json
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from cell import geometry as G  # noqa: E402
from cell.perception import Detection, Perception  # noqa: E402
from cell.perception_detector import (Box, DetectorPerception, JsonBoxes, border_height, iou, match_boxes,  # noqa: E402
                                      noise_sigma, yaw_error_deg)
from cell.perception_vision import CameraModel  # noqa: E402

CAM_Z = 1.60
W, H = 640, 360
F = (W / 2) / math.tan(math.radians(G.D435_HFOV_DEG) / 2)      # 458 px: a phone is about 43 x 21 px, as cam1 at half resolution
TABLE_RGB = (205, 182, 150)
PHONE_RGB = (40, 40, 45)


def overhead_camera():
    # Camera-to-world in USD's row-vector layout: no rotation (looking down -Z, straight down the
    # table), translation in the last row.
    world = np.eye(4)
    world[3, :3] = (0.0, 0.0, CAM_Z)
    return CameraModel.from_intrinsics(F, F, (W - 1) / 2, (H - 1) / 2, world, res=(W, H))


class Phone:
    def __init__(self, x, y, z_top, yaw_deg, length=0.150, width=0.075, colour=PHONE_RGB):
        self.x, self.y, self.z_top, self.yaw_deg, self.length, self.width, self.colour = x, y, z_top, yaw_deg, length, width, colour

    def inside(self, xs, ys):
        c, s = math.cos(math.radians(self.yaw_deg)), math.sin(math.radians(self.yaw_deg))
        dx, dy = xs - self.x, ys - self.y
        along, across = dx * c + dy * s, -dx * s + dy * c
        return (np.abs(along) <= self.length / 2) & (np.abs(across) <= self.width / 2)


def render(camera, phones, noise_m=0.0, seed=0):
    """Depth (m, along the optical axis), RGB and one pixel mask per phone (its visible part),
    with higher phones hiding lower ones. Phones are flat: the top face at z_top."""
    vv, uu = np.mgrid[0:H, 0:W]
    depth = np.full((H, W), CAM_Z, dtype=float)
    rgb = np.empty((H, W, 3), dtype=np.uint8)
    rgb[:] = TABLE_RGB
    masks = []
    for p in sorted(phones, key=lambda p: p.z_top):           # lowest first, higher ones overwrite
        pts = camera.pixels_to_world(uu, vv, np.full((H, W), CAM_Z - p.z_top))
        m = p.inside(pts[..., 0], pts[..., 1])
        depth[m] = CAM_Z - p.z_top
        rgb[m] = p.colour
        masks.append(m)
    visible = []
    for p, m in zip(sorted(phones, key=lambda p: p.z_top), masks):
        visible.append(m & np.isclose(depth, CAM_Z - p.z_top))
    order = sorted(range(len(phones)), key=lambda i: phones[i].z_top)
    by_input = [None] * len(phones)
    for k, i in enumerate(order):
        by_input[i] = visible[k]
    if noise_m > 0:
        depth = depth + np.random.default_rng(seed).normal(0.0, noise_m, depth.shape)
    return depth, rgb, by_input


def loose_box(mask, loose_px=2, conf=0.9):
    ys, xs = np.nonzero(mask)
    return Box(xs.min() - loose_px, ys.min() - loose_px, xs.max() + loose_px, ys.max() + loose_px, conf)


class FixedBoxes:
    def __init__(self, boxes):
        self._boxes = list(boxes)

    def boxes(self, rgb=None, key=None):
        return list(self._boxes)


def perceive(phones, boxes=None, noise_m=0.0, **kw):
    camera = overhead_camera()
    depth, rgb, masks = render(camera, phones, noise_m)
    boxes = [loose_box(m) for m in masks] if boxes is None else boxes
    per = DetectorPerception(FixedBoxes(boxes), **kw)
    return per, per.find_phones_in(rgb, depth, camera, "test"), masks


# --- one flat phone -------------------------------------------------------------------
def test_flat_phone_pose_height_and_size():
    phone = Phone(0.50, 0.15, 0.0085, 30.0)
    per, dets, _ = perceive([phone])
    assert len(dets) == 1
    d = dets[0]
    assert per.last[0]["mode"] == "depth"
    assert math.hypot(d.x - phone.x, d.y - phone.y) < 0.0015
    assert yaw_error_deg(d.yaw_deg, phone.yaw_deg) < 1.0
    assert d.z_top == pytest.approx(phone.z_top, abs=0.0005)
    assert d.tilt_deg < 0.5
    assert d.length == pytest.approx(phone.length, abs=0.010)      # mask_pose spans the 2nd to 98th percentile
    assert d.width == pytest.approx(phone.width, abs=0.010)
    assert d.covered is False and d.model is None and d.confidence == pytest.approx(0.9)
    assert d.path == "test:box0"


@pytest.mark.parametrize("yaw", [0.0, 90.0, 123.0])
def test_yaw_conventions_match_the_truth(yaw):
    phone = Phone(0.40, -0.10, 0.008, yaw)
    _, dets, _ = perceive([phone])
    assert len(dets) == 1
    assert yaw_error_deg(dets[0].yaw_deg, yaw) < 1.0
    assert 0.0 <= dets[0].yaw_deg < 180.0


def test_small_phone_is_whole_not_partly_hidden():
    # the smallest catalogue phone, 115 x 59 mm, must not read as a partly hidden one
    phone = Phone(0.45, 0.10, 0.009, 70.0, length=0.1152, width=0.0586)
    _, dets, _ = perceive([phone])
    assert len(dets) == 1 and dets[0].covered is False


# --- a stacked pair -------------------------------------------------------------------
def stacked_pair():
    low = Phone(0.50, 0.15, 0.0085, 0.0)
    high = Phone(0.59, 0.17, 0.0165, 60.0, colour=(180, 30, 30))      # lying across the lower one's end
    return low, high


def test_stacked_pair_covered_flag_heights_and_centres():
    low, high = stacked_pair()
    per, dets, _ = perceive([low, high])
    assert len(dets) == 2
    d_low, d_high = dets
    assert d_low.covered is True
    assert d_high.covered is False
    assert d_high.z_top == pytest.approx(high.z_top, abs=0.0005)
    assert d_low.z_top == pytest.approx(low.z_top, abs=0.0005)
    assert math.hypot(d_high.x - high.x, d_high.y - high.y) < 0.0015
    assert yaw_error_deg(d_high.yaw_deg, high.yaw_deg) < 1.0
    # the lower phone's pose is that of its visible part (notched by the top phone): roughly on
    # its long axis, which is all the loop needs from a phone it picks last and sees again
    assert yaw_error_deg(d_low.yaw_deg, low.yaw_deg) < 10.0
    assert math.hypot(d_low.x - low.x, d_low.y - low.y) < 0.025


def test_stacked_pair_pick_order_takes_the_top_phone():
    low, high = stacked_pair()
    camera = overhead_camera()
    depth, rgb, masks = render(camera, [low, high])
    per = DetectorPerception(FixedBoxes([loose_box(m) for m in masks]), frames=lambda: (rgb, depth, camera, "live"))
    order = per.pick_order()
    assert [d.path for d in order] == ["live:box1"]
    assert order[0].z_top == pytest.approx(high.z_top, abs=0.0005)


def test_lower_box_is_not_mistaken_for_the_top_phone_even_without_its_box():
    # Only the lower phone's box: the top phone's part inside it spans two sides of the box, the
    # lower phone's visible face reaches all four, so the box settles on the lower phone, covered.
    low, high = stacked_pair()
    camera = overhead_camera()
    depth, rgb, masks = render(camera, [low, high])
    per = DetectorPerception(FixedBoxes([loose_box(masks[0])]))
    dets = per.find_phones_in(rgb, depth, camera)
    assert len(dets) == 1
    assert dets[0].covered is True
    assert dets[0].z_top == pytest.approx(low.z_top, abs=0.0005)


# --- neighbours and duplicates ---------------------------------------------------------
def test_higher_neighbour_in_the_box_corner_does_not_cover():
    # B stands higher (on something else, not on A) and its corner falls inside A's loose box
    a = Phone(0.50, 0.15, 0.0085, 30.0)                        # turned, so its box has empty corners
    b = Phone(0.64, 0.24, 0.0170, 45.0, colour=(30, 120, 30))   # one corner of B in A's box corner
    camera = overhead_camera()
    depth, rgb, masks = render(camera, [a, b])
    b_xy = camera.pixels_to_world(*np.nonzero(masks[1])[::-1], CAM_Z - b.z_top)
    assert not a.inside(b_xy[:, 0], b_xy[:, 1]).any()           # B does not lie on A
    box_a = loose_box(masks[0], loose_px=4)
    u0, u1, v0, v1 = box_a.clipped(W, H)
    assert masks[1][v0:v1, u0:u1].sum() > 20                     # but B is inside A's box
    for boxes in ([box_a, loose_box(masks[1])], [box_a]):
        per = DetectorPerception(FixedBoxes(boxes))
        dets = per.find_phones_in(rgb, depth, camera)
        d = dets[0]
        assert d.covered is False, per.last[0]
        assert math.hypot(d.x - a.x, d.y - a.y) < 0.0015
        assert d.z_top == pytest.approx(a.z_top, abs=0.0005)


def test_second_box_on_the_same_phone_is_dropped():
    phone = Phone(0.50, 0.15, 0.0085, 20.0)
    camera = overhead_camera()
    depth, rgb, masks = render(camera, [phone])
    b = loose_box(masks[0])
    twin = Box(b.x0 + 1, b.y0 - 1, b.x1 + 2, b.y1 + 1, 0.5)
    per = DetectorPerception(FixedBoxes([b, twin]))
    dets = per.find_phones_in(rgb, depth, camera)
    assert len(dets) == 1
    assert [r["reason"] for r in per.last if not r["kept"]] == ["duplicate"]


def test_box_on_bare_table_gives_nothing():
    phone = Phone(0.50, 0.15, 0.0085, 20.0)
    camera = overhead_camera()
    depth, rgb, masks = render(camera, [phone])
    per = DetectorPerception(FixedBoxes([Box(20, 20, 80, 60, 0.3)]))
    assert per.find_phones_in(rgb, depth, camera) == []
    assert per.last[0]["reason"] == "too few pixels"


# --- noisy depth: the colour mask and the averaged plane --------------------------------
def test_noisy_depth_switches_to_colour_and_keeps_centre_yaw_and_coarse_height():
    phone = Phone(0.50, 0.15, 0.0085, 30.0)
    per, dets, _ = perceive([phone], noise_m=0.011)
    assert len(dets) == 1
    rec, d = per.last[0], dets[0]
    assert rec["noisy"] and rec["mode"] == "colour"
    assert rec["sigma"] == pytest.approx(0.011, rel=0.25)
    assert math.hypot(d.x - phone.x, d.y - phone.y) < 0.003
    assert yaw_error_deg(d.yaw_deg, phone.yaw_deg) < 2.0
    assert d.z_top == pytest.approx(phone.z_top, abs=0.003)
    assert d.covered is False


def test_noisy_depth_with_a_table_coloured_phone_falls_back_to_the_box():
    phone = Phone(0.50, 0.15, 0.0085, 0.0, colour=TABLE_RGB)
    per, dets, _ = perceive([phone], noise_m=0.011)
    assert len(dets) == 1
    assert per.last[0]["fill"] == -1.0                 # the box interior
    d = dets[0]
    assert math.hypot(d.x - phone.x, d.y - phone.y) < 0.004
    assert d.z_top == pytest.approx(phone.z_top, abs=0.003)


def test_forced_depth_mode_on_clean_depth_matches_auto():
    phone = Phone(0.50, 0.15, 0.0085, 30.0)
    _, auto, _ = perceive([phone])
    _, forced, _ = perceive([phone], mask="depth")
    assert (auto[0].x, auto[0].y, auto[0].yaw_deg) == pytest.approx((forced[0].x, forced[0].y, forced[0].yaw_deg))


# --- helpers ---------------------------------------------------------------------------
def test_border_height_reads_the_table_past_a_neighbour_in_the_ring():
    z = np.zeros((40, 60))
    z[:, 40:] = 0.009                      # a neighbour across the right third of the ring
    valid = np.ones_like(z, dtype=bool)
    assert border_height(z, valid) == pytest.approx(0.0)
    assert math.isnan(border_height(z, np.zeros_like(valid)))


def test_noise_sigma_on_flat_and_noisy_regions():
    rng = np.random.default_rng(0)
    flat = np.full((50, 80), 0.008)
    valid = np.ones_like(flat, dtype=bool)
    assert noise_sigma(flat, valid) == pytest.approx(0.0, abs=1e-9)
    noisy = flat + rng.normal(0, 0.011, flat.shape)
    assert noise_sigma(noisy, valid) == pytest.approx(0.011, rel=0.2)


def test_json_boxes_round_trip(tmp_path):
    path = tmp_path / "boxes.json"
    table = {"images/a.png": [Box(1, 2, 30, 40, 0.8, "phone")], "images/b.png": []}
    JsonBoxes.write(str(path), table, weights="w.pt", conf=0.25)
    src = JsonBoxes(str(path))
    assert src.meta == {"weights": "w.pt", "conf": 0.25}
    got = src.boxes(None, "images/a.png")
    assert len(got) == 1 and got[0].as_list() == [1.0, 2.0, 30.0, 40.0, 0.8, "phone"]
    assert src.boxes(None, "images/b.png") == []
    with pytest.raises(KeyError):
        src.boxes(None, "images/c.png")
    assert json.load(open(path))["boxes"]["images/a.png"] == [[1.0, 2.0, 30.0, 40.0, 0.8, "phone"]]


def test_box_clipping_and_area():
    b = Box(-3.5, 2.2, 10.7, 5.9)
    assert b.clipped(8, 100) == (0, 8, 2, 7)
    assert b.area() == pytest.approx(14.2 * 3.7)


def test_iou_match_and_merged_boxes():
    truth = [[0, 0, 10, 10], [20, 0, 30, 10], [11, 0, 19, 10]]
    pred = [[1, 0, 11, 10], [19, 0, 30, 11], [50, 50, 60, 60]]
    assert iou([0, 0, 10, 10], [0, 0, 10, 10]) == 1.0 and iou([0, 0, 10, 10], [20, 20, 30, 30]) == 0.0
    pairs, lost_t, lost_p, merged = match_boxes(pred, truth)
    assert sorted(pairs) == [(0, 0), (1, 1)] and lost_t == [2] and lost_p == [2] and merged == []
    wide = [[0, 0, 19, 10]]                      # one box over truth 0 and most of truth 2
    pairs, lost_t, lost_p, merged = match_boxes(wide, truth)
    assert pairs == [(0, 0)] and merged == [0]
    _, _, _, merged = match_boxes(wide, truth, truth_free=[True, True, False])
    assert merged == []                          # the second phone is hidden, not a merge


def test_yaw_error_wraps_at_180():
    assert yaw_error_deg(179.0, 1.0) == pytest.approx(2.0)
    assert yaw_error_deg(0.0, 90.0) == pytest.approx(90.0)
    assert yaw_error_deg(45.0, 225.0) == pytest.approx(0.0)


# --- pick_order's all-covered fallback (cell/perception.py) ----------------------------
class AllCovered(Perception):
    def __init__(self, dets):
        self.dets = dets

    def find_phones(self):
        return self.dets


def det(path, z_top, covered=True, tilt=0.0):
    return Detection(path, None, 0.5, 0.1, z_top, z_top - 0.004, 0.0, None, tilt_deg=tilt, covered=covered)


def test_pick_order_falls_back_to_the_highest_when_everything_looks_covered():
    order = AllCovered([det("a", 0.010), det("b", 0.030), det("c", 0.020)]).pick_order()
    assert [d.path for d in order] == ["b", "c", "a"]


def test_pick_order_prefers_free_phones_when_there_are_any():
    order = AllCovered([det("a", 0.010, covered=False), det("b", 0.030), det("c", 0.020)]).pick_order()
    assert [d.path for d in order] == ["a"]
    assert AllCovered([]).pick_order() == []


# --- the sorting loop's needs (PLAN-v2 area 3 step 3) --------------------------------------
def test_locate_policy_on_noisy_depth_reports_no_tilt_and_not_covered():
    phone = Phone(0.50, 0.15, 0.0085, 30.0)
    per, dets, _ = perceive([phone], noise_m=0.011, noisy_policy="locate")
    assert len(dets) == 1 and per.last[0]["noisy"]
    d = dets[0]
    assert d.tilt_deg == 0.0 and d.covered is False
    assert math.hypot(d.x - phone.x, d.y - phone.y) < 0.004
    assert d.z_top == pytest.approx(phone.z_top, abs=0.003)


def test_locate_policy_with_box_mask_gives_the_centre_and_the_standard_footprint():
    phone = Phone(0.50, 0.15, 0.0085, 30.0)
    per, dets, _ = perceive([phone], noise_m=0.011, noisy_policy="locate", noisy_mask="box")
    assert len(dets) == 1 and per.last[0]["mode"] == "box" and per.last[0]["fill"] == -1.0
    d = dets[0]
    assert math.hypot(d.x - phone.x, d.y - phone.y) < 0.004
    assert (d.length, d.width) == (G.PHONE_SIZE[0], G.PHONE_SIZE[1])
    assert per.noisy_boxes == 1 and per.frames_seen == 1


def test_clean_depth_is_untouched_by_the_noisy_policy():
    phone = Phone(0.50, 0.15, 0.0085, 30.0)
    _, full, _ = perceive([phone])
    _, locate, _ = perceive([phone], noisy_policy="locate", noisy_mask="box")
    assert (full[0].x, full[0].y, full[0].yaw_deg, full[0].tilt_deg) == pytest.approx((locate[0].x, locate[0].y, locate[0].yaw_deg, locate[0].tilt_deg))


def test_keep_filter_drops_detections_outside_the_pickup_area():
    a, b = Phone(0.50, 0.15, 0.0085, 0.0), Phone(0.10, -0.30, 0.0085, 0.0)
    per, dets, _ = perceive([a, b], keep=lambda d: math.hypot(d.x - 0.50, d.y - 0.15) < 0.2)
    assert len(dets) == 1 and per.dropped == 1
    assert math.hypot(dets[0].x - a.x, dets[0].y - a.y) < 0.003


def test_subprocess_boxes_round_trip_through_the_fake_worker():
    import sys
    from cell.perception_detector import SubprocessBoxes
    src = SubprocessBoxes("none", fake=True, python=sys.executable).start()
    try:
        assert src.names == ["phone"] and src.worker_device == "fake"
        out = src.boxes(np.zeros((72, 128, 3), dtype=np.uint8))
        assert len(out) == 1 and (out[0].x0, out[0].y0, out[0].x1, out[0].y1) == (10.0, 20.0, 110.0, 70.0)
        assert out[0].conf == 0.9 and out[0].label == "phone" and src.calls == 1
        out = src.boxes(np.zeros((36, 64, 4), dtype=np.uint8))       # RGBA is cut to RGB
        assert len(out) == 1 and src.calls == 2
    finally:
        src.close()
    assert src.proc is None


def test_noisy_box_mask_ignores_a_tall_object_in_the_box():
    # The arm's tool hanging over a phone after a skipped pick: a 25 x 25 mm block 150 mm up inside
    # the phone's box. The box-interior mask gates it away by the border height and the plane
    # is seeded at the median, so the height stays the phone's.
    phone = Phone(0.50, 0.15, 0.0085, 30.0)
    tool = Phone(0.52, 0.15, 0.150, 0.0, length=0.025, width=0.025, colour=(200, 200, 200))
    camera = overhead_camera()
    depth, rgb, masks = render(camera, [phone, tool], noise_m=0.011)
    per = DetectorPerception(FixedBoxes([loose_box(masks[0] | masks[1])]), noisy_policy="locate", noisy_mask="box")
    dets = per.find_phones_in(rgb, depth, camera, "test")
    assert len(dets) == 1
    assert dets[0].z_top == pytest.approx(phone.z_top, abs=0.004)
    assert dets[0].z_max < 0.05


def test_a_box_on_the_arm_does_not_claim_a_phone_s_pixels():
    # sort-v5-exact.log (run of 2026-12-18 15:20): the last phone's box (conf 0.93) was dropped as a
    # duplicate because a large box round the parked arm, resolved first (higher), had claimed
    # the region. A set higher than a phone stack claims nothing; a box far larger than a phone
    # is not looked at.
    phone = Phone(0.50, 0.15, 0.0085, 0.0)
    link = Phone(0.10, 0.15, 0.30, 0.0, length=0.30, width=0.05, colour=(230, 230, 230))     # an arm link 300 mm up, beside the phone (perspective spreads it)
    camera = overhead_camera()
    depth, rgb, masks = render(camera, [phone, link], noise_m=0.0)
    arm_box = loose_box(masks[1] | masks[0], loose_px=4, conf=0.4)                            # the detector's box round the arm, spanning the phone
    per = DetectorPerception(FixedBoxes([arm_box, loose_box(masks[0])]))
    dets = per.find_phones_in(rgb, depth, camera, "test")
    assert per.last[0]["reason"] in ("box too big", "too few pixels")      # the link's set is too high, the phone's part does not fill it
    assert len(dets) == 1 and math.hypot(dets[0].x - phone.x, dets[0].y - phone.y) < 0.003
    # a box several phones wide (the whole arm) is not looked at
    wide = Box(0, 0, 300, 120, 0.4)
    per = DetectorPerception(FixedBoxes([wide, loose_box(masks[0])]))
    dets = per.find_phones_in(rgb, depth, camera, "test")
    assert per.last[0]["reason"] == "box too big" and len(dets) == 1
    # a box of plausible size whose planar set is the link alone still makes no detection
    link_only = Phone(0.30, 0.15, 0.30, 0.0, length=0.08, width=0.04, colour=(230, 230, 230))
    depth, rgb, masks = render(camera, [phone, link_only], noise_m=0.0)
    per = DetectorPerception(FixedBoxes([loose_box(masks[1]), loose_box(masks[0])]))
    dets = per.find_phones_in(rgb, depth, camera, "test")
    assert len(dets) == 1 and per.last[0]["reason"] == "too few pixels"


def test_worker_stdout_guard_keeps_protocol_clean(tmp_path):
    """A library print before the hello (ultralytics' first-run settings line on a fresh machine) must not
    corrupt the length-prefixed protocol: the worker moves fd 1 to stderr and keeps a private handle."""
    import subprocess, sys, os
    from cell.detector_worker import LENGTH, _read_exact
    import json
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    proc = subprocess.Popen([sys.executable, "-m", "cell.detector_worker", "--fake", "--noise-test"],
                            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, cwd=root)
    try:
        n, = LENGTH.unpack(_read_exact(proc.stdout, LENGTH.size))
        hello = json.loads(_read_exact(proc.stdout, n))
        assert hello["ready"] is True and hello["device"] == "fake"
    finally:
        proc.stdin.close(); proc.wait(timeout=10)
    assert b"noise before the hello" in proc.stderr.read()
