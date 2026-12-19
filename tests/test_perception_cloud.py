"""The point-cloud split (cell/perception_cloud.py) on synthetic depth, without a stage: an
overhead camera looking straight down, phones as flat (or tilted) rectangles at known poses,
the table at z = 0. Two touching coplanar rectangles, a stacked pair, one phone alone, and
the fallback wired into DetectorPerception. Run in the Isaac venv (USD is not needed):
    source ~/env_isaacsim/bin/activate && python -m pytest tests/test_perception_cloud.py -q
"""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from cell import geometry as G  # noqa: E402
from cell.perception_cloud import (CloudSettings, PHONE_MAX_AREA, cloud_detections, face_is_oversize,  # noqa: E402
                                   split_region)
from cell.perception_detector import Box, DetectorPerception, yaw_error_deg  # noqa: E402
from cell.perception_vision import CameraModel  # noqa: E402

CAM_Z = 1.60
W, H = 1280, 720
F = (W / 2) / math.tan(math.radians(G.D435_HFOV_DEG) / 2)      # 925 px: a phone is about 87 x 43 px, as cam1
TABLE_RGB = (205, 182, 150)
DARK = (40, 40, 45)
WHITE = (230, 230, 225)


def overhead_camera():
    world = np.eye(4)
    world[3, :3] = (0.0, 0.0, CAM_Z)
    return CameraModel.from_intrinsics(F, F, (W - 1) / 2, (H - 1) / 2, world, res=(W, H))


class Phone:
    def __init__(self, x, y, z_top, yaw_deg, length=0.150, width=0.075, colour=DARK, tilt_deg=0.0):
        self.x, self.y, self.z_top, self.yaw_deg = x, y, z_top, yaw_deg
        self.length, self.width, self.colour, self.tilt_deg = length, width, colour, tilt_deg

    def local(self, xs, ys):
        c, s = math.cos(math.radians(self.yaw_deg)), math.sin(math.radians(self.yaw_deg))
        dx, dy = xs - self.x, ys - self.y
        return dx * c + dy * s, -dx * s + dy * c

    def inside(self, xs, ys):
        along, across = self.local(xs, ys)
        return (np.abs(along) <= self.length / 2) & (np.abs(across) <= self.width / 2)

    def height(self, xs, ys):
        """Top face height: z_top at the centre, rising along the long axis by the tilt."""
        along, _ = self.local(xs, ys)
        return self.z_top + along * math.tan(math.radians(self.tilt_deg))


def render(camera, phones):
    """Exact depth (m), RGB and one visible mask per phone; higher phones hide lower ones. The
    table plane is sampled first, then each phone's top face by its own height field."""
    vv, uu = np.mgrid[0:H, 0:W]
    z = np.zeros((H, W))
    rgb = np.empty((H, W, 3), dtype=np.uint8)
    rgb[:] = TABLE_RGB
    owner = np.full((H, W), -1)
    for i, p in enumerate(phones):
        # a pixel's world xy depends on the height it hits: sample at the face's own height
        # (twice for a tilted face), not at the table plane 8 mm lower
        hz = np.full((H, W), p.z_top)
        for _ in range(2):
            w = camera.pixels_to_world(uu, vv, CAM_Z - hz)
            xs, ys = w[..., 0], w[..., 1]
            hz = p.height(xs, ys)
        m = p.inside(xs, ys)
        take = m & (hz > z)
        z[take] = hz[take]
        rgb[take] = p.colour
        owner[take] = i
    depth = CAM_Z - z            # straight-down camera: depth along the axis is the camera height minus z
    return depth, rgb, [owner == i for i in range(len(phones))]


def run(phones, region=None, **kw):
    camera = overhead_camera()
    depth, rgb, masks = render(camera, phones)
    res = split_region(depth, camera, rgb, region, settings=CloudSettings(**kw))
    dets, _, _ = cloud_detections(depth, camera, rgb, settings=CloudSettings(**kw), region=region)
    return res, dets, masks, (depth, rgb, camera)


def nearest(dets, phone):
    return min(dets, key=lambda d: math.hypot(d.x - phone.x, d.y - phone.y))


# --- one phone alone --------------------------------------------------------------------
def test_one_phone_is_one_candidate_with_its_pose():
    phone = Phone(0.50, 0.15, 0.008, 30.0)
    res, dets, _, _ = run([phone])
    assert len(res.candidates) == 1 and res.cuts == 0
    c = res.candidates[0]
    assert not c.oversize and c.rectangularity > 0.85 and c.origin == "component"
    assert len(dets) == 1
    d = dets[0]
    assert math.hypot(d.x - phone.x, d.y - phone.y) < 0.0015
    assert yaw_error_deg(d.yaw_deg, phone.yaw_deg) < 1.0
    assert d.z_top == pytest.approx(0.008, abs=0.0005)
    assert d.covered is False


def test_the_table_alone_gives_nothing():
    camera = overhead_camera()
    depth, rgb, _ = render(camera, [])
    res = split_region(depth, camera, rgb)
    assert res.candidates == []


# --- two touching coplanar rectangles -------------------------------------------------
@pytest.mark.parametrize("yaw", [0.0, 35.0])
def test_two_coplanar_phones_side_by_side_same_colour_are_cut_apart(yaw):
    # long sides touching: a 150 x 150 mm square, oversize in width, no height or colour cue
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    a = Phone(0.50, 0.10, 0.008, yaw)
    b = Phone(0.50 - s * 0.075, 0.10 + c * 0.075, 0.008, yaw)
    res, dets, _, _ = run([a, b])
    assert len(res.candidates) == 2, [(x.origin, x.rect_size) for x in res.candidates]
    assert res.cuts == 1 and all(x.origin == "cut:geometry" for x in res.candidates)
    for p in (a, b):
        d = nearest(dets, p)
        assert math.hypot(d.x - p.x, d.y - p.y) < 0.003
        assert yaw_error_deg(d.yaw_deg, yaw) < 2.0
        assert d.width == pytest.approx(0.075, abs=0.008)


def test_two_coplanar_phones_end_to_end_are_cut_apart():
    a = Phone(0.40, 0.20, 0.008, 90.0)
    b = Phone(0.40, 0.35, 0.008, 90.0, colour=WHITE)        # 300 mm long together: oversize
    res, dets, _, _ = run([a, b])
    assert len(res.candidates) == 2
    assert res.candidates[0].origin.startswith("cut:")
    for p in (a, b):
        d = nearest(dets, p)
        assert math.hypot(d.x - p.x, d.y - p.y) < 0.003


def test_two_coplanar_phones_in_an_l_shape_use_the_colour_seam():
    # b's end touches a's side at a right angle: poor rectangularity, two colours
    a = Phone(0.50, 0.10, 0.008, 0.0)
    b = Phone(0.50 + 0.030, 0.10 + 0.0375 + 0.075, 0.008, 90.0, colour=WHITE)
    res, dets, _, _ = run([a, b])
    assert len(res.candidates) == 2, [(x.origin, x.rect_size) for x in res.candidates]
    assert all(x.origin in ("cut:colour", "cut:geometry") for x in res.candidates)
    for p in (a, b):
        d = nearest(dets, p)
        assert math.hypot(d.x - p.x, d.y - p.y) < 0.003
        assert yaw_error_deg(d.yaw_deg, p.yaw_deg) < 2.0


def test_a_small_and_a_large_phone_side_by_side():
    # the smallest and the largest catalogue phones touching along their long sides
    a = Phone(0.50, 0.10, 0.008, 0.0, length=0.1152, width=0.0586)
    b = Phone(0.50, 0.10 + 0.0293 + 0.0379, 0.008, 0.0, length=0.1599, width=0.0758)
    res, dets, _, _ = run([a, b])
    assert len(res.candidates) == 2
    for p in (a, b):
        d = nearest(dets, p)
        assert math.hypot(d.x - p.x, d.y - p.y) < 0.003


# --- a stacked pair, a tilted neighbour -----------------------------------------------
def test_stacked_pair_separates_by_the_height_step():
    low = Phone(0.50, 0.15, 0.008, 0.0)
    top = Phone(0.50 + 0.050, 0.15 + 0.030, 0.016, 20.0, colour=WHITE)
    res, dets, _, _ = run([low, top])
    assert len(res.candidates) == 2
    assert res.cuts == 0                                   # the step alone does it
    d_top = nearest(dets, top)
    assert math.hypot(d_top.x - top.x, d_top.y - top.y) < 0.002
    assert d_top.z_top == pytest.approx(0.016, abs=0.0007)
    assert yaw_error_deg(d_top.yaw_deg, 20.0) < 1.5
    d_low = nearest(dets, low)
    assert d_low.z_top == pytest.approx(0.008, abs=0.0007)
    assert d_low.covered is False


def test_tilted_phone_leaning_on_a_flat_one_comes_apart():
    # b rests on a's edge: at the contact its face is at a's height (no step) and it rises
    # away at 10 degrees; the normal test or the plane split must separate them
    a = Phone(0.50, 0.10, 0.008, 0.0)
    b = Phone(0.50, 0.10 + 0.075 + 0.002, 0.016, 90.0, tilt_deg=10.0, colour=DARK)
    res, dets, _, _ = run([a, b])
    assert len(res.candidates) == 2, [(x.origin, x.rect_size, x.z) for x in res.candidates]
    d_a = nearest(dets, a)
    assert math.hypot(d_a.x - a.x, d_a.y - a.y) < 0.003
    assert d_a.tilt_deg < 1.5
    d_b = nearest(dets, b)
    assert d_b.tilt_deg == pytest.approx(10.0, abs=1.5)


def test_a_region_limits_the_split_to_the_box():
    a = Phone(0.50, 0.10, 0.008, 0.0)
    far = Phone(0.20, -0.20, 0.008, 60.0)
    camera = overhead_camera()
    u, v, _ = camera.world_to_pixel((a.x, a.y, a.z_top))
    region = (int(u) - 95, int(u) + 95, int(v) - 50, int(v) + 50)
    depth, rgb, _ = render(camera, [a, far])
    res = split_region(depth, camera, rgb, region)
    assert len(res.candidates) == 1
    assert res.candidates[0].mask.shape == (100, 190)


# --- the trigger and the fallback inside DetectorPerception -----------------------------
def test_face_is_oversize_trigger():
    assert not face_is_oversize(0.150, 0.075)
    assert not face_is_oversize(0.1609, 0.0761)                 # the biggest catalogue dimensions together
    assert face_is_oversize(0.150, 0.150)                       # two phones side by side
    assert face_is_oversize(0.300, 0.075)                       # two end to end
    assert face_is_oversize(0.200, 0.080)                       # over 1.3 x the largest footprint


class FixedBoxes:
    def __init__(self, boxes):
        self._boxes = list(boxes)

    def boxes(self, rgb=None, key=None):
        return list(self._boxes)


def loose_box(mask, loose_px=3):
    ys, xs = np.nonzero(mask)
    return Box(xs.min() - loose_px, ys.min() - loose_px, xs.max() + loose_px, ys.max() + loose_px, 0.9)


def test_detector_perception_splits_a_merged_box_with_the_cloud_fallback():
    a = Phone(0.50, 0.10, 0.008, 20.0)
    c, s = math.cos(math.radians(20.0)), math.sin(math.radians(20.0))
    b = Phone(0.50 - s * 0.075, 0.10 + c * 0.075, 0.008, 20.0)
    camera = overhead_camera()
    depth, rgb, masks = render(camera, [a, b])
    merged = loose_box(masks[0] | masks[1])                      # the detector drew one box round both
    without = DetectorPerception(FixedBoxes([merged]), cloud_fallback=False)
    dets0 = without.find_phones_in(rgb, depth, camera, "t")
    assert len(dets0) == 1 and face_is_oversize(dets0[0].length, dets0[0].width)
    with_ = DetectorPerception(FixedBoxes([merged]), cloud_fallback=True)
    dets = with_.find_phones_in(rgb, depth, camera, "t")
    assert len(dets) == 2
    assert with_.cloud_splits == 1
    assert sorted(d.path for d in dets) == ["t:box0.0", "t:box0.1"]
    assert with_.last[0]["cloud"]["orphans"] == 1
    for p in (a, b):
        d = nearest(dets, p)
        assert math.hypot(d.x - p.x, d.y - p.y) < 0.003
        assert yaw_error_deg(d.yaw_deg, 20.0) < 2.0
        assert not face_is_oversize(d.length, d.width)
        assert d.covered is False
    rec = with_.last[0]
    assert rec["cloud"]["candidates"] == 2 and rec["det"] is dets[0]


def test_a_piece_another_box_covers_is_left_to_that_box():
    # one detector box round both phones and a second box on phone b alone: the first box's
    # phone is a (its face without b's pixels), b stays with its own box, no duplicate
    a = Phone(0.50, 0.10, 0.008, 0.0)
    b = Phone(0.50, 0.10 + 0.075, 0.008, 0.0, colour=WHITE)
    camera = overhead_camera()
    depth, rgb, masks = render(camera, [a, b])
    per = DetectorPerception(FixedBoxes([loose_box(masks[0] | masks[1]), loose_box(masks[1])]), cloud_fallback=True)
    dets = per.find_phones_in(rgb, depth, camera, "t")
    assert sorted(d.path for d in dets) == ["t:box0", "t:box1"]
    assert per.cloud_splits == 0 and per.last[0]["cloud"]["pieces"] == 2 and per.last[0]["cloud"]["orphans"] == 0
    d_a, d_b = dets
    assert math.hypot(d_a.x - a.x, d_a.y - a.y) < 0.003 and d_a.width == pytest.approx(0.075, abs=0.008)
    assert math.hypot(d_b.x - b.x, d_b.y - b.y) < 0.003


def test_detector_perception_leaves_a_single_phone_box_alone():
    a = Phone(0.50, 0.10, 0.008, 20.0)
    camera = overhead_camera()
    depth, rgb, masks = render(camera, [a])
    per = DetectorPerception(FixedBoxes([loose_box(masks[0])]), cloud_fallback=True)
    dets = per.find_phones_in(rgb, depth, camera, "t")
    assert len(dets) == 1 and per.cloud_splits == 0 and dets[0].path == "t:box0"


def test_noisy_depth_still_returns_candidates():
    # D435 noise at 1.6 m: the split must not fall over; two touching phones of different
    # colours still come out as two by the colour seam, or as one: either way no crash and
    # every candidate is a phone-sized or oversize footprint
    from cell.depth_noise import realsense_like
    from cell.perception_detector import noise_sigma
    from cell.perception_cloud import region_points
    a = Phone(0.50, 0.10, 0.008, 0.0)
    b = Phone(0.50, 0.10 + 0.075, 0.008, 0.0, colour=WHITE)
    camera = overhead_camera()
    depth, rgb, masks = render(camera, [a, b])
    noisy = realsense_like(depth, "D435", np.random.default_rng(3))
    u, v, _ = camera.world_to_pixel((a.x, a.y + 0.0375, a.z_top))
    region = (int(u) - 60, int(u) + 60, int(v) - 70, int(v) + 70)
    pts, valid, _ = region_points(noisy, camera, region)
    sigma = noise_sigma(pts[..., 2], valid)
    assert sigma > 0.005
    res = split_region(noisy, camera, rgb, region, sigma=sigma)
    assert 1 <= len(res.candidates) <= 3
    assert all(c.area >= 4e-4 for c in res.candidates)


def test_assigning_pixels_to_no_candidate_is_a_no_op():
    """stuck_stack, clean-up hover: split_points returned no candidate and np.argmin raised on an empty sequence."""
    from types import SimpleNamespace
    from cell.perception_cloud import _assign_pixels
    grid = SimpleNamespace(nx=2, ny=2)
    assert _assign_pixels(grid, [], np.zeros((0, 3)), np.zeros(0), np.zeros(0, dtype=int), CloudSettings(), 0.003, np.zeros(4, dtype=bool)) is None
