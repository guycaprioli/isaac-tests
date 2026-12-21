"""cell.pile_top: the pile top from synthetic overhead depth frames, its validity and age, and the heights derived from it
(issues #114, #161; FMEA row G10)."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from cell import pile_top as PT  # noqa: E402

CENTRE = (0.0, 0.457)
CAM_Z = 1.2


class DownCamera:
    """A pinhole straight down at (CENTRE, CAM_Z): 87 deg across W pixels (a D455-like footprint)."""

    def __init__(self, W=320, H=200, hfov_deg=87.0):
        self.W, self.H = W, H
        self.f = (W / 2) / math.tan(math.radians(hfov_deg / 2))

    def pixels_to_world(self, u, v, d):
        u, v, d = (np.asarray(a, dtype=float) for a in (u, v, d))
        x = CENTRE[0] + (u - self.W / 2) / self.f * d
        y = CENTRE[1] - (v - self.H / 2) / self.f * d
        return np.stack([x, y, CAM_Z - d], axis=-1)


def render(cam, height_fn):
    """Depth of a height field under the camera: a few fixed-point steps of d = CAM_Z - h(x(d), y(d))."""
    vv, uu = np.mgrid[0:cam.H, 0:cam.W].astype(float)
    d = np.full(uu.shape, CAM_Z)
    for _ in range(6):
        p = cam.pixels_to_world(uu, vv, d)
        d = CAM_Z - height_fn(p[..., 0], p[..., 1])
    return d


def mound(top_m, side=0.14):
    """A stepped mound: a 0.30 m square at 40 percent of the top, a `side` square at the top (a phone cap on a support)."""
    def h(x, y):
        dx, dy = np.abs(x - CENTRE[0]), np.abs(y - CENTRE[1])
        z = np.zeros_like(x)
        z = np.where((dx < 0.15) & (dy < 0.15), 0.4 * top_m, z)
        return np.where((dx < side / 2) & (dy < side / 2), top_m, z)
    return h


def flat(x, y):
    return np.zeros_like(x)


def test_flat_table_reads_zero_and_is_valid():
    cam = DownCamera()
    e = PT.pile_top_from_depth(render(cam, flat), cam, CENTRE)
    assert e.valid and abs(e.z_m) < 0.002 and e.n_valid == e.n_patch > PT.PILE_TOP_MIN_POINTS


@pytest.mark.parametrize("top", [0.20, 0.305])
def test_a_tall_mound_reads_its_top(top):
    cam = DownCamera()
    e = PT.pile_top_from_depth(render(cam, mound(top)), cam, CENTRE)
    assert e.valid and abs(e.z_m - top) < 0.005, e


def test_holes_are_left_out_and_too_many_make_it_invalid():
    cam = DownCamera()
    d = render(cam, mound(0.305))
    rng = np.random.default_rng(3)
    holed = d.copy()
    m = rng.uniform(size=d.shape)
    holed[m < 0.20] = 0.0
    holed[(m >= 0.20) & (m < 0.40)] = np.nan           # 40 percent of the frame without depth, inside the mound as well
    e = PT.pile_top_from_depth(holed, cam, CENTRE)
    assert e.valid and abs(e.z_m - 0.305) < 0.005 and e.n_valid < 0.7 * e.n_patch
    swiss = d.copy()
    swiss[rng.uniform(size=d.shape) < 0.9] = np.inf    # 90 percent holes: under the 20 percent valid share
    bad = PT.pile_top_from_depth(swiss, cam, CENTRE)
    assert not bad.valid and "hold depth" in bad.reason and bad.z_m is None


def test_flying_pixels_and_the_arm_do_not_lift_the_top():
    cam = DownCamera()
    d = render(cam, mound(0.20))
    d[100, 160] = CAM_Z - 0.40          # one flying pixel at 0.40 m inside the patch
    d[60:70, 150:170] = CAM_Z - 0.80    # the arm over the pile at 0.8 m: above PILE_TOP_Z_MAX_M, not the pile
    e = PT.pile_top_from_depth(d, cam, CENTRE)
    assert e.valid and abs(e.z_m - 0.20) < 0.005


def test_noise_moves_the_top_by_less_than_a_centimetre():
    cam = DownCamera()
    d = render(cam, mound(0.305)) + np.random.default_rng(1).normal(0, 0.003, (200, 320))
    e = PT.pile_top_from_depth(d, cam, CENTRE)
    assert e.valid and abs(e.z_m - 0.305) < 0.010


def test_stale_frame_is_not_valid_and_a_bad_frame_keeps_the_last_good_one():
    cam, now = DownCamera(), [0.0]
    src = PT.PileTopSource(CENTRE, clock=lambda: now[0], max_age_s=120.0)
    assert not src().valid and "no overhead frame" in src().reason
    src.update(render(cam, mound(0.20)), cam)
    now[0] = 60.0
    e = src()
    assert e.valid and abs(e.age_s - 60.0) < 1e-9 and abs(e.z_m - 0.20) < 0.005
    src.update(np.zeros((200, 320)), cam)           # a frame with no depth: the last valid estimate is kept
    assert src().valid and src.invalid_frames == 1
    now[0] = 200.0
    old = src()
    assert not old.valid and "old" in old.reason and old.age_s == pytest.approx(200.0)


def test_filter_height_follows_only_a_tall_top():
    cam = DownCamera()
    src = PT.PileTopSource(CENTRE, clock=lambda: 0.0)
    src.update(render(cam, mound(0.08)), cam)
    assert src.filter_height_m() == 0.10                 # at or below the assumed top: today's 0.10 m
    src.update(render(cam, mound(0.305)), cam)
    assert src.filter_height_m() == pytest.approx(0.305 + PT.PILE_FILTER_SLACK_M, abs=0.006)


def top(z):
    return PT.PileTop(z, True)


def test_heights_today_up_to_the_assumed_top_and_top_plus_margin_above():
    assert PT.pile_heights(None, 150.0).hover_mm == 150.0 and not PT.pile_heights(None, 150.0).tall
    for z in (0.0, 0.05, 0.10):
        h = PT.pile_heights(top(z), 150.0)
        assert h.ok and h.hover_mm == 150.0 and not h.tall and h.floor_mm is None
    h20, h30 = PT.pile_heights(top(0.20), 150.0), PT.pile_heights(top(0.305), 150.0)
    assert h20.tall and h20.hover_mm == pytest.approx(350.0) and h20.floor_mm == pytest.approx(350.0)
    assert h30.tall and h30.hover_mm == pytest.approx(455.0)
    big = PT.pile_heights(top(0.40), 150.0)
    assert not big.ok and big.code == PT.CODE_PILE_TOO_TALL and "envelope" in big.reason
    unk = PT.pile_heights(PT.PileTop(None, False, reason="no overhead frame yet"), 150.0)
    assert not unk.ok and unk.code == PT.CODE_PILE_TOP_UNKNOWN and "unknown" in unk.reason


def test_transit_under_top_endpoint_rule():
    c = CENTRE
    over = (0.0, 457.0)
    pad = (300.0, -300.0)
    assert PT.transit_under_top((*pad, 150.0), (*over, 455.0), None, c) == ""           # no floor: today's behaviour
    assert PT.transit_under_top((*pad, 455.0), (*over, 455.0), 455.0, c) == ""
    why = PT.transit_under_top((*pad, 150.0), (*over, 455.0), 455.0, c)
    assert "start" in why and "150" in why
    assert "target" in PT.transit_under_top((*pad, 455.0), (*over, 300.0), 455.0, c)
    assert PT.transit_under_top((*pad, 150.0), (-300.0, -300.0, 150.0), 455.0, c) == ""   # neither end over the pile patch


def test_a_frame_with_the_arm_over_the_patch_does_not_move_the_top():
    """tall_pile30 2026-12-21: an arm left over the pile read as a 0.442 m top. Such a frame is counted, not used."""
    cam, now = DownCamera(), [0.0]
    src = PT.PileTopSource(CENTRE, clock=lambda: now[0])
    src.update(render(cam, mound(0.305)), cam)
    arm_in = render(cam, mound(0.305))
    arm_in[60:140, 120:200] = CAM_Z - 0.44
    src.update(arm_in, cam, occluded="the arm is over the pile patch")
    e = src()
    assert e.valid and abs(e.z_m - 0.305) < 0.005 and src.occluded_frames == 1 and src.invalid_frames == 1
    assert src.filter_height_m() == pytest.approx(0.305 + PT.PILE_FILTER_SLACK_M, abs=0.006)


class _Arm:
    def __init__(self, pos, code=0):
        self.pos, self.code = pos, code

    def get_position(self):
        return self.code, self.pos


def test_arm_over_patch_from_the_tcp():
    assert "over the pile patch" in PT.arm_over_patch(_Arm([0.0, 457.0, 475.0, 180, 0, 0]), CENTRE)
    assert PT.arm_over_patch(_Arm([300.0, -300.0, 150.0, 180, 0, 0]), CENTRE) == ""      # at a pad
    assert PT.arm_over_patch(_Arm(None, code=-1), CENTRE) == ""
