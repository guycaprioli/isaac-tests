"""cell/brand.py without the network: the crop geometry classify-v1 trained on, the
product-of-experts fusion and its threshold. Run in the Isaac venv:
    source ~/env_isaacsim/bin/activate && python -m pytest tests/test_brand.py -q
"""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from cell.brand import BRANDS, bbox_of_points, crop_box, crop_from, fuse, touches_border  # noqa: E402

T = 0.826           # the threshold classify-v1 wrote (brand-calibration.json), rounded


def vec(**kw):
    """A probability vector over BRANDS from named masses; the rest is spread evenly."""
    p = np.zeros(len(BRANDS))
    for k, v in kw.items():
        p[BRANDS.index(k)] = v
    rest = 1.0 - p.sum()
    free = p == 0
    p[free] = rest / max(1, free.sum())
    return p


# --- crops -----------------------------------------------------------------------
def test_crop_box_pads_by_fifteen_percent_of_the_longer_side_and_clips():
    assert crop_box((100, 50, 80, 40), 1280, 720) == (88, 38, 192, 102)       # pad = int(0.15 * 80) = 12
    assert crop_box((2, 3, 80, 40), 1280, 720) == (0, 0, 94, 55)              # clipped at the top left
    assert crop_box((1230, 700, 80, 40), 1280, 720) == (1218, 688, 1280, 720)  # clipped at the bottom right


def test_crop_from_cuts_the_padded_box_and_drops_alpha():
    img = np.zeros((720, 1280, 4), dtype=np.uint8)
    img[38:102, 88:192, :3] = 7
    crop = crop_from(img, (100, 50, 80, 40))
    assert crop.shape == (64, 104, 3) and crop.min() == 7
    assert crop_from(img, (5, 5, 1, 1)) is None


def test_bbox_of_points_and_border_test():
    assert bbox_of_points([10, 50, 30], [5, 25, 15]) == (10.0, 5.0, 40.0, 20.0)
    assert not touches_border((100, 100, 50, 50), 1280, 720)
    assert touches_border((0, 100, 50, 50), 1280, 720)
    assert touches_border((1200, 100, 80, 50), 1280, 720)
    assert touches_border((100, 680, 50, 40), 1280, 720)


# --- fusion -----------------------------------------------------------------------
def test_fuse_one_view_is_that_view():
    p = vec(apple=0.9)
    brand, conf, fused = fuse([p], T)
    assert brand == "apple" and conf == pytest.approx(0.9) and fused == pytest.approx(p)


def test_fuse_agreeing_views_grow_more_confident():
    p = vec(samsung=0.7)
    alone = fuse([p], T)
    both = fuse([p, p], T)
    assert alone[0] is None and alone[1] == pytest.approx(0.7)
    assert both[0] == "samsung" and both[1] > 0.9
    # the product of experts, renormalised: 0.49 / (0.49 + 4 * 0.075^2)
    assert both[1] == pytest.approx(0.49 / (0.49 + 4 * 0.075 ** 2))


def test_fuse_a_sure_back_view_overrides_an_unsure_screen_view():
    screen = vec(google=0.55, apple=0.25)             # a face-up phone seen from above
    back = vec(apple=0.97)                            # the station sees the logo
    brand, conf, _ = fuse([screen, back], T)
    assert brand == "apple" and conf > T
    brand2, conf2, _ = fuse([screen, screen, back], T)
    assert brand2 == "apple" and conf2 > T


def test_fuse_disagreeing_sure_views_cancel_to_unknown():
    a, b = vec(apple=0.9), vec(samsung=0.9)
    brand, conf, fused = fuse([a, b], T)
    assert brand is None
    assert fused[BRANDS.index("apple")] == pytest.approx(fused[BRANDS.index("samsung")])
    assert conf < T


def test_fuse_result_is_a_distribution_and_ignores_empty_views():
    views = [vec(motorola=0.6), None, [], vec(motorola=0.5, other=0.3)]
    brand, conf, fused = fuse(views, T)
    assert fused.sum() == pytest.approx(1.0) and (fused >= 0).all()
    assert brand == "motorola" and conf == pytest.approx(fused.max())


def test_fuse_with_no_views_is_unknown():
    brand, conf, fused = fuse([], T)
    assert brand is None and conf == 0.0 and fused == pytest.approx(np.full(len(BRANDS), 0.2))


def test_fuse_weights_are_exponents():
    p = vec(apple=0.7)
    half = fuse([p, p], T, weights=[0.5, 0.5])
    one = fuse([p], T)
    assert half[1] == pytest.approx(one[1])            # two half votes equal one full vote
    assert half[0] is None


def test_fuse_threshold_is_inclusive_and_names_the_argmax():
    p = vec(other=0.5, apple=0.3)
    assert fuse([p], 0.5)[0] == "other"
    assert fuse([p], 0.501)[0] is None
    assert fuse([p], 0.5, brands=["a", "s", "g", "m", "o"])[0] == "o"


def test_view_weights_make_the_same_face_one_witness():
    from cell.brand import VIEW_WEIGHTS
    assert VIEW_WEIGHTS["cam1"] + VIEW_WEIGHTS["wrist"] == pytest.approx(1.0)
    assert VIEW_WEIGHTS["station"] == 1.0
    screen = vec(other=0.42, apple=0.3)
    wrist = vec(other=0.97)
    back = vec(apple=0.97)
    same_face = fuse([screen, wrist], T, weights=[0.5, 0.5])
    assert same_face[0] in (None, "other")
    three = fuse([screen, wrist, back], T, weights=[0.5, 0.5, 1.0])
    assert three[0] == "apple"                         # the independent back view decides
    plain = fuse([screen, wrist, back], T)
    assert plain[0] is None                           # with full votes the two screen views cancel it
