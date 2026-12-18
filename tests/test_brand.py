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


# --- the "screen" class of classify-v2 ----------------------------------------------
B6 = BRANDS + ["screen"]


def vec6(**kw):
    p = np.zeros(len(B6))
    for k, v in kw.items():
        p[B6.index(k)] = v
    rest = 1.0 - p.sum()
    free = p == 0
    p[free] = rest / max(1, free.sum())
    return p


def test_brand_mass_spreads_the_screen_mass_over_the_brands():
    from cell.brand import brand_mass
    p = np.array([0.1, 0.0, 0.0, 0.0, 0.0, 0.9])
    m = brand_mass(p, B6)
    assert m == pytest.approx([0.28, 0.18, 0.18, 0.18, 0.18, 0.0])
    assert m.sum() == pytest.approx(1.0)
    five = vec(apple=0.7)
    assert brand_mass(five, BRANDS) == pytest.approx(five)       # a five-class vector passes unchanged


def test_a_lone_screen_view_fuses_to_unknown():
    brand, conf, fused = fuse([vec6(screen=0.95)], T, brands=B6)
    assert brand is None and conf < 0.3
    assert fused[B6.index("screen")] == 0.0 and fused.sum() == pytest.approx(1.0)
    # a confident screen reading never names a brand, however the brand remainder leans
    brand2, conf2, _ = fuse([np.array([0.0, 0.0, 0.0, 0.0, 0.12, 0.88])], T, brands=B6)
    assert brand2 is None and conf2 < T


def test_a_screen_view_does_not_pull_a_sure_back_view_down():
    screen = vec6(screen=0.9, other=0.05)             # the wrist saw the screen, leaning "other"
    back = vec6(apple=0.97)                           # the station saw the logo
    alone = fuse([back], T, brands=B6)
    both = fuse([screen, back], T, brands=B6)
    assert both[0] == "apple" and both[1] >= alone[1] - 0.02
    three = fuse([screen, screen, back], T, brands=B6, weights=[0.5, 0.5, 1.0])
    assert three[0] == "apple" and three[1] > T


def test_fuse_with_six_classes_and_no_views_is_uniform_over_the_brands():
    brand, conf, fused = fuse([], T, brands=B6)
    assert brand is None and conf == 0.0
    assert fused == pytest.approx([0.2, 0.2, 0.2, 0.2, 0.2, 0.0])


def test_fused_answer_is_never_screen():
    for p in (vec6(screen=0.99), vec6(screen=0.5, samsung=0.45), vec6(screen=0.34, google=0.33, apple=0.33)):
        brand, conf, fused = fuse([p], 0.0, brands=B6)
        assert brand in BRANDS and fused[B6.index("screen")] == 0.0
    brand, conf, _ = fuse([vec6(screen=0.5, samsung=0.45)], T, brands=B6)
    assert brand is None and conf == pytest.approx(0.55)          # 0.45 + 0.5 / 5


def test_decide_maps_screen_to_unknown_without_the_network(tmp_path):
    import json
    from cell.brand import BrandClassifier
    cal = tmp_path / "brand-calibration.json"
    cal.write_text(json.dumps({"temperature": 1.0, "threshold": 0.8, "brands": B6, "crop": 224}))
    clf = BrandClassifier(weights=str(tmp_path / "none.pt"), calibration=str(cal))
    assert clf.brand_names == BRANDS
    assert clf.decide(vec6(screen=0.95)) == (None, pytest.approx(0.2))
    assert clf.decide(vec6(apple=0.9)) == ("apple", pytest.approx(0.904))     # 0.9 + the 0.02 screen share / 5
    assert clf.screen_probability(vec6(screen=0.95)) == pytest.approx(0.95)
    assert clf.fuse([vec6(screen=0.95), vec6(apple=0.9)], view_names=["wrist", "station"])[0] == "apple"


def test_from_dir_reads_a_run_folder(tmp_path):
    import json
    from cell.brand import BrandClassifier
    (tmp_path / "brand-calibration.json").write_text(json.dumps({"temperature": 1.3, "threshold": 0.7, "brands": BRANDS, "crop": 160}))
    clf = BrandClassifier.from_dir(str(tmp_path))
    assert clf.temperature == 1.3 and clf.threshold == 0.7 and clf.crop_px == 160 and clf.brands == BRANDS
    assert clf.weights_path == str(tmp_path / "brand-resnet18.pt") and clf.run_dir == str(tmp_path)


def test_label_says_screen_for_a_screen_view_and_the_brand_otherwise():
    from cell.brand import SCREEN, label, screen_mass
    screen, back = vec6(screen=0.95), vec6(apple=0.97)
    brand, conf, fused = fuse([screen], T, brands=B6)
    assert brand is None and label(brand, fused, [screen], B6) == SCREEN          # the log says "screen", not the 0.2 argmax
    brand, conf, fused = fuse([screen, screen], T, brands=B6, weights=[0.5, 0.5])
    assert label(brand, fused, [screen, screen], B6) == SCREEN                     # overhead and wrist both on the screen face
    brand, conf, fused = fuse([screen, back], T, brands=B6, weights=[0.5, 1.0])
    assert brand == "apple" and label(brand, fused, [screen, back], B6) == "apple"  # the station's back view names the brand
    leaning = vec6(google=0.6, screen=0.1)                                        # an unsure back reading keeps its leaning
    brand, conf, fused = fuse([leaning], 0.95, brands=B6)
    assert brand is None and label(brand, fused, [leaning], B6) == "google"
    assert screen_mass([screen, back], B6) == pytest.approx((0.95 + 0.006) / 2, abs=1e-3)
    five = vec(apple=0.5)
    assert screen_mass([five], BRANDS) == 0.0 and label(None, five, [five], BRANDS) == "apple"
    assert label(None, fused, [], B6) in BRANDS                                    # no views: a brand, never screen
    # sort-bench with classify-v2: a face-up iphone_x read screen from the overhead and twice from
    # the wrist, then apple 0.88 from the station (under the 0.95 threshold): the log names apple
    weak_back = vec6(apple=0.88, screen=0.02)
    views = [screen, screen, screen, weak_back]
    brand, conf, fused = fuse(views, 0.95, brands=B6, weights=[0.5, 0.5, 0.5, 1.0])
    assert brand is None and 0.8 < conf < 0.95 and screen_mass(views, B6) > 0.5
    assert label(brand, fused, views, B6) == "apple"
