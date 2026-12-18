"""cell.texture_capture on synthetic captures: a generated catalogue texture photographed by
a perspective warp with the D435 noise model, recovered, measured. No camera, no GPU."""
import json
import os
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cell import phones as P  # noqa: E402
from cell import texture_capture as T  # noqa: E402


@pytest.fixture(scope="module")
def textures(tmp_path_factory):
    d = tmp_path_factory.mktemp("tex")
    out = {}
    for name in ("iphone_11", "pixel_3"):
        paths = P.make_textures(name, 0, d / name)
        out[name] = {face: cv2.cvtColor(cv2.imread(str(p)), cv2.COLOR_BGR2RGB) for face, p in paths.items()}
    return out


def _run(textures, name, face, top="auto", **kw):
    m = P.get_model(name)
    orig = textures[name][face]
    cap, truth = T.synth_capture(orig, m.size_mm, seed=3, **kw)
    crop, info = T.extract_texture(cap, m, face, top=top)
    return orig, crop, info, truth


@pytest.mark.parametrize("tilt,yaw", [(12.0, 25.0), (0.0, 0.0), (20.0, 100.0), (8.0, -60.0)])
def test_back_recovered_measured_and_oriented(textures, tilt, yaw):
    orig, crop, info, truth = _run(textures, "iphone_11", "back", tilt_deg_=tilt, yaw_deg=yaw)
    assert crop.shape == (orig.shape[0], orig.shape[1], 3)
    assert abs(info["length_mm"] - truth["length_mm"]) < 2.5
    assert abs(info["width_mm"] - truth["width_mm"]) < 2.5
    assert info["top"] == truth["top"]                                     # the bump end found by auto
    err = T.texture_error(crop, orig)
    assert err["mae"] < 8.0 and err["corr"] > 0.8
    assert err["mae_flipped"] > 2 * err["mae"]                             # not upside down
    assert info["mask_source"] in ("depth", "depth+colour")
    assert abs(info["tilt_deg"] - truth["tilt_deg"]) < 2.0
    assert abs(info["distance_m"] - truth["distance_m"]) < 0.01


def test_screen_with_top_given(textures):
    orig, crop, info, truth = _run(textures, "pixel_3", "screen", top="auto", tilt_deg_=15.0, yaw_deg=100.0)
    assert info["top"] == truth["top"]                                     # auto on a screen: along the long axis, as placed
    err = T.texture_error(crop, orig)
    assert err["mae"] < 8.0 and err["corr"] > 0.9
    assert abs(info["length_mm"] - truth["length_mm"]) < 2.5


def test_top_override_turns_the_texture(textures):
    orig, crop_r, info_r, truth = _run(textures, "iphone_11", "back", top="right", tilt_deg_=5.0, yaw_deg=0.0)
    _, crop_l, info_l, _ = _run(textures, "iphone_11", "back", top="left", tilt_deg_=5.0, yaw_deg=0.0)
    assert truth["top"] == "right" and info_r["top"] == "right" and info_l["top"] == "left"
    assert T.texture_error(crop_r, orig)["mae"] < T.texture_error(crop_l, orig)["mae"]
    assert T.texture_error(crop_l[::-1, ::-1], orig)["mae"] < 8.0           # the left one is the right one turned 180 deg


def test_detector_box_limits_the_search_and_colour_fallback(textures):
    m = P.get_model("iphone_11")
    orig = textures["iphone_11"]["back"]
    cap, truth = T.synth_capture(orig, m.size_mm, seed=5, tilt_deg_=10.0, yaw_deg=30.0)
    x0, y0 = truth["corners_px"].min(axis=0)
    x1, y1 = truth["corners_px"].max(axis=0)
    # a loose detector box round the phone
    crop, info = T.extract_texture(cap, m, "back", boxes=[(x0 - 15, y0 - 15, x1 + 15, y1 + 15, 0.9)])
    assert info["boxes"] and abs(info["length_mm"] - truth["length_mm"]) < 2.5
    # no depth relief (a zero-thickness "phone"): the depth finds nothing; the box's colour difference does
    flat, truth2 = T.synth_capture(orig, (m.size_mm[0], m.size_mm[1], 0.0), seed=5, tilt_deg_=10.0, yaw_deg=30.0)
    with pytest.raises(LookupError):
        T.extract_texture(flat, m, "back")
    crop2, info2 = T.extract_texture(flat, m, "back", boxes=[(x0 - 15, y0 - 15, x1 + 15, y1 + 15, 0.9)])
    assert info2["mask_source"] == "colour"
    assert abs(info2["length_mm"] - truth2["length_mm"]) < 3.0
    assert T.texture_error(crop2, orig)["mae"] < 10.0


def test_nothing_under_the_camera_raises(textures):
    rng = np.random.default_rng(0)
    K = T.default_intrinsics()
    h, w = 720, 1280
    depth = np.full((h, w), 900.0) + rng.normal(0, 2.0, (h, w))           # a bare table
    rgb = np.full((h, w, 3), 120, np.uint8)
    with pytest.raises(LookupError):
        T.find_phone(T.Capture(rgb, depth, K))


def test_unknown_model_sized_from_the_measurement(textures):
    orig = textures["pixel_3"]["back"]
    cap, truth = T.synth_capture(orig, (145.6, 68.2, 7.9), seed=7, tilt_deg_=6.0, yaw_deg=10.0)
    crop, info = T.extract_texture(cap, None, "back")
    assert info["model"] is None and info["catalogue_length_mm"] is None
    assert crop.shape[1] == P.TEXTURE_LONG_EDGE
    assert abs(crop.shape[0] - P.TEXTURE_LONG_EDGE * 68.2 / 145.6) <= 6


def test_save_load_capture_round_trip(textures, tmp_path):
    m = P.get_model("iphone_11")
    cap, truth = T.synth_capture(textures["iphone_11"]["back"], m.size_mm, seed=1)
    folder = T.save_capture(str(tmp_path / "back_1"), cap.rgb, cap.depth_mm, cap.K, {"model": "iphone_11", "face": "back"})
    back = T.load_capture(folder)
    assert back.rgb.shape == cap.rgb.shape and back.K == cap.K
    assert np.array_equal(back.depth_mm, cap.depth_mm)
    assert back.meta["model"] == "iphone_11"
    crop, info = T.extract_texture(back, m, "back")
    assert abs(info["length_mm"] - truth["length_mm"]) < 2.5


def test_write_texture_makes_the_real_folder(textures, tmp_path):
    m = P.get_model("iphone_11")
    orig = textures["iphone_11"]["back"]
    cap, truth = T.synth_capture(orig, m.size_mm, seed=2)
    crop, info = T.extract_texture(cap, m, "back")
    paths = T.write_texture(m, "back", crop, info, asset_dir=tmp_path)
    d = tmp_path / "iphone_11_real"
    assert (d / "back.png").exists() and (d / "sides.png").exists() and (d / "measure.json").exists()
    assert set(paths) >= {"back", "sides", "measure"}
    measure = json.load(open(d / "measure.json"))
    assert measure["back"]["length_mm"] == info["length_mm"] and "rail_colour" in measure["back"]
    assert P.real_faces("iphone_11", tmp_path) == ("back", "sides")
    assert P.real_models(tmp_path) == ["iphone_11"]
    # an unknown phone gets a model.json
    g = P.generic_model("real_1", info["length_mm"], info["width_mm"], back_colour=measure["back"]["rail_colour"])
    T.write_texture(g, "back", crop, dict(info, model="real_1"), asset_dir=tmp_path)
    assert (tmp_path / "real_1_real" / "model.json").exists()
    loaded = P.load_real_model("real_1", tmp_path)
    assert loaded.size_mm[0] == pytest.approx(info["length_mm"]) and loaded.brand == "other"
    assert P.get_model("real_1", tmp_path).name == "real_1"


def test_order_corners_each_direction():
    sq = np.array([[100.0, 100.0], [300.0, 100.0], [300.0, 200.0], [100.0, 200.0]])   # long axis along x
    r = T.order_corners(sq, "right")
    assert np.allclose(r, sq)
    l = T.order_corners(sq, "left")
    assert np.allclose(l, sq[[2, 3, 0, 1]])                                  # turned 180 deg
    tall = np.array([[100.0, 100.0], [200.0, 100.0], [200.0, 300.0], [100.0, 300.0]])  # long axis along y
    d = T.order_corners(tall, "down")
    assert np.allclose(d[1], [200.0, 300.0]) and np.allclose(d[0], [200.0, 100.0])
    u = T.order_corners(tall, "up")
    assert np.allclose(u[1], [100.0, 100.0]) and np.allclose(u[0], [100.0, 300.0])
