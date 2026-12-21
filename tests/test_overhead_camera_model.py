"""Issue #152: the overhead pair is a D435 or a D455 (G.OVERHEAD_CAMERA_MODEL); the field of view, the cam1 footprint
the scenarios use, the off_camera spots and the depth-noise profile follow the model."""
import importlib
import math
import os
import subprocess
import sys

import numpy as np
import pytest

from cell import depth_noise as DN
from cell import geometry as G
from cell import scenarios as S
from cell.catalogue import CATALOGUE

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def test_constants_and_model_table():
    assert G.D455_HFOV_DEG == 87.0 and G.D455_COLOUR_HFOV_DEG == 90.0 and G.D455_DEPTH_VFOV_DEG == 58.0
    assert G.OVERHEAD_CAMERA_FOVS == {"D435": 69.4, "D455": 87.0}
    assert G.overhead_hfov_deg("D435") == G.D435_HFOV_DEG and G.overhead_hfov_deg("d455") == G.D455_HFOV_DEG
    assert G.OVERHEAD_CAMERA_MODEL in G.OVERHEAD_CAMERA_FOVS
    assert G.overhead_hfov_deg() == G.OVERHEAD_HFOV_DEG == G.OVERHEAD_CAMERA_FOVS[G.OVERHEAD_CAMERA_MODEL]
    assert G.D405_HFOV_DEG == 87.0                                   # the wrist is not touched
    for m in G.OVERHEAD_CAMERA_FOVS:
        assert G.overhead_depth_profile(m) == m and DN.PROFILES[m] is not None
    with pytest.raises(KeyError):
        G.overhead_depth_profile("D999")


def test_heights_and_footprints_for_both_models():
    assert G.OVERHEAD_CAMERA_HEIGHTS == {"D435": 1.64, "D455": 1.2}
    assert G.overhead_height_m("D435") == 1.64 and G.overhead_height_m("d455") == 1.2
    assert G.overhead_height_m() == G.OVERHEAD_CAMERA_Z
    assert all(z == G.OVERHEAD_CAMERA_Z for _, _, z in G.OVERHEAD_CAMERAS.values())
    w4, h4 = G.footprint(G.overhead_hfov_deg("D435"), G.overhead_height_m("D435"))
    w5, h5 = G.footprint(G.overhead_hfov_deg("D455"), G.overhead_height_m("D455"))
    assert (w4, h4) == pytest.approx((2.27, 1.28), abs=0.01)
    assert (w5, h5) == pytest.approx((2.28, 1.28), abs=0.01)        # the owner's 1.2 m (issue #162): the old D435 footprint
    assert w5 == pytest.approx(w4, rel=0.01) and h5 == pytest.approx(h4, rel=0.01)
    # a D455 left at the old 1.64 m would span the table in x (2.44 m) and see 1.75 m in y
    w6, h6 = G.footprint(G.D455_HFOV_DEG, 1.64)
    assert (w6, h6) == pytest.approx((3.11, 1.75), abs=0.01) and w6 > G.TABLE_LENGTH
    # pixels per mm at the table agree between the two layouts
    assert G.CAMERA_RES[0] / (w5 * 1000) == pytest.approx(G.CAMERA_RES[0] / (w4 * 1000), rel=0.01)


def test_d455_underside_matches_the_arm_ceiling_derivation():
    from cell.arm import DEFAULT_CEILING_Z_M, QUAD_UNDERSIDE_Z_M
    from cell.link_watch import CAMERA_BODY_M
    assert G.overhead_height_m("D455") - CAMERA_BODY_M == pytest.approx(QUAD_UNDERSIDE_Z_M)
    assert DEFAULT_CEILING_Z_M == pytest.approx(1.12)             # unchanged by the move from the quad to the D455 pair


def test_d455_noise_is_lower_than_d435_at_the_overhead_range():
    assert DN.sigma(1.64, "D455") < DN.sigma(1.64, "D435")
    assert DN.sigma(1.64, "D455") == pytest.approx(0.0005 + 0.0021 * 1.64 ** 2, rel=0.02)


def test_in_camera_view_follows_the_model():
    # cam1 is at y = +0.457: its southern edge is -0.18 m (D435 at 1.64 m, D455 at 1.2 m) or -0.42 m (D455 at 1.64 m)
    for model in ("D435", "D455"):
        assert not G.in_camera_view(0.0, -0.30, "cam1", hfov_deg=G.overhead_hfov_deg(model), height=G.overhead_height_m(model))
        assert G.in_camera_view(0.0, -0.10, "cam1", hfov_deg=G.overhead_hfov_deg(model), height=G.overhead_height_m(model))
    assert G.in_camera_view(0.0, -0.30, "cam1", hfov_deg=G.D455_HFOV_DEG, height=1.64)
    assert not G.in_camera_view(0.0, -0.50, "cam1", hfov_deg=G.D455_HFOV_DEG, height=1.64)


def test_in_camera_view_default_reads_the_model_at_call_time(monkeypatch):
    # the default field of view follows the module's model at the module's lens height: a point between the two half-widths
    half_d435 = G.footprint(G.D435_HFOV_DEG, G.OVERHEAD_CAMERA_Z)[0] / 2
    half_d455 = G.footprint(G.D455_HFOV_DEG, G.OVERHEAD_CAMERA_Z)[0] / 2
    x = (half_d435 + half_d455) / 2
    monkeypatch.setattr(G, "OVERHEAD_CAMERA_MODEL", "D435")
    assert not G.in_camera_view(x, 0.457, "cam1")
    monkeypatch.setattr(G, "OVERHEAD_CAMERA_MODEL", "D455")
    assert G.in_camera_view(x, 0.457, "cam1")


def test_cam1_y_range_by_model():
    lo4, hi4 = S.cam1_y_range("D435")
    lo5, hi5 = S.cam1_y_range("D455")
    assert (lo4, hi4) == pytest.approx((-0.18, 1.10), abs=0.01)
    assert (lo5, hi5) == pytest.approx((-0.18, 1.10), abs=0.01)         # a D455 at 1.2 m: the D435 footprint at 1.64 m
    assert S.CAM1_Y_RANGE == S.cam1_y_range(G.OVERHEAD_CAMERA_MODEL)
    # at the old 1.64 m mount a D455 reaches 0.24 m further south
    assert S.cam1_y_range("D455")[0] > G.OVERHEAD_CAMERAS["cam1"][1] - G.footprint(G.D455_HFOV_DEG, 1.64)[1] / 2


def pad_clear(x, y):
    return all(math.hypot(x - zx, y - zy) > G.zone_size(n)[1] / 2 + 0.09 for n, (zx, zy, _) in G.pad_layout().items())


@pytest.mark.parametrize("model", ["D435", "D455"])
def test_off_camera_spots_are_outside_cam1_inside_reach_and_clear(model, monkeypatch):
    monkeypatch.setattr(G, "OVERHEAD_CAMERA_MODEL", model)
    monkeypatch.setattr(G, "OVERHEAD_CAMERA_Z", G.OVERHEAD_CAMERA_HEIGHTS[model])
    lo, _ = S.cam1_y_range(model)
    fov, z = G.overhead_hfov_deg(model), G.overhead_height_m(model)
    spots = S.off_camera_spots(model)
    assert len(spots) == 2
    for x, y in spots:
        assert y < lo - 0.02                                          # past the edge by more than the +-0.015 m jitter
        assert not G.in_camera_view(x, y, "cam1", hfov_deg=fov, height=z)
        assert math.hypot(x, y) < S.REACH_FAR_M - 0.05
        assert pad_clear(x, y)
        assert math.hypot(x - G.STATION[0], y - G.STATION[1]) > 0.2
        # cam2 sees it in the real cell
        assert G.in_camera_view(x, y, "cam2", hfov_deg=fov, height=z)
    L = S.off_camera(8, 100, CATALOGUE)
    off = [p for p in L.phones if p.tag == "off camera"]
    assert len(off) == 2 and len(L.phones) == 8
    for p in off:
        assert p.y < lo and not G.in_camera_view(p.x, p.y, "cam1", hfov_deg=fov, height=z) and pad_clear(p.x, p.y)
    assert all(p.y > lo for p in L.phones if p.tag != "off camera")


def test_off_camera_spots_for_a_d455_left_at_1_64_m(monkeypatch):
    """The wider pair is chosen when the footprint reaches y = -0.42 (OVERHEAD_CAMERA_Z=1.64 with a D455)."""
    monkeypatch.setattr(G, "OVERHEAD_CAMERA_MODEL", "D455")
    monkeypatch.setattr(G, "OVERHEAD_CAMERA_Z", 1.64)
    assert S.cam1_y_range()[0] == pytest.approx(-0.418, abs=0.002)
    assert S.off_camera_spots() == S.OFF_CAMERA_SPOTS_WIDE
    monkeypatch.setattr(G, "OVERHEAD_CAMERA_Z", 1.2)
    assert S.off_camera_spots() == S.OFF_CAMERA_SPOTS


def test_noise_scaling_defaults_to_the_overhead_profile(monkeypatch):
    for model in ("D435", "D455"):
        monkeypatch.setattr(G, "OVERHEAD_CAMERA_MODEL", model)
        before = {n: DN.PROFILES[n]["b"] for n in ("D435", "D455", "D405")}
        restore = S.scale_noise_profiles(2.0)
        try:
            assert DN.PROFILES[model]["b"] == pytest.approx(2 * before[model])
            assert DN.PROFILES["D405"]["b"] == pytest.approx(2 * before["D405"])
            other = "D455" if model == "D435" else "D435"
            assert DN.PROFILES[other]["b"] == before[other]
        finally:
            restore()
        assert {n: DN.PROFILES[n]["b"] for n in before} == before


def test_default_arguments_take_the_overhead_fov():
    from cell.perception_detector import RigFrames
    from cell.perception_vision import SegmentationPerception
    import inspect
    for cls in (RigFrames, SegmentationPerception):
        assert inspect.signature(cls.__init__).parameters["hfov_deg"].default == G.OVERHEAD_HFOV_DEG


def _env_run(model, code):
    env = dict(os.environ, PYTHONPATH=ROOT)
    env.pop("OVERHEAD_CAMERA_Z", None)
    if model is None:
        env.pop("OVERHEAD_CAMERA_MODEL", None)
    else:
        env["OVERHEAD_CAMERA_MODEL"] = model
    return subprocess.run([sys.executable, "-c", code], cwd=ROOT, env=env, capture_output=True, text=True)


def test_environment_variable_selects_the_model_at_import():
    code = ("from cell import geometry as G, scenarios as S; print(G.OVERHEAD_CAMERA_MODEL, G.OVERHEAD_HFOV_DEG, "
            "G.OVERHEAD_CAMERA_Z, round(S.CAM1_Y_RANGE[0], 3))")
    assert _env_run("D455", code).stdout.split() == ["D455", "87.0", "1.2", "-0.183"]
    assert _env_run("d435", code).stdout.split() == ["D435", "69.4", "1.64", "-0.182"]


def test_environment_variable_overrides_the_height():
    code = "from cell import geometry as G, scenarios as S; print(G.OVERHEAD_CAMERA_Z, G.OVERHEAD_CAMERAS['cam2'][2], round(S.CAM1_Y_RANGE[0], 3))"
    env = dict(os.environ, PYTHONPATH=ROOT, OVERHEAD_CAMERA_MODEL="D455", OVERHEAD_CAMERA_Z="1.64")
    r = subprocess.run([sys.executable, "-c", code], cwd=ROOT, env=env, capture_output=True, text=True)
    assert r.stdout.split() == ["1.64", "1.64", "-0.418"], r.stderr


def test_unknown_model_is_refused():
    r = _env_run("D999", "from cell import geometry")
    assert r.returncode != 0 and "OVERHEAD_CAMERA_MODEL" in r.stderr


def test_the_default_model_is_the_d455_pair():
    code = ("from cell import geometry as G; print(G.OVERHEAD_CAMERA_MODEL, G.OVERHEAD_HFOV_DEG, G.overhead_depth_profile(), "
            "G.OVERHEAD_CAMERA_Z)")
    assert _env_run(None, code).stdout.split() == ["D455", "87.0", "D455", "1.2"]
