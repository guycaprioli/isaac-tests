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


def test_footprint_at_1_64_m_for_both_models():
    w4, h4 = G.footprint(G.overhead_hfov_deg("D435"), G.OVERHEAD_CAMERA_Z)
    w5, h5 = G.footprint(G.overhead_hfov_deg("D455"), G.OVERHEAD_CAMERA_Z)
    assert (w4, h4) == pytest.approx((2.27, 1.28), abs=0.01)
    assert (w5, h5) == pytest.approx((3.11, 1.75), abs=0.01)
    assert w5 > G.TABLE_LENGTH and h5 < 2 * G.TABLE_WIDTH            # one D455 spans the table in x (2.44 m) and 1.75 m in y


def test_d455_noise_is_lower_than_d435_at_the_overhead_range():
    assert DN.sigma(1.64, "D455") < DN.sigma(1.64, "D435")
    assert DN.sigma(1.64, "D455") == pytest.approx(0.0005 + 0.0021 * 1.64 ** 2, rel=0.02)


def test_in_camera_view_follows_the_model():
    # cam1 is at y = +0.457: its southern edge is -0.18 m (D435) or -0.42 m (D455)
    assert not G.in_camera_view(0.0, -0.30, "cam1", hfov_deg=G.overhead_hfov_deg("D435"))
    assert G.in_camera_view(0.0, -0.30, "cam1", hfov_deg=G.overhead_hfov_deg("D455"))
    assert not G.in_camera_view(0.0, -0.50, "cam1", hfov_deg=G.overhead_hfov_deg("D455"))
    # the default is the module's model, read at call time
    default = G.in_camera_view(0.0, -0.30, "cam1")
    assert default == (G.OVERHEAD_CAMERA_MODEL == "D455")


def test_in_camera_view_default_reads_the_model_at_call_time(monkeypatch):
    for m, expect in (("D435", False), ("D455", True)):
        monkeypatch.setattr(G, "OVERHEAD_CAMERA_MODEL", m)
        assert G.in_camera_view(0.0, -0.30, "cam1") is expect


def test_cam1_y_range_by_model():
    lo4, hi4 = S.cam1_y_range("D435")
    lo5, hi5 = S.cam1_y_range("D455")
    assert (lo4, hi4) == pytest.approx((-0.18, 1.10), abs=0.01)
    assert (lo5, hi5) == pytest.approx((-0.42, 1.33), abs=0.01)
    assert S.CAM1_Y_RANGE == S.cam1_y_range(G.OVERHEAD_CAMERA_MODEL)
    # cam2 mirrors cam1 about the seam: the two overlap by 2 * (0.457 - lo) of the table
    assert -lo5 > -lo4


def pad_clear(x, y):
    return all(math.hypot(x - zx, y - zy) > G.zone_size(n)[1] / 2 + 0.09 for n, (zx, zy, _) in G.pad_layout().items())


@pytest.mark.parametrize("model", ["D435", "D455"])
def test_off_camera_spots_are_outside_cam1_inside_reach_and_clear(model, monkeypatch):
    monkeypatch.setattr(G, "OVERHEAD_CAMERA_MODEL", model)
    lo, _ = S.cam1_y_range(model)
    spots = S.off_camera_spots(model)
    assert len(spots) == 2
    for x, y in spots:
        assert y < lo - 0.02                                          # past the edge by more than the +-0.015 m jitter
        assert not G.in_camera_view(x, y, "cam1")
        assert math.hypot(x, y) < S.REACH_FAR_M - 0.05
        assert pad_clear(x, y)
        assert math.hypot(x - G.STATION[0], y - G.STATION[1]) > 0.2
        # cam2 sees it in the real cell
        assert G.in_camera_view(x, y, "cam2", hfov_deg=G.overhead_hfov_deg(model))
    L = S.off_camera(8, 100, CATALOGUE)
    off = [p for p in L.phones if p.tag == "off camera"]
    assert len(off) == 2 and len(L.phones) == 8
    for p in off:
        assert p.y < lo and not G.in_camera_view(p.x, p.y, "cam1") and pad_clear(p.x, p.y)
    assert all(p.y > lo for p in L.phones if p.tag != "off camera")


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
    if model is None:
        env.pop("OVERHEAD_CAMERA_MODEL", None)
    else:
        env["OVERHEAD_CAMERA_MODEL"] = model
    return subprocess.run([sys.executable, "-c", code], cwd=ROOT, env=env, capture_output=True, text=True)


def test_environment_variable_selects_the_model_at_import():
    code = "from cell import geometry as G, scenarios as S; print(G.OVERHEAD_CAMERA_MODEL, G.OVERHEAD_HFOV_DEG, round(S.CAM1_Y_RANGE[0], 3))"
    assert _env_run("D455", code).stdout.split() == ["D455", "87.0", "-0.418"]
    assert _env_run("d435", code).stdout.split() == ["D435", "69.4", "-0.182"]


def test_unknown_model_is_refused():
    r = _env_run("D999", "from cell import geometry")
    assert r.returncode != 0 and "OVERHEAD_CAMERA_MODEL" in r.stderr


def test_the_default_model_is_the_d455_pair():
    code = "from cell import geometry as G; print(G.OVERHEAD_CAMERA_MODEL, G.OVERHEAD_HFOV_DEG, G.overhead_depth_profile())"
    assert _env_run(None, code).stdout.split() == ["D455", "87.0", "D455"]
