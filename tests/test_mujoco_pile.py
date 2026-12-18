"""mujoco-pile-v1.py (PLAN-v2 area 8 step 4): one small deterministic pile and one cup press in MuJoCo.

Runs in ~/env_mujoco (mujoco, usd-core, pillow); skipped where mujoco is not importable.
"""
import importlib.util
import math
import sys
from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))


def _load():
    spec = importlib.util.spec_from_file_location("mujoco_pile_v1", ROOT / "mujoco-pile-v1.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


mp = _load()


def test_pose_quat_matches_the_usd_convention():
    # face down flips about x first: the body z axis then points down whatever the yaw
    for yaw in (0.0, 37.0, 200.0):
        w, x, y, z = mp.pose_quat(yaw, face_up=False)
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, np.array([w, x, y, z]))
        assert R.reshape(3, 3)[2, 2] == pytest.approx(-1.0, abs=1e-9)
    w, x, y, z = mp.pose_quat(90.0, face_up=True)
    assert (w, x, y, z) == pytest.approx((math.cos(math.pi / 4), 0, 0, math.sin(math.pi / 4)))


def test_small_pile_settles_and_is_counted():
    models = mp.phone_models("standins")
    rng = np.random.default_rng(11)
    pile = mp.random_pile_poses(8, 0.30, rng, models)
    model = mujoco.MjModel.from_xml_string(mp.pile_xml(pile))
    data = mujoco.MjData(model)
    mp.settle(model, data, 1.5)
    before = data.xpos[1:9].copy()
    mp.settle(model, data, 0.5)
    moved = np.linalg.norm(data.xpos[1:9] - before, axis=1)
    assert moved.max() < 0.003                                  # at rest to a few millimetres
    rows = mp.analyse_pile(model, data, pile)
    assert len(rows) == 8
    for r in rows:
        assert 0.003 < r["z"] < 0.06                            # on the table or on a phone, nothing sank or flew
        assert 0.0 <= r["tilt"] < 45.0
        assert set(r["suction"]) == set(mp.CUP_DIAMETERS)
    # the eight phones in 0.3 m overlap: at least one lies over another, and every uncovered phone takes a 20 mm cup
    assert any(r["over_another"] for r in rows)
    assert all(r["suction"][0.020] for r in rows if r["uncovered"])
    # determinism: the same seed gives the same pile
    rng2 = np.random.default_rng(11)
    pile2 = mp.random_pile_poses(8, 0.30, rng2, models)
    assert [(p[0].name, p[1], p[2], p[3]) for p in pile2] == [(p[0].name, p[1], p[2], p[3]) for p in pile]


def test_disc_test_matches_tool_v1_geometry():
    xs = np.arange(-0.1, 0.1, mp.RES)
    poly = [(-0.075, -0.0375), (0.075, -0.0375), (0.075, 0.0375), (-0.075, 0.0375)]   # a flat 150 x 75 phone
    mask = mp.raster(poly, xs, xs)
    assert mp.disc_fits(mask, int(round(0.020 / mp.RES)))      # a 40 mm disc fits a 75 mm wide face
    assert not mp.disc_fits(mask, int(round(0.040 / mp.RES)))  # an 80 mm disc does not


def test_cup_holds_a_phone_through_the_fast_transit():
    models = mp.phone_models("standins")
    heaviest = max(models, key=lambda m: m.mass_kg)
    caps = mp.capacities_for((60.0,))
    r = mp.lift_run(heaviest, (0.0, 0.0), 500.0, 5000.0, caps)
    assert all(v is None for v in r["lost"].values())
    assert r["peaks"]["pull"] == pytest.approx(heaviest.mass_kg * (9.81 + 5.0), rel=0.05)
    f, tau = mp.cup_capacity(60.0)
    assert f == pytest.approx(42.4, abs=0.2) and tau == pytest.approx(0.636, abs=0.01)
