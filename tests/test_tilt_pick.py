"""cell.tilt_pick: the face-normal tool pose and the seal-vs-tilt model (no simulator)."""
import math

import numpy as np
import pytest

from cell import tilt_pick as T


def test_rpy_round_trip_and_tool_down():
    for rpy in [(180, 0, 0), (170, 10, 45), (-165, -20, -120), (175, 5, 90)]:
        R = T.rpy_to_matrix(*rpy)
        assert np.allclose(T.rpy_to_matrix(*T.matrix_to_rpy(R)), R, atol=1e-9)
    assert np.allclose(T.tool_axis(*T.tool_down_rpy(37)), [0, 0, -1])


@pytest.mark.parametrize("tilt", [0, 5, 10, 20, 30, 45])
@pytest.mark.parametrize("d", [0, 90, 180, -90, 33])
def test_tool_axis_goes_into_the_face(tilt, d):
    rpy = T.tool_rpy_for_normal(tilt, d, yaw_deg=25)
    ax = T.tool_axis(*rpy)
    assert T.angle_between_deg(-ax, T.face_normal(tilt, d)) < 1e-6
    assert T.angle_between_deg(ax, [0, 0, -1]) == pytest.approx(tilt, abs=1e-6)


def test_tilt_zero_is_the_vertical_pose():
    assert np.allclose(T.rpy_to_matrix(*T.tool_rpy_for_normal(0, 70, 25)), T.rpy_to_matrix(*T.tool_down_rpy(25)))


def test_tool_yaw_is_kept_for_small_tilts():
    # the tool's x axis stays within the tilt of where the vertical tool's would be
    for yaw in (0, 60, -100):
        R0 = T.rpy_to_matrix(*T.tool_down_rpy(yaw))
        R1 = T.rpy_to_matrix(*T.tool_rpy_for_normal(15, 90, yaw))
        assert T.angle_between_deg(R0[:, 0], R1[:, 0]) <= 15 + 1e-6


def test_tilt_of_normal_inverts_face_normal():
    for t, d in [(0, 0), (12, 45), (30, -135)]:
        tt, dd = T.tilt_of_normal(T.face_normal(t, d))
        assert tt == pytest.approx(t, abs=1e-9)
        if t:
            assert dd == pytest.approx(d, abs=1e-9)
    assert T.tilt_of_normal(-T.face_normal(20, 10))[0] == pytest.approx(20)


def test_tilted_pick_partial_and_approach():
    p = T.tilted_pick(0.0, 0.45, 0.04, 25, 90, 0, standoff_m=0.05, max_tool_tilt_deg=15)
    assert p.tool_tilt_deg == 15 and p.residual_deg == pytest.approx(10)
    ax = T.tool_axis(*p.rpy)
    d = (np.array(p.contact_mm) - np.array(p.approach_mm)) / 1000
    assert np.linalg.norm(d) == pytest.approx(0.05)
    assert T.angle_between_deg(d, ax) < 1e-6
    # the normal leans toward +y, so the tool comes in from +y and above
    assert p.approach_mm[1] > p.contact_mm[1] and p.approach_mm[2] > p.contact_mm[2]
    full = T.tilted_pick(0.0, 0.45, 0.04, 25, 90, 0)
    assert full.residual_deg == 0 and full.tool_tilt_deg == 25


def test_seal_model():
    assert T.SEAL_FULL_DEG == pytest.approx(4.76, abs=0.01)
    assert T.SEAL_NONE_DEG == pytest.approx(10.39, abs=0.01)
    assert T.seal_fraction(0) == 1 and T.seal_fraction(T.SEAL_FULL_DEG) == 1
    assert T.seal_fraction(T.SEAL_NONE_DEG) == 0 and T.seal_fraction(30) == 0
    mid = 0.5 * (T.SEAL_FULL_DEG + T.SEAL_NONE_DEG)
    assert T.seal_fraction(mid) == pytest.approx(0.5)
    xs = np.linspace(0, 12, 200)
    fs = [T.seal_fraction(x) for x in xs]
    assert all(a >= b for a, b in zip(fs, fs[1:]))
    lim = T.seal_limit_deg(10.0)
    assert T.pull_off_n(lim) == pytest.approx(10.0)
    assert T.seal_limit_deg(50) == T.SEAL_FULL_DEG and T.seal_limit_deg(0) == T.SEAL_NONE_DEG
