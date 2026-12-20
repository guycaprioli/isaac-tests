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


# ----- the loop's plan (issue #21) ---------------------------------------------------------
from cell.arm_fake import FakeArm  # noqa: E402


def ready_fake(ik=None):
    arm = FakeArm()
    arm.connect(); arm.motion_enable(True); arm.set_mode(0); arm.set_state(0)
    arm.ik_fn = ik
    return arm


def ik_up_to(max_tilt_deg, j5=40.0):
    """An IK stub that accepts poses whose tool axis is within max_tilt_deg of straight down."""
    def ik(x, y, z, r, p, yw):
        t = T.angle_between_deg(T.tool_axis(r, p, yw), [0, 0, -1])
        return (0, [0.0, 10.0, -30.0, 0.0, j5, 0.0]) if t <= max_tilt_deg + 1e-6 else (1, None)
    return ik


def test_plan_reachable_full_alignment_and_the_axis_line():
    p = T.plan_tilt(ready_fake(ik_up_to(40)), 0.5, -0.2, 0.03, 15.0, 90.0, 30.0, hover_mm=150, approach_mm=2)
    assert p.tilted and p.tool_tilt_deg == 15 and p.residual_deg == 0 and p.ik_checked
    ax = np.array(p.axis)
    assert T.angle_between_deg(-ax, T.face_normal(15, 90)) < 1e-6
    h, c = np.array(p.hover_mm), np.array(p.contact_mm)
    assert h[2] == pytest.approx(150, abs=1e-6)
    assert T.angle_between_deg(c - h, ax) < 1e-6                     # hover -> contact is one line along the axis
    assert np.linalg.norm(np.array([500, -200, 30]) - c) == pytest.approx(2.0)   # approach_mm back from the face centre
    assert h[1] > c[1]                                               # comes in from the side the normal leans to


def test_plan_capped_at_the_tool_limit():
    p = T.plan_tilt(ready_fake(ik_up_to(40)), 0.5, -0.2, 0.03, 25.0, 0.0, 0.0, tool_max_deg=20, residual_max_deg=8.5)
    assert p.tilted and p.tool_tilt_deg == 20 and p.residual_deg == pytest.approx(5)


def test_plan_steps_down_when_the_ik_refuses():
    p = T.plan_tilt(ready_fake(ik_up_to(10)), 0.5, -0.2, 0.03, 15.0, 45.0, 0.0, tool_max_deg=20, residual_max_deg=8.5, step_deg=5)
    assert p.tilted and p.tool_tilt_deg == 10 and p.residual_deg == pytest.approx(5)


def test_plan_deferred_over_the_cap_plus_residual_keeps_the_reachable_pose():
    p = T.plan_tilt(ready_fake(ik_up_to(40)), 0.5, -0.2, 0.03, 35.0, 0.0, 0.0, tool_max_deg=20, residual_max_deg=8.5)
    assert p.deferred and not p.tilted and p.reach_tilt_deg == 20 and p.residual_deg == pytest.approx(15)
    assert p.reach is not None and p.reach.tool_tilt_deg == 20 and p.reach.residual_deg == pytest.approx(15)
    # the IK refuses everything past 10: a 25 deg face (floor 16.5) is deferred with a 10 deg reach
    q = T.plan_tilt(ready_fake(ik_up_to(10)), 0.5, -0.2, 0.03, 25.0, 0.0, 0.0, tool_max_deg=20, residual_max_deg=8.5)
    assert q.deferred and q.reach_tilt_deg == 10


def test_plan_unreachable_small_tilt_falls_back_to_vertical():
    p = T.plan_tilt(ready_fake(ik_up_to(0.1)), 0.5, -0.2, 0.03, 6.0, 0.0, 0.0, tool_max_deg=20, residual_max_deg=8.5)
    assert not p.deferred and not p.tilted and p.tool_tilt_deg == 0 and p.residual_deg == 6


def test_plan_without_ik_takes_the_pose_unchecked():
    p = T.plan_tilt(ready_fake(None), 0.5, -0.2, 0.03, 12.0, 0.0, 33.0)
    assert p.tilted and not p.ik_checked and p.yaw_deg == pytest.approx(33.0)


def test_plan_yaw_keeps_the_wrist_off_its_singularity():
    """Yaws whose solution puts joint 5 near zero lose to one with the wrist bent, whatever the travel."""
    def ik(x, y, z, r, p, yw):
        good = abs(T._wrap(yw - 120.0)) < 1
        return 0, [0.0, 10.0, -30.0, 0.0, 30.0 if good else 2.0, 0.0]
    p = T.plan_tilt(ready_fake(ik), 0.5, -0.2, 0.03, 15.0, 0.0, 0.0, n_yaw=12)
    assert p.tilted and p.yaw_deg == pytest.approx(120.0)
    assert p.yaws_tried == 12
