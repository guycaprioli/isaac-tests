"""The tool stack (issue #168, cell.tools.ToolStack): flange -> F/T sensor -> camera stand plate -> tool, and the wrist
D405's pose on the stand. Pure arithmetic, no Isaac."""
import math

import numpy as np
import pytest

from cell import calibration as C
from cell import geometry as G
from cell import tools as T


def test_legacy_is_every_earlier_run():
    st = T.get_stack("legacy")
    assert st.mount_m == 0.0 and not st.stand
    assert st.camera_offset == (0.06, 0.0, 0.0) == G.WRIST_CAMERA_OFFSET_LEGACY
    assert np.allclose(st.camera_rotation(), np.eye(3))
    for spec in T.TOOLS.values():
        assert T.on_stack(spec, st) is spec                    # not even a copy: today's numbers bit for bit
    assert np.allclose(C.nominal_wrist_camera(stack="legacy"), C.transform(np.eye(3), (0.06, 0.0, 0.0)))


def test_default_stack_is_legacy(monkeypatch):
    monkeypatch.delenv(T.STACK_ENV, raising=False)
    assert T.get_stack().name == "legacy"
    monkeypatch.setenv(T.STACK_ENV, "stand")
    assert T.get_stack().name == "stand"
    assert np.allclose(C.nominal_wrist_camera(), C.nominal_wrist_camera(stack="stand"))
    monkeypatch.setenv(T.STACK_ENV, "bogus")
    with pytest.raises(ValueError):
        T.get_stack()


def test_stand_adds_the_plate_to_every_tool():
    st = T.get_stack("stand")
    assert T.FT_SENSOR_HEIGHT_M is None                        # until the vendor file or the caliper says otherwise
    assert st.mount_m == pytest.approx(0.003)
    for spec in T.TOOLS.values():
        on = T.on_stack(spec, st)
        assert on.tool_length == pytest.approx(spec.tool_length + 0.003)
        assert T.bare_tool_length(on, st) == pytest.approx(spec.tool_length)
        assert on.cups == spec.cups and on.mass_kg == spec.mass_kg
    assert T.on_stack(T.CUP30, st).tool_length == pytest.approx(0.203)
    assert T.on_stack(T.VACUUM5, st).tool_length == pytest.approx(0.098)


def test_stand_camera_pose():
    st = T.get_stack("stand")
    assert st.camera_offset == pytest.approx((0.0515, -0.009, 0.026))
    R = st.camera_rotation()
    assert np.allclose(R[:, 0], (0, 1, 0))                     # image x along flange +y
    assert np.allclose(R[:, 1], (-1, 0, 0))                    # image y (down) along flange -x, toward the flange axis
    assert np.allclose(R[:, 2], (0, 0, 1))                     # optical axis along the tool
    assert np.linalg.det(R) == pytest.approx(1.0)
    X = C.nominal_wrist_camera(stack="stand")
    assert np.allclose(X[:3, :3], C.rot_z(90.0)) and np.allclose(X[:3, 3], (0.0515, -0.009, 0.026))
    # the radial distance off the tool axis: 52.3 mm (60 mm before), the left imager 9 mm across from the body centre
    assert math.hypot(*st.camera_offset[:2]) == pytest.approx(0.05228, abs=1e-5)


def test_stand_geometry_does_not_hide_the_camera():
    st = T.get_stack("stand")
    (pc, ps) = st.plate_box()
    assert pc[0] - ps[0] / 2 == pytest.approx(-0.0375) and pc[0] + ps[0] / 2 == pytest.approx(0.0755)
    assert ps[1] == pytest.approx(0.075) and ps[2] == pytest.approx(0.003) and pc[2] == pytest.approx(0.0015)
    (bc, bs) = st.camera_body_box()
    cx, cy, cz = st.camera_offset
    # the body sits on the plate's tool face and ends at the camera: nothing of it lies in front of the lens
    assert bc[2] - bs[2] / 2 == pytest.approx(0.003)
    assert bc[2] + bs[2] / 2 == pytest.approx(cz)
    assert abs(cx - bc[0]) < bs[0] / 2 and abs(cy - bc[1]) == pytest.approx(G.D405_BASELINE_M / 2)
    # the body stays on the plate's tab
    assert bc[0] + bs[0] / 2 <= pc[0] + ps[0] / 2 + 1e-9


def test_one_constant_moves_the_whole_stack(monkeypatch):
    """Setting FT_SENSOR_HEIGHT_M (here a made-up 35 mm) moves every tool_length, the camera and the stand geometry."""
    monkeypatch.setattr(T, "FT_SENSOR_HEIGHT_M", 0.035)
    st = T.get_stack("stand")
    assert st.mount_m == pytest.approx(0.038)
    assert T.on_stack(T.CUP30, st).tool_length == pytest.approx(0.238)
    assert st.camera_offset == pytest.approx((0.0515, -0.009, 0.061))
    assert st.plate_box()[0][2] == pytest.approx(0.0365)
    assert st.camera_body_box()[0][2] == pytest.approx(0.038 + 0.0115)
    assert C.nominal_wrist_camera(stack="stand")[2, 3] == pytest.approx(0.061)
    assert T.get_stack("legacy").mount_m == 0.0                # legacy never takes the sensor
    assert T.stacks(ft_sensor_m=None)["stand"].mount_m == pytest.approx(0.003)


def test_prescan_range_with_the_camera_off_the_flange():
    """cell.topness.prescan_poses puts the camera on the flange (TCP + tool_length). On the stand the D405 sits 26 mm
    toward the TCP, so the same poses give a 26 mm shorter range: the arithmetic the results file reports."""
    from cell import topness as TP
    st = T.get_stack("stand")
    L = T.on_stack(T.CUP30, st).tool_length
    z_tcp = TP.prescan_poses((0.0, 0.5), L, 0.10, n=1)[0][2] / 1000.0
    camera_z = z_tcp + L - st.camera_offset[2]
    assert camera_z - 0.10 == pytest.approx(TP.PRESCAN_RANGE_M - 0.026)
