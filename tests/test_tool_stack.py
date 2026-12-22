"""The tool stack (issue #168, cell.tools.ToolStack): flange -> F/T sensor -> camera stand plate -> tool, and the wrist
camera's pose on the stand. Pure arithmetic, no Isaac."""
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


def test_stand_adds_the_sensor_and_plate_to_every_tool():
    st = T.get_stack("stand")
    assert T.FT_SENSOR_HEIGHT_M == pytest.approx(0.0616)        # from the vendor STEP, to confirm on the real sensor
    assert st.mount_m == pytest.approx(0.0646)
    for spec in T.TOOLS.values():
        on = T.on_stack(spec, st)
        own = T.CAD_TOOLS.get(spec.name, {}).get("tool_length", spec.tool_length)
        assert on.tool_length == pytest.approx(own + 0.0646)
        assert T.bare_tool_length(on, st) == pytest.approx(own)
        assert on.mass_kg == spec.mass_kg and on.kind == spec.kind
    assert T.on_stack(T.CUP30, st).tool_length == pytest.approx(0.2646)
    assert T.on_stack(T.VACUUM5, st).tool_length == pytest.approx(0.1265 + 0.0646)   # vendor CAD 126.5 mm, not 95
    assert T.on_stack(T.FINGERS, st).tool_length == pytest.approx(0.1763 + 0.0646)
    assert T.on_stack(T.BIO, st).tool_length == pytest.approx(0.160 + 0.0646)        # BIO STEP not used (AB1100, side mount)
    v = T.on_stack(T.VACUUM5, st)
    assert v.cups[1] == pytest.approx((0.018, 0.02645)) and v.body_size == pytest.approx((0.0636, 0.0916, 0.106))
    assert v.cup_height + v.body_size[2] == pytest.approx(0.1265)
    assert T.on_stack(T.VACUUM5, T.get_stack("legacy")).cups == T.VACUUM5.cups      # legacy keeps the estimates


def test_stand_camera_pose():
    st = T.get_stack("stand")
    assert st.camera_offset == pytest.approx((0.0675, -0.0175, 0.0616 + 0.0238))
    assert G.WRIST_CAMERA_OFFSET[2] == pytest.approx(0.003 + 0.025 - 0.0042)   # plate + body - depth start behind the glass
    R = st.camera_rotation()
    assert np.allclose(R[:, 0], (0, 1, 0))                     # image x along flange +y
    assert np.allclose(R[:, 1], (-1, 0, 0))                    # image y (down) along flange -x, toward the flange axis
    assert np.allclose(R[:, 2], (0, 0, 1))                     # optical axis along the tool
    assert np.linalg.det(R) == pytest.approx(1.0)
    X = C.nominal_wrist_camera(stack="stand")
    assert np.allclose(X[:3, :3], C.rot_z(90.0)) and np.allclose(X[:3, 3], (0.0675, -0.0175, 0.0854))
    # the colour lens, 15 mm outside the left imager, lands where UFACTORY measured it on this plate (67.1, -31.1, 21.6 mm)
    assert math.dist((0.0675, -0.0175 - 0.015, 0.0238), (0.0671, -0.0311, 0.0216)) < 0.003


def test_the_gripper_body_is_three_sections_and_the_camera_clears_it():
    v = T.on_stack(T.VACUUM5, T.get_stack("stand"))
    z = 0.0
    for px, py, z0, z1 in v.body_parts:
        assert z0 == pytest.approx(z) and z1 > z0
        z = z1
    assert z == pytest.approx(v.body_size[2])
    assert max(p[1] for p in v.body_parts) == pytest.approx(v.body_size[1])
    st = T.get_stack("stand")
    (bc, bs) = st.camera_body_box()
    inner = bc[0] - bs[0] / 2
    assert inner - 0.075 / 2 == pytest.approx(0.0175)            # 17.5 mm between the camera and the gripper's top disc
    assert T.on_stack(T.VACUUM5, T.get_stack("legacy")).body_parts == ()


def test_stand_geometry_does_not_hide_the_camera():
    st = T.get_stack("stand")
    (pc, ps) = st.plate_box()
    assert pc[0] - ps[0] / 2 == pytest.approx(-0.0375) and pc[0] + ps[0] / 2 == pytest.approx(0.0755)
    assert ps[1] == pytest.approx(0.075) and ps[2] == pytest.approx(0.003) and pc[2] == pytest.approx(0.0616 + 0.0015)
    zc, r, h = st.ft_cylinder()
    assert (zc, r, h) == pytest.approx((0.0308, 0.0388, 0.0616))
    (bc, bs) = st.camera_body_box()
    cx, cy, cz = st.camera_offset
    # the body sits on the plate's tool face; the depth origin is 4.2 mm behind its front glass, inside the camera
    # prim's 10 mm near clip (cell.build.camera), so the body's own front face never renders
    assert bc[2] - bs[2] / 2 == pytest.approx(st.mount_m)
    gap = bc[2] + bs[2] / 2 - cz
    assert gap == pytest.approx(0.0042) and gap < 0.010
    assert abs(cx - bc[0]) < bs[0] / 2 and abs(cy - bc[1]) == pytest.approx(0.0175)
    # the body hangs 4.5 mm over the tab's end
    assert bc[0] + bs[0] / 2 - (pc[0] + ps[0] / 2) == pytest.approx(0.0045)


def test_one_constant_moves_the_whole_stack(monkeypatch):
    """FT_SENSOR_HEIGHT_M moves every tool_length, the camera and the stand geometry (here None, then a made-up 35 mm)."""
    monkeypatch.setattr(T, "FT_SENSOR_HEIGHT_M", None)
    st = T.get_stack("stand")
    assert st.mount_m == pytest.approx(0.003) and st.ft_cylinder()[2] == 0.0
    assert st.camera_offset[2] == pytest.approx(0.0238)
    monkeypatch.setattr(T, "FT_SENSOR_HEIGHT_M", 0.035)
    st = T.get_stack("stand")
    assert st.mount_m == pytest.approx(0.038)
    assert T.on_stack(T.CUP30, st).tool_length == pytest.approx(0.238)
    assert st.camera_offset == pytest.approx((0.0675, -0.0175, 0.0588))
    assert st.plate_box()[0][2] == pytest.approx(0.0365)
    assert st.camera_body_box()[0][2] == pytest.approx(0.038 + 0.0125)
    assert C.nominal_wrist_camera(stack="stand")[2, 3] == pytest.approx(0.0588)
    assert T.get_stack("legacy").mount_m == 0.0                # legacy never takes the sensor
    assert T.stacks(ft_sensor_m=None)["stand"].mount_m == pytest.approx(0.003)


def test_prescan_range_with_the_camera_off_the_flange():
    """cell.topness.prescan_poses puts the camera on the flange (TCP + tool_length). On the stand the camera sits
    H + 23.8 mm toward the TCP, so the same poses give a range that much shorter: the arithmetic the results file
    reports. The camera's height at a given TCP pose does not depend on H (it rides on the sensor)."""
    from cell import topness as TP
    st = T.get_stack("stand")
    L = T.on_stack(T.CUP30, st).tool_length
    z_tcp = TP.prescan_poses((0.0, 0.5), L, 0.10, n=1)[0][2] / 1000.0
    camera_z = z_tcp + L - st.camera_offset[2]
    assert camera_z - 0.10 == pytest.approx(TP.PRESCAN_RANGE_M - 0.0616 - 0.0238)
    assert L - st.camera_offset[2] == pytest.approx(0.2 + 0.003 - 0.0238)          # 179.2 mm, whatever H is
