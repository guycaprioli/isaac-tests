"""The station's outside dressing and indicator lights (cell/build.py), usd-core only."""
import os
import sys

import pytest
from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from cell import build as B  # noqa: E402
from cell import geometry as G  # noqa: E402


def _emissive(stage, path):
    return tuple(UsdShade.Shader(stage.GetPrimAtPath(path + "/Shader")).GetInput("emissiveColor").Get())


def test_default_style_is_the_plain_box():
    plain = Usd.Stage.CreateInMemory()
    st = B.station(plain)
    assert "indicator" not in st and not plain.GetPrimAtPath("/World/station/housing")
    assert len(st["walls"]) == 5 and plain.GetPrimAtPath("/World/station/wall_n").IsValid()


def test_indicator_prims_created_off_and_switch():
    stage = Usd.Stage.CreateInMemory()
    st = B.station(stage, style="slr")
    assert len(st["indicator_prims"]) >= 2 and len(st["indicator_materials"]) == 3
    for p in st["indicator_prims"]:
        assert stage.GetPrimAtPath(p).IsValid()
    for path in st["indicator_materials"]:
        assert _emissive(stage, path) == (0.0, 0.0, 0.0)
    B.station_indicator(stage, st, True)
    for path, on in st["indicator_materials"].items():
        assert _emissive(stage, path) == pytest.approx(on)
    from pxr import UsdLux
    flash = UsdLux.RectLight(stage.GetPrimAtPath(st["flash_light"]))
    assert flash.GetIntensityAttr().Get() == B.FLASH_LIGHT_INTENSITY
    B.station_indicator(stage, st, True, light=False)                # lit window, no glow light
    assert flash.GetIntensityAttr().Get() == 0.0
    B.station_indicator(stage, st, False)
    for path in st["indicator_materials"]:
        assert _emissive(stage, path) == (0.0, 0.0, 0.0)
    assert flash.GetIntensityAttr().Get() == 0.0


def test_slr_replaces_the_walls_and_stays_in_the_envelope():
    stage = Usd.Stage.CreateInMemory()
    st = B.station(stage, style="slr")
    assert st["walls"] == ["/World/station/floor"]               # no rectangular walls
    assert [p.GetPath().pathString for p in stage.Traverse() if "Light" in p.GetTypeName()] == \
        ["/World/station/light_e", "/World/station/light_w", "/World/station/housing/flash_light"]
    ex, ey, ez = G.STATION_ENVELOPE
    sx, sy = G.STATION
    for p in stage.GetPrimAtPath("/World/station/housing").GetChildren():
        assert not p.HasAPI(UsdPhysics.CollisionAPI), p.GetName()
        if p.IsA(UsdGeom.Mesh):
            m = UsdGeom.Xformable(p).ComputeLocalToWorldTransform(0)
            for pt in UsdGeom.Mesh(p).GetPointsAttr().Get():
                x, y, z = m.Transform(Gf.Vec3d(*pt))
                assert abs(x - sx) <= ex / 2 + 2e-3 and abs(y - sy) <= ey / 2 + 2e-3 and z <= ez + 1e-4, (p.GetName(), x, y, z)
    # the barrel is a hollow mesh: no solid cylinder of the barrel's size anywhere
    for p in stage.GetPrimAtPath("/World/station/housing").GetChildren():
        if p.IsA(UsdGeom.Cylinder):
            assert UsdGeom.Cylinder(p).GetRadiusAttr().Get() < B.BARREL_RI
    assert stage.GetPrimAtPath("/World/station/housing/cavity").IsValid()
