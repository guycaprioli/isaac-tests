"""The station's outside dressing and indicator lights (cell/build.py), usd-core only."""
import os
import sys

import pytest
from pxr import Usd, UsdGeom, UsdShade

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from cell import build as B  # noqa: E402
from cell import geometry as G  # noqa: E402


def _emissive(stage, path):
    return tuple(UsdShade.Shader(stage.GetPrimAtPath(path + "/Shader")).GetInput("emissiveColor").Get())


def test_indicator_off_by_default_and_changes_nothing():
    plain = Usd.Stage.CreateInMemory()
    st = B.station(plain)
    assert "indicator" not in st and not plain.GetPrimAtPath("/World/station/housing")


def test_indicator_prims_created_off_and_switch():
    stage = Usd.Stage.CreateInMemory()
    st = B.station(stage, indicator=True)
    assert len(st["indicator_prims"]) >= 2 and len(st["indicator_materials"]) == 2
    for p in st["indicator_prims"]:
        assert stage.GetPrimAtPath(p).IsValid()
    for path in st["indicator_materials"]:
        assert _emissive(stage, path) == (0.0, 0.0, 0.0)
    B.station_indicator(stage, st, True)
    for path, on in st["indicator_materials"].items():
        assert _emissive(stage, path) == pytest.approx(on)
    B.station_indicator(stage, st, False)
    for path in st["indicator_materials"]:
        assert _emissive(stage, path) == (0.0, 0.0, 0.0)


def test_housing_leaves_the_box_open_and_adds_no_light():
    stage = Usd.Stage.CreateInMemory()
    B.station(stage, indicator=True)
    assert [p.GetPath().pathString for p in stage.Traverse() if "Light" in p.GetTypeName()] == \
        ["/World/station/light_e", "/World/station/light_w"]
    L, W, H = G.STATION_SIZE
    sx, sy = G.STATION
    # the hood encloses the box corners; no housing prim stands over the interior or reaches the lens
    assert B.HOOD_R > (L ** 2 + W ** 2) ** 0.5 / 2
    for p in stage.GetPrimAtPath("/World/station/housing").GetChildren():
        if p.GetName().startswith("body_") and not p.GetName().startswith("body_corner"):
            c = UsdGeom.Xformable(p).ComputeLocalToWorldTransform(0).ExtractTranslation()
            s = p.GetAttribute("xformOp:scale").Get()
            x0, x1, y0, y1 = c[0] - s[0] / 2, c[0] + s[0] / 2, c[1] - s[1] / 2, c[1] + s[1] / 2
            e = 1e-6
            overlap = x0 < sx + L / 2 - e and x1 > sx - L / 2 + e and y0 < sy + W / 2 - e and y1 > sy - W / 2 + e
            assert not overlap, p.GetName()
