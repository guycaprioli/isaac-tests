"""Tests for cell.catalogue: run with `pytest tests/` inside the Isaac venv (no Isaac Sim needed)."""
import sys
from pathlib import Path

import pytest
from PIL import Image, ImageChops
from pxr import Usd, UsdSemantics

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cell import catalogue as C  # noqa: E402
from cell import phones as P  # noqa: E402


def test_twenty_models_four_per_brand():
    assert len(C.CATALOGUE) == 20
    assert C.BRANDS == ("apple", "samsung", "google", "motorola", "other")
    assert C.UNKNOWN not in C.BRANDS
    per_brand = {b: sum(1 for m in C.CATALOGUE if m.brand == b) for b in C.BRANDS}
    assert per_brand == {b: 4 for b in C.BRANDS}
    assert {m.brand for m in C.CATALOGUE} <= set(C.BRANDS)
    assert {b: len(v) for b, v in C.by_brand().items()} == per_brand
    assert {b: len(v) for b, v in P.models_by_brand().items()} == per_brand


def test_names_unique_and_distinct_from_the_stand_ins():
    names = [m.name for m in C.CATALOGUE]
    assert len(set(names)) == 20
    assert not set(names) & set(P.MODEL_BY_NAME)
    assert len({m.display_name for m in C.CATALOGUE}) == 20
    for n in names:
        assert n.replace("_", "").isalnum() and n == n.lower(), n  # usable as a USD path segment


def test_dimensions_in_phone_range():
    for m in C.CATALOGUE:
        L, W, T = m.size_mm
        assert 100.0 <= L <= 180.0, m.name
        assert 50.0 <= W <= 90.0, m.name
        assert 6.0 <= T <= 14.0, m.name
        assert L > W > T, m.name
        assert 0.10 <= m.mass_kg <= 0.25, m.name
        assert 2010 <= m.year <= 2020, m.name
        assert m.back_colours and m.back_colour == m.back_colours[0], m.name
        assert m.bezel_mm < m.end_bezel + 1e-9 or m.notch in ("hole", "hole-left", "notch", "none"), m.name


def test_brand_marks_and_camera_layouts():
    """Each big brand has its own logo glyph; 'other' carries none of them; layouts cover the five kinds."""
    for m in C.CATALOGUE:
        if m.brand in ("apple", "samsung", "motorola"):
            assert m.logo == m.brand, m.name
        elif m.brand == "google":
            assert m.logo in ("google", "bar"), m.name  # the Nexus 5 has no G on its back
        else:
            assert m.logo not in ("apple", "samsung", "google", "motorola"), m.name
        b = m.bump
        assert 0 < b.u < 1 and 0 < b.v < 1 and 0 < b.du < 1 and 0 < b.dv < 1, m.name
        # the bump stays inside the back
        assert b.u - b.du / 2 >= 0 and b.u + b.du / 2 <= 1, m.name
        assert b.v - b.dv / 2 >= 0 and b.v + b.dv / 2 <= 1, m.name
    kinds = {(m.bump.lenses, m.bump.layout) for m in C.CATALOGUE}
    assert (1, "single") in kinds
    assert (2, "row") in kinds        # dual vertical (along the length)
    assert (3, "row") in kinds        # triple module
    assert (3, "column") in kinds     # triple across the width (round module)
    assert (2, "diagonal") in kinds   # square module


def test_get_model_finds_both_catalogues():
    assert P.get_model("iphone_x") is C.CATALOGUE_BY_NAME["iphone_x"]
    assert P.get_model("alpha") is P.MODEL_BY_NAME["alpha"]
    assert P.get_model("alpha").brand == "other"
    assert len(P.all_models()) == 28
    with pytest.raises(KeyError):
        P.get_model("nokia_3310")


def test_assets_build_for_one_seed(tmp_path):
    built = []
    for m in C.CATALOGUE:
        path = P.ensure_asset(m, 0, asset_dir=tmp_path)
        assert path.exists() and path.parent == tmp_path / f"{m.name}_s0"
        for face in ("screen", "back", "sides"):
            assert (path.parent / f"{face}.png").exists()
        stage = Usd.Stage.Open(str(path))
        root = stage.GetPrimAtPath("/phone")
        assert root.GetAttribute("phone:model").Get() == m.name
        assert list(UsdSemantics.LabelsAPI.Get(root, "model").GetLabelsAttr().Get()) == [m.name]
        size = root.GetAttribute("phone:size").Get()
        assert tuple(size) == pytest.approx(m.size_m)
        built.append(path)
    assert len(built) == 20
    # the back textures differ between models of the same brand (the classifier must not get one look per brand)
    backs = [Image.open(tmp_path / f"{m.name}_s0" / "back.png").convert("RGB") for m in C.by_brand()["apple"]]
    for i in range(len(backs)):
        for j in range(i + 1, len(backs)):
            a, b = backs[i], backs[j]
            assert a.size != b.size or ImageChops.difference(a, b).getbbox() is not None


def test_seed_picks_a_back_colour(tmp_path):
    """A model with several colour options shows more than one across the seeds."""
    m = C.CATALOGUE_BY_NAME["iphone_11"]
    seen = set()
    for seed in range(6):
        im = Image.open(P.make_textures(m, seed, tmp_path / f"s{seed}")["back"]).convert("RGB")
        seen.add(im.getpixel((im.width // 10, im.height // 2)))
    assert len(seen) >= 2
