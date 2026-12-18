"""Tests for cell.phones: run with `pytest tests/` inside the Isaac venv (no Isaac Sim needed)."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest
from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdSemantics, UsdShade

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cell import phones as P  # noqa: E402

CORNERS = {(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)}


@pytest.fixture(scope="module")
def asset_dir(tmp_path_factory):
    return tmp_path_factory.mktemp("phones")


@pytest.fixture(scope="module")
def alpha_stage(asset_dir):
    path = P.write_phone_usd("alpha", 0, asset_dir / "alpha_s0" / "phone.usda")
    return Usd.Stage.Open(str(path))


def _uv_quads(stage):
    mesh = UsdGeom.Mesh(stage.GetPrimAtPath("/phone/body"))
    uv = UsdGeom.PrimvarsAPI(mesh).GetPrimvar("st").Get()
    assert len(uv) == 24
    return [[(round(float(q[0]), 6), round(float(q[1]), 6)) for q in uv[4 * f:4 * f + 4]] for f in range(6)]


def _signed_area(quad):
    return 0.5 * sum(quad[i][0] * quad[(i + 1) % 4][1] - quad[(i + 1) % 4][0] * quad[i][1] for i in range(4))


def test_catalogue_sizes_and_masses():
    assert len(P.MODELS) == 8
    assert len({m.name for m in P.MODELS}) == 8
    for m in P.MODELS:
        L, W, T = m.size_mm
        assert P.LENGTH_MM[0] <= L <= P.LENGTH_MM[1], m.name
        assert P.WIDTH_MM[0] <= W <= P.WIDTH_MM[1], m.name
        assert P.THICKNESS_MM[0] <= T <= P.THICKNESS_MM[1], m.name
        assert P.MASS_KG[0] <= m.mass_kg <= P.MASS_KG[1], m.name
        assert 0.3 <= m.back_roughness <= 0.6, m.name
        assert 1 <= m.bump.lenses <= 4, m.name


def test_models_look_different():
    looks = {(m.back_colour, m.bump.layout, m.bump.lenses, m.logo) for m in P.MODELS}
    assert len(looks) == len(P.MODELS)
    assert len({m.back_colour for m in P.MODELS}) == len(P.MODELS)


def test_mesh_is_a_centred_box(alpha_stage):
    mesh = UsdGeom.Mesh(alpha_stage.GetPrimAtPath("/phone/body"))
    pts = mesh.GetPointsAttr().Get()
    assert len(pts) == 8
    assert list(mesh.GetFaceVertexCountsAttr().Get()) == [4] * 6
    size = P.MODEL_BY_NAME["alpha"].size_m
    for i in range(3):
        vals = sorted({round(float(p[i]), 9) for p in pts})
        assert vals == pytest.approx([-size[i] / 2, size[i] / 2])
    assert UsdGeom.GetStageUpAxis(alpha_stage) == UsdGeom.Tokens.z
    assert UsdGeom.GetStageMetersPerUnit(alpha_stage) == 1.0
    assert alpha_stage.GetDefaultPrim().GetPath() == "/phone"


def test_uv_layout_per_face(alpha_stage):
    """Every face maps the whole unit square, counter-clockwise (not mirrored)."""
    mesh = UsdGeom.Mesh(alpha_stage.GetPrimAtPath("/phone/body"))
    st = UsdGeom.PrimvarsAPI(mesh).GetPrimvar("st")
    assert st.GetInterpolation() == UsdGeom.Tokens.faceVarying
    for f, quad in enumerate(_uv_quads(alpha_stage)):
        assert set(quad) == CORNERS, f"face {f}: {quad}"
        assert _signed_area(quad) == pytest.approx(1.0), f"face {f} is mirrored: {quad}"


def test_screen_and_back_share_the_top_end(alpha_stage):
    """s = 1 is the +x end on both z faces, so the camera end lines up through the body."""
    mesh = UsdGeom.Mesh(alpha_stage.GetPrimAtPath("/phone/body"))
    pts = mesh.GetPointsAttr().Get()
    idx = mesh.GetFaceVertexIndicesAttr().Get()
    uv = UsdGeom.PrimvarsAPI(mesh).GetPrimvar("st").Get()
    for face in (P.FACE_SCREEN, P.FACE_BACK):
        for k in range(4):
            x = pts[idx[4 * face + k]][0]
            s = uv[4 * face + k][0]
            assert (s > 0.5) == (x > 0), (face, k, x, s)


def test_materials_bound_per_face(alpha_stage):
    mesh = UsdGeom.Mesh(alpha_stage.GetPrimAtPath("/phone/body"))
    subsets = {s.GetPrim().GetName(): list(s.GetIndicesAttr().Get())
               for s in UsdGeom.Subset.GetGeomSubsets(mesh, UsdGeom.Tokens.face, "materialBind")}
    assert subsets == {"screen": [0], "back": [1], "sides": [2, 3, 4, 5]}
    for name in subsets:
        sub = alpha_stage.GetPrimAtPath(f"/phone/body/{name}")
        mat = UsdShade.MaterialBindingAPI(sub).ComputeBoundMaterial()[0]
        assert mat.GetPath() == f"/phone/Looks/{name}"
        tex = UsdShade.Shader(alpha_stage.GetPrimAtPath(f"/phone/Looks/{name}/texture"))
        asset = tex.GetInput("file").Get()
        assert asset.path == f"./{name}.png"
        assert Path(asset.resolvedPath).exists()
    rough = {n: UsdShade.Shader(alpha_stage.GetPrimAtPath(f"/phone/Looks/{n}/surface")).GetInput("roughness").Get()
             for n in subsets}
    assert rough["screen"] == pytest.approx(0.1)
    assert 0.3 <= rough["back"] <= 0.6
    assert rough["sides"] > rough["screen"]


def test_physics_and_labels(alpha_stage):
    root = alpha_stage.GetPrimAtPath("/phone")
    assert root.HasAPI(UsdPhysics.RigidBodyAPI)
    assert root.HasAPI(UsdPhysics.MassAPI)
    assert 0.17 <= UsdPhysics.MassAPI(root).GetMassAttr().Get() <= 0.23
    assert alpha_stage.GetPrimAtPath("/phone/body").HasAPI(UsdPhysics.CollisionAPI)
    assert list(UsdSemantics.LabelsAPI.Get(root, "class").GetLabelsAttr().Get()) == ["phone"]
    assert list(UsdSemantics.LabelsAPI.Get(root, "model").GetLabelsAttr().Get()) == ["alpha"]


def test_textures_sized_and_varying(asset_dir):
    from PIL import Image, ImageChops
    a = P.make_textures("bravo", 0, asset_dir / "tex_b0")
    b = P.make_textures("bravo", 1, asset_dir / "tex_b1")
    a2 = P.make_textures("bravo", 0, asset_dir / "tex_b0_again")
    for face in ("screen", "back", "sides"):
        im = Image.open(a[face])
        assert max(im.size) == P.TEXTURE_LONG_EDGE
        assert ImageChops.difference(Image.open(a[face]).convert("RGB"),
                                     Image.open(a2[face]).convert("RGB")).getbbox() is None, "not deterministic"
    assert ImageChops.difference(Image.open(a["back"]).convert("RGB"),
                                 Image.open(b["back"]).convert("RGB")).getbbox() is not None, "no instance variation"
    L, W, _ = P.MODEL_BY_NAME["bravo"].size_mm
    im = Image.open(a["screen"])
    assert im.height == pytest.approx(im.width * W / L, abs=1)


@pytest.mark.parametrize("face_up", [True, False])
def test_spawn_pose(asset_dir, face_up):
    stage = Usd.Stage.CreateInMemory()
    prim = P.spawn_phone(stage, "/World/p", "charlie", (0.3, -0.2, 0.05), 30.0, face_up=face_up,
                         seed=1, asset_dir=asset_dir)
    xf = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    t = xf.ExtractTranslation()
    assert tuple(t) == pytest.approx((0.3, -0.2, 0.05))
    up = xf.TransformDir(Gf.Vec3d(0, 0, 1))
    assert up[2] == pytest.approx(1.0 if face_up else -1.0)
    along = xf.TransformDir(Gf.Vec3d(1, 0, 0))
    assert tuple(along) == pytest.approx((math.cos(math.radians(30)), math.sin(math.radians(30)), 0.0), abs=1e-6)
    # the referenced asset's payload composes onto the spawned prim
    assert prim.GetAttribute("phone:model").Get() == "charlie"
    assert prim.GetAttribute("phone:faceUp").Get() == face_up
    assert prim.HasAPI(UsdPhysics.RigidBodyAPI)
    assert list(UsdSemantics.LabelsAPI.Get(prim, "model").GetLabelsAttr().Get()) == ["charlie"]
    assert stage.GetPrimAtPath("/World/p/body").IsA(UsdGeom.Mesh)
    assert (asset_dir / "charlie_s1" / "phone.usda").exists()


def test_random_pile(asset_dir):
    stage = Usd.Stage.CreateInMemory()
    prims = P.random_pile(stage, 12, 0.4, np.random.default_rng(3), centre=(0.5, 0.1), asset_dir=asset_dir)
    assert len(prims) == 12
    for p in prims:
        xf = UsdGeom.Xformable(p).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        x, y, z = xf.ExtractTranslation()
        assert 0.3 <= x <= 0.7 and -0.1 <= y <= 0.3
        assert 0.02 <= z <= 0.25, "phones should start a few centimetres above the table"
        up = xf.TransformDir(Gf.Vec3d(0, 0, 1))[2]
        assert up == pytest.approx(1.0 if p.GetAttribute("phone:faceUp").Get() else -1.0)
    assert len({p.GetAttribute("phone:model").Get() for p in prims}) > 1
    # a random.Random works too
    import random
    more = P.random_pile(stage, 3, 0.2, random.Random(1), prefix="/World/more", asset_dir=asset_dir)
    assert len(more) == 3


# ----- photographed textures (phones-v3.py, cell.texture_capture) --------------------------------

def _fake_real_folder(asset_dir, name="iphone_11", faces=("back",)):
    from PIL import Image
    d = asset_dir / f"{name}_real"
    d.mkdir(parents=True, exist_ok=True)
    for f in faces:
        Image.new("RGB", (512, 256), (200, 30, 30) if f == "back" else (10, 10, 10)).save(d / f"{f}.png")
    return d


def test_real_texture_asset_uses_the_photographed_faces(tmp_path):
    d = _fake_real_folder(tmp_path)
    assert P.real_faces("iphone_11", tmp_path) == ("back",)
    assert P.real_models(tmp_path) == ["iphone_11"]
    path = P.ensure_asset("iphone_11", 0, asset_dir=tmp_path, real_texture=True)
    assert path == d / "phone.usda" and path.exists()
    # the photographed back untouched, the other faces generated beside it
    assert (d / "back.png").exists() and (d / "screen.png").exists() and (d / "sides.png").exists()
    from PIL import Image
    assert Image.open(d / "back.png").getpixel((10, 10)) == (200, 30, 30)
    stage = Usd.Stage.Open(str(path))
    prim = stage.GetPrimAtPath("/phone")
    assert list(prim.GetAttribute("phone:realFaces").Get()) == ["back"]
    tex = UsdShade.Shader(stage.GetPrimAtPath("/phone/Looks/back/texture")).GetInput("file").Get()
    assert tex.path == "./back.png"
    # the generated path is unchanged and separate
    gen = P.ensure_asset("iphone_11", 0, asset_dir=tmp_path)
    assert gen == tmp_path / "iphone_11_s0" / "phone.usda" and gen.exists()
    gen_stage = Usd.Stage.Open(str(gen))
    assert list(gen_stage.GetPrimAtPath("/phone").GetAttribute("phone:realFaces").Get()) == []
    # a second call reuses the cached asset
    assert P.ensure_asset("iphone_11", 2, asset_dir=tmp_path, real_texture=True) == path


def test_real_texture_from_another_folder_is_copied(tmp_path):
    src = _fake_real_folder(tmp_path / "src", faces=("back", "screen"))
    out = tmp_path / "out" / "phone.usda"
    P.write_phone_usd("pixel_3", 1, out, real_texture=src)
    assert (out.parent / "back.png").exists() and (out.parent / "screen.png").exists() and (out.parent / "sides.png").exists()
    stage = Usd.Stage.Open(str(out))
    assert list(stage.GetPrimAtPath("/phone").GetAttribute("phone:realFaces").Get()) == ["screen", "back"]


def test_real_texture_needs_a_face(tmp_path):
    (tmp_path / "empty").mkdir()
    with pytest.raises(FileNotFoundError):
        P.write_phone_usd("pixel_3", 0, tmp_path / "x" / "phone.usda", real_texture=tmp_path / "empty")


def test_make_textures_keep_leaves_files(tmp_path):
    from PIL import Image
    d = tmp_path / "t"
    d.mkdir()
    Image.new("RGB", (8, 8), (1, 2, 3)).save(d / "back.png")
    paths = P.make_textures("alpha", 0, d, keep=("back",))
    assert Image.open(paths["back"]).size == (8, 8)                        # kept
    assert Image.open(paths["screen"]).size[0] == P.TEXTURE_LONG_EDGE      # generated
    # the generated look is the same as without keep (the rng sequence is unchanged)
    ref = P.make_textures("alpha", 0, tmp_path / "ref")
    assert list(Image.open(paths["screen"]).getdata()) == list(Image.open(ref["screen"]).getdata())


def test_generic_model_and_model_json_round_trip(tmp_path):
    g = P.generic_model("real_7", 151.3, 72.8, back_colour=(0.2, 0.3, 0.4))
    assert g.brand == "other" and g.size_mm == (151.3, 72.8, 8.0) and 0.15 < g.mass_kg < 0.2
    P.save_real_model(g, tmp_path)
    assert P.load_real_model("real_7", tmp_path) == g
    assert P.get_model("real_7", tmp_path) == g
    with pytest.raises(KeyError):
        P.get_model("real_8", tmp_path)
    # a real-texture asset for it, once a face exists
    _fake_real_folder(tmp_path, "real_7", ("screen",))
    path = P.ensure_asset("real_7", 0, asset_dir=tmp_path, real_texture=True)
    assert path.exists()
    stage = Usd.Stage.Open(str(path))
    size = stage.GetPrimAtPath("/phone").GetAttribute("phone:size").Get()
    assert abs(size[0] - 0.1513) < 1e-6


def test_sides_texture_in_a_given_colour(tmp_path):
    from PIL import Image
    p = P.sides_texture("iphone_11", (0.9, 0.1, 0.1), tmp_path / "sides.png")
    img = Image.open(p)
    assert img.size == (P.TEXTURE_LONG_EDGE, P.SIDE_TEXTURE_HEIGHT)
    r, g, b = img.getpixel((5, 5))
    assert r > 120 and g < 60 and b < 60
