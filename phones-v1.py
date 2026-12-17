"""phones-v1: generate the phone stand-in assets and check them with plain USD.

Writes every model in cell.phones.MODELS at three seeds into assets/phones/,
opens each file with pxr, checks mesh, UVs, materials, texture paths, physics
APIs and semantic labels, spawns a random pile into an in-memory stage, and
saves a contact sheet of the textures as phones-v1-textures.png. No Isaac Sim.

Run: python phones-v1.py 2>&1 | tee phones-v1.log | grep -E "RESULT|Error|Traceback"
"""
import math
import os
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from pxr import Usd, UsdGeom, UsdPhysics, UsdSemantics, UsdShade

from cell import phones as P

SEEDS = (0, 1, 2)
HERE = Path(__file__).resolve().parent
ASSET_DIR = Path(os.environ.get("PHONE_ASSETS", P.ASSET_DIR))


def check_file(path, model, seed):
    """Open one asset and return a list of problems (empty when it passes)."""
    problems = []
    stage = Usd.Stage.Open(str(path))
    if stage is None:
        return [f"{path}: cannot open"]
    if UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z:
        problems.append("up axis is not z")
    if abs(UsdGeom.GetStageMetersPerUnit(stage) - 1.0) > 1e-9:
        problems.append("metersPerUnit is not 1")
    root = stage.GetDefaultPrim()
    if not root or root.GetPath() != "/phone":
        problems.append("default prim is not /phone")

    mesh = UsdGeom.Mesh(stage.GetPrimAtPath("/phone/body"))
    if not mesh:
        return problems + ["no mesh at /phone/body"]
    pts = mesh.GetPointsAttr().Get()
    counts = mesh.GetFaceVertexCountsAttr().Get()
    if len(pts) != 8 or list(counts) != [4] * 6:
        problems.append(f"mesh has {len(pts)} points, faces {list(counts)}")
    lo = [min(p[i] for p in pts) for i in range(3)]
    hi = [max(p[i] for p in pts) for i in range(3)]
    size = [hi[i] - lo[i] for i in range(3)]
    for i, (want, got) in enumerate(zip(model.size_m, size)):
        if abs(want - got) > 1e-6:
            problems.append(f"size axis {i}: {got} != {want}")
    if any(abs(lo[i] + hi[i]) > 1e-6 for i in range(3)):
        problems.append("box is not centred on the origin")
    st = UsdGeom.PrimvarsAPI(mesh).GetPrimvar("st")
    if not st or st.GetInterpolation() != UsdGeom.Tokens.faceVarying:
        problems.append("st primvar missing or not faceVarying")
    else:
        uv = st.Get()
        if len(uv) != 24:
            problems.append(f"{len(uv)} UVs, want 24")
        corners = {(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)}
        for f in range(6):
            quad = [(round(float(q[0]), 6), round(float(q[1]), 6)) for q in uv[4 * f:4 * f + 4]]
            if set(quad) != corners:
                problems.append(f"face {f} UVs {quad} do not cover the unit square")
    subsets = UsdGeom.Subset.GetGeomSubsets(mesh, UsdGeom.Tokens.face, "materialBind")
    names = sorted(s.GetPrim().GetName() for s in subsets)
    if names != ["back", "screen", "sides"]:
        problems.append(f"material subsets {names}")
    faces_bound = sorted(i for s in subsets for i in s.GetIndicesAttr().Get())
    if faces_bound != [0, 1, 2, 3, 4, 5]:
        problems.append(f"subset faces {faces_bound}")

    # materials and textures
    tex_sizes = {}
    for name in ("screen", "back", "sides"):
        mat = UsdShade.Material(stage.GetPrimAtPath(f"/phone/Looks/{name}"))
        if not mat:
            problems.append(f"no material {name}")
            continue
        surf = mat.GetSurfaceOutput().GetConnectedSource()
        if not surf:
            problems.append(f"{name}: surface not connected")
        tex = UsdShade.Shader(stage.GetPrimAtPath(f"/phone/Looks/{name}/texture"))
        if tex.GetIdAttr().Get() != "UsdUVTexture":
            problems.append(f"{name}: texture shader id {tex.GetIdAttr().Get()}")
        asset = tex.GetInput("file").Get()
        if not asset or not asset.path.startswith("./"):
            problems.append(f"{name}: texture path not relative: {asset}")
        elif not asset.resolvedPath or not Path(asset.resolvedPath).exists():
            problems.append(f"{name}: texture does not resolve: {asset.path}")
        else:
            with Image.open(asset.resolvedPath) as im:
                tex_sizes[name] = im.size
        shader = UsdShade.Shader(stage.GetPrimAtPath(f"/phone/Looks/{name}/surface"))
        rough = shader.GetInput("roughness").Get()
        want = {"screen": (0.05, 0.15), "back": (0.3, 0.6), "sides": (0.5, 1.0)}[name]
        if not (want[0] - 1e-6 <= rough <= want[1] + 1e-6):  # float32 round trip
            problems.append(f"{name}: roughness {rough} outside {want}")
        if not shader.GetInput("diffuseColor").GetConnectedSource():
            problems.append(f"{name}: diffuseColor not connected to the texture")

    # physics
    if not root.HasAPI(UsdPhysics.RigidBodyAPI):
        problems.append("no RigidBodyAPI on /phone")
    if not root.HasAPI(UsdPhysics.MassAPI):
        problems.append("no MassAPI on /phone")
    else:
        mass = UsdPhysics.MassAPI(root).GetMassAttr().Get()
        if not (P.MASS_KG[0] <= mass <= P.MASS_KG[1]):
            problems.append(f"mass {mass} outside {P.MASS_KG}")
    if not mesh.GetPrim().HasAPI(UsdPhysics.CollisionAPI):
        problems.append("no CollisionAPI on the mesh")

    # semantics
    for taxonomy, want in (("class", ["phone"]), ("model", [model.name])):
        api = UsdSemantics.LabelsAPI.Get(root, taxonomy)
        labels = list(api.GetLabelsAttr().Get() or []) if api else None
        if labels != want:
            problems.append(f"labels {taxonomy}: {labels} != {want}")
    return problems, tex_sizes


def contact_sheet(out_png):
    """Rows per model, columns: screen and back at each seed, then the side strip."""
    cell_w, pad = 200, 6
    rows = []
    for m in P.MODELS:
        tiles = []
        for s in SEEDS:
            d = ASSET_DIR / f"{m.name}_s{s}"
            for face in ("screen", "back"):
                im = Image.open(d / f"{face}.png").convert("RGB")
                tiles.append(im.resize((cell_w, int(cell_w * im.height / im.width))))
        side = Image.open(ASSET_DIR / f"{m.name}_s0" / "sides.png").convert("RGB")
        tiles.append(side.resize((cell_w, 14)))
        rows.append((m, tiles))
    label_w = 90
    row_h = max(t.height for _, tiles in rows for t in tiles) + pad
    W = label_w + len(rows[0][1]) * (cell_w + pad) + pad
    H = len(rows) * (row_h + pad) + 28
    sheet = Image.new("RGB", (W, H), (30, 30, 32))
    draw = ImageDraw.Draw(sheet)
    draw.text((pad, 6), "phones-v1: screen / back at seeds 0, 1, 2; side strip", fill=(220, 220, 220))
    for r, (m, tiles) in enumerate(rows):
        y = 28 + r * (row_h + pad)
        draw.text((pad, y + row_h // 2 - 6), f"{m.name}\n{m.size_mm[0]:.0f}x{m.size_mm[1]:.0f}",
                  fill=(220, 220, 220))
        x = label_w
        for t in tiles:
            sheet.paste(t, (x, y + (row_h - t.height) // 2))
            x += cell_w + pad
    sheet.save(out_png)
    return sheet.size


def main():
    t0 = time.time()
    total_bytes, n_files, failures = 0, 0, 0
    tex_sizes_seen = set()
    for m in P.MODELS:
        for s in SEEDS:
            path = P.asset_path(m, s, ASSET_DIR)
            P.write_phone_usd(m, s, path)
            problems, tex_sizes = check_file(path, m, s)
            tex_sizes_seen.update((k, v) for k, v in tex_sizes.items())
            sizes = {f.name: f.stat().st_size for f in path.parent.iterdir()}
            total_bytes += sum(sizes.values())
            n_files += len(sizes)
            status = "ok" if not problems else "FAIL " + "; ".join(problems)
            failures += bool(problems)
            print(f"RESULT {m.name} seed {s}: usda {sizes['phone.usda']} B, textures "
                  f"screen {sizes['screen.png']} B back {sizes['back.png']} B sides {sizes['sides.png']} B, "
                  f"mass {m.mass_kg:.3f} kg, size {m.size_mm[0]:.1f}x{m.size_mm[1]:.1f}x{m.size_mm[2]:.1f} mm: {status}")
    gen_s = time.time() - t0
    print(f"RESULT generated {len(P.MODELS)} models x {len(SEEDS)} seeds = {len(P.MODELS) * len(SEEDS)} phones, "
          f"{n_files} files, {total_bytes / 1e6:.2f} MB total, {gen_s:.1f} s, {failures} failed checks")
    print(f"RESULT texture sizes (px): {sorted(set(v for _, v in tex_sizes_seen))}")

    # a pile in an in-memory stage, as random_pile would be used in the cell
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    rng = np.random.default_rng(7)
    prims = P.random_pile(stage, 20, 0.5, rng, asset_dir=ASSET_DIR)
    models = {}
    face_down = 0
    zs = []
    for p in prims:
        models[p.GetAttribute("phone:model").Get()] = models.get(p.GetAttribute("phone:model").Get(), 0) + 1
        face_down += not p.GetAttribute("phone:faceUp").Get()
        xf = UsdGeom.Xformable(p).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        zs.append(xf.ExtractTranslation()[2])
        labels = UsdSemantics.LabelsAPI.Get(p, "model").GetLabelsAttr().Get()
        assert list(labels) == [p.GetAttribute("phone:model").Get()], labels
        assert p.HasAPI(UsdPhysics.RigidBodyAPI)
    print(f"RESULT pile of {len(prims)} in a 0.5 m patch: {face_down} face down, models {dict(sorted(models.items()))}, "
          f"spawn heights {min(zs) * 100:.1f} to {max(zs) * 100:.1f} cm, labels and rigid bodies composed on every prim")

    size = contact_sheet(HERE / "phones-v1-textures.png")
    print(f"RESULT contact sheet phones-v1-textures.png {size[0]}x{size[1]} px")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
