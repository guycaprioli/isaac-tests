"""Build the cell in a USD stage from cell.geometry, plus camera helpers.

Import only inside a running Isaac Sim (needs pxr and omni)."""
import math
import os
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

from . import geometry as G

PIPE_COLOUR = (0.62, 0.63, 0.65)
MAPLE = (0.76, 0.60, 0.42)
FLOOR_COLOUR = (0.35, 0.35, 0.37)
CAMERA_COLOUR = (0.15, 0.15, 0.15)


def ensure_physics_scene(stage):
    for p in stage.Traverse():
        if p.IsA(UsdPhysics.Scene):
            return p
    return UsdPhysics.Scene.Define(stage, "/physicsScene").GetPrim()


def _colour(gprim, rgb):
    gprim.CreateDisplayColorAttr([Gf.Vec3f(*rgb)])


def box(stage, path, size, pos, colour, yaw=0.0, collide=False):
    """Box of `size` (m) centred at `pos`, yaw in degrees about z."""
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(cube.GetPrim())
    xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
    xf.AddRotateZOp().Set(float(yaw))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    _colour(cube, colour)
    if collide:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube


def pipe(stage, path, p0, p1, radius=G.PIPE_R, colour=PIPE_COLOUR, collide=False):
    """Cylinder from p0 to p1."""
    p0, p1 = Gf.Vec3d(*p0), Gf.Vec3d(*p1)
    d = p1 - p0
    length = d.GetLength()
    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.CreateRadiusAttr(float(radius))
    cyl.CreateHeightAttr(float(length))
    cyl.CreateAxisAttr("Z")
    rot = Gf.Rotation(Gf.Vec3d(0, 0, 1), d / length)
    m = Gf.Matrix4d().SetRotate(rot) * Gf.Matrix4d().SetTranslate((p0 + p1) / 2)
    UsdGeom.Xformable(cyl.GetPrim()).AddTransformOp().Set(m)
    _colour(cyl, colour)
    if collide:
        UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())
    return cyl


def frame_matrix(origin, x_axis, z_axis):
    """Transform whose local x and z axes are the given world vectors (row-vector layout)."""
    x = Gf.Vec3d(*x_axis).GetNormalized()
    z = Gf.Vec3d(*z_axis).GetNormalized()
    y = Gf.Cross(z, x).GetNormalized()
    x = Gf.Cross(y, z)
    return Gf.Matrix4d(x[0], x[1], x[2], 0,
                       y[0], y[1], y[2], 0,
                       z[0], z[1], z[2], 0,
                       origin[0], origin[1], origin[2], 1)


def look_at(eye, target, up=(0, 0, 1)):
    """Camera-to-world transform for a USD camera (looks down its -Z) at `eye` aimed at `target`."""
    eye, target = Gf.Vec3d(*eye), Gf.Vec3d(*target)
    back = (eye - target).GetNormalized()          # camera +Z points away from the target
    upv = Gf.Vec3d(*up)
    if abs(Gf.Dot(back, upv.GetNormalized())) > 0.999:
        upv = Gf.Vec3d(0, 1, 0)
    right = Gf.Cross(upv, back).GetNormalized()
    return frame_matrix(eye, right, back)


def camera(stage, path, hfov_deg, world=None, res=G.CAMERA_RES, near=0.01, far=100.0):
    """USD camera with the given horizontal field of view on a 16:9 sensor."""
    cam = UsdGeom.Camera.Define(stage, path)
    cam.CreateHorizontalApertureAttr(20.955)
    cam.CreateVerticalApertureAttr(20.955 * res[1] / res[0])
    cam.CreateFocalLengthAttr(G.focal_length_mm(hfov_deg))
    cam.CreateClippingRangeAttr(Gf.Vec2f(near, far))
    op = UsdGeom.Xformable(cam.GetPrim()).AddTransformOp()
    op.Set(world if world is not None else Gf.Matrix4d(1.0))
    return cam, op


def build_cell(stage, root="/World/cell", even_light=True, bar_lights=False,
               dome_intensity=1000.0, bar_intensity=20000.0, collide=True, bars_up=False):
    """Tables, frame, camera pipes, camera bodies and lights. Returns a dict of paths."""
    ensure_physics_scene(stage)
    UsdGeom.Xform.Define(stage, root)
    out = {"root": root, "parts": []}
    box(stage, f"{root}/floor", (8.0, 8.0, 0.02), (0, 0, G.FLOOR_Z - 0.01), FLOOR_COLOUR, collide=collide)
    for i, sy in ((1, 1), (2, -1)):
        yc = sy * G.TABLE_CENTRE_Y
        box(stage, f"{root}/table{i}_top", (G.TABLE_LENGTH, G.TABLE_WIDTH, G.TABLE_TOP_THICKNESS),
            (0, yc, -G.TABLE_TOP_THICKNESS / 2), MAPLE, collide=collide)
        leg_h = G.TABLE_HEIGHT - G.TABLE_TOP_THICKNESS
        for lx in (-1, 1):
            for ly in (-1, 1):
                box(stage, f"{root}/table{i}_leg_{'e' if lx > 0 else 'w'}{'n' if ly > 0 else 's'}",
                    (0.05, 0.05, leg_h),
                    (lx * (G.TABLE_HALF_LENGTH - 0.08), yc + ly * (G.TABLE_WIDTH / 2 - 0.08),
                     -G.TABLE_TOP_THICKNESS - leg_h / 2), (0.3, 0.3, 0.32))
    for name, p0, p1 in G.frame_parts():
        pipe(stage, f"{root}/{name}", p0, p1, collide=collide)
        out["parts"].append(name)
        if name.startswith("column"):
            pipe(stage, f"{root}/{name}_flange", (p0[0], p0[1], 0.0),
                 (p0[0], p0[1], G.FLANGE_THICKNESS), radius=G.FLANGE_OD / 2, collide=False)
    # Camera bodies: D435 90 x 25 x 25 mm hung from a clamp under the pipe, long side along x.
    for name, (x, y, z) in G.OVERHEAD_CAMERAS.items():
        box(stage, f"{root}/{name}_body", (0.090, 0.025, 0.025), (x, y, z + 0.0125), CAMERA_COLOUR)
        clamp_bottom, clamp_top = z + 0.025, G.CAMERA_PIPE_Z - G.PIPE_R
        box(stage, f"{root}/{name}_clamp", (0.03, 0.03, clamp_top - clamp_bottom),
            (x, y, (clamp_top + clamp_bottom) / 2), (0.2, 0.2, 0.2))
    out["lights"] = []
    if even_light:
        UsdLux.DomeLight.Define(stage, f"{root}/dome_light").CreateIntensityAttr(dome_intensity)
        out["lights"].append("dome")
    if bar_lights:
        for name, centre, axis in G.light_bars():
            box(stage, f"{root}/{name}_body",
                (G.LIGHT_BAR_LENGTH if axis[0] else G.LIGHT_BAR_WIDTH,
                 G.LIGHT_BAR_LENGTH if axis[1] else G.LIGHT_BAR_WIDTH, 0.03),
                (centre[0], centre[1], centre[2] + 0.015), (0.9, 0.9, 0.9))
            to_centre = Gf.Vec3d(*G.ARM_BASE) - Gf.Vec3d(*centre)
            if bars_up:   # aim at the cover instead: straight up, slightly inward
                to_centre = Gf.Vec3d(-0.25 * centre[0] / max(abs(centre[0]), 1e-6) if abs(centre[0]) > 0.5 else 0.0,
                                     -0.25 * centre[1] / max(abs(centre[1]), 1e-6) if abs(centre[1]) > 0.5 else 0.0, 1.0)
            light = UsdLux.RectLight.Define(stage, f"{root}/{name}")
            light.CreateWidthAttr(G.LIGHT_BAR_LENGTH)
            light.CreateHeightAttr(G.LIGHT_BAR_WIDTH)
            light.CreateIntensityAttr(bar_intensity)
            # RectLight emits along its -Z; aim that at the arm centre, bar along the rail.
            # The emitter sits just inboard of the bar body so the body does not shadow it.
            inward = to_centre.GetNormalized() * 0.04
            origin = (centre[0] + inward[0], centre[1] + inward[1], centre[2] + 0.015 + inward[2])
            if bars_up:
                origin = (centre[0], centre[1], centre[2] + 0.035)
            UsdGeom.Xformable(light.GetPrim()).AddTransformOp().Set(frame_matrix(origin, axis, -to_centre))
            out["lights"].append(name)
    return out


def glossy_material(stage, path, colour, roughness=0.12):
    """A UsdPreviewSurface that reflects lights like a glass screen or a glossy back."""
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*colour))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    shader.CreateInput("specular", Sdf.ValueTypeNames.Float).Set(0.6)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def matte_material(stage, path, colour, roughness=1.0):
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*colour))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    shader.CreateInput("specular", Sdf.ValueTypeNames.Float).Set(0.0)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def white_cover(stage, root="/World/cell", shape="flat", eave_z=None, ridge_z=None, size=None, colour=(0.92, 0.92, 0.92)):
    """A real white sheet over the frame for path-traced lighting tests: 'flat' at
    eave_z, or 'pitched' with the ridge along x (parallel to the seam) at ridge_z
    and the eaves at eave_z over the long rails. Returns the prims."""
    size = size or (2 * G.COLUMN_X + 0.1, 2 * G.COLUMN_Y + 0.1)
    eave_z = eave_z if eave_z is not None else G.CAMERA_PIPE_Z + G.PIPE_R + 0.06
    ridge_z = ridge_z if ridge_z is not None else eave_z + 0.60
    mat = matte_material(stage, f"/World/Looks/cover_white", colour)
    prims = []
    if shape == "flat":
        sheet = box(stage, f"{root}/cover_flat", (size[0], size[1], 0.004), (0, 0, eave_z), colour)
        prims.append(sheet.GetPrim())
    else:
        half = size[1] / 2
        rise = ridge_z - eave_z
        slant = math.hypot(half, rise)
        tilt = math.degrees(math.atan2(rise, half))
        for sy in (1, -1):
            cube = UsdGeom.Cube.Define(stage, f"{root}/cover_pitched_{'n' if sy > 0 else 's'}")
            cube.CreateSizeAttr(1.0)
            xf = UsdGeom.Xformable(cube.GetPrim())
            xf.AddTranslateOp().Set(Gf.Vec3d(0, sy * half / 2, (eave_z + ridge_z) / 2))
            xf.AddRotateXOp().Set(-sy * tilt)         # outer edge down to the eaves, inner edge up at the ridge
            xf.AddScaleOp().Set(Gf.Vec3f(size[0], slant, 0.004))
            _colour(cube, colour)
            prims.append(cube.GetPrim())
    for p in prims:
        UsdShade.MaterialBindingAPI.Apply(p).Bind(mat)
    return prims


def canopy_light(stage, root="/World/cell", intensity=5000.0, size=None, height=None):
    """A lit white cover over the top ring, modelled as what it is optically: a large,
    dim, downward-facing area light. `intensity` per unit area; compare with the bars by
    total power (intensity x area)."""
    size = size or (2 * G.COLUMN_X, 2 * G.COLUMN_Y)
    height = height if height is not None else G.CAMERA_PIPE_Z + G.PIPE_R + 0.08
    light = UsdLux.RectLight.Define(stage, f"{root}/canopy")
    light.CreateWidthAttr(float(size[0]))
    light.CreateHeightAttr(float(size[1]))
    light.CreateIntensityAttr(float(intensity))
    # RectLight emits along its local -Z: identity rotation faces the tabletop.
    UsdGeom.Xformable(light.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(0, 0, height))
    box(stage, f"{root}/canopy_sheet", (size[0], size[1], 0.005), (0, 0, height + 0.01), (0.95, 0.95, 0.95))
    return light


def phone(stage, path, pos, colour, yaw=0.0, size=G.PHONE_SIZE, collide=False, glossy=False):
    cube = box(stage, path, size, (pos[0], pos[1], size[2] / 2 + 0.001), colour, yaw=yaw, collide=collide)
    if glossy:
        mat = glossy_material(stage, "/World/Looks/" + path.strip("/").replace("/", "_") + "_mat", colour)
        UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(mat)
    return cube


STATION_CAMERA_NAME = "station"       # the CameraRig entry for the under-view camera
STATION_COLOUR = (0.03, 0.03, 0.03)   # matte dark inside and out


def station(stage, root="/World/station", light_intensity=4000.0, collide=True, camera_body=True, indicator=False):
    """The under-view station of PLAN-v2 area 1 step 6: an open-top box at G.STATION with
    matte dark walls, a camera on its floor looking straight up (D405 field of view, rolled
    180 deg so the image's up is the world's -y), and two small up-facing area lights beside
    the lens, below its plane so they stay out of the frame. Returns the paths: root, camera,
    lights, walls, and the rim height.

    indicator=True adds a cosmetic housing on the OUTSIDE of the walls (graphite metal
    cladding, a slender stand with a beacon, an emissive band near the rim) and a lens barrel
    behind the lens plane; the interior, the lamps and the lens are exactly as without it.
    The indicator is dark until station_indicator(stage, st, True). Adds "indicator" (the
    emissive material path) and "indicator_prims" to the result."""
    sx, sy = G.STATION
    L, W, H = G.STATION_SIZE
    t = G.STATION_WALL
    UsdGeom.Xform.Define(stage, root)
    mat = matte_material(stage, f"{root}/Looks/matte_dark", STATION_COLOUR)
    walls = []
    for name, size, pos in (
        ("wall_n", (L, t, H), (sx, sy + W / 2 - t / 2, H / 2)),
        ("wall_s", (L, t, H), (sx, sy - W / 2 + t / 2, H / 2)),
        ("wall_e", (t, W - 2 * t, H), (sx + L / 2 - t / 2, sy, H / 2)),
        ("wall_w", (t, W - 2 * t, H), (sx - L / 2 + t / 2, sy, H / 2)),
        ("floor", (L - 2 * t, W - 2 * t, 0.002), (sx, sy, 0.001)),
    ):
        cube = box(stage, f"{root}/{name}", size, pos, STATION_COLOUR, collide=collide and name != "floor")
        UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(mat)
        walls.append(f"{root}/{name}")
    # The camera: looks down its -Z; a half turn about x points it up (+Z) with image up = -y.
    roll = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(1, 0, 0), 180.0))
    cam_world = roll * Gf.Matrix4d().SetTranslate(Gf.Vec3d(sx, sy, G.STATION_CAMERA_Z))
    cam_path = f"{root}/camera"
    camera(stage, cam_path, G.STATION_CAMERA_HFOV_DEG, cam_world, near=0.01)
    if camera_body:    # D405 42 x 42 x 23 mm on its back under the lens
        box(stage, f"{root}/camera_body", (0.042, 0.042, 0.016), (sx, sy, G.STATION_CAMERA_Z - 0.010), CAMERA_COLOUR)
    lights = []
    for name, dx in (("light_e", 0.07), ("light_w", -0.07)):
        light = UsdLux.RectLight.Define(stage, f"{root}/{name}")
        light.CreateWidthAttr(0.05)
        light.CreateHeightAttr(0.12)
        light.CreateIntensityAttr(float(light_intensity))
        # RectLight emits along its -Z: the same half turn makes it shine up at the phone.
        UsdGeom.Xformable(light.GetPrim()).AddTransformOp().Set(
            roll * Gf.Matrix4d().SetTranslate(Gf.Vec3d(sx + dx, sy, G.STATION_CAMERA_Z - 0.004)))
        lights.append(f"{root}/{name}")
    out = {"root": root, "camera": cam_path, "lights": lights, "walls": walls, "rim_z": H}
    if indicator:
        out.update(_station_housing(stage, root))
    return out


INDICATOR_ON = (14.0, 11.0, 5.5)     # warm white, emissive, outside faces only
INDICATOR_OFF = (0.0, 0.0, 0.0)


def _emissive_material(stage, path, base):
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*base))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.4)
    shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*INDICATOR_OFF))
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def _metal_material(stage, path, colour, roughness=0.35, metallic=0.85):
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*colour))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def _bind(prim_or_geom, mat):
    UsdShade.MaterialBindingAPI.Apply(prim_or_geom.GetPrim()).Bind(mat)


def _mesh(stage, path, points, counts, indices, colour):
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr([Gf.Vec3f(*p) for p in points])
    m.CreateFaceVertexCountsAttr(counts)
    m.CreateFaceVertexIndicesAttr(indices)
    m.CreateDoubleSidedAttr(True)
    m.CreateSubdivisionSchemeAttr("none")
    _colour(m, colour)
    return m


def _tube(stage, path, cx, cy, r, z0, z1, colour, n=96):
    """Open cylinder wall (outer surface, normals out) round (cx, cy)."""
    pts, idx = [], []
    for i in range(n):
        a = 2 * math.pi * i / n
        pts += [(cx + r * math.cos(a), cy + r * math.sin(a), z0), (cx + r * math.cos(a), cy + r * math.sin(a), z1)]
    for i in range(n):
        j = (i + 1) % n
        idx += [2 * i, 2 * j, 2 * j + 1, 2 * i + 1]
    return _mesh(stage, path, pts, [4] * n, idx, colour)


def _annulus(stage, path, cx, cy, r0, r1, z, colour, n=96):
    pts, idx = [], []
    for i in range(n):
        a = 2 * math.pi * i / n
        pts += [(cx + r0 * math.cos(a), cy + r0 * math.sin(a), z), (cx + r1 * math.cos(a), cy + r1 * math.sin(a), z)]
    for i in range(n):
        j = (i + 1) % n
        idx += [2 * i, 2 * j, 2 * j + 1, 2 * i + 1]
    return _mesh(stage, path, pts, [4] * n, idx, colour)


def _hood_cap(stage, path, cx, cy, hx, hy, r, z, colour, n=24):
    """Flat top between the rectangle (half sizes hx, hy) and the circle of radius r: four
    polygons, one per rectangle side, each a chord and the arc beyond it."""
    corners = [(hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy)]
    pts, counts, idx = [], [], []
    for k in range(4):
        (ax, ay), (bx, by) = corners[k], corners[(k + 1) % 4]
        a0, a1 = math.atan2(ay, ax), math.atan2(by, bx)
        if a1 < a0:
            a1 += 2 * math.pi
        poly = [(ax, ay), (bx, by)] + [(r * math.cos(a1 - (a1 - a0) * t / n), r * math.sin(a1 - (a1 - a0) * t / n)) for t in range(n + 1)]
        base = len(pts)
        pts += [(cx + x, cy + y, z) for x, y in poly]
        counts.append(len(poly))
        idx += list(range(base, base + len(poly)))
    return _mesh(stage, path, pts, counts, idx, colour)


HOOD_R = 0.172             # encloses the box's corners (0.160 m from its centre)
BODY_X = (-0.22, 0.16)     # slab extent from the box centre, m (short on the arm side)
BODY_SIZE = (BODY_X[1] - BODY_X[0], 0.36, 0.035)   # camera body slab: x, y, height, m
RECORD_RED = (16.0, 0.8, 0.5)


def _station_housing(stage, root):
    """Outside-only dressing for the station (see station()): a cylindrical lens-hood shell
    round the box on a flat camera body, grip rings, a bevel ring, a shutter button, and two
    indicators (warm rim strip, red record dot). Nothing collides; the box's interior is
    untouched, the body slab leaves the box's footprint open, and the lens barrel sits behind
    the camera's plane."""
    sx, sy = G.STATION
    L, W, H = G.STATION_SIZE
    graphite = _metal_material(stage, f"{root}/Looks/graphite", (0.13, 0.14, 0.16), 0.40, 0.7)
    body_m = _metal_material(stage, f"{root}/Looks/body", (0.30, 0.31, 0.34), 0.45, 0.6)
    steel = _metal_material(stage, f"{root}/Looks/aluminium", (0.72, 0.73, 0.75), 0.28, 0.9)
    glow = _emissive_material(stage, f"{root}/Looks/indicator", (0.04, 0.04, 0.04))
    red = _emissive_material(stage, f"{root}/Looks/indicator_red", (0.15, 0.02, 0.02))
    lens = glossy_material(stage, f"{root}/Looks/lens_glass", (0.02, 0.03, 0.05), 0.05)
    d = f"{root}/housing"
    UsdGeom.Xform.Define(stage, d)
    prims = []
    # camera body: a rounded slab round (never over) the box's footprint
    aw, ae, b, r, h = -BODY_X[0], BODY_X[1], BODY_SIZE[1] / 2, 0.035, BODY_SIZE[2]
    fx, fy = L / 2, W / 2
    k = 0
    for name, size, pos in (
        ("body_n", (aw + ae - 2 * r, b - fy, h), (sx + (ae - aw) / 2, sy + (fy + b) / 2, h / 2)),
        ("body_s", (aw + ae - 2 * r, b - fy, h), (sx + (ae - aw) / 2, sy - (fy + b) / 2, h / 2)),
        ("body_w", (aw - fx, 2 * (b - r), h), (sx - (aw + fx) / 2, sy, h / 2)),
        ("body_e", (ae - fx, 2 * (b - r), h), (sx + (ae + fx) / 2, sy, h / 2)),
    ):
        _bind(box(stage, f"{d}/{name}", size, pos, (0.3, 0.31, 0.34)), body_m)
    for i, (ux, uy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        cx_ = sx + (ae - r if ux > 0 else -(aw - r))
        cyl = UsdGeom.Cylinder.Define(stage, f"{d}/body_corner{i}")
        cyl.CreateRadiusAttr(r); cyl.CreateHeightAttr(h); cyl.CreateAxisAttr("Z")
        UsdGeom.Xformable(cyl.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(cx_, sy + uy * (b - r), h / 2))
        _colour(cyl, (0.3, 0.31, 0.34)); _bind(cyl, body_m)
    # lens hood: the shell from the body to the rim, the top between the box and the circle,
    # grip rings, a bright bevel ring at the top edge
    z0 = h
    _bind(_tube(stage, f"{d}/hood", sx, sy, HOOD_R, z0, H, (0.13, 0.14, 0.16)), graphite)
    _bind(_hood_cap(stage, f"{d}/hood_top", sx, sy, fx, fy, HOOD_R, H + 0.0005, (0.13, 0.14, 0.16)), graphite)
    _bind(_annulus(stage, f"{d}/bevel", sx, sy, HOOD_R - 0.007, HOOD_R, H + 0.0015, (0.72, 0.73, 0.75)), steel)
    _bind(_tube(stage, f"{d}/bevel_edge", sx, sy, HOOD_R + 0.0005, H - 0.006, H + 0.0015, (0.72, 0.73, 0.75)), steel)
    for i, zc in enumerate((0.085, 0.105, 0.125)):      # hollow rings: a solid cylinder would fill the box
        r1, z0g, z1g = HOOD_R + 0.008, zc - 0.005, zc + 0.005
        for nm, mesh in (("wall", _tube(stage, f"{d}/grip{i}", sx, sy, r1, z0g, z1g, (0.13, 0.14, 0.16))),
                         ("top", _annulus(stage, f"{d}/grip{i}_top", sx, sy, HOOD_R, r1, z1g, (0.13, 0.14, 0.16))),
                         ("bot", _annulus(stage, f"{d}/grip{i}_bot", sx, sy, HOOD_R, r1, z0g, (0.13, 0.14, 0.16)))):
            _bind(mesh, graphite)
    # warm indicator strip: a thin emissive tube round the hood just under the rim
    strip = _tube(stage, f"{d}/rim_strip", sx, sy, HOOD_R + 0.0015, H - 0.032, H - 0.022, (0.04, 0.04, 0.04))
    _bind(strip, glow)
    prims.append(str(strip.GetPath()))
    # shutter button and the red record dot on the body top, outside the hood
    btn = UsdGeom.Cylinder.Define(stage, f"{d}/shutter_button")
    btn.CreateRadiusAttr(0.014); btn.CreateHeightAttr(0.012); btn.CreateAxisAttr("Z")
    UsdGeom.Xformable(btn.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(sx - 0.185, sy - 0.15, h + 0.006))
    _colour(btn, (0.72, 0.73, 0.75)); _bind(btn, steel)
    bezel = UsdGeom.Cylinder.Define(stage, f"{d}/record_bezel")
    bezel.CreateRadiusAttr(0.019); bezel.CreateHeightAttr(0.003); bezel.CreateAxisAttr("Z")
    UsdGeom.Xformable(bezel.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(sx + 0.13, sy - 0.15, h + 0.0015))
    _colour(bezel, (0.05, 0.05, 0.05)); _bind(bezel, graphite)
    dot = UsdGeom.Cylinder.Define(stage, f"{d}/record_dot")
    dot.CreateRadiusAttr(0.013); dot.CreateHeightAttr(0.002); dot.CreateAxisAttr("Z")
    UsdGeom.Xformable(dot.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(sx + 0.13, sy - 0.15, h + 0.004))
    _colour(dot, (0.15, 0.02, 0.02)); _bind(dot, red)
    prims.append(str(dot.GetPath()))
    # lens barrel: behind the lens plane (z <= STATION_CAMERA_Z), so the camera never sees it
    barrel = UsdGeom.Cylinder.Define(stage, f"{d}/lens_barrel")
    barrel.CreateRadiusAttr(0.012); barrel.CreateHeightAttr(0.0015); barrel.CreateAxisAttr("Z")
    UsdGeom.Xformable(barrel.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(sx, sy, G.STATION_CAMERA_Z - 0.00175))
    _bind(barrel, lens)
    return {"indicator": f"{root}/Looks/indicator", "indicator_prims": prims,
            "indicator_materials": {f"{root}/Looks/indicator": INDICATOR_ON, f"{root}/Looks/indicator_red": RECORD_RED}}


def station_indicator(stage, st, on):
    """Switch the station's indicators (a station(..., indicator=True) result) on or off by
    setting the emissive colour of their materials: the warm strip round the hood's top and
    the red record dot on the body. They emit from the outside only; there is no light
    object, so nothing is added inside the box."""
    for path, colour in st["indicator_materials"].items():
        shader = UsdShade.Shader(stage.GetPrimAtPath(path + "/Shader"))
        shader.GetInput("emissiveColor").Set(Gf.Vec3f(*(colour if on else INDICATOR_OFF)))
    return bool(on)


# --- Readouts ------------------------------------------------------------------

def camera_world(pose_annotator):
    """World transform of a camera as the renderer used it (Gf row-vector layout)."""
    view = np.array(pose_annotator.get_data()["cameraViewTransform"], dtype=float).reshape(4, 4)
    world = np.linalg.inv(view)
    if np.allclose(world[3, :3], 0) and not np.allclose(world[:3, 3], 0):
        world = world.T
    return Gf.Matrix4d(*world.flatten().tolist())


def describe(world):
    at = world.ExtractTranslation()
    look = -Gf.Vec3d(world[2][0], world[2][1], world[2][2]).GetNormalized()
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, -look[2]))))
    return (f"at ({at[0]:.3f}, {at[1]:.3f}, {at[2]:.3f}) m, "
            f"looking ({look[0]:.2f}, {look[1]:.2f}, {look[2]:.2f}), {tilt:.1f} deg off straight down")


def level_local(link_world, offset=G.WRIST_CAMERA_OFFSET):
    """Camera transform in a link's frame: at link + offset, looking straight down, x to world x."""
    want = Gf.Matrix4d(1.0).SetTranslate(link_world.ExtractTranslation() + Gf.Vec3d(*offset))
    return want * link_world.GetInverse()


def save_rgb(rgb_annotator, path):
    from PIL import Image
    img = np.asarray(rgb_annotator.get_data())
    if img.size == 0:
        return False
    Image.fromarray(img[:, :, :3]).save(path)
    return True


def depth_span(depth_annotator):
    d = np.asarray(depth_annotator.get_data())
    near = d[np.isfinite(d)]
    return (float(near.min()), float(near.max())) if near.size else None


class CameraRig:
    """Named cameras with render products that stay paused except while an image is
    taken. A 1280x720 render product costs half the simulation's frame rate (46 fps
    without rendering, 21 with one camera, 14 with two, measured on the 5060 Ti), and
    pausing a render product's updates gives the frames back.

    specs: name -> camera prim path. annotators: names from the Replicator registry.
    """

    def __init__(self, specs, res=G.CAMERA_RES, annotators=("rgb",), seg_colorize=False):
        import omni.replicator.core as rep
        self.rps, self.ann = {}, {}
        self.paths = dict(specs)           # camera prim paths by name
        for name, path in specs.items():
            rp = rep.create.render_product(path, res)
            self.rps[name] = rp
            self.ann[name] = {}
            for a in annotators:
                params = {"colorize": seg_colorize} if "segmentation" in a else None
                ann = rep.AnnotatorRegistry.get_annotator(a, init_params=params) if params else rep.AnnotatorRegistry.get_annotator(a)
                ann.attach([rp])
                self.ann[name][a] = ann
        self.enabled = True
        self.pause()

    def set_enabled(self, enabled, names=None):
        for name, rp in self.rps.items():
            if names is None or name in names:
                rp.hydra_texture.set_updates_enabled(bool(enabled))
        self.enabled = bool(enabled)

    def pause(self):
        self.set_enabled(False)

    def resume(self):
        self.set_enabled(True)

    def capture(self, step, names=None, warmup=8, keep_running=False):
        """Render the named cameras: enable, step the simulation `warmup` frames with
        `step()`, read every annotator, pause again. Returns name -> annotator -> data."""
        names = list(self.rps) if names is None else list(names)
        self.set_enabled(True, names)
        for _ in range(warmup):
            step()
        out = {n: {a: ann.get_data() for a, ann in self.ann[n].items()} for n in names}
        if not keep_running:
            self.set_enabled(False, names)
        return out

    def save(self, step, out_dir, prefix, names=None, warmup=8):
        from PIL import Image
        data = self.capture(step, names, warmup)
        paths = {}
        for n, d in data.items():
            if "rgb" in d:
                img = np.asarray(d["rgb"])
                if img.size:
                    paths[n] = os.path.join(out_dir, f"{prefix}-{n}.png")
                    Image.fromarray(img[:, :, :3]).save(paths[n])
        return paths
