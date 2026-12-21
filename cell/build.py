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


def zone_path(name, root="/World/zones"):
    """Prim path of a drop zone's plate: pad names like "apple-1" carry a hyphen, which USD prim names do not allow."""
    return f"{root}/{name.replace('-', '_')}"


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
    # Camera bodies hung from a clamp under the pipe, long side along x: a D455 124 x 26 x 29 mm (x, y, z), a D435 90 x 25 x 25 mm.
    # Frame v4 hangs the D455s at 1.2 m under pipes at 1.28 m; a D435 at its old 1.64 m is above them, so it gets no clamp.
    bx, by, bz = (0.124, 0.026, 0.029) if G.OVERHEAD_CAMERA_MODEL == "D455" else (0.090, 0.025, 0.025)
    for name, (x, y, z) in G.OVERHEAD_CAMERAS.items():
        box(stage, f"{root}/{name}_body", (bx, by, bz), (x, y, z + bz / 2), CAMERA_COLOUR)
        clamp_bottom, clamp_top = z + bz, G.CAMERA_PIPE_Z - G.PIPE_R
        if clamp_top > clamp_bottom:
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


def station(stage, root="/World/station", light_intensity=4000.0, collide=True, camera_body=True, style="box"):
    """The under-view station of PLAN-v2 area 1 step 6: an open-top box at G.STATION with
    matte dark walls, a camera on its floor looking straight up (D405 field of view, rolled
    180 deg so the image's up is the world's -y), and two small up-facing area lights beside
    the lens, below its plane so they stay out of the frame. Returns the paths: root, camera,
    lights, walls, and the rim height.

    style="slr" (the demo's look) replaces the four walls with an SLR camera lying on its back, its lens
    pointing up (see _station_housing): the dark round barrel cavity is the surround the
    station camera sees. The camera, floor patch and lamps are exactly as without it. The
    indicators are dark until station_indicator(stage, st, True). Adds "indicator",
    "indicator_prims" and "indicator_materials" to the result."""
    sx, sy = G.STATION
    L, W, H = G.STATION_SIZE
    t = G.STATION_WALL
    UsdGeom.Xform.Define(stage, root)
    mat = matte_material(stage, f"{root}/Looks/matte_dark", STATION_COLOUR)
    walls = []
    slr = style == "slr"
    wall_specs = () if slr else (
        ("wall_n", (L, t, H), (sx, sy + W / 2 - t / 2, H / 2)),
        ("wall_s", (L, t, H), (sx, sy - W / 2 + t / 2, H / 2)),
        ("wall_e", (t, W - 2 * t, H), (sx + L / 2 - t / 2, sy, H / 2)),
        ("wall_w", (t, W - 2 * t, H), (sx - L / 2 + t / 2, sy, H / 2)),
    )
    for name, size, pos in wall_specs + (("floor", (0.05, 0.05, 0.002) if slr else (L - 2 * t, W - 2 * t, 0.002), (sx, sy, 0.001)),):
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
        if slr:       # the 0.07 m offset would be inside the half-size body: two small lamps in the lens cavity
            dx = 0.018 if dx > 0 else -0.018
            light.CreateWidthAttr(0.02)
            light.CreateHeightAttr(0.04)
            light.CreateIntensityAttr(float(light_intensity * SLR_LAMP_FACTOR))
        else:
            light.CreateWidthAttr(0.05)
            light.CreateHeightAttr(0.12)
            light.CreateIntensityAttr(float(light_intensity))
        # RectLight emits along its -Z: the same half turn makes it shine up at the phone.
        UsdGeom.Xformable(light.GetPrim()).AddTransformOp().Set(
            roll * Gf.Matrix4d().SetTranslate(Gf.Vec3d(sx + dx, sy, G.STATION_CAMERA_Z - 0.004)))
        lights.append(f"{root}/{name}")
    out = {"root": root, "camera": cam_path, "lights": lights, "walls": walls, "rim_z": H}
    if slr:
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


BODY_A, BODY_B, BODY_H = 0.198, 0.128, 0.08    # the leatherette stands 1.5 mm proud
BARREL_RO, BARREL_RI = 0.07, 0.055      # barrel outer and cavity radius, m
BARREL_TOP = BODY_H + 0.075             # front of the lens, m (full-size numbers; the whole camera is then scaled)
SLR_LAMP_FACTOR = 2.0                   # lamp intensity of the slr style relative to the box style's
SLR_SCALE = 0.5                         # the demo's camera is half the size of the full-size drawing
RECORD_RED = (16.0, 0.8, 0.5)
FLASH_ON = (18.0, 18.0, 18.0)
FLASH_LIGHT_INTENSITY = 60000.0      # the flash's glow on the table, while it is lit


def _superellipse(cx, cy, a, b, n=6.0, count=128):
    """Rounded-rectangle outline |x/a|^n + |y/b|^n = 1 as `count` points, counter-clockwise."""
    pts = []
    for i in range(count):
        t = 2 * math.pi * i / count
        c, s_ = math.cos(t), math.sin(t)
        pts.append((cx + a * math.copysign(abs(c) ** (2 / n), c), cy + b * math.copysign(abs(s_) ** (2 / n), s_)))
    return pts


def _prism(stage, path, outline, z0, z1, colour, scale=1.0):
    """Convex outline extruded from z0 to z1 (side wall and top fan)."""
    n = len(outline)
    cx = sum(p[0] for p in outline) / n
    cy = sum(p[1] for p in outline) / n
    pts = []
    for x, y in outline:
        x, y = cx + (x - cx) * scale, cy + (y - cy) * scale
        pts += [(x, y, z0), (x, y, z1)]
    idx = []
    for i in range(n):
        j = (i + 1) % n
        idx += [2 * i, 2 * j, 2 * j + 1, 2 * i + 1]
    counts = [4] * n
    top = [2 * i + 1 for i in range(n)]
    return _mesh(stage, path, pts, counts + [n], idx + top, colour)


def _ribbed_tube(stage, path, cx, cy, r, z0, z1, colour, ribs=60, depth=0.0025):
    pts, idx, n = [], [], ribs * 4
    for i in range(n):
        a = 2 * math.pi * i / n
        rr = r + (depth if (i // 2) % 2 else 0.0)
        pts += [(cx + rr * math.cos(a), cy + rr * math.sin(a), z0), (cx + rr * math.cos(a), cy + rr * math.sin(a), z1)]
    for i in range(n):
        j = (i + 1) % n
        idx += [2 * i, 2 * j, 2 * j + 1, 2 * i + 1]
    return _mesh(stage, path, pts, [4] * n, idx, colour)


def _station_housing(stage, root):
    """The station dressed as an SLR camera lying on its back, lens up, all centred on
    G.STATION, nothing above G.STATION_ENVELOPE's height and nothing colliding. The lens barrel
    is a hollow mesh: its matte black cavity (radius BARREL_RI, from the floor patch to the
    front) is the dark surround the station camera sees. Body: rounded graphite box with a
    leatherette band, a grip at the -x end, a pentaprism hump with a hot shoe on the side away
    from the arm (-y), a mode dial and shutter button by the grip. Lens: zoom and focus
    rings, a red line, a lit strip, a front ring and a light bezel."""
    H = BARREL_TOP
    sx, sy = 0.0, 0.0       # built full size about the origin, then the group is halved about the station
    graphite = _metal_material(stage, f"{root}/Looks/graphite", (0.12, 0.13, 0.15), 0.40, 0.6)
    leather = matte_material(stage, f"{root}/Looks/leatherette", (0.035, 0.035, 0.04), 0.9)
    steel = _metal_material(stage, f"{root}/Looks/aluminium", (0.72, 0.73, 0.75), 0.28, 0.9)
    glow = _emissive_material(stage, f"{root}/Looks/indicator", (0.04, 0.04, 0.04))
    red = _emissive_material(stage, f"{root}/Looks/indicator_red", (0.15, 0.02, 0.02))
    flash = _emissive_material(stage, f"{root}/Looks/indicator_flash", (0.55, 0.56, 0.58))
    redline = matte_material(stage, f"{root}/Looks/red_line", (0.55, 0.02, 0.02), 0.5)
    cavity = matte_material(stage, f"{root}/Looks/cavity", STATION_COLOUR)
    d = f"{root}/housing"
    grp = UsdGeom.Xform.Define(stage, d)
    gx = UsdGeom.Xformable(grp.GetPrim())
    gx.AddTranslateOp().Set(Gf.Vec3d(G.STATION[0], G.STATION[1], 0.0))
    gx.AddScaleOp().Set(Gf.Vec3f(SLR_SCALE, SLR_SCALE, SLR_SCALE))
    prims = []
    GR = (0.12, 0.13, 0.15)

    def cyl(name, x, y, z, r, h, colour, mat):
        c = UsdGeom.Cylinder.Define(stage, f"{d}/{name}")
        c.CreateRadiusAttr(r); c.CreateHeightAttr(h); c.CreateAxisAttr("Z")
        UsdGeom.Xformable(c.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(x, y, z))
        _colour(c, colour); _bind(c, mat)
        return c

    # body: outline, leatherette band on the sides, top face with the lens hole
    outline = _superellipse(sx, sy, BODY_A, BODY_B)
    _bind(_tube_loop(stage, f"{d}/body_side", outline, 0.0, BODY_H, GR), graphite)
    _bind(_tube_loop(stage, f"{d}/leatherette", outline, 0.008, BODY_H - 0.008, (0.035, 0.035, 0.04), grow=0.0015, cx=sx, cy=sy), leather)
    n = len(outline)
    pts, idx = [], []
    for i, (x, y) in enumerate(outline):
        t = 2 * math.pi * i / n
        pts += [(x, y, BODY_H), (sx + BARREL_RI * math.cos(t), sy + BARREL_RI * math.sin(t), BODY_H)]
    for i in range(n):
        j = (i + 1) % n
        idx += [2 * i, 2 * j, 2 * j + 1, 2 * i + 1]
    _bind(_mesh(stage, f"{d}/body_top", pts, [4] * n, idx, GR), graphite)
    # grip at the -x end, a pentaprism hump on the -y side, hot shoe, dial and shutter button
    grip = _superellipse(sx - 0.161, sy, 0.036, 0.120, 4.0, 64)
    _bind(_prism(stage, f"{d}/grip", grip, 0.0, BODY_H + 0.025, GR), graphite)
    _bind(_prism(stage, f"{d}/grip_leather", grip, 0.012, BODY_H + 0.015, (0.035, 0.035, 0.04), scale=1.012), leather)
    y0, y1, zb, zt = sy - 0.124, sy - 0.062, BODY_H - 0.02, BODY_H + 0.03
    hump = [(sx - 0.080, y0, zb), (sx + 0.080, y0, zb), (sx + 0.080, y1, zb), (sx - 0.080, y1, zb),
            (sx - 0.052, y0 + 0.014, zt), (sx + 0.052, y0 + 0.014, zt), (sx + 0.052, y1, zt), (sx - 0.052, y1, zt)]
    faces = [(0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7), (4, 5, 6, 7)]
    _bind(_mesh(stage, f"{d}/pentaprism", hump, [4] * 5, [i for f in faces for i in f], GR), graphite)
    shoe = box(stage, f"{d}/hot_shoe", (0.045, 0.02, 0.004), (sx, sy - 0.098, zt + 0.002), (0.72, 0.73, 0.75)); _bind(shoe, steel)
    # pop-up flash head on the hump: a small block, a light-grey diffuser window tilted up and a
    # little toward the lens, and a light that glows on the table only while lit
    fy_ = sy - 0.092
    head = box(stage, f"{d}/flash_head", (0.052, 0.030, 0.014), (sx, fy_, zt + 0.007), GR); _bind(head, graphite)
    win = UsdGeom.Cube.Define(stage, f"{d}/flash_window")
    win.CreateSizeAttr(1.0)
    wx = UsdGeom.Xformable(win.GetPrim())
    wx.AddTranslateOp().Set(Gf.Vec3d(sx, fy_, zt + 0.0145))
    wx.AddRotateXOp().Set(-25.0)
    wx.AddScaleOp().Set(Gf.Vec3f(0.042, 0.022, 0.0016))
    _colour(win, (0.75, 0.76, 0.78)); _bind(win, flash)
    prims.append(str(win.GetPath()))
    fl = UsdLux.RectLight.Define(stage, f"{d}/flash_light")
    fl.CreateWidthAttr(0.042); fl.CreateHeightAttr(0.022); fl.CreateIntensityAttr(0.0)
    # emits along -Z: the half turn points it up, the 60 deg tilt away from the lens (-y)
    UsdGeom.Xformable(fl.GetPrim()).AddTransformOp().Set(
        Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(1, 0, 0), 180.0)) * Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(1, 0, 0), 60.0))
        * Gf.Matrix4d().SetTranslate(Gf.Vec3d(sx, fy_ - 0.006, zt + 0.016)))
    cyl("mode_dial", sx - 0.165, sy + 0.07, BODY_H + 0.025 + 0.006, 0.018, 0.012, (0.72, 0.73, 0.75), steel)
    cyl("shutter_button", sx - 0.165, sy - 0.06, BODY_H + 0.025 + 0.005, 0.010, 0.010, (0.72, 0.73, 0.75), steel)
    # lens barrel: hollow, outer wall, cavity wall, rings
    _bind(_tube(stage, f"{d}/barrel", sx, sy, BARREL_RO, BODY_H, H - 0.008, GR), graphite)
    _bind(_tube(stage, f"{d}/cavity", sx, sy, BARREL_RI, 0.002, H, STATION_COLOUR), cavity)
    rr = BARREL_RO + 0.0035
    _bind(_ribbed_tube(stage, f"{d}/zoom_ring", sx, sy, rr, BODY_H + 0.012, BODY_H + 0.036, (0.05, 0.05, 0.055), 40, 0.0022), leather)
    _bind(_ribbed_tube(stage, f"{d}/focus_ring", sx, sy, rr, BODY_H + 0.042, BODY_H + 0.054, (0.05, 0.05, 0.055), 40, 0.0018), leather)
    _bind(_tube(stage, f"{d}/red_line", sx, sy, BARREL_RO + 0.0012, BODY_H + 0.0565, BODY_H + 0.0595, (0.55, 0.02, 0.02)), redline)
    strip = _tube(stage, f"{d}/rim_strip", sx, sy, BARREL_RO + 0.0012, BODY_H + 0.0625, BODY_H + 0.0685, (0.04, 0.04, 0.04))
    _bind(strip, glow)
    prims.append(str(strip.GetPath()))
    _bind(_tube(stage, f"{d}/front_ring", sx, sy, BARREL_RO + 0.003, BODY_H + 0.069, H, GR), graphite)
    _bind(_annulus(stage, f"{d}/front_top", sx, sy, BARREL_RI + 0.006, BARREL_RO + 0.003, H, GR), graphite)
    _bind(_annulus(stage, f"{d}/bezel", sx, sy, BARREL_RI, BARREL_RI + 0.006, H, (0.72, 0.73, 0.75)), steel)
    # red record LED on the body top beside the lens
    cyl("record_bezel", sx + 0.165, sy, BODY_H + 0.0015, 0.0095, 0.003, (0.05, 0.05, 0.05), graphite)
    dot = cyl("record_dot", sx + 0.165, sy, BODY_H + 0.004, 0.0065, 0.002, (0.15, 0.02, 0.02), red)
    prims.append(str(dot.GetPath()))
    return {"indicator": f"{root}/Looks/indicator", "indicator_prims": prims,
            "indicator_materials": {f"{root}/Looks/indicator": INDICATOR_ON, f"{root}/Looks/indicator_red": RECORD_RED,
                                    f"{root}/Looks/indicator_flash": FLASH_ON},
            "flash_light": f"{d}/flash_light"}


def _tube_loop(stage, path, outline, z0, z1, colour, grow=0.0, cx=0.0, cy=0.0):
    """Wall over a closed outline from z0 to z1, pushed out by `grow` metres from (cx, cy)."""
    n = len(outline)
    pts, idx = [], []
    for x, y in outline:
        dx, dy = x - cx, y - cy
        k = 1.0 + (grow / math.hypot(dx, dy) if grow else 0.0)
        pts += [(cx + dx * k, cy + dy * k, z0), (cx + dx * k, cy + dy * k, z1)]
    for i in range(n):
        j = (i + 1) % n
        idx += [2 * i, 2 * j, 2 * j + 1, 2 * i + 1]
    return _mesh(stage, path, pts, [4] * n, idx, colour)


def station_indicator(stage, st, on, light=True):
    """Switch the station's indicators (a station(..., style="slr") result) on or off by
    setting the emissive colour of their materials: the warm strip round the lens, the flash window and
    the red record dot on the body. They emit from the outside only; there is no light
    object, so nothing is added inside the box."""
    for path, colour in st["indicator_materials"].items():
        shader = UsdShade.Shader(stage.GetPrimAtPath(path + "/Shader"))
        shader.GetInput("emissiveColor").Set(Gf.Vec3f(*(colour if on else INDICATOR_OFF)))
    if st.get("flash_light"):      # the glow on the table; light=False keeps it off (e.g. while the frame is taken)
        UsdLux.RectLight(stage.GetPrimAtPath(st["flash_light"])).GetIntensityAttr().Set(FLASH_LIGHT_INTENSITY if on and light else 0.0)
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


def level_local(link_world, offset=G.WRIST_CAMERA_OFFSET_LEGACY):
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

    def __init__(self, specs, res=G.CAMERA_RES, annotators=("rgb",), seg_colorize=False, mode=None):
        import omni.replicator.core as rep
        # mode (results/area-9-gpu-leak.md): "pause" pauses the render products between captures (fast, but the
        # renderer keeps about 110 MiB of GPU memory per capture); "running" leaves them on (flat, about 2.5 times the
        # wall time); "auto" (default) pauses until this process holds half the card (cell.memwatch.RunningSwitch),
        # then leaves them running. Experiments: "tick" pauses them and keeps one tiny render product of the first
        # camera on every frame; "recreate" makes and destroys the render products per capture (both still grow).
        self.mode = mode or os.environ.get("CAMERA_RIG_MODE", "auto")
        self.requested_mode = self.mode
        self.switch = None
        if self.mode == "auto":
            from cell.memwatch import RunningSwitch
            self.switch = RunningSwitch()
        self.switched = None               # (captures, MiB) when "auto" went to running
        self.res, self.annotators, self.seg_colorize = res, tuple(annotators), seg_colorize
        self.rps, self.ann = {}, {}
        self.paths = dict(specs)           # camera prim paths by name
        if self.mode != "recreate":        # "recreate": each capture makes its render products and destroys them after
            for name in specs:
                self._make(name)
        self.enabled = True
        self.captures = {name: 0 for name in specs}      # capture() calls per camera (memory watch, results/area-9-gpu-leak.md)
        self.tick_rp = None
        if self.mode == "tick" and specs:
            self.tick_rp = rep.create.render_product(next(iter(specs.values())), (64, 36))
            self.tick_ann = rep.AnnotatorRegistry.get_annotator("rgb")
            self.tick_ann.attach([self.tick_rp])
        self.pause()

    def _make(self, name):
        import omni.replicator.core as rep
        rp = rep.create.render_product(self.paths[name], self.res)
        self.rps[name] = rp
        self.ann[name] = {}
        for a in self.annotators:
            params = {"colorize": self.seg_colorize} if "segmentation" in a else None
            ann = rep.AnnotatorRegistry.get_annotator(a, init_params=params) if params else rep.AnnotatorRegistry.get_annotator(a)
            ann.attach([rp])
            self.ann[name][a] = ann

    def _drop(self, name):
        rp = self.rps.pop(name)
        for ann in self.ann.pop(name).values():
            ann.detach([rp])
        rp.destroy()

    def set_enabled(self, enabled, names=None):
        if self.mode == "running":
            enabled = True
        for name, rp in self.rps.items():
            if names is None or name in names:
                rp.hydra_texture.set_updates_enabled(bool(enabled))
        self.enabled = bool(enabled)

    def pause(self):
        self.set_enabled(False)

    def resume(self):
        self.set_enabled(True)

    def capture(self, step, names=None, warmup=None, keep_running=False):
        """Render the named cameras: enable, step the simulation `warmup` frames with
        `step()`, read every annotator, pause again. Returns name -> annotator -> data."""
        names = list(self.paths) if names is None else list(names)
        if self.mode == "recreate":
            for n in names:
                self._make(n)
        if warmup is None:
            warmup = int(os.environ.get("CAMERA_RIG_WARMUP", "8"))
        for n in names:
            self.captures[n] = self.captures.get(n, 0) + 1
        tr = getattr(self, "trace", None)           # diagnosis (results/area-9-gpu-leak.md): tr(label) after each stage
        tr and tr("before")
        self.set_enabled(True, names)
        tr and tr("enabled")
        for i in range(warmup):
            step()
            tr and tr(f"step{i}")
        out = {n: {a: ann.get_data() for a, ann in self.ann[n].items()} for n in names}
        tr and tr("read")
        if not keep_running:
            self.set_enabled(False, names)
        if self.mode == "recreate":
            for n in names:
                self._drop(n)
        tr and tr("paused")
        if self.mode == "auto" and self.switch is not None and self.switch.due():
            self.mode = "running"          # from here on set_enabled keeps every render product on
            self.resume()
            self.switched = (sum(self.captures.values()), self.switch.last_mb)
            print(f"RESULT camera rig: auto mode leaves the render products running from capture {self.switched[0]} on "
                  f"(GPU {self.switched[1]} MiB >= {self.switch.threshold_mb:.0f} MiB; results/area-9-gpu-leak.md)", flush=True)
        if os.environ.get("CAMERA_RIG_GC") == "1":     # experiment (results/area-9-gpu-leak.md): a full collection after each capture
            import gc
            gc.collect()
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


def fiducial_tags(stage, texture_dir, root="/World/fiducials", layout=None, px_per_cell=32):
    """The AprilTag stickers of cell.fiducials on the table (issue #142): one textured quad per tag, its white margin
    included, its printed face at cell.fiducials.TAG_Z above the tabletop, upright toward +y at yaw 0. The tag images
    are written to `texture_dir` (PNG, 10 x 10 cells of px_per_cell). Returns {tag id: prim path}. Visual only: no
    collision, so a phone or the cup passes over them as over paper."""
    from pxr import Vt
    from . import fiducials as FD
    import cv2
    layout = FD.LAYOUT if layout is None else layout
    os.makedirs(texture_dir, exist_ok=True)
    UsdGeom.Xform.Define(stage, root)
    out = {}
    for i, tag in layout.items():
        png = os.path.abspath(os.path.join(texture_dir, f"tag36h11-{i:03d}.png"))
        cv2.imwrite(png, FD.tag_plate(i, px_per_cell))
        half = FD.plate_size_m(tag) / 2.0
        c, s = math.cos(math.radians(tag.yaw_deg)), math.sin(math.radians(tag.yaw_deg))
        corners = [(-half, -half), (half, -half), (half, half), (-half, half)]            # plate-local, counter-clockwise seen from above
        pts = [Gf.Vec3f(tag.x + c * u - s * v, tag.y + s * u + c * v, FD.TAG_Z) for u, v in corners]
        path = f"{root}/tag_{i:02d}"
        mesh = UsdGeom.Mesh.Define(stage, path)
        mesh.CreatePointsAttr(Vt.Vec3fArray(pts))
        mesh.CreateFaceVertexCountsAttr([4])
        mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
        mesh.CreateNormalsAttr(Vt.Vec3fArray([Gf.Vec3f(0, 0, 1)] * 4))
        mesh.SetNormalsInterpolation("vertex")
        mesh.CreateDoubleSidedAttr(True)
        # image row 0 is the plate's top edge: v = 1 at the +v corners, so the tag reads upright
        uv = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
        uv.Set(Vt.Vec2fArray([Gf.Vec2f(0, 0), Gf.Vec2f(1, 0), Gf.Vec2f(1, 1), Gf.Vec2f(0, 1)]))
        mat = UsdShade.Material.Define(stage, f"{root}/Looks/tag_{i:02d}")
        shader = UsdShade.Shader.Define(stage, f"{root}/Looks/tag_{i:02d}/surface")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(1.0)
        shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        reader = UsdShade.Shader.Define(stage, f"{root}/Looks/tag_{i:02d}/st_reader")
        reader.CreateIdAttr("UsdPrimvarReader_float2")
        reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        reader.CreateOutput("result", Sdf.ValueTypeNames.Float2)
        tex = UsdShade.Shader.Define(stage, f"{root}/Looks/tag_{i:02d}/texture")
        tex.CreateIdAttr("UsdUVTexture")
        tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(png))
        tex.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
        tex.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("clamp")
        tex.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("clamp")
        tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), "result")
        tex.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), "rgb")
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
        out[i] = path
    return out
