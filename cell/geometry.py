"""Every dimension of the cell in one place, in metres.

Source: "Camera pipe frame build instructions v3 (braced)", 2026-12-15, and
the decisions in PLAN.md. Frame of reference: origin at the arm centre mark on
the seam, tabletop at z = 0, x along the seam, y across it, z up. This is also
the arm's base frame. Change a number here and every script follows.
"""
import math
import os

IN = 0.0254


def inches(v):
    return v * IN


# --- Tables -------------------------------------------------------------------
TABLE_LENGTH = inches(96)        # along the seam (x)
TABLE_WIDTH = inches(48)         # across the seam (y), each table
TABLE_TOP_THICKNESS = inches(1.75)
TABLE_HEIGHT = inches(35)        # floor to tabletop
SEAM_GAP = 0.0                   # to be measured once the tables are set
FLOOR_Z = -TABLE_HEIGHT
# Table i (i = +1 or -1) centre in y: half its width plus half the seam gap.
TABLE_CENTRE_Y = TABLE_WIDTH / 2 + SEAM_GAP / 2
TABLE_HALF_SPAN = TABLE_WIDTH + SEAM_GAP / 2   # outer edge in y
TABLE_HALF_LENGTH = TABLE_LENGTH / 2           # outer edge in x

# --- Pipe frame ---------------------------------------------------------------
PIPE_OD = 1.66 * IN              # SteelTek 1-1/4 in structural
PIPE_R = PIPE_OD / 2
COLUMN_INSET = inches(4)         # column centre in from the table edge
COLUMN_X = TABLE_HALF_LENGTH - COLUMN_INSET     # +-1.117 m
COLUMN_Y = TABLE_HALF_SPAN - COLUMN_INSET       # +-1.117 m (plus half the seam gap)
# Frame v4 (owner 2026-12-21, docs/frame-build-v4-2026-12-21.md): the whole frame comes down with the cameras, columns 48-3/4 in
# (the v3 frame of 2026-12-15 had 66 in): top ring 1.238 m, camera pipes 1.280 m, lower ring 0.627 m, light bars on it at 0.67 m.
COLUMN_HEIGHT = inches(48.75)    # flange to top, above the tabletop
TOP_RING_Z = COLUMN_HEIGHT       # rail axis, taken at the column top
LOWER_RING_DROP = inches(24)
LOWER_RING_Z = TOP_RING_Z - LOWER_RING_DROP
BRACE_LENGTH = inches(22)
BRACE_DROP_SIDE = inches(15)     # column socket below the top rail, brace to the side rail
BRACE_DROP_LONG = inches(19)     # column socket below the top rail, brace to the long rail
FLANGE_OD = inches(4.5)
FLANGE_THICKNESS = inches(0.5)

# --- Camera pipes and cameras --------------------------------------------------
CAMERA_PIPE_LENGTH = inches(96)
CAMERA_PIPE_Y = inches(18)       # each side of the arm centre, parallel to the seam
CAMERA_PIPE_Z = TOP_RING_Z + PIPE_OD   # rests on top of the side rails in a crossover
# Lowest a camera's underside may hang: 46 in = 1.168 m, the 1.12 m software ceiling (cell.arm.DEFAULT_CEILING_Z_M) plus a 50 mm
# budget (v3 had 59 in = 1.50 m, set by the arm's own reach; the ceiling refuses everything above 1.12 m now).
CAMERA_MIN_UNDERSIDE_Z = inches(46)
# Which camera the overhead pair (cam1, cam2) is. OVERHEAD_CAMERA_MODEL picks its field of view, its depth-noise profile
# (cell.depth_noise.PROFILES key of the same name) and its lens height everywhere the sim reads them for an overhead camera;
# the wrist D405 and the station camera are not affected. The default is D455 (owner 2026-12-20, issue #152, after the smoke
# runs of results/area-3-d455-cell.md); the environment variable of the same name overrides it per run (D435 reproduces the
# old cell: D435 optics at 1.64 m).
OVERHEAD_CAMERA_MODELS = ("D435", "D455")
OVERHEAD_CAMERA_MODEL = os.environ.get("OVERHEAD_CAMERA_MODEL", "D455").strip().upper()
if OVERHEAD_CAMERA_MODEL not in OVERHEAD_CAMERA_MODELS:
    raise ValueError(f"OVERHEAD_CAMERA_MODEL={OVERHEAD_CAMERA_MODEL!r}: choose one of {', '.join(OVERHEAD_CAMERA_MODELS)}")
# The overhead pair's lens height per model. D455: 1.2 m since the owner's decision of 2026-12-21 (issue #162, after #150): the
# pair hangs at the height the quad of D435s would have had, a D455 housing (124 x 26 x 29 mm: x along the pipe, y, z) with its underside about
# 1.17 m (lens reference 1.20 m minus the ~30 mm housing; cell.arm.QUAD_UNDERSIDE_Z_M and the 1.12 m z ceiling derive from
# it, CAMERA_MIN_UNDERSIDE_Z is now 1.168 m, the ceiling plus 50 mm). D435: the 1.64 m of the cell
# before that decision (D435 body 90 x 25 x 25 mm under the camera pipe of the v3 frame, underside above 1.50 m), kept so the old cell and
# the 1.64 m rows of results/area-3-d455-cell.md can be reproduced: OVERHEAD_CAMERA_MODEL=D435, or OVERHEAD_CAMERA_Z=1.64
# (the environment overrides the height for a D455 at any other mount).
OVERHEAD_CAMERA_HEIGHTS = {"D435": 1.64, "D455": 1.2}
OVERHEAD_CAMERA_Z = float(os.environ.get("OVERHEAD_CAMERA_Z", OVERHEAD_CAMERA_HEIGHTS[OVERHEAD_CAMERA_MODEL]))
OVERHEAD_CAMERA_X = 0.0          # in line with the arm centre mark
OVERHEAD_CAMERAS = {             # name: (x, y, z)
    "cam1": (OVERHEAD_CAMERA_X, +CAMERA_PIPE_Y, OVERHEAD_CAMERA_Z),
    "cam2": (OVERHEAD_CAMERA_X, -CAMERA_PIPE_Y, OVERHEAD_CAMERA_Z),
}

# RealSense optics, colour streams at 1280x720. Horizontal field of view in
# degrees; the vertical follows from the 16:9 sensor.
D435_HFOV_DEG = 69.4
D405_HFOV_DEG = 87.0
# D435 native depth stream (not aligned to colour): 87 x 58 deg (Intel datasheet). D435_HFOV_DEG above
# stays 69.4 deg: it is the colour FOV and the FOV of depth aligned to colour, which is what the RGB
# detector pipeline uses. A depth-only fusion can use the wider native depth stream. The Isaac camera
# prim (cell.build.camera) takes an HFOV and a 16:9 sensor, so an 87 deg prim renders 87 x 56.2 deg
# (vfov_deg(87)), not 87 x 58: the 1280x720 render keeps square pixels.
D435_DEPTH_HFOV_DEG = 87.0
D435_DEPTH_VFOV_DEG = 58.0
# OAK-D Pro / OAK 4 D Pro (Luxonis): OV9282 global-shutter stereo pair, 75 mm baseline, dot projector;
# depth 77 x 52.7 deg (owner's choice of model 2026-12-19; spec listing from the Luxonis page as given at
# https://www.cnx-software.com/2025/12/15/luxonis-oak4-standalone-ai-vision-camera-features-qualcomm-qcs8550-soc-with-up-to-52-tops-performance/).
# The 16:9 Isaac prim renders 77 x 48.2 deg (vfov_deg(77)), not 52.7.
OAKDPRO_DEPTH_HFOV_DEG = 77.0
OAKDPRO_DEPTH_VFOV_DEG = 52.7
# RealSense D455 / D456 (owner's decision 2026-12-20, PLAN.md Overhead layout, issue #150): the overhead pair is D455s at
# 1.64 m (1.2 m since 2026-12-21, issue #162). The sim renders one 16:9 pinhole per camera, so the field of view used is the depth stream's 87 x 58 deg (the
# one the point clouds come from; the Isaac prim at 87 deg renders 87 x 56.2 deg, as the D435's native depth); the colour
# stream is 90 x 65 deg (D455_COLOUR_HFOV_DEG, not used by the sim). A model until a unit is measured (docs/camera-day.md 5b).
D455_HFOV_DEG = 87.0
D455_COLOUR_HFOV_DEG = 90.0
D455_DEPTH_VFOV_DEG = 58.0
# OVERHEAD_CAMERA_MODEL (set above, with the lens height) picks the overhead pair's field of view here.
OVERHEAD_CAMERA_FOVS = {"D435": D435_HFOV_DEG, "D455": D455_HFOV_DEG}


def overhead_hfov_deg(model=None):
    """Horizontal field of view (deg) the sim gives an overhead camera of `model` (default: OVERHEAD_CAMERA_MODEL)."""
    return OVERHEAD_CAMERA_FOVS[OVERHEAD_CAMERA_MODEL if model is None else model.upper()]


def overhead_height_m(model=None):
    """Lens height (m) of an overhead camera of `model` (default: OVERHEAD_CAMERA_MODEL, at OVERHEAD_CAMERA_Z)."""
    if model is None or model.upper() == OVERHEAD_CAMERA_MODEL:
        return OVERHEAD_CAMERA_Z
    return OVERHEAD_CAMERA_HEIGHTS[model.upper()]


def overhead_depth_profile(model=None):
    """The cell.depth_noise profile of an overhead camera of `model` (the model's own name)."""
    m = OVERHEAD_CAMERA_MODEL if model is None else model.upper()
    if m not in OVERHEAD_CAMERA_FOVS:
        raise KeyError(m)
    return m


OVERHEAD_HFOV_DEG = overhead_hfov_deg()        # fixed at import from the environment: a default-argument friendly value
CAMERA_RES = (1280, 720)
# The wrist camera on the "stand" stack: a D435 on UFACTORY's camera plate (owner 2026-12-22, PLAN.md "Wrist camera:
# D435"; results/area-3-plate-correction.md). The plate (docs/vendor/ufactory-camera-stand-AD1100V1-20250717.STEP, 3 mm,
# between the F/T sensor and the tool, its camera tab along flange +x) has two M3 holes 45 mm apart, 67.5 mm from the
# flange axis: the D435's own pattern (datasheet figure 10-9). Until 2026-12-22 this block described a D405 at 51.48 mm on
# "8 mm slots"; scripts/step-holes-v1.py had printed the middles of half circles as hole centres. The plate has no
# pattern for the D405 (its screws are 20 mm apart).
# The D435 (90 x 25 x 25 mm, table 3-52) sits with its back on the plate's tool-side face, looking along the tool (+z).
# Its depth origin is the left imager, 17.5 mm from the body centreline (table 4-20), 4.2 mm behind the front glass (table
# 4-17): 25 - 4.2 = 20.8 mm out from its back. With the image x axis along flange +y (yaw 90 deg; UFACTORY's own D435
# demo on this plate measured 91 deg, and the colour lens at 67.1, -31.1, 21.6 mm) the left imager is at y = -17.5 mm;
# the colour lens is 15 mm further out, at -32.5 mm.
# Offsets are (x, y, z) in the flange frame (z along the tool axis, out of the flange face), metres, to the depth
# origin, from the face the stand sits on (cell.tools.ToolStack adds the F/T sensor's height): 3 mm plate + 20.8 mm.
# ASSUMED until the bench: the yaw and the plate's quarter turn (tab along flange +x). Hand-eye (ICD CAM-09) measures
# the real pose.
WRIST_CAMERA_OFFSET = (0.0675, -0.0175, 0.0238)
WRIST_CAMERA_YAW_DEG = 90.0              # image x along flange +y, image y along flange -x, optical axis along flange +z
# Every run before issue #168: a point 60 mm along flange x in the flange plane, image x along flange x (STACK=legacy).
WRIST_CAMERA_OFFSET_LEGACY = (0.06, 0.0, 0.0)
WRIST_CAMERA_YAW_DEG_LEGACY = 0.0
D405_BODY_M = (0.042, 0.042, 0.023)      # width, height, depth (Intel's published body size)
D405_BASELINE_M = 0.018
D435_BODY_M = (0.090, 0.025, 0.025)      # width, height, depth (datasheet table 3-52)


def focal_length_mm(hfov_deg, horizontal_aperture_mm=20.955):
    """Focal length that gives hfov_deg on a USD camera with the default aperture."""
    return horizontal_aperture_mm / 2 / math.tan(math.radians(hfov_deg) / 2)


def in_camera_view(x, y, camera="cam1", margin=0.0, hfov_deg=None, height=None):
    """Whether the table point (x, y) is inside the straight-down footprint of an overhead camera, shrunk by
    `margin` metres on every side (the footprint is 2.27 x 1.28 m for a D435 at 1.64 m and 2.28 x 1.28 m for a D455 at 1.2 m; x along the table;
    the model is OVERHEAD_CAMERA_MODEL unless hfov_deg is given)."""
    cx, cy, cz = OVERHEAD_CAMERAS[camera]
    w, h = footprint(overhead_hfov_deg() if hfov_deg is None else hfov_deg, cz if height is None else height)
    return abs(x - cx) <= w / 2 - margin and abs(y - cy) <= h / 2 - margin


def vfov_deg(hfov_deg, aspect=16 / 9):
    return math.degrees(2 * math.atan(math.tan(math.radians(hfov_deg) / 2) / aspect))


def footprint(hfov_deg, height, aspect=16 / 9, vfov_deg=None):
    """Width and height on a plane `height` below a camera looking straight down. The vertical extent
    follows from the aspect unless an explicit vertical FOV is given (e.g. D435_DEPTH_VFOV_DEG for the
    real D435 depth stream; the 16:9 Isaac render of an 87 deg prim is 56.2 deg, the aspect default)."""
    w = 2 * height * math.tan(math.radians(hfov_deg) / 2)
    if vfov_deg is None:
        return w, w / aspect
    return w, 2 * height * math.tan(math.radians(vfov_deg) / 2)


# --- Lights -------------------------------------------------------------------
LIGHT_BAR_LENGTH = 0.60          # LED bars are not specified; a 600 mm bar is assumed
LIGHT_BAR_WIDTH = 0.04
LIGHT_BAR_Z = LOWER_RING_Z + PIPE_OD   # on top of the lower rail

# --- Arm ----------------------------------------------------------------------
ARM_BASE = (0.0, 0.0, 0.0)
ARM_REACH = 0.85                 # UFactory 850 nominal
TOOL_LENGTH_MAX = 0.20
ARM_CENTRE_TOLERANCE = 0.05      # must stay within this of the frame centre

# --- Phones -------------------------------------------------------------------
PHONE_SIZE = (0.15, 0.075, 0.008)


def frame_parts():
    """Every pipe of the frame as (name, p0, p1) in metres. Rails run centre to
    centre between columns; the real pipes are a little shorter and end in the
    fittings, which is not visible at this scale."""
    parts = []
    corners = [(sx * COLUMN_X, sy * COLUMN_Y) for sx in (-1, 1) for sy in (-1, 1)]
    for i, (x, y) in enumerate(corners):
        parts.append((f"column{i + 1}", (x, y, 0.0), (x, y, COLUMN_HEIGHT)))
    for z, ring in ((TOP_RING_Z, "top"), (LOWER_RING_Z, "lower")):
        for sy in (-1, 1):   # long rails, parallel to the seam
            parts.append((f"{ring}_long_rail_{'n' if sy > 0 else 's'}",
                          (-COLUMN_X, sy * COLUMN_Y, z), (COLUMN_X, sy * COLUMN_Y, z)))
        for sx in (-1, 1):   # side rails, across the seam
            parts.append((f"{ring}_side_rail_{'e' if sx > 0 else 'w'}",
                          (sx * COLUMN_X, -COLUMN_Y, z), (sx * COLUMN_X, COLUMN_Y, z)))
    # Braces: from a socket on the column up to a socket on the top rail.
    run_side = math.sqrt(BRACE_LENGTH ** 2 - BRACE_DROP_SIDE ** 2)
    run_long = math.sqrt(BRACE_LENGTH ** 2 - BRACE_DROP_LONG ** 2)
    for i, (x, y) in enumerate(corners):
        sx, sy = (1 if x > 0 else -1), (1 if y > 0 else -1)
        # to the side rail (runs in y, toward the frame centre)
        parts.append((f"brace{i + 1}_side",
                      (x, y, TOP_RING_Z - BRACE_DROP_SIDE), (x, y - sy * run_side, TOP_RING_Z)))
        # to the long rail (runs in x, toward the frame centre)
        parts.append((f"brace{i + 1}_long",
                      (x, y, TOP_RING_Z - BRACE_DROP_LONG), (x - sx * run_long, y, TOP_RING_Z)))
    for name, sy in (("camera_pipe_n", 1), ("camera_pipe_s", -1)):
        parts.append((name, (-CAMERA_PIPE_LENGTH / 2, sy * CAMERA_PIPE_Y, CAMERA_PIPE_Z),
                      (CAMERA_PIPE_LENGTH / 2, sy * CAMERA_PIPE_Y, CAMERA_PIPE_Z)))
    return parts


def light_bars():
    """Four bars centred on the lower ring rails: (name, centre, axis) where axis
    is the unit vector along the bar."""
    return [
        ("bar_n", (0.0, COLUMN_Y, LIGHT_BAR_Z), (1, 0, 0)),
        ("bar_s", (0.0, -COLUMN_Y, LIGHT_BAR_Z), (1, 0, 0)),
        ("bar_e", (COLUMN_X, 0.0, LIGHT_BAR_Z), (0, 1, 0)),
        ("bar_w", (-COLUMN_X, 0.0, LIGHT_BAR_Z), (0, 1, 0)),
    ]


def summary():
    lines = [
        f"tables 2 x {TABLE_LENGTH:.3f} x {TABLE_WIDTH:.3f} m, top at {TABLE_HEIGHT:.3f} m, seam gap {SEAM_GAP:.3f} m",
        f"columns at x=+-{COLUMN_X:.3f} y=+-{COLUMN_Y:.3f}, {COLUMN_HEIGHT:.3f} m tall",
        f"top ring {TOP_RING_Z:.3f} m, lower ring {LOWER_RING_Z:.3f} m above the tabletop",
        f"camera pipes at y=+-{CAMERA_PIPE_Y:.3f}, axis {CAMERA_PIPE_Z:.3f} m; cameras at z={OVERHEAD_CAMERA_Z:.3f} m",
        f"overhead {OVERHEAD_CAMERA_MODEL} {overhead_hfov_deg()} x {vfov_deg(overhead_hfov_deg()):.1f} deg, D435 {D435_HFOV_DEG} x {vfov_deg(D435_HFOV_DEG):.1f} deg, D405 {D405_HFOV_DEG} x {vfov_deg(D405_HFOV_DEG):.1f} deg",
    ]
    return lines


if __name__ == "__main__":
    for line in summary():
        print(line)
    for name, p0, p1 in frame_parts():
        L = math.dist(p0, p1)
        print(f"{name:22s} {L:.3f} m  {p0} -> {p1}")


# --- Sorting layout ------------------------------------------------------------
# Owner's decision of 2026-12-18 (the original design): two overhead D435s, cam1
# centred over the PICK area (the pile, north table) and cam2 over the DROP area
# (the pads, south table); their footprints overlap a little in the middle of the
# table. The pile sits directly under cam1; the six brand pads sit on an arc on the
# south half under cam2. The model layout (eight pads, Phase 2) is kept for the old
# scripts and tests, on a wider arc across the south and west.
PILE_CENTRE = (OVERHEAD_CAMERA_X, CAMERA_PIPE_Y)   # directly below cam1: (0, 0.457); near edge 0.277 m from the base, far corner 0.662 m
PILE_SIZE = 0.36
PILE_CAMERA = "cam1"             # the overhead camera that watches the pile
DROP_CAMERA = "cam2"             # the overhead camera that watches the drop pads
DROP_ZONE_SIZE = (0.22, 0.13)    # m, long side tangential to the arc
# Brand pads (pad_layout): on an arc about the arm centre on the south half, under cam2.
# 0.65 m and 200 to 340 deg give 70 mm between neighbouring pads (0.60 m would need
# 195 to 345 deg for 60 mm), the farthest pad corner at 0.72 m, inside the 0.80 m
# tool-down reach.
# (First layout, six pads, 2026-12-18: PAD_RADIUS 0.65 m, azimuth 200 to 340 deg. Replaced 2026-12-19 by three pads per
# brand on two arcs: see pad_layout. PAD_RADIUS stays the middle of the pads' reach for the tests that size the station.)
PADS_PER_BRAND = 3
PAD_SIZE = (0.17, 0.09)          # m, long side radial: a phone (0.161 x 0.076 m at most) fits with a few mm to spare
OUTER_PAD_RADIUS = 0.70          # twelve pads, corners at 0.787 m (tool-down reach 0.80 m)
OUTER_PAD_ARC_DEG = (192.0, 348.0)
INNER_PAD_RADIUS = 0.46          # six pads, three each side of the station
INNER_PAD_AZIMUTHS_DEG = (188.0, 211.0, 234.0, 306.0, 329.0, 352.0)   # apple, samsung, google | motorola, other, unknown
PAD_RADIUS = 0.58
PAD_ARC_DEG = (192.0, 348.0)
# Model layout (drop_zones, the 2026-12-17 Phase 2 stand-in sort): eight pads, wider arc.
DROP_ZONE_RADIUS = 0.68          # m from the arm centre
DROP_ZONE_ARC_DEG = (160.0, 340.0)   # west round to the south-east, clear of the pile
DROP_ZONE_MODELS = ("alpha", "bravo", "charlie", "delta", "echo", "foxtrot", "golf", "hotel")
# Sort key per the 2026-12-18 decision: brand plus an unknown bin. The order runs
# west to east along the arc (increasing azimuth, so from the west past the south);
# the unknown bin sits at the eastern end so a doubtful phone travels the same arc
# as any other and the operator finds it at one end.
BRAND_ZONES = ("apple", "samsung", "google", "motorola", "other", "unknown")
UNKNOWN_ZONE = "unknown"


def arc_zones(names, radius=DROP_ZONE_RADIUS, arc_deg=DROP_ZONE_ARC_DEG):
    """name -> (x, y, yaw_deg) for pads spaced evenly along an arc about the arm
    centre, first name at arc_deg[0], last at arc_deg[1]; yaw is the direction of
    the pad's long side (tangential), folded into [0, 180)."""
    zones = {}
    n = len(names)
    start, end = arc_deg
    for i, name in enumerate(names):
        a = math.radians(start if n == 1 else start + (end - start) * i / (n - 1))
        zones[name] = (radius * math.cos(a), radius * math.sin(a), (math.degrees(a) + 90.0) % 180.0)
    return zones


def drop_zones():
    """One zone per stand-in model (Phase 2 layout): name -> (x, y, yaw_deg)."""
    return arc_zones(DROP_ZONE_MODELS)


# The reject area (owner's decision of 2026-12-19): a holding place for what is not a sortable phone, an
# object the loop gripped that is not a phone (charger, box, case, coil) and a unit the after-lift check
# refuses as not one phone (a stuck pair or stack). It is not a brand and not the unknown pads (a phone whose
# brand could not be read). It sits at the west end of the outer pad arc (azimuth 174 deg, 0.70 m, the
# outer pads start at 192 deg), long side along the arc: 55 mm clear of every pad (the layout's 50 mm rule),
# 0.47 m from the station, corners at 0.78 m (inside the 0.80 m tool-down reach), wholly inside cam2's
# footprint (it straddles the 0 mm seam), far from the pile and the frame columns.
REJECT_ZONE = "reject"
REJECT_SIZE = (0.20, 0.14)       # m, long side along the arc
REJECT_AZIMUTH_DEG = 174.0
REJECT_RADIUS = 0.70
REJECT_GRID_STEP = (0.065, 0.05)  # m, the offset grid of set-downs along and across the zone's long side
REJECT_CAPACITY = 9              # flat set-downs the 3 x 3 grid holds; past it the area is full and the operator takes the rest


def zone_size(name=None):
    """The (long, short) size of a zone's rectangle: the reject area and the 18 brand pads have their own."""
    if name == REJECT_ZONE:
        return REJECT_SIZE
    if name is not None and brand_of_pad(name) in BRAND_ZONES and brand_of_pad(name) != name:
        return PAD_SIZE
    return DROP_ZONE_SIZE


def reject_zone():
    """(x, y, yaw_deg) of the reject area; the yaw is the direction of its long side (along the arc)."""
    a = math.radians(REJECT_AZIMUTH_DEG)
    return (REJECT_RADIUS * math.cos(a), REJECT_RADIUS * math.sin(a), (REJECT_AZIMUTH_DEG + 90.0) % 180.0)


def reject_offset(k: int):
    """The k-th set-down offset (u along the long side, v across) from the reject centre: a grid that
    grows from the middle outwards, so mixed objects lie flat side by side and never stack."""
    cells = sorted(((i, j) for i in range(-1, 2) for j in range(-1, 2)), key=lambda c: (abs(c[0]) * 1.3 + abs(c[1]), c))
    if k >= len(cells):
        raise IndexError(f"the reject area holds {len(cells)} set-downs")
    i, j = cells[k]
    return (i * REJECT_GRID_STEP[0], j * REJECT_GRID_STEP[1])


def reject_spot(k: int):
    """(x, y, yaw_deg) of the k-th flat set-down in the reject area, as a zone tuple."""
    x, y, yaw = reject_zone()
    u, v = reject_offset(k)
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return (x + u * c - v * s, y + u * s + v * c, yaw)


def brand_of_pad(name: str) -> str:
    """The brand a pad belongs to: "apple-2" -> "apple"; a name with no pad number (a legacy layout, the reject area) is its own."""
    base, sep, num = name.rpartition("-")
    return base if sep and num.isdigit() else name


def pad_names(brand: str):
    """The brand's pads in the order the loop fills them: apple-1, apple-2, apple-3."""
    return [f"{brand}-{i}" for i in range(1, PADS_PER_BRAND + 1)]


def pad_layout():
    """Every drop pad, the single source of their positions: name -> (x, y, yaw_deg). Three pads per brand (owner,
    2026-12-19), 18 in all, on two concentric arcs on the south half, long side radial: an outer arc of twelve at
    OUTER_PAD_RADIUS (two per brand, west to east, the brand's -2 and -3) and an inner arc of six at INNER_PAD_RADIUS
    (one per brand, its -1; the middle is left open for the under-view station). The reject area comes last
    (REJECT_ZONE); it is not a brand, so BRAND_ZONES stays six."""
    zones = {}
    outer = arc_zones(range(12), radius=OUTER_PAD_RADIUS, arc_deg=OUTER_PAD_ARC_DEG)
    for k, brand in enumerate(BRAND_ZONES):
        x, y, yaw = outer[2 * k]
        zones[brand + "-2"] = (x, y, (math.degrees(math.atan2(y, x)) + 360.0) % 180.0)
        x, y, yaw = outer[2 * k + 1]
        zones[brand + "-3"] = (x, y, (math.degrees(math.atan2(y, x)) + 360.0) % 180.0)
    for brand, az in zip(BRAND_ZONES, INNER_PAD_AZIMUTHS_DEG):
        a = math.radians(az)
        zones[brand + "-1"] = (INNER_PAD_RADIUS * math.cos(a), INNER_PAD_RADIUS * math.sin(a), az % 180.0)
    ordered = {n: zones[n] for b in BRAND_ZONES for n in pad_names(b)}
    ordered[REJECT_ZONE] = reject_zone()
    return ordered


def legacy_pad_layout():
    """One pad per brand under its plain name (the first of its three), no reject area: the single-pad layout the older scripts
    and tests were written for. Same positions as pad_layout()."""
    full = pad_layout()
    return {b: full[b + "-1"] for b in BRAND_ZONES}


# --- The under-view station (PLAN-v2 area 1 step 6, area 7 step 4) -------------
# A box on the table, open at the top, matte dark inside, with a camera at the
# bottom looking up and its own light. A picked phone whose brand is still in
# doubt is carried over it at STATION_HOVER_M above the rim for one frame of
# its underside. Where it may stand is set by the carries (layout of 2026-12-18:
# pile at azimuth 90 deg under cam1, pads at 200 to 340 deg under cam2): a
# joint-space transit from a pick in the pile (0.33 to 0.66 m from the base,
# azimuth 57 to 123 deg) to a pad (0.65 m) runs at the 0.15 m hover, below the
# 0.20 m rim, west round to the pad if it is at 256 deg or less, east round
# otherwise, and ends at 0.6 m or more from the base. The sector no carry
# crosses at small radius is between the google (256 deg) and motorola (284 deg)
# pads, so the station sits at azimuth 270 deg, 0.33 m out (far corner 0.45 m),
# 0.12 m short of the pads' inner edges, under cam2, within the tool-down reach
# measured in reach-v2 (0.15 to 0.80 m). (Before: azimuth 210 deg, between the
# old motorola and other pads on the 0.68 m arc; the first run of sort-brand-v2
# had it at azimuth 80 deg and the first carry knocked a phone off the box.)
STATION = (0.0, -0.33)                 # box centre on the table, m: 0.33 m from the base at azimuth 270 deg, between the google and motorola pads
STATION_SIZE = (0.25, 0.20, 0.20)      # outer x, y, height, m (area 7 step 4)
STATION_WALL = 0.006                   # wall thickness, m
STATION_ENVELOPE = (0.20, 0.13, 0.078)  # outer x, y, height of the station's style="slr" dressing (demo only, not used by benchmarks); STATION_SIZE and STATION_WALL stay the inner box the camera footprint maths use
STATION_CAMERA_Z = 0.02                # the lens, above the tabletop inside the box, looking up
STATION_HOVER_M = 0.15                 # the cup above the box top during the frame
STATION_HOVER_Z = STATION_SIZE[2] + STATION_HOVER_M   # TCP height above the tabletop at the station
STATION_CAMERA_HFOV_DEG = D405_HFOV_DEG


def station_hover():
    """Where the TCP goes for the under-view frame: (x, y, z) in metres."""
    return STATION[0], STATION[1], STATION_HOVER_Z


def station_view_width(z_m=None):
    """Width and height (m) of the station camera's view at height z_m above the table
    (default: the underside of a phone at the hover), limited by the box opening: the
    opening seen from the camera scales with distance, the lens footprint with the FOV."""
    z = STATION_HOVER_Z - 0.012 if z_m is None else z_m
    d = z - STATION_CAMERA_Z
    fw, fh = footprint(STATION_CAMERA_HFOV_DEG, d)
    scale = d / (STATION_SIZE[2] - STATION_CAMERA_Z)          # the rim is this much nearer than the phone
    ow, oh = (STATION_SIZE[0] - 2 * STATION_WALL) * scale, (STATION_SIZE[1] - 2 * STATION_WALL) * scale
    return min(fw, ow), min(fh, oh)
