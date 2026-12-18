"""Every dimension of the cell in one place, in metres.

Source: "Camera pipe frame build instructions v3 (braced)", 2026-12-15, and
the decisions in PLAN.md. Frame of reference: origin at the arm centre mark on
the seam, tabletop at z = 0, x along the seam, y across it, z up. This is also
the arm's base frame. Change a number here and every script follows.
"""
import math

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
COLUMN_HEIGHT = inches(66)       # flange to top, above the tabletop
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
CAMERA_MIN_UNDERSIDE_Z = inches(59)
# D435 body 90 x 25 x 25 mm hung from a clamp under the pipe; lens height is a
# guess until the clamp is chosen. Underside must stay at or above 1.50 m.
OVERHEAD_CAMERA_Z = 1.64
OVERHEAD_CAMERA_X = 0.0          # in line with the arm centre mark
OVERHEAD_CAMERAS = {             # name: (x, y, z)
    "cam1": (OVERHEAD_CAMERA_X, +CAMERA_PIPE_Y, OVERHEAD_CAMERA_Z),
    "cam2": (OVERHEAD_CAMERA_X, -CAMERA_PIPE_Y, OVERHEAD_CAMERA_Z),
}

# RealSense optics, colour streams at 1280x720. Horizontal field of view in
# degrees; the vertical follows from the 16:9 sensor.
D435_HFOV_DEG = 69.4
D405_HFOV_DEG = 87.0
CAMERA_RES = (1280, 720)
WRIST_CAMERA_OFFSET = (0.06, 0.0, 0.0)   # from the flange, in the levelled camera's frame


def focal_length_mm(hfov_deg, horizontal_aperture_mm=20.955):
    """Focal length that gives hfov_deg on a USD camera with the default aperture."""
    return horizontal_aperture_mm / 2 / math.tan(math.radians(hfov_deg) / 2)


def vfov_deg(hfov_deg, aspect=16 / 9):
    return math.degrees(2 * math.atan(math.tan(math.radians(hfov_deg) / 2) / aspect))


def footprint(hfov_deg, height, aspect=16 / 9):
    """Width and height on a plane `height` below a camera looking straight down."""
    w = 2 * height * math.tan(math.radians(hfov_deg) / 2)
    return w, w / aspect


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
        f"D435 {D435_HFOV_DEG} x {vfov_deg(D435_HFOV_DEG):.1f} deg, D405 {D405_HFOV_DEG} x {vfov_deg(D405_HFOV_DEG):.1f} deg",
    ]
    return lines


if __name__ == "__main__":
    for line in summary():
        print(line)
    for name, p0, p1 in frame_parts():
        L = math.dist(p0, p1)
        print(f"{name:22s} {L:.3f} m  {p0} -> {p1}")


# --- Sorting layout (Phase 2) --------------------------------------------------
# Phones arrive loose in a patch east of the arm; sorted phones go to drop zones
# on the tabletop on an arc to the west, all inside reach. Two layouts share the
# arc: one zone per stand-in model (Phase 2, drop_zones) and one per brand plus
# an unknown bin (PLAN-v2 area 1, brand_zones). Both use DROP_ZONE_SIZE pads.
PILE_CENTRE = (0.52, 0.15)       # inside cam1's footprint (y >= -0.18) and within 0.80 m reach at its corners
PILE_SIZE = 0.36
PILE_CAMERA = "cam1"             # the overhead camera that watches the pile
DROP_ZONE_RADIUS = 0.68          # m from the arm centre
DROP_ZONE_SIZE = (0.22, 0.13)    # m, long side tangential to the arc
DROP_ZONE_ARC_DEG = (105.0, 255.0)   # the western arc, clear of the pile
DROP_ZONE_MODELS = ("alpha", "bravo", "charlie", "delta", "echo", "foxtrot", "golf", "hotel")
# Sort key per the 2026-12-18 decision: brand plus an unknown bin. The order runs
# north to south along the arc; the unknown bin sits at the southern end so a
# doubtful phone travels the same arc as any other and the operator finds it at one end.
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


def brand_zones():
    """One zone per brand plus the unknown bin: name -> (x, y, yaw_deg), 30 deg apart."""
    return arc_zones(BRAND_ZONES)


# --- The under-view station (PLAN-v2 area 1 step 6, area 7 step 4) -------------
# A box on the table, open at the top, matte dark inside, with a camera at the
# bottom looking up and its own light. A picked phone whose brand is still in
# doubt is carried over it at STATION_HOVER_M above the rim for one frame of
# its underside. The plan says "about 0.45 m from the base on the pads' side".
# Where it may stand is set by the carries: a joint-space transit from a pick
# in the pile (0.34 to 0.70 m from the base, azimuth -5 to 45 deg) to a pad
# (0.68 m, 105 to 255 deg) runs at the 0.15 m hover, below the 0.20 m rim,
# and sweeps every azimuth from -105 deg through 0 to 195 deg at 0.34 to
# 0.68 m. sort-brand-v2's first run had the box at azimuth 80 deg, 0.33 m,
# and the first carry knocked its phone 1.1 m away on the box. The one sector
# no carry crosses at small radius is between the motorola and other pads:
# a carry ends there at 0.6 m or more. So the station sits at azimuth 210 deg,
# 0.33 m out, inside the pad arc, 0.5 m short of the carries' ends, within
# the tool-down reach measured in reach-v2 (0.15 to 0.80 m); the second leg
# of the detour to any pad is then 15 to 105 deg of joint 1.
STATION = (-0.286, -0.165)             # box centre on the table, m: 0.33 m at azimuth 210 deg
STATION_SIZE = (0.25, 0.20, 0.20)      # outer x, y, height, m (area 7 step 4)
STATION_WALL = 0.006                   # wall thickness, m
STATION_ENVELOPE = (0.40, 0.26, 0.155)  # outer x, y, height of the station's style="slr" dressing (demo only, not used by benchmarks); STATION_SIZE and STATION_WALL stay the inner box the camera footprint maths use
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
