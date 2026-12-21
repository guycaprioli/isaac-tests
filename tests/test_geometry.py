"""Invariants of cell/geometry.py: the sorting layout fits the arm, the cameras hang
inside the frame over the tables, the frame stays out of the arm's reach, and the
optics helpers agree with the measured footprints in RESULTS.md. Run in the Isaac venv:
    source ~/env_isaacsim/bin/activate && python -m pytest tests/test_geometry.py -q
"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from cell import geometry as G  # noqa: E402

FRAME_CLEARANCE = 0.2            # m beyond ARM_REACH a frame part must keep, unless it is high up
FRAME_SAFE_Z = 1.0               # m above the tabletop: higher than the arm plus any tool can get


def _rect_corners(cx, cy, size, yaw_deg):
    """Corners of a rectangle centred on (cx, cy) with its long side along yaw_deg."""
    hl, hw = size[0] / 2, size[1] / 2
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return [(cx + dx * c - dy * s, cy + dx * s + dy * c) for dx in (-hl, hl) for dy in (-hw, hw)]


def _aabb(points):
    xs, ys = [p[0] for p in points], [p[1] for p in points]
    return min(xs), max(xs), min(ys), max(ys)


def _rect_gap(A, B):
    """Smallest distance between two convex quadrilaterals given by their corners (0 when they touch)."""
    def seg(p, a, b):
        ax, ay, bx, by = a[0], a[1], b[0], b[1]
        L2 = (bx - ax) ** 2 + (by - ay) ** 2
        t = max(0.0, min(1.0, ((p[0] - ax) * (bx - ax) + (p[1] - ay) * (by - ay)) / L2))
        return math.hypot(p[0] - (ax + t * (bx - ax)), p[1] - (ay + t * (by - ay)))
    return min(seg(p, Q[i], Q[(i + 1) % 4]) for P, Q in ((A, B), (B, A)) for p in P for i in range(4))


def _segment_min_horizontal_distance(p0, p1):
    """Closest approach of the segment p0-p1 to the z axis, in the xy plane."""
    ax, ay = p0[0], p0[1]
    bx, by = p1[0] - ax, p1[1] - ay
    L2 = bx * bx + by * by
    t = 0.0 if L2 == 0 else min(1.0, max(0.0, -(ax * bx + ay * by) / L2))
    return math.hypot(ax + t * bx, ay + t * by)


# --- drop zones (model layout and brand layout share the arc) -----------------
def _brand_pads():
    """The six brand pads: pad_layout without the reject area, which has its own tests (a different size, place and yaw)."""
    return {k: v for k, v in G.pad_layout().items() if k != G.REJECT_ZONE}


LAYOUTS = {"model": (G.drop_zones, G.DROP_ZONE_MODELS)}        # the brand layout is two arcs with their own tests below
LAYOUT_ARC = {"model": (G.DROP_ZONE_RADIUS, G.DROP_ZONE_ARC_DEG)}
ZONE_CASES = [(layout, name) for layout, (_, names) in LAYOUTS.items() for name in names]


def _zones(layout):
    return LAYOUTS[layout][0]()


@pytest.mark.parametrize("layout", sorted(LAYOUTS))
def test_zones_one_per_name(layout):
    fn, names = LAYOUTS[layout]
    zones = fn()
    assert set(zones) == set(names)
    assert len(zones) == len(names)


@pytest.mark.parametrize("layout,name", ZONE_CASES)
def test_zone_inside_reach(layout, name):
    x, y, yaw = _zones(layout)[name]
    assert math.hypot(x, y) == pytest.approx(LAYOUT_ARC[layout][0], abs=1e-9)
    assert math.hypot(x, y) < G.ARM_REACH
    for cx, cy in _rect_corners(x, y, G.DROP_ZONE_SIZE, yaw):   # the whole pad, not just its centre
        assert math.hypot(cx, cy) < G.ARM_REACH, f"{name} corner at {math.hypot(cx, cy):.3f} m"


@pytest.mark.parametrize("layout,name", ZONE_CASES)
def test_zone_outside_pile(layout, name):
    x, y, yaw = _zones(layout)[name]
    zx0, zx1, zy0, zy1 = _aabb(_rect_corners(x, y, G.DROP_ZONE_SIZE, yaw))
    half = G.PILE_SIZE / 2
    px0, px1 = G.PILE_CENTRE[0] - half, G.PILE_CENTRE[0] + half
    py0, py1 = G.PILE_CENTRE[1] - half, G.PILE_CENTRE[1] + half
    disjoint = zx1 < px0 or zx0 > px1 or zy1 < py0 or zy0 > py1
    assert disjoint, f"{name} overlaps the pile"


@pytest.mark.parametrize("layout", sorted(LAYOUTS))
def test_zones_do_not_overlap_each_other(layout):
    zones = _zones(layout)
    names = list(zones)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            (ax, ay, _), (bx, by, _) = zones[a], zones[b]
            # Pads sit on an arc with the long side tangential; neighbours must be at least a long
            # side apart along the arc for the pads not to touch.
            assert math.dist((ax, ay), (bx, by)) > G.DROP_ZONE_SIZE[0], f"{a} and {b} touch"


@pytest.mark.parametrize("layout", sorted(LAYOUTS))
def test_zone_yaw_is_tangential(layout):
    for name, (x, y, yaw) in _zones(layout).items():
        radial = math.degrees(math.atan2(y, x))
        d = (yaw - (radial + 90.0)) % 180.0
        assert min(d, 180.0 - d) < 1e-6, f"{name} long side not tangential"
        assert 0.0 <= yaw < 180.0


@pytest.mark.parametrize("layout", sorted(LAYOUTS))
def test_zones_span_the_arc_evenly(layout):
    zones = _zones(layout)
    angles = [math.degrees(math.atan2(y, x)) % 360.0 for x, y, _ in zones.values()]
    arc = LAYOUT_ARC[layout][1]
    assert angles[0] == pytest.approx(arc[0])
    assert angles[-1] == pytest.approx(arc[1])
    steps = [b - a for a, b in zip(angles, angles[1:])]
    assert all(st == pytest.approx(steps[0]) for st in steps)


def _pad_corners(name):
    x, y, yaw = G.pad_layout()[name]
    return _rect_corners(x, y, G.zone_size(name), yaw)


def test_three_pads_per_brand_named_in_fill_order_and_brand_of_pad_reads_them():
    zones = G.pad_layout()
    assert set(G.BRAND_ZONES) == {"apple", "samsung", "google", "motorola", "other", "unknown"}
    pads = _brand_pads()
    assert len(pads) == 18 and len(zones) == 19 and list(zones)[-1] == G.REJECT_ZONE
    for b in G.BRAND_ZONES:
        assert G.pad_names(b) == [f"{b}-1", f"{b}-2", f"{b}-3"] and all(n in pads for n in G.pad_names(b))
        assert all(G.brand_of_pad(n) == b for n in G.pad_names(b))
    assert G.brand_of_pad("reject") == "reject" and G.brand_of_pad("apple") == "apple" and G.brand_of_pad("unknown-3") == "unknown"


def test_pads_sit_on_two_arcs_long_side_radial():
    for name, (x, y, yaw) in _brand_pads().items():
        r = math.hypot(x, y)
        assert r == pytest.approx(G.INNER_PAD_RADIUS) or r == pytest.approx(G.OUTER_PAD_RADIUS), name
        radial = math.degrees(math.atan2(y, x)) % 180.0
        d = abs(yaw - radial) % 180.0
        assert min(d, 180.0 - d) < 1e-6, f"{name} long side not radial"
        assert G.zone_size(name) == G.PAD_SIZE
    assert sum(1 for x, y, _ in _brand_pads().values() if math.hypot(x, y) == pytest.approx(G.OUTER_PAD_RADIUS)) == 12


def test_a_brands_pads_are_together_west_to_east_in_brand_order():
    zones = _brand_pads()
    az = lambda n: math.degrees(math.atan2(zones[n][1], zones[n][0])) % 360.0
    firsts = [az(G.pad_names(b)[1]) for b in G.BRAND_ZONES]       # the outer pairs run west to east in brand order
    assert firsts == sorted(firsts)
    for b in G.BRAND_ZONES:
        assert az(G.pad_names(b)[2]) > az(G.pad_names(b)[1])
        assert abs(az(f"{b}-1") - az(f"{b}-2")) < 32.0           # the inner pad is near its brand's outer pair


def test_pads_inside_the_tool_down_reach_and_the_whole_pad_under_cam2():
    cx, cy, cz = G.OVERHEAD_CAMERAS[G.DROP_CAMERA]
    w, h = G.footprint(G.D435_HFOV_DEG, cz)
    for name in _brand_pads():
        for px, py in _pad_corners(name):
            assert math.hypot(px, py) < 0.80, name
            assert py < 0 and abs(px - cx) <= w / 2 and abs(py - cy) <= h / 2, f"{name} outside cam2's footprint or north of the seam"


def test_pads_clear_of_each_other_by_50_mm_and_of_the_station_and_the_pile():
    z = list(_brand_pads())
    for i, a in enumerate(z):
        for b in z[i + 1:]:
            assert _rect_gap(_pad_corners(a), _pad_corners(b)) >= 0.050, (a, b)
    st = _rect_corners(G.STATION[0], G.STATION[1], G.STATION_SIZE[:2], 0.0)
    for n in z:
        assert _rect_gap(_pad_corners(n), st) >= 0.050, n
        x0, x1, y0, y1 = _aabb(_pad_corners(n))
        assert y1 < G.PILE_CENTRE[1] - G.PILE_SIZE / 2


def test_pads_clear_of_the_frame_columns():
    for name in _brand_pads():
        for cx, cy in _pad_corners(name):
            assert math.hypot(abs(cx) - G.COLUMN_X, abs(cy) - G.COLUMN_Y) > 0.3, name


def test_arc_zones_single_name_sits_at_the_arc_start():
    (x, y, yaw), = G.arc_zones(("only",)).values()
    assert math.degrees(math.atan2(y, x)) % 360.0 == pytest.approx(G.DROP_ZONE_ARC_DEG[0])
    assert yaw == pytest.approx((G.DROP_ZONE_ARC_DEG[0] + 90.0) % 180.0)


def test_pile_directly_under_cam1_and_clear_of_the_base():
    cx, cy, _ = G.OVERHEAD_CAMERAS[G.PILE_CAMERA]
    assert G.PILE_CENTRE == (cx, cy)
    half = G.PILE_SIZE / 2
    assert G.PILE_CENTRE[1] - half > 0.20                  # near edge clear of the base's keep-out radius


def test_footprints_overlap_in_the_middle_and_hold_pile_and_pads():
    _, y1, z1 = G.OVERHEAD_CAMERAS["cam1"]
    _, y2, z2 = G.OVERHEAD_CAMERAS["cam2"]
    _, h = G.footprint(G.D435_HFOV_DEG, z1)
    lo, hi = max(y1 - h / 2, y2 - h / 2), min(y1 + h / 2, y2 + h / 2)
    assert 0.0 < hi - lo < 0.5 and lo < 0.0 < hi        # a little overlap, spanning the seam


def test_pile_inside_reach():
    half = G.PILE_SIZE / 2
    for sx in (-1, 1):
        for sy in (-1, 1):
            corner = (G.PILE_CENTRE[0] + sx * half, G.PILE_CENTRE[1] + sy * half)
            assert math.hypot(*corner) < G.ARM_REACH


# --- cameras ------------------------------------------------------------------
@pytest.mark.parametrize("name", sorted(G.OVERHEAD_CAMERAS))
def test_overhead_camera_above_tables_inside_frame(name):
    x, y, z = G.OVERHEAD_CAMERAS[name]
    assert z > 0.0                                    # above the tabletop plane
    # the underside (lens minus the ~30 mm housing) clears the arm's ceiling by 50 mm: 46 in = 1.168 m (frame v4)
    from cell.arm import DEFAULT_CEILING_Z_M, QUAD_UNDERSIDE_Z_M
    from cell.link_watch import CAMERA_BODY_M
    assert G.CAMERA_MIN_UNDERSIDE_Z == pytest.approx(DEFAULT_CEILING_Z_M + 0.05, abs=0.003)     # 46 in is 1.168 m, the ceiling plus 50 mm to the nearest 2 mm
    assert z - CAMERA_BODY_M >= G.CAMERA_MIN_UNDERSIDE_Z - 1e-9
    assert z - CAMERA_BODY_M >= QUAD_UNDERSIDE_Z_M - 1e-9
    if G.OVERHEAD_CAMERA_MODEL == "D455":
        assert z < G.CAMERA_PIPE_Z                    # hangs below the pipe it clamps to (the D435 option's 1.64 m was the v3 frame's)
    assert abs(x) < G.COLUMN_X and abs(y) < G.COLUMN_Y   # inside the column rectangle
    assert abs(x) < G.TABLE_HALF_LENGTH and abs(y) < G.TABLE_HALF_SPAN   # over the table tops
    assert abs(abs(y) - G.CAMERA_PIPE_Y) < 1e-9       # on one of the two camera pipes


def test_frame_v4_heights():
    """docs/frame-build-v4-2026-12-21.md: the whole frame comes down with the cameras (columns 48-3/4 in)."""
    assert G.COLUMN_HEIGHT == pytest.approx(1.238, abs=0.001) and G.TOP_RING_Z == G.COLUMN_HEIGHT
    assert G.CAMERA_PIPE_Z == pytest.approx(1.280, abs=0.001)
    assert G.LOWER_RING_Z == pytest.approx(0.629, abs=0.001)           # 24 in below the top ring (the doc's 0.627 m is 24-3/4 in)
    assert G.LIGHT_BAR_Z == pytest.approx(0.671, abs=0.001)
    # the cover and eave of cell.build sit above the cameras' bodies (D455 up to 1.2 + 0.029 m) by the 60 and 80 mm over the pipe tops
    cam_z = G.OVERHEAD_CAMERA_HEIGHTS["D455"]                         # the D435 option's 1.64 m is the v3 frame's: no cover under it
    for cover in (G.CAMERA_PIPE_Z + G.PIPE_R + 0.06, G.CAMERA_PIPE_Z + G.PIPE_R + 0.08):
        assert cover > cam_z + 0.029 + 0.10


def test_overhead_cameras_on_both_pipes():
    ys = sorted(v[1] for v in G.OVERHEAD_CAMERAS.values())
    assert ys == pytest.approx([-G.CAMERA_PIPE_Y, G.CAMERA_PIPE_Y])


def test_pile_camera_sees_the_pile():
    cx, cy, cz = G.OVERHEAD_CAMERAS[G.PILE_CAMERA]
    w, h = G.footprint(G.D435_HFOV_DEG, cz)
    half = G.PILE_SIZE / 2
    assert abs(G.PILE_CENTRE[0] - cx) + half <= w / 2
    assert abs(G.PILE_CENTRE[1] - cy) + half <= h / 2


# --- frame --------------------------------------------------------------------
def test_frame_parts_out_of_reach():
    parts = G.frame_parts()
    assert len(parts) == 4 + 8 + 8 + 2               # columns, two rings of four rails, braces, camera pipes
    limit = G.ARM_REACH + FRAME_CLEARANCE
    for name, p0, p1 in parts:
        for p in (p0, p1):
            horizontal = math.hypot(p[0], p[1])
            assert horizontal > limit or p[2] > FRAME_SAFE_Z, f"{name} end {p} within reach"
        # The whole pipe, not only its ends: the closest point of the segment must also be clear.
        closest = _segment_min_horizontal_distance(p0, p1)
        low_z = min(p0[2], p1[2])
        assert closest > limit or low_z > FRAME_SAFE_Z, f"{name} passes within {closest:.3f} m at z {low_z:.3f}"


def test_frame_part_lengths_match_the_build():
    lengths = {name: math.dist(p0, p1) for name, p0, p1 in G.frame_parts()}
    for i in range(1, 5):
        assert lengths[f"column{i}"] == pytest.approx(G.COLUMN_HEIGHT)
        assert lengths[f"brace{i}_side"] == pytest.approx(G.BRACE_LENGTH)
        assert lengths[f"brace{i}_long"] == pytest.approx(G.BRACE_LENGTH)
    for ring in ("top", "lower"):
        assert lengths[f"{ring}_long_rail_n"] == pytest.approx(2 * G.COLUMN_X)
        assert lengths[f"{ring}_side_rail_e"] == pytest.approx(2 * G.COLUMN_Y)
    assert lengths["camera_pipe_n"] == pytest.approx(G.CAMERA_PIPE_LENGTH)


def test_braces_end_on_the_top_rails():
    for name, p0, p1 in G.frame_parts():
        if not name.startswith("brace"):
            continue
        assert p1[2] == pytest.approx(G.TOP_RING_Z)
        assert p0[2] < p1[2]
        on_side_rail = abs(abs(p1[0]) - G.COLUMN_X) < 1e-9 and abs(p1[1]) < G.COLUMN_Y
        on_long_rail = abs(abs(p1[1]) - G.COLUMN_Y) < 1e-9 and abs(p1[0]) < G.COLUMN_X
        # The far end sits on the rail that leaves this column, inboard of the corner.
        if name.endswith("_side"):
            assert on_side_rail and not on_long_rail, name
        else:
            assert on_long_rail and not on_side_rail, name


# --- optics -------------------------------------------------------------------
def test_overhead_footprint_at_camera_height_matches_results():
    # a D435 at 1.64 m and a D455 at 1.2 m see the same 2.27 x 1.28 m (results/area-3-d455-cell.md)
    w, h = G.footprint(G.OVERHEAD_HFOV_DEG, G.OVERHEAD_CAMERA_Z)
    assert w == pytest.approx(2.27, rel=0.02)
    assert h == pytest.approx(1.28, rel=0.02)
    assert w / h == pytest.approx(16 / 9)


def test_d405_footprint_at_hover_matches_results():
    w, h = G.footprint(G.D405_HFOV_DEG, 0.25)
    assert w == pytest.approx(0.47, rel=0.02)
    assert h == pytest.approx(0.27, rel=0.02)


def test_vfov_follows_from_hfov_and_aspect():
    v = G.vfov_deg(G.D435_HFOV_DEG)
    assert v < G.D435_HFOV_DEG
    assert math.tan(math.radians(v) / 2) * (16 / 9) == pytest.approx(math.tan(math.radians(G.D435_HFOV_DEG) / 2))
    assert G.vfov_deg(90.0, aspect=1.0) == pytest.approx(90.0)


def test_focal_length_round_trip():
    f = G.focal_length_mm(G.D435_HFOV_DEG)
    hfov = math.degrees(2 * math.atan(20.955 / 2 / f))
    assert hfov == pytest.approx(G.D435_HFOV_DEG)
    assert G.focal_length_mm(G.D405_HFOV_DEG) < f   # wider view, shorter lens


def test_pixels_per_mm_at_camera_height():
    w, _ = G.footprint(G.OVERHEAD_HFOV_DEG, G.OVERHEAD_CAMERA_Z)
    px_per_mm = G.CAMERA_RES[0] / (w * 1000)
    assert px_per_mm == pytest.approx(0.56, abs=0.01)   # RESULTS.md: 0.56 px/mm


# --- lights -------------------------------------------------------------------
def test_light_bars_four_on_the_lower_ring():
    bars = G.light_bars()
    assert len(bars) == 4
    assert {b[0] for b in bars} == {"bar_n", "bar_s", "bar_e", "bar_w"}
    for name, (x, y, z), axis in bars:
        assert z == pytest.approx(G.LIGHT_BAR_Z)
        assert G.LOWER_RING_Z < z < G.TOP_RING_Z          # on the lower ring, below the top one
        assert math.hypot(*axis) == pytest.approx(1.0)
        on_long_rail = abs(abs(y) - G.COLUMN_Y) < 1e-9 and abs(x) < 1e-9 and axis == (1, 0, 0)
        on_side_rail = abs(abs(x) - G.COLUMN_X) < 1e-9 and abs(y) < 1e-9 and axis == (0, 1, 0)
        assert on_long_rail or on_side_rail, f"{name} is not centred on a lower rail"
        assert G.LIGHT_BAR_LENGTH < 2 * min(G.COLUMN_X, G.COLUMN_Y)   # fits between the columns


# --- the under-view station (PLAN-v2 area 1 step 6, area 7 step 4) ------------
def _station_aabb(margin=0.0):
    sx, sy = G.STATION
    L, W, _ = G.STATION_SIZE
    return sx - L / 2 - margin, sx + L / 2 + margin, sy - W / 2 - margin, sy + W / 2 + margin


def test_station_hover_inside_tool_down_reach():
    x, y, z = G.station_hover()
    r = math.hypot(x, y)
    assert 0.15 < r < 0.80, f"station at {r:.3f} m; reach-v2 measured 0.15 to 0.80 m tool-down"
    for cx, cy in _rect_corners(G.STATION[0], G.STATION[1], G.STATION_SIZE[:2], 0.0):
        assert math.hypot(cx, cy) < G.ARM_REACH
    assert z == pytest.approx(G.STATION_SIZE[2] + G.STATION_HOVER_M)
    assert z > G.STATION_SIZE[2] + 0.1                    # the phone hangs a few mm below the cup


def test_station_clear_of_the_pile_with_a_phone_length_to_spare():
    x0, x1, y0, y1 = _station_aabb()
    half = G.PILE_SIZE / 2 + G.PHONE_SIZE[0] / 2          # a phone centred on the patch edge sticks out half a length
    px0, px1 = G.PILE_CENTRE[0] - half, G.PILE_CENTRE[0] + half
    py0, py1 = G.PILE_CENTRE[1] - half, G.PILE_CENTRE[1] + half
    assert x1 < px0 or x0 > px1 or y1 < py0 or y0 > py1, "the station overlaps the pile's reach"


@pytest.mark.parametrize("name", list(_brand_pads()))
def test_station_clear_of_every_brand_pad(name):
    zx0, zx1, zy0, zy1 = _aabb(_pad_corners(name))
    x0, x1, y0, y1 = _station_aabb(margin=0.03)
    assert x1 < zx0 or x0 > zx1 or y1 < zy0 or y0 > zy1, f"the station touches pad {name}"


def test_station_out_of_the_transit_band_and_off_the_base():
    """The joint-space carries from the pile to the pads sweep 0.5 to 0.7 m from the base at
    the 0.15 m hover, lower than the box; the box must stay inside that band and clear of
    the arm's base plate (about 0.1 m radius)."""
    far = max(math.hypot(cx, cy) for cx, cy in _rect_corners(G.STATION[0], G.STATION[1], G.STATION_SIZE[:2], 0.0))
    near = min(math.hypot(cx, cy) for cx, cy in _rect_corners(G.STATION[0], G.STATION[1], G.STATION_SIZE[:2], 0.0))
    assert far < G.OUTER_PAD_RADIUS - G.PAD_SIZE[0] / 2 - G.PHONE_SIZE[0] / 2
    assert near > 0.12


def test_station_view_covers_a_200_mm_square_at_the_hover():
    w, h = G.station_view_width()
    assert w >= 0.20 and h >= 0.20, (w, h)
    assert G.STATION_CAMERA_Z < G.STATION_SIZE[2]
    assert G.STATION_CAMERA_Z > 0.0


def test_station_on_one_table_and_out_of_the_carries():
    x0, x1, y0, y1 = _station_aabb()
    assert -G.TABLE_HALF_LENGTH < x0 and x1 < G.TABLE_HALF_LENGTH
    assert -G.TABLE_HALF_SPAN < y0 and y1 < G.TABLE_HALF_SPAN
    assert y1 < -0.01 or y0 > 0.01                            # on one table, not astride the seam
    # The carries from the pile (azimuth 57 to 123 deg) to the pads (200 to 340 deg) sweep west
    # round to the google pad and east round to the motorola pad and end 0.6 m or more out. The
    # station must sit between those two pads, with every corner well short of the pads' inner edge.
    pads = G.pad_layout()
    az = lambda n: math.degrees(math.atan2(pads[n][1], pads[n][0])) % 360.0
    assert az("google-1") < math.degrees(math.atan2(G.STATION[1], G.STATION[0])) % 360.0 < az("motorola-1")
    for cx, cy in _rect_corners(G.STATION[0], G.STATION[1], G.STATION_SIZE[:2], 0.0):
        assert math.hypot(cx, cy) < 0.5, f"station corner at {math.hypot(cx, cy):.2f} m is in the carries' last stretch"


def test_d435_depth_fov_constants_and_explicit_vfov_footprint():
    assert G.D435_HFOV_DEG == 69.4                       # colour / depth aligned to colour: unchanged
    assert G.D435_DEPTH_HFOV_DEG == 87.0 and G.D435_DEPTH_VFOV_DEG == 58.0
    assert G.OAKDPRO_DEPTH_HFOV_DEG == 77.0 and G.OAKDPRO_DEPTH_VFOV_DEG == 52.7
    assert abs(G.vfov_deg(G.OAKDPRO_DEPTH_HFOV_DEG) - 48.2) < 0.05
    assert abs(G.vfov_deg(G.D435_DEPTH_HFOV_DEG) - 56.2) < 0.05   # what the 16:9 Isaac prim renders
    w, h = G.footprint(G.D435_DEPTH_HFOV_DEG, 1.64)
    w2, h2 = G.footprint(G.D435_DEPTH_HFOV_DEG, 1.64, vfov_deg=G.D435_DEPTH_VFOV_DEG)
    assert abs(w - w2) < 1e-12 and abs(w - 3.113) < 0.002
    assert abs(h - 1.751) < 0.002 and abs(h2 - 1.818) < 0.002
    assert G.footprint(69.4, 1.0) == G.footprint(69.4, 1.0, vfov_deg=None)
# --- the reject area (owner's decision of 2026-12-19) ---------------------------
def _reject_corners():
    x, y, yaw = G.pad_layout()[G.REJECT_ZONE]
    return _rect_corners(x, y, G.REJECT_SIZE, yaw)


def test_reject_is_the_last_zone_and_not_a_brand():
    zones = G.pad_layout()
    assert len(zones) == 19 and list(zones)[-1] == G.REJECT_ZONE
    assert G.REJECT_ZONE not in G.BRAND_ZONES and len(G.BRAND_ZONES) == 6
    assert G.zone_size(G.REJECT_ZONE) == G.REJECT_SIZE and G.zone_size("apple-2") == G.PAD_SIZE and G.zone_size("alpha") == G.DROP_ZONE_SIZE


def test_reject_clear_of_every_pad_the_station_and_the_columns_by_50_mm():
    rc = _reject_corners()
    for name in _brand_pads():
        assert _rect_gap(rc, _pad_corners(name)) >= 0.050, name
    st = _rect_corners(G.STATION[0], G.STATION[1], G.STATION_ENVELOPE[:2], 0.0)
    assert _rect_gap(rc, st) >= 0.050
    for cx, cy in ((sx * G.COLUMN_X, sy * G.COLUMN_Y) for sx in (-1, 1) for sy in (-1, 1)):
        assert min(math.hypot(px - cx, py - cy) for px, py in rc) > 0.3
    half = G.PILE_SIZE / 2
    x0, x1, y0, y1 = _aabb(rc)
    assert x1 < G.PILE_CENTRE[0] - half - 0.06 or y1 < G.PILE_CENTRE[1] - half - 0.06


def test_reject_inside_the_tool_down_reach_and_under_cam2():
    rc = _reject_corners()
    assert max(math.hypot(x, y) for x, y in rc) < 0.80
    cx, cy, cz = G.OVERHEAD_CAMERAS[G.DROP_CAMERA]
    w, h = G.footprint(G.OVERHEAD_HFOV_DEG, cz)
    assert all(abs(px - cx) <= w / 2 and abs(py - cy) <= h / 2 for px, py in rc)


def test_reject_set_down_grid_grows_from_the_centre_and_stays_inside_the_zone_plus_reach():
    cx, cy, _ = G.pad_layout()[G.REJECT_ZONE]
    assert G.reject_spot(0)[:2] == pytest.approx((cx, cy))
    spots = [G.reject_spot(k) for k in range(G.REJECT_CAPACITY)]
    assert len({(round(x, 4), round(y, 4)) for x, y, _ in spots}) == G.REJECT_CAPACITY      # no two the same: nothing is stacked
    for x, y, _ in spots:
        assert math.hypot(x - cx, y - cy) <= 0.10
        assert math.hypot(x, y) < 0.78
    ds = [math.hypot(x - cx, y - cy) for x, y, _ in spots]
    assert ds == sorted(ds) or ds[:3] == sorted(ds[:3])                                       # the first are the nearest
    with pytest.raises(IndexError):
        G.reject_offset(G.REJECT_CAPACITY)
