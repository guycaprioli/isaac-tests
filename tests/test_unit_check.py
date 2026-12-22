"""cell/unit_check.py: the one-phone test after the lift, on synthetic measurements (no camera, no arm).
Runs in ~/env_mujoco or the Isaac venv: python -m pytest tests/test_unit_check.py -q"""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from cell import catalogue as C  # noqa: E402
from cell import unit_check as U  # noqa: E402

NOISE_M = 0.0004        # the D405 per-pixel noise at the 0.25 m hover (cell/depth_noise.py: 0.3 mm + 0.002 z^2)


def by(name):
    return C.CATALOGUE_BY_NAME[name].size_m


# --- unit_trip on measurements ---------------------------------------------------------------
@pytest.mark.parametrize("name", [m.name for m in C.CATALOGUE])
def test_every_catalogue_phone_passes_at_its_own_size_and_thickness(name):
    L, W, T = by(name)
    assert U.unit_trip(U.HeldUnit(L + 0.004, W + 0.004, thickness_m=T + 0.0008)) is None


def test_the_thickest_phone_passes_and_two_of_the_thinnest_stacked_trip():
    L, W, T = by("moto_g")
    assert T == pytest.approx(U.MAX_THICKNESS_M)
    assert U.unit_trip(U.HeldUnit(L, W, thickness_m=T + 0.001)) is None          # read 1 mm thick: still one phone
    L6, W6, T6 = by("iphone_6")
    why = U.unit_trip(U.HeldUnit(L6, W6, thickness_m=2 * T6 - 0.001))            # read 1 mm thin: still two
    assert why and "thick" in why


def test_side_by_side_pair_trips_on_width_even_when_clipped():
    L, W, _ = by("iphone_4")                                                     # the narrowest phones: 2 x 58.6 mm
    why = U.unit_trip(U.HeldUnit(L, 2 * W + 0.0015))
    assert why and "wider" in why
    # the image shows only 30 mm of the partner: 89 mm across, still wider than any phone
    assert U.unit_trip(U.HeldUnit(L, W + 0.030, clipped=True))


def test_end_to_end_pair_trips_on_length():
    L, W, _ = by("iphone_4")
    assert "longer" in U.unit_trip(U.HeldUnit(2 * L, W))


def test_co_lift_trips_whatever_the_extents_say():
    L, W, T = by("pixel_3")
    assert U.unit_trip(U.HeldUnit(L, W, clipped=True, thickness_m=T, co_lifted=True))
    assert U.unit_trip(U.HeldUnit(L, W, thickness_m=T, co_lifted=False)) is None


def test_missing_measurements_never_trip():
    assert U.unit_trip(None) is None
    assert U.unit_trip(U.HeldUnit()) is None


# --- edge_step_thickness on synthetic wrist points -------------------------------------------
def frame_of(cx, cy, L, W, z, yaw=0.0):
    a = math.radians(yaw)
    ca, sa = math.cos(a), math.sin(a)
    return {"c": np.array([cx, cy, z]), "n": np.array([0.0, 0.0, 1.0]), "ca": ca, "sa": sa,
            "mid_a": cx * ca + cy * sa, "mid_c": -cx * sa + cy * ca, "half_a": L / 2, "half_c": W / 2}


def scene_points(boxes, extent=0.18, spacing=0.0015, seed=0):
    """Height samples of a table with boxes on it seen from above: boxes (cx, cy, L, W, z_top, yaw),
    later ones drawn over earlier ones (higher)."""
    g = np.arange(-extent, extent, spacing)
    X, Y = np.meshgrid(g, g)
    Z = np.zeros_like(X)
    for cx, cy, L, W, z, yaw in boxes:
        a = math.radians(yaw)
        dx, dy = X - cx, Y - cy
        inside = (np.abs(dx * math.cos(a) + dy * math.sin(a)) <= L / 2) & (np.abs(-dx * math.sin(a) + dy * math.cos(a)) <= W / 2)
        Z[inside] = z
    Z = Z + np.random.default_rng(seed).normal(0.0, NOISE_M, Z.shape)
    return np.column_stack([X.ravel(), Y.ravel(), Z.ravel()])


def test_edge_step_of_a_phone_on_the_table_is_its_thickness():
    L, W, T = by("moto_g")
    pts = scene_points([(0, 0, L, W, T, 20.0)])
    t = U.edge_step_thickness(pts, frame_of(0, 0, L, W, T, 20.0))
    assert t == pytest.approx(T, abs=0.0008)
    assert U.unit_trip(U.HeldUnit(L, W, thickness_m=t)) is None


def test_edge_step_of_a_taped_stack_is_both_phones():
    L, W, T = by("iphone_6")
    pts = scene_points([(0, 0, L, W, 2 * T, 0.0)])                              # one rigid block, two phones high
    t = U.edge_step_thickness(pts, frame_of(0, 0, L, W, 2 * T))
    assert t == pytest.approx(2 * T, abs=0.0008)
    assert U.unit_trip(U.HeldUnit(L, W, thickness_m=t))


def test_edge_step_of_a_loose_phone_on_another_takes_the_lower_phone_where_it_shows():
    (L, W, T), (L2, W2, T2) = by("lg_g4"), by("pixel_3")
    pts = scene_points([(0.0, 0.0, L, W, T, 0.0), (0.02, 0.015, L2, W2, T + T2, 10.0)])   # pixel lying on the lg, offset
    t = U.edge_step_thickness(pts, frame_of(0.02, 0.015, L2, W2, T + T2, 10.0))
    assert t == pytest.approx(T2, abs=0.0012)
    assert U.unit_trip(U.HeldUnit(L2, W2, thickness_m=t)) is None


def test_edge_step_is_none_when_nothing_steps_down():
    L, W, T = by("pixel_3")
    pts = scene_points([(0, 0, 0.34, 0.34, 0.02, 0.0), (0, 0, L, W, 0.02 + 0.0001, 0.0)])   # level with the surroundings
    assert U.edge_step_thickness(pts, frame_of(0, 0, L, W, 0.0201)) is None


# --- the ledger and the free spot ---------------------------------------------------------------
def test_trip_ledger_follows_the_unit_to_where_it_was_set_down():
    led = U.TripLedger()
    assert led.trips(0.40, 0.10) == 0
    assert led.trip((0.40, 0.10), (0.45, 0.20)) == 1
    assert led.trips(0.40, 0.10) == 0                       # it is no longer there (0.11 m away)
    assert led.trips(0.47, 0.22) == 1                       # the overhead centres a little off the set-down point
    assert led.trip((0.47, 0.22), (0.35, 0.05)) == 2
    assert led.trips(0.35, 0.05) == 2
    led.close(0.35, 0.05)                                   # routed to unknown: a new unit set down there starts afresh
    assert led.trips(0.35, 0.05) == 0


def test_free_spot_keeps_clear_of_the_other_phones_and_inside_the_pile():
    centre, r = (0.45, 0.0), 0.2
    others = [(0.45 + 0.1 * math.cos(a), 0.1 * math.sin(a)) for a in np.linspace(0, math.pi, 8)]   # the +y half is full
    x, y = U.free_spot(others + [(0.45, 0.0)], centre, r, exclude=(0.45, 0.0))
    assert math.hypot(x - centre[0], y - centre[1]) <= r
    assert y < 0                                            # the empty half
    assert min(math.hypot(x - a, y - b) for a, b in others) > 0.08


# --- WristDepthRefiner.held_unit on a synthetic wrist frame after the lift -----------------------
from cell import geometry as G  # noqa: E402
from cell.perception_vision import CameraModel, WristDepthRefiner  # noqa: E402

TCP = (0.0, 0.0, 0.150)                  # the cup tip at the hover, m
CAM = (0.06, 0.0, 0.250)                 # the wrist camera 60 mm off the tool axis, 0.1 m above the tip (the loop's hover)


def lifted_frame(boxes, res=(640, 360), seed=2):
    """Depth from a straight-down camera at CAM over the table (z = 0) with boxes (cx, cy, L, W, z_top, yaw) on it or in
    the air; the topmost box wins along each ray (each is a flat face at its z_top)."""
    M = np.eye(4)
    M[3, :3] = CAM
    model = CameraModel.from_matrix(M, G.D405_HFOV_DEG, res=res)
    W, H = res
    vv, uu = np.mgrid[0:H, 0:W]
    depth = np.full((H, W), CAM[2])
    for cx, cy, L, Wd, z, yaw in sorted(boxes, key=lambda b: b[4]):
        p = model.pixels_to_world(uu, vv, np.full((H, W), CAM[2] - z))
        a = math.radians(yaw)
        dx, dy = p[..., 0] - cx, p[..., 1] - cy
        inside = (np.abs(dx * math.cos(a) + dy * math.sin(a)) <= L / 2) & (np.abs(-dx * math.sin(a) + dy * math.cos(a)) <= Wd / 2)
        depth[inside] = CAM[2] - z
    depth = depth + np.random.default_rng(seed).normal(0.0, 0.0003, depth.shape)
    return model, depth


def refiner(model, depth, hover):
    r = WristDepthRefiner(None, None, None, model=model, source=lambda: {"distance_to_image_plane": depth})
    r.last_hover = hover
    return r


def neighbour_points(cx, cy, L, W, z, spacing=0.004):
    a, b = np.meshgrid(np.arange(-L / 2, L / 2, spacing), np.arange(-W / 2, W / 2, spacing))
    return np.column_stack([cx + a.ravel(), cy + b.ravel(), np.full(a.size, z)])


def test_held_unit_one_phone_passes():
    L, W, T = by("lg_g4")                                         # the widest phone
    z_face = TCP[2] - 0.002
    model, depth = lifted_frame([(0.0, 0.0, L, W, z_face, 90.0)])
    u = refiner(model, depth, {"z_top": T, "yaw_deg": 90.0, "neighbour_pts": []}).held_unit(tuple(1000 * v for v in TCP))
    assert u is not None and u.width_m == pytest.approx(W, abs=0.004)
    assert U.unit_trip(u) is None


def test_held_unit_side_by_side_pair_trips_on_the_partner_coming_up_or_on_width():
    (L, W, T), (L2, W2, _) = by("lg_g4"), by("pixel_3")
    z_face = TCP[2] - 0.002
    off = (W + W2) / 2 + 0.0015                                   # the partner beside it, across (world -x here, away from the camera)
    hover = {"z_top": T, "yaw_deg": 90.0, "neighbour_pts": [neighbour_points(-off, 0.0, W2, L2, T)]}
    model, depth = lifted_frame([(0.0, 0.0, L, W, z_face, 90.0), (-off, 0.0, L2, W2, z_face, 90.0)])
    u = refiner(model, depth, hover).held_unit(tuple(1000 * v for v in TCP))
    # the far side of the cup from the camera is out of view at the lifted height (the frame ends 37 mm past the
    # tool axis): no verdict, which is why the loop turns the tool to put the camera over the neighbour first
    assert u.co_lifted is None and U.unit_trip(u) is None
    assert U.turn_for_neighbour(TCP[:2], CAM[:2], (0.0, 0.0), (-off, 0.0))
    # turned half round, the camera is over the partner: it is seen to come up
    model, depth = lifted_frame([(0.0, 0.0, L, W, z_face, 90.0), (off, 0.0, L2, W2, z_face, 90.0)])
    hover["neighbour_pts"] = [neighbour_points(off, 0.0, W2, L2, T)]
    u = refiner(model, depth, hover).held_unit(tuple(1000 * v for v in TCP))
    assert u.co_lifted is True and U.unit_trip(u)
    # the partner on the camera's side: the face itself is wider than any phone
    model, depth = lifted_frame([(0.0, 0.0, L, W, z_face, 90.0), (off, 0.0, L2, W2, z_face, 90.0)])
    hover["neighbour_pts"] = [neighbour_points(off, 0.0, W2, L2, T)]
    u = refiner(model, depth, hover).held_unit(tuple(1000 * v for v in TCP))
    assert u.width_m > U.MAX_WIDTH_M + U.EXTENT_TOL_M and U.unit_trip(u)
    assert u.centre_dx == pytest.approx(off / 2, abs=0.004) and abs(u.centre_dy) < 0.004   # the pair's middle, half a phone over


def test_held_unit_a_loose_neighbour_stays_on_the_table():
    (L, W, T), (L2, W2, T2) = by("lg_g4"), by("pixel_3")
    off = (W + W2) / 2 + 0.0015
    hover = {"z_top": T, "yaw_deg": 90.0, "neighbour_pts": [neighbour_points(off, 0.0, W2, L2, T2)]}
    model, depth = lifted_frame([(0.0, 0.0, L, W, TCP[2] - 0.002, 90.0), (off, 0.0, L2, W2, T2, 90.0)])
    u = refiner(model, depth, hover).held_unit(tuple(1000 * v for v in TCP))
    assert u.co_lifted is False and U.unit_trip(u) is None


# --- issue #158 (FMEA S1): other surfaces on the held face's plane are not the face ------------------
def _overlay_surface(model, depth, z_of, region):
    """Replace the depth inside `region(x, y)` by a surface z = z_of(x, y) (topmost wins), seen from CAM."""
    H, W = depth.shape
    vv, uu = np.mgrid[0:H, 0:W]
    d = depth.copy()
    for _ in range(8):                                    # fixed point: the ray's ground point moves with the depth
        p = model.pixels_to_world(uu, vv, d)
        d = CAM[2] - z_of(p[..., 0], p[..., 1])
    p = model.pixels_to_world(uu, vv, d)
    inside = region(p[..., 0], p[..., 1]) & (d < depth)
    out = depth.copy()
    out[inside] = d[inside]
    return out


def _held_lg_g4(extra):
    L, W, T = by("lg_g4")
    z_face = TCP[2] - 0.002
    model, depth = lifted_frame([(0.0, 0.0, L, W, z_face, 90.0)] + extra)
    return model, depth, (L, W, T), z_face


def test_held_unit_a_stack_top_at_the_face_height_is_not_part_of_the_face(monkeypatch):
    # a level surface (a pad stack or a pile top) at the held face's height, 12 mm clear of its edge
    model, depth, (L, W, T), z_face = _held_lg_g4([(0.09, 0.0, 0.08, 0.10, TCP[2] - 0.002, 0.0)])
    hover = {"z_top": T, "yaw_deg": 90.0, "neighbour_pts": []}
    u = refiner(model, depth, hover).held_unit(tuple(1000 * v for v in TCP))
    assert u.width_m == pytest.approx(W, abs=0.004) and U.unit_trip(u) is None and u.stray_face_pts > 0
    monkeypatch.setenv(U.FACE_CONNECTED_ENV, "0")         # the old face takes the stack top in: a false refusal
    u0 = refiner(model, depth, hover).held_unit(tuple(1000 * v for v in TCP))
    assert u0.width_m > U.MAX_WIDTH_M + U.EXTENT_TOL_M and U.unit_trip(u0) and u0.stray_face_pts == 0


def test_held_unit_a_surface_crossing_a_tilted_face_plane_is_not_part_of_the_face(monkeypatch):
    # the held face level here, a sloped surface below it rising through the face's height 50 mm past its edge
    model, depth, (L, W, T), z_face = _held_lg_g4([])
    depth = _overlay_surface(model, depth, lambda x, y: z_face + 0.35 * (x - 0.09),
                             lambda x, y: (x > 0.05) & (np.abs(y) < 0.05))
    hover = {"z_top": T, "yaw_deg": 90.0, "neighbour_pts": []}
    u = refiner(model, depth, hover).held_unit(tuple(1000 * v for v in TCP))
    assert u.width_m == pytest.approx(W, abs=0.004) and U.unit_trip(u) is None
    monkeypatch.setenv(U.FACE_CONNECTED_ENV, "0")
    assert U.unit_trip(refiner(model, depth, hover).held_unit(tuple(1000 * v for v in TCP)))


def test_held_unit_a_phone_turned_on_the_cup_measures_its_own_width(monkeypatch):
    # issue #158 (FMEA S1, second cause): the phone hangs 40 deg off the hover's yaw (held-028 of the diagnosis run)
    L, W, T = by("lg_g4")
    model, depth = lifted_frame([(0.0, 0.0, L, W, TCP[2] - 0.002, 50.0)])
    hover = {"z_top": T, "yaw_deg": 90.0, "neighbour_pts": []}
    u = refiner(model, depth, hover).held_unit(tuple(1000 * v for v in TCP))
    assert u.width_m == pytest.approx(W, abs=0.004) and U.unit_trip(u) is None
    monkeypatch.setenv(U.FACE_CONNECTED_ENV, "0")          # the old search within 15 deg of the hover's yaw: a false refusal
    assert U.unit_trip(refiner(model, depth, hover).held_unit(tuple(1000 * v for v in TCP)))


def test_connected_face_bridges_a_seam_under_one_cell_and_not_a_gap_of_two():
    xs = np.arange(-0.04, 0.04, 0.0005)
    a = np.column_stack([np.repeat(xs, 20), np.tile(np.linspace(-0.02, 0.02, 20), len(xs))])
    for gap, joined in ((0.0015, True), (0.0085, False)):
        b = a + [0.08 + gap, 0.0]
        xy = np.vstack([a, b])
        on = np.ones(len(xy), bool)
        seed = np.zeros(len(xy), bool)
        seed[np.hypot(xy[:, 0], xy[:, 1]) < 0.01] = True
        face = U.connected_face(xy, on, seed, (0.0, 0.0))
        assert face[: len(a)].all() and face[len(a):].all() == joined and (face[len(a):].any() == joined)


# --- the loop: a unit that fails the test is set back in the pile, then sent to unknown --------
from cell.arm_fake import FakeArm  # noqa: E402
from cell.perception import Detection, Perception  # noqa: E402
from cell.sorting import SortSettings, sort_pile  # noqa: E402

ZONES = {"apple": (0.30, -0.40, 0.0), "unknown": (-0.30, -0.40, 0.0)}


class OneUnit(Perception):
    """One unit in the pile at `start`; it lies wherever the cup last let go of it, and counts as sorted on a pad."""
    def __init__(self, arm, start):
        self.arm, self.start = arm, start

    def where(self):
        pos, last = self.start, None
        for name, kw in self.arm.calls:
            if name == "set_position":
                last = (kw["x"] / 1000, kw["y"] / 1000)
            elif name == "set_vacuum_gripper" and not kw.get("on") and last is not None:
                pos = last
        return pos

    def find_phones(self):
        x, y = self.where()
        if any(math.hypot(x - zx, y - zy) < 0.05 for zx, zy, _ in ZONES.values()):
            return []
        return [Detection("cam1:box0", None, x, y, 0.0158, 0.0079, 0.0, True, brand="apple", brand_confidence=0.99)]

    def classify(self, det):
        return det.brand


def run_loop(unit):
    arm = FakeArm()
    arm.connect(); arm.motion_enable(True); arm.set_mode(0); arm.set_state(0)
    arm.object_under_cup = True
    perc = OneUnit(arm, G.PILE_CENTRE)

    def live(path):
        c, tcp = arm.get_position()
        d = Detection("held", None, tcp[0] / 1000, tcp[1] / 1000, tcp[2] / 1000 - 0.002, tcp[2] / 1000 - 0.006, 0.0, None)
        d.held_unit = U.HeldUnit(**unit)
        return d
    lines = []
    res = sort_pile(arm, perc, ZONES, SortSettings(max_picks=6), log=lines.append, zone_of=lambda d: d.brand, live=live)
    return res, perc, lines


def test_loop_sets_a_pair_back_once_then_sends_it_to_unknown_never_to_its_brand_pad():
    res, perc, lines = run_loop({"length_m": 0.146, "width_m": 0.140, "co_lifted": True})
    assert [r.unit_trip for r in res] == [True, False]
    first, second = res
    assert not first.ok and "not one phone" in first.note
    assert math.hypot(first.x_mm / 1000 - G.PILE_CENTRE[0], first.y_mm / 1000 - G.PILE_CENTRE[1]) <= G.PILE_SIZE / 2
    assert second.ok and second.zone == "unknown" and "second trip" in second.note
    x, y = perc.where()
    assert math.hypot(x - ZONES["unknown"][0], y - ZONES["unknown"][1]) < 0.01
    assert [t["trip"] for t in res.unit_trips] == [1, 2]
    assert len(res.unit_routed) == 1 and any("more than one phone" in o for o in res.operator_items)
    assert any("NOT ONE PHONE" in m for m in lines)


def test_loop_sets_a_routed_unit_down_centred_on_the_pad():
    res, perc, _ = run_loop({"length_m": 0.146, "width_m": 0.140, "co_lifted": True, "centre_dx": 0.036, "centre_dy": 0.0})
    assert res[-1].zone == "unknown"
    x, y = perc.where()                                   # where the cup let go: the TCP, half a phone off the pad centre
    ux, uy = ZONES["unknown"][:2]
    assert math.hypot(x - ux, y - uy) == pytest.approx(0.036, abs=0.001)


def test_loop_sends_the_thickest_phone_to_its_brand_pad():
    L, W, T = by("moto_g")
    res, perc, _ = run_loop({"length_m": L, "width_m": W, "thickness_m": T + 0.0008, "co_lifted": False})
    assert len(res) == 1 and res[0].ok and res[0].zone == "apple" and not res.unit_trips


def test_loop_with_the_check_off_sends_the_pair_to_its_brand_pad():
    arm = FakeArm()
    arm.connect(); arm.motion_enable(True); arm.set_mode(0); arm.set_state(0)
    arm.object_under_cup = True

    def live(path):
        c, tcp = arm.get_position()
        d = Detection("held", None, tcp[0] / 1000, tcp[1] / 1000, tcp[2] / 1000 - 0.002, tcp[2] / 1000 - 0.006, 0.0, None)
        d.held_unit = U.HeldUnit(0.146, 0.140, co_lifted=True)
        return d
    res = sort_pile(arm, OneUnit(arm, G.PILE_CENTRE), ZONES, SortSettings(max_picks=6, unit_check=False), log=lambda m: None,
                    zone_of=lambda d: d.brand, live=live)
    assert len(res) == 1 and res[0].zone == "apple"


def test_connected_face_opening_cuts_a_thin_bridge_only_when_asked():
    # two 80 x 40 mm patches joined by a 4 mm wide bridge: one region by default, two with open_cells=1
    g = np.arange(-0.04, 0.04, 0.001)
    a = np.column_stack([np.repeat(g, 40), np.tile(np.linspace(-0.02, 0.02, 40), len(g))])
    b = a + [0.13, 0.0]
    bridge = np.column_stack([np.repeat(np.arange(0.04, 0.09, 0.001), 4), np.tile(np.linspace(-0.0015, 0.0015, 4), 50)])
    xy = np.vstack([a, bridge, b])
    on = np.ones(len(xy), bool)
    seed = np.hypot(xy[:, 0], xy[:, 1]) < 0.01
    assert U.connected_face(xy, on, seed, (0.0, 0.0))[-len(b):].all()
    opened = U.connected_face(xy, on, seed, (0.0, 0.0), open_cells=1)
    assert opened[: len(a)].all() and not opened[-len(b):].any()
