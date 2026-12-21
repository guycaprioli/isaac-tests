"""cell.tools: the end-effector specs, the pad footprint and seal rule, the jaw width logic,
and the sorting loop's jaw path on the fake arm (no simulator)."""
import math

import pytest

from cell import tools as T
from cell.arm_fake import FakeArm
from cell.perception import Detection
from cell.sorting import CODE_NO_OBJECT, SortSettings, pick_and_place, tool_of
from cell import geometry as G


# ----- the specs ---------------------------------------------------------------
def test_four_bench_tools_and_the_default_cup():
    assert set(T.BENCH_TOOLS) <= set(T.TOOLS)
    assert T.DEFAULT_TOOL is T.CUP30 and T.CUP30.kind == "cup" and T.CUP30.n_cups == 1
    assert T.VACUUM5.n_cups == 5 and T.FINGERS.kind == "jaws" and T.BIO.kind == "jaws"
    for spec in T.TOOLS.values():
        assert spec.sources and spec.tool_length > 0 and spec.mass_kg > 0
        assert T.describe(spec).startswith(spec.name)


def test_cup30_keeps_simarm_placeholder_forces():
    assert T.CUP30.coaxial_force == 40.0 and T.CUP30.shear_force == 20.0 and T.CUP30.tool_length == 0.20
    legacy = T.cup_spec(0.20, 0.015, 40.0, 20.0, 0.02)
    assert legacy.coaxial_force == 40.0 and legacy.shear_force == 20.0 and legacy.cups == ((0.0, 0.0),)
    assert legacy.name == "cup30" and not legacy.seal_check and not legacy.body_collides


def test_vacuum5_per_cup_forces_follow_the_mujoco_arithmetic():
    # a 30 mm cup at 55 kPa: area 7.07 cm^2 -> 38.9 N pull-off, half that in shear at mu 0.5
    assert T.VACUUM5.coaxial_force == pytest.approx(math.pi * 0.015 ** 2 * 55000.0)
    assert T.VACUUM5.coaxial_force == pytest.approx(38.9, abs=0.1)
    assert T.VACUUM5.shear_force == pytest.approx(19.4, abs=0.1)
    pull, shear = T.pad_capacity_n(T.VACUUM5, 5)
    assert pull == pytest.approx(194.4, abs=0.5) and shear == pytest.approx(97.2, abs=0.5)
    assert T.VACUUM5_DP15.coaxial_force == pytest.approx(math.pi * 0.0075 ** 2 * 55000.0)


# ----- the pad footprint and the seal rule -------------------------------------
def test_pad_footprint_fits_the_published_body():
    x0, x1, y0, y1 = T.pad_footprint(T.VACUUM5)
    assert (x1 - x0) == pytest.approx(2 * (T.VAC_CORNER + 0.015)) and (y1 - y0) == pytest.approx(2 * (T.VAC_CORNER + 0.015))
    assert (x1 - x0) <= 0.0916 and (y1 - y0) <= 0.0916          # inside the 91.6 mm pad
    assert T.pad_footprint(T.CUP30) == pytest.approx((-0.015, 0.015, -0.015, 0.015))
    # the corner cups must clear the centre cup
    for cx, cy in T.VACUUM5.cups[1:]:
        assert math.hypot(cx, cy) >= 2 * T.VACUUM5.cup_radius


def test_single_cup_seals_anywhere_inside_its_radius():
    assert T.cups_sealed_on_face(T.CUP30, 0.15, 0.075) == [True]
    assert T.cups_sealed_on_face(T.CUP30, 0.15, 0.075, dy=0.0225) == [True]      # 22.5 + 15 = 37.5 = the edge
    assert T.cups_sealed_on_face(T.CUP30, 0.15, 0.075, dy=0.024) == [False]


def test_five_cup_pad_overhangs_narrow_phones_and_keeps_the_centre():
    # catalogue widths run 58.6 (iPhone 4) to 76.1 mm (LG G4); DP-30 corner cups reach 37 mm out
    sealed = T.cups_sealed_on_face(T.VACUUM5, 0.1152, 0.0586)
    assert sealed == [True, False, False, False, False]
    sealed = T.cups_sealed_on_face(T.VACUUM5, 0.1489, 0.0761)
    assert all(sealed)
    assert sum(T.cups_sealed_on_face(T.VACUUM5, 0.1436, 0.0709)) == 1        # iPhone X: centre only
    # the DP-15 cups keep all five on everything 59 mm and wider
    assert all(T.cups_sealed_on_face(T.VACUUM5_DP15, 0.1381, 0.067))
    assert sum(T.cups_sealed_on_face(T.VACUUM5_DP15, 0.1152, 0.0586)) == 1  # the iPhone 4 is 0.4 mm too narrow


def test_pad_turned_across_the_phone_loses_more():
    # with the pad's x along the width the corner cups also run off the ends of a short phone
    along = sum(T.cups_sealed_on_face(T.VACUUM5_DP15, 0.1253, 0.0661, rel_yaw_deg=0.0))
    across = sum(T.cups_sealed_on_face(T.VACUUM5_DP15, 0.1253, 0.0661, rel_yaw_deg=90.0))
    assert along == 5 and across == 5
    assert sum(T.cups_sealed_on_face(T.VACUUM5_DP15, 0.1253, 0.0661, dx=0.04)) == 3     # 40 mm off along the length


def test_disc_on_face_matches_cups_sealed():
    assert T.disc_on_face(0.0, 0.0, 0.015, 0.15, 0.075)
    assert not T.disc_on_face(0.0, 0.03, 0.015, 0.15, 0.075)
    assert not T.disc_on_face(0.07, 0.0, 0.015, 0.15, 0.075)


# ----- jaw logic ------------------------------------------------------------------
def test_jaw_opening_width_plus_clearance_capped_at_the_stroke():
    assert T.jaw_open_mm(0.070, T.FINGERS) == 76.0
    assert T.jaw_open_mm(0.0761, T.FINGERS) == pytest.approx(82.1)      # LG G4: 1.9 mm inside the 84 mm stroke
    assert T.jaw_open_mm(0.082, T.FINGERS) == 84.0                      # a cased phone: capped
    assert T.jaw_fits(0.0761, T.FINGERS) and not T.jaw_fits(0.082, T.FINGERS)
    assert not T.jaw_fits(0.0761, T.FINGERS, clearance_mm=5.0)         # 5 mm a side would exclude the three widest phones
    assert T.jaw_fits(0.0761, T.BIO) and not T.jaw_fits(0.0761, T.BIO, clearance_mm=5.0)
    assert T.jaw_open_mm(0.0586, T.BIO) == pytest.approx(64.6)
    assert T.jaw_open_mm(0.0, T.BIO) == 6.0 and T.jaw_open_mm(-0.01, T.BIO) == T.BIO.min_opening_mm


def test_jaw_holding_tells_a_phone_from_nothing():
    for spec in (T.FINGERS, T.BIO):
        assert T.jaw_holding(58.6, spec) and T.jaw_holding(76.1, spec)
        assert not T.jaw_holding(spec.min_opening_mm, spec)
        assert not T.jaw_holding(spec.min_opening_mm + spec.compliance_mm, spec)
    assert not T.jaw_holding(8.0, T.FINGERS)                   # closed on a phone's thickness (edge-on) is not a grip


def test_jaw_approach_depth_covers_the_phone_without_touching_the_table():
    # an 8 mm phone on the table: the pads go 7 mm below its top, 1 mm clear of the table
    assert T.jaw_grip_depth(0.008, T.FINGERS) == pytest.approx(0.007)
    assert T.jaw_approach_z(0.008, 0.008, T.FINGERS) == pytest.approx(0.001)
    assert T.jaw_carry_offset(0.008, T.FINGERS) == pytest.approx(0.001)
    # the 11.6 mm Moto G: still the thickness less 1 mm (pads are 25 mm tall)
    assert T.jaw_grip_depth(0.0116, T.BIO) == pytest.approx(0.0106)
    # a pad shorter than the phone is thick is limited by the pad height
    short = T.ToolSpec("x", "jaws", 0.1, 0.5, stroke_mm=80, pad_size=(0.02, 0.006, 0.01))
    assert T.jaw_grip_depth(0.008, short) == pytest.approx(0.003)
    assert T.jaw_carry_offset(0.008, short) == pytest.approx(0.005)


def test_pick_yaw_candidates():
    assert T.pick_yaw_candidates(30.0, T.CUP30) == (30.0, 120.0, -60.0)
    assert T.pick_yaw_candidates(30.0, T.FINGERS) == (120.0, -60.0)
    assert T.pick_yaw_candidates(30.0, T.BIO) == (120.0, -60.0)


def test_friction_capacity_against_a_phone():
    # the heaviest catalogue phone is 0.199 kg (2.0 N); the fast transit adds 0.25 g
    assert T.friction_capacity_n(T.FINGERS) == pytest.approx(50.0)
    assert T.friction_capacity_n(T.BIO) == pytest.approx(22.0)
    assert T.friction_capacity_n(T.BIO) > 0.199 * 9.81 * 1.25 * 3


def test_pulses_cover_the_sdk_range():
    assert T.FINGERS.open_pulses == 840.0 and T.FINGERS.closed_pulses == 0.0
    assert T.BIO.open_pulses == 830.0 and T.BIO.closed_pulses == 40.0
    assert T.FINGERS.open_pulses <= 850 and T.BIO.open_pulses <= 850


# ----- the loop on the fake arm with a jaw tool ----------------------------------
def ready_fake(tool=None, stop_pulses=None):
    arm = FakeArm()
    arm.connect(); arm.motion_enable(True); arm.set_mode(0); arm.set_state(0)
    arm.object_under_cup = True
    if tool is not None:
        arm.tool = tool
    arm.jaw_stop_pulses = stop_pulses
    return arm


def names(arm):
    return [c[0] for c in arm.calls]


def test_tool_of_defaults_to_the_cup():
    assert tool_of(FakeArm()) is T.CUP30
    a = FakeArm(); a.tool = T.BIO
    assert tool_of(a) is T.BIO
    a.tool = "bio"
    assert tool_of(a) is T.CUP30


def test_fingers_pick_on_fake_arm_opens_closes_and_reads_the_width():
    arm = ready_fake(T.FINGERS, stop_pulses=720)              # a 72 mm phone stops the close
    det = Detection("/World/phones/p0", "galaxy_s5", 0.5, -0.2, 0.0081, 0.00405, 30.0, True, length=0.142, width=0.0725, thickness=0.0081)
    zone = G.legacy_pad_layout()["samsung"]
    res = pick_and_place(arm, det, zone, 0.0, SortSettings())
    assert res.ok, res.note
    n = names(arm)
    assert n.count("set_vacuum_gripper") == 0
    grip_calls = [kw for name, kw in arm.calls if name == "set_gripper_position"]
    assert grip_calls[0]["pos"] == pytest.approx(785.0)        # 72.5 + 2 x 3 mm open
    assert grip_calls[1]["pos"] == 0.0                         # close until stopped
    assert grip_calls[-1]["pos"] == pytest.approx(785.0)       # release by opening
    # the descend went to the jaw height, not the cup's 2 mm above the face
    descends = [kw for name, kw in arm.calls if name == "set_position" and kw["z"] is not None and kw["z"] < 50]
    assert descends[0]["z"] == pytest.approx(T.jaw_approach_z(0.0081, 0.0081, T.FINGERS) * 1000)
    # jaws across the width: tool yaw a quarter turn from the phone's
    assert descends[0]["yaw"] == pytest.approx(120.0)
    # set-down: the phone's bottom at the clearance above the pad (carry offset 1 mm)
    assert descends[1]["z"] == pytest.approx((0.004 + T.jaw_carry_offset(0.0081, T.FINGERS)) * 1000)


def test_fingers_close_on_nothing_is_a_failed_grip_with_a_retry():
    arm = ready_fake(T.FINGERS, stop_pulses=None)
    det = Detection("/World/phones/p0", "pixel", 0.5, 0.0, 0.0085, 0.00425, 0.0, True, width=0.0695, thickness=0.0085)
    res = pick_and_place(arm, det, G.legacy_pad_layout()["google"], 0.0, SortSettings())
    assert not res.ok and "no grip" in res.note and str(CODE_NO_OBJECT) in res.note
    closes = [kw for name, kw in arm.calls if name == "set_gripper_position" and kw["pos"] == 0.0]
    assert len(closes) == 2                                    # one retry a little lower
    assert names(arm).count("set_position") >= 4


def test_fingers_refuse_a_phone_wider_than_the_stroke():
    arm = ready_fake(T.FINGERS, stop_pulses=820)
    det = Detection("/World/phones/p0", "cased", 0.5, 0.0, 0.0098, 0.0049, 0.0, True, width=0.082, thickness=0.0098)
    res = pick_and_place(arm, det, G.legacy_pad_layout()["other"], 0.0, SortSettings())
    assert not res.ok and "wider than" in res.note
    assert "set_gripper_position" not in names(arm)


def test_bio_pick_uses_its_own_range_and_a_stack():
    arm = ready_fake(T.BIO, stop_pulses=586)
    det = Detection("/World/phones/p0", "iphone_4", 0.5, 0.0, 0.0093, 0.00465, 90.0, False, length=0.1152, width=0.0586, thickness=0.0093)
    res = pick_and_place(arm, det, G.legacy_pad_layout()["apple"], 2 * 0.0093, SortSettings())
    assert res.ok, res.note
    grip_calls = [kw for name, kw in arm.calls if name == "set_gripper_position"]
    assert grip_calls[0]["pos"] == pytest.approx(646.0) and grip_calls[1]["pos"] == 40.0
    descends = [kw for name, kw in arm.calls if name == "set_position" and kw["z"] is not None and kw["z"] < 50]
    assert descends[1]["z"] == pytest.approx((2 * 0.0093 + 0.004 + T.jaw_carry_offset(0.0093, T.BIO)) * 1000)


def test_cup_path_is_unchanged_with_an_explicit_cup30():
    plain, explicit = ready_fake(), ready_fake(T.CUP30)
    det = Detection("/World/phones/p0", "bravo", 0.5, -0.2, 0.008, 0.004, 30.0, True)
    zone = G.drop_zones()["bravo"]
    r1 = pick_and_place(plain, det, zone, 0.0, SortSettings())
    r2 = pick_and_place(explicit, det, zone, 0.0, SortSettings())
    assert r1.ok and r2.ok
    assert [c for c in plain.calls if c[0] != "connect"] == [c for c in explicit.calls if c[0] != "connect"]


def test_stiff_cup_tilt_seal_on_the_cup_specs():
    """issue #21: the cup specs carry the stiff cup's tilt limit (A 4.8, B 10.4 deg, estimates until the bench)."""
    from cell import tilt_pick as TP
    for spec in (T.CUP30, T.VACUUM5, T.VACUUM5_DP15, T.cup_spec()):
        assert T.has_tilt_limit(spec)
        assert spec.seal_full_deg == pytest.approx(4.76, abs=0.01) and spec.seal_none_deg == pytest.approx(10.39, abs=0.01)
        assert T.seal_fraction(spec, 0.0) == 1.0 and T.seal_fraction(spec, 4.7) == 1.0
        assert T.seal_fraction(spec, 10.4) == 0.0 and T.seal_fraction(spec, 30.0) == 0.0
        assert T.seal_fraction(spec, 7.6) == pytest.approx(TP.seal_fraction(7.6))
    assert not T.has_tilt_limit(T.FINGERS) and T.seal_fraction(T.FINGERS, 40.0) == 1.0
    import dataclasses
    loose = dataclasses.replace(T.CUP30, seal_full_deg=None, seal_none_deg=None)     # the one-line way back to the any-tilt seal
    assert T.seal_fraction(loose, 40.0) == 1.0
    bellows = dataclasses.replace(T.CUP30, seal_full_deg=10.0, seal_none_deg=20.0)   # the bench's numbers replace A and B
    assert T.seal_fraction(bellows, 9.0) == 1.0 and 0.0 < T.seal_fraction(bellows, 15.0) < 1.0


# ----- finger spacing per phone width (issue #167) -----------------------------------------------
def test_side_clearance_against_the_error_budget_and_the_strokes():
    rss, linear = T.clearance_budget_mm()
    assert 3.0 < rss < 3.5 and linear == pytest.approx(4.2)       # 3 mm covers 1.4 sigma of the budget, not the worst case
    lo, hi = T.CATALOGUE_WIDTH_MM
    for spec in (T.FINGERS, T.BIO):
        assert spec.side_clearance_mm == 3.0                      # unchanged default (owner)
        assert T.jaw_fits(hi / 1000.0, spec)                      # the widest catalogue phone fits with 3 mm a side
        assert not T.jaw_fits(hi / 1000.0, spec, clearance_mm=4.0)  # 4 mm a side would not, in either stroke
    # the most clearance the stroke allows on the widest phone: 3.95 mm (G2), 3.45 mm (BIO reversed)
    assert (T.FINGERS.stroke_mm - hi) / 2 == pytest.approx(3.95) and (T.BIO.stroke_mm - hi) / 2 == pytest.approx(3.45)


def test_jaw_pick_width_prefers_the_wrist_inside_the_window():
    assert T.jaw_pick_width(0.0700, 0.0712) == (0.0712, "wrist")
    assert T.jaw_pick_width(0.0700, 0.0312) == (0.0700, "overhead")          # a face clipped by the tool's shadow
    assert T.jaw_pick_width(0.0700, 0.1400) == (0.0700, "overhead")          # merged with a neighbour
    assert T.jaw_pick_width(0.0700, 0.0712, wrist_ok=False) == (0.0700, "overhead")
    assert T.jaw_pick_width(0.0700, None) == (0.0700, "overhead")
    assert T.jaw_pick_width(0.0700, float("nan")) == (0.0700, "overhead")


def test_jaw_width_check_reads_nothing_extra_and_narrow():
    assert T.jaw_width_check(2.0, 0.070, T.FINGERS) == "nothing"
    assert T.jaw_width_check(70.4, 0.070, T.FINGERS) == "ok"
    assert T.jaw_width_check(83.0, 0.070, T.FINGERS) == "extra"               # two phones, or a phone and something else
    assert T.jaw_width_check(55.0, 0.070, T.FINGERS) == "narrow"
    assert T.jaw_width_check(63.0, 0.070, T.BIO) == "ok"                      # the BIO's 4 mm compliance squeezes in


def test_bio_mount_for_the_catalogue_lot_is_reversed():
    lo, hi = T.CATALOGUE_WIDTH_MM
    m = T.bio_mount_for_lot(lo / 1000, hi / 1000, T.BIO)
    assert m.mount == "reversed"
    rev = next(r for r in m.rows if r.mount == "reversed")
    dft = next(r for r in m.rows if r.mount == "default")
    assert rev.ok and rev.open_margin_mm == pytest.approx(0.9) and rev.close_margin_mm == pytest.approx(50.6)
    assert not dft.ok and dft.close_margin_mm == pytest.approx(-16.4)     # 71 mm closed cannot squeeze a 58.6 mm phone


def test_bio_mount_for_cased_lots():
    m = T.bio_mount_for_lot(0.075, 0.090, T.BIO)                             # cased phones, all over 75 mm
    assert m.mount == "default"
    split = T.bio_mount_for_lot(0.062, 0.082, T.BIO)                         # bare and cased mixed: neither mounting
    assert split.mount is None and "split the lot" in split.note and "77" in split.note and "75" in split.note
    d = T.spec_with_mount(T.BIO, "default")
    assert (d.min_opening_mm, d.stroke_mm, d.mount) == (71.0, 150.0, "default")
    assert T.BIO.mount == "reversed" and (T.BIO.min_opening_mm, T.BIO.stroke_mm) == (4.0, 83.0)
    with pytest.raises(ValueError):
        T.spec_with_mount(T.FINGERS, "reversed")
    one = T.bio_mount_for_lot(0.0586, 0.0761, T.FINGERS)                     # a fixed-range tool: one row
    assert one.mount == "fixed" and len(one.rows) == 1


# ----- the jaw path with the pre-check and the wrist width (issue #167) ---------------------------------
def _jaw_det(**kw):
    d = Detection("/World/phones/p0", "galaxy_s5", 0.5, -0.2, 0.0081, 0.00405, 30.0, True, length=0.142, width=0.0725, thickness=0.0081)
    for k, v in kw.items():
        setattr(d, k, v)
    return d


def test_jaw_precheck_refusal_skips_before_any_jaw_or_descent():
    from cell import jaw_check as J
    arm = ready_fake(T.FINGERS, stop_pulses=720)
    seen = []

    def hook(det, tool, width_m, unseen):
        seen.append((tool.name, round(width_m, 4), unseen))
        side = J.SideAccess(1, 120, 40, 2.0, 7.0, True, True)
        return J.JawAccess(False, "edge +1 blocked: 40 points", "edge", (side, J.SideAccess(-1, 90, 0, float("inf"), 0.0, True, False)),
                           0, 0.001, (30.0, 1.5, 15.0))
    s = SortSettings(); s.jaw_access_hook = hook
    res = pick_and_place(arm, _jaw_det(), G.legacy_pad_layout()["samsung"], 0.0, s)
    assert res.skipped and not res.ok and res.jaw_refused == "edge" and "jaw refused: edge +1 blocked" in res.note
    assert seen == [("fingers", 0.0725, "allow")]
    assert "set_gripper_position" not in names(arm)                       # the jaws never moved
    assert not [kw for name, kw in arm.calls if name == "set_position" and kw["z"] is not None and kw["z"] < 50]
    assert res.jaw["access"]["kind"] == "edge" and res.jaw["access"]["sides"][0]["block"] == 40


def test_jaw_precheck_off_or_no_cloud_goes_ahead():
    for setting, reply in ((False, "refuse"), (True, None)):
        arm = ready_fake(T.FINGERS, stop_pulses=720)
        s = SortSettings(); s.jaw_precheck = setting
        s.jaw_access_hook = lambda *a: (_ for _ in ()).throw(AssertionError("called")) if not setting else reply
        res = pick_and_place(arm, _jaw_det(), G.legacy_pad_layout()["samsung"], 0.0, s)
        assert res.ok, res.note
        assert not res.jaw_refused


def test_jaw_opens_for_the_wrist_width_when_it_saw_the_face():
    arm = ready_fake(T.FINGERS, stop_pulses=712)
    res = pick_and_place(arm, _jaw_det(wrist_seen=True, wrist_width=0.0712), G.legacy_pad_layout()["samsung"], 0.0, SortSettings())
    assert res.ok, res.note
    grip_calls = [kw for name, kw in arm.calls if name == "set_gripper_position"]
    assert grip_calls[0]["pos"] == pytest.approx(772.0)                    # 71.2 + 2 x 3 mm, not the overhead's 72.5
    assert res.jaw["width_source"] == "wrist" and res.jaw["overhead_width_mm"] == 72.5 and res.jaw["read_check"] == "ok"
    arm = ready_fake(T.FINGERS, stop_pulses=720)
    res = pick_and_place(arm, _jaw_det(wrist_seen=True, wrist_width=0.031), G.legacy_pad_layout()["samsung"], 0.0, SortSettings())
    assert res.jaw["width_source"] == "overhead" and res.jaw["width_mm"] == 72.5      # a clipped face falls back


def test_jaw_close_reading_too_wide_is_logged_as_extra():
    arm = ready_fake(T.FINGERS, stop_pulses=830)                          # 83 mm read on a 72.5 mm phone
    lines = []
    res = pick_and_place(arm, _jaw_det(), G.legacy_pad_layout()["samsung"], 0.0, SortSettings(), log=lines.append)
    assert res.jaw["read_check"] == "extra" and res.jaw["read_mm"] == 83.0
    assert any("jaw close: read 83.0 mm against 72.5 mm (overhead): extra" in l for l in lines)


def test_cup_path_never_calls_the_jaw_hook():
    arm = ready_fake()
    s = SortSettings(); s.jaw_access_hook = lambda *a: (_ for _ in ()).throw(AssertionError("called"))
    res = pick_and_place(arm, Detection("/World/phones/p0", "bravo", 0.5, -0.2, 0.008, 0.004, 30.0, True), G.drop_zones()["bravo"], 0.0, s)
    assert res.ok and res.jaw == {} and res.jaw_refused == ""


def test_sort_pile_holds_a_refused_phone_without_a_miss_and_stops():
    """A jaw refusal is a fact about the pile (like a covered phone): the phone is held until the pile changes, never
    counted as a miss; with nothing else to pick the loop ends instead of retrying it."""
    from cell import jaw_check as J
    from cell.perception import Perception
    from cell.sorting import sort_pile

    class One(Perception):
        def __init__(self, dets):
            self.dets = dets

        def find_phones(self):
            return self.dets

    arm = ready_fake(T.FINGERS, stop_pulses=720)
    calls = []

    def refuse(det, tool, width_m, unseen):
        calls.append(det.path)
        s_ = J.SideAccess(1, 100, 30, 1.0, 8.0, True, True)
        return J.JawAccess(False, "edge +1 blocked", "edge", (s_,), 0, 0.001, (30.0, 1.5, 15.0))
    s = SortSettings(max_picks=6); s.jaw_access_hook = refuse
    zones = G.legacy_pad_layout()
    res = sort_pile(arm, One([_jaw_det(x=0.45, y=0.10)]), zones, s, log=lambda m: None, zone_of=lambda d: "samsung", stacks={})
    assert len(calls) == 1 and len(res) == 1
    assert res[0].skipped and res[0].jaw_refused == "edge" and not res[0].ok
    assert "set_gripper_position" not in names(arm)


def test_jaw_precheck_hook_gets_the_pick_yaw_when_it_asks_for_it():
    """issue #167: an asymmetric tool (the real BIO) needs the tool yaw to place its body; a hook taking tool_yaw gets it."""
    arm = ready_fake(T.FINGERS, stop_pulses=720)
    got = []

    def hook(det, tool, width_m, unseen, tool_yaw=None):
        got.append(tool_yaw)
        return None
    s = SortSettings(); s.jaw_access_hook = hook
    res = pick_and_place(arm, _jaw_det(), G.legacy_pad_layout()["samsung"], 0.0, s)
    assert res.ok and got == [pytest.approx(120.0)]                      # the phone's 30 deg plus a quarter turn
