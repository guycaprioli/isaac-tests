"""The triggered pre-scan (cell.prescan_plan): the plan, the cheap check on the overhead frame and each trigger, on
synthetic D435 frames (a straight-down camera 1.64 m over the pile, cell.depth_noise at its D435 profile). No Isaac."""
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cell import prescan_plan as PP  # noqa: E402
from cell.depth_noise import realsense_like  # noqa: E402
from cell.perception import Detection  # noqa: E402
from cell.sorting import PRESCAN_MODES, SortSettings, prescan_mode  # noqa: E402

CENTRE = (0.0, 0.457)
CAM_Z = 1.64
W, H = 1280, 720
F = (W / 2) / math.tan(math.radians(69.4) / 2)     # the D435's colour field of view at 1280 x 720


class DownModel:
    """cell.perception_vision.CameraModel's pixels_to_world for a straight-down camera over the pile centre."""

    def pixels_to_world(self, u, v, d):
        u, v, d = (np.asarray(a, dtype=float) for a in (u, v, d))
        return np.stack([CENTRE[0] + (u - (W - 1) / 2) * d / F, CENTRE[1] - (v - (H - 1) / 2) * d / F, CAM_Z - d], axis=-1)


MODEL = DownModel()
_V, _U = np.mgrid[0:H, 0:W]


def phone(name, x, y, yaw, top, length=0.15, width=0.07):
    return {"name": name, "x": x, "y": y, "yaw": yaw, "top": top, "length": length, "width": width}


def render(phones):
    """Exact depth of a pile of flat boxes (each phone's top at its own height; the highest wins where they overlap)."""
    def height(x, y):
        z = np.zeros_like(x)
        for p in phones:
            inside = PP.footprint_mask(x, y, p["x"], p["y"], p["yaw"], p["length"] / 2, p["width"] / 2)
            z = np.where(inside, np.maximum(z, p["top"]), z)
        return z
    d = np.full((H, W), CAM_Z)
    for _ in range(3):
        w = MODEL.pixels_to_world(_U, _V, d)
        d = CAM_Z - height(w[..., 0], w[..., 1])
    return d


def noisy(phones, seed):
    return realsense_like(render(phones), "D435", np.random.default_rng(seed))


def capture(phones, seed):
    return (None, noisy(phones, seed), MODEL, "cam1")


def det_of(p, path=None, yaw=None, dx=0.0):
    return Detection(path or p["name"], "alpha", p["x"] + dx, p["y"], p["top"], p["top"] - 0.004, p["yaw"] if yaw is None else yaw, True,
                     length=p["length"], width=p["width"])


# A small mound: a free phone on top of a stack (top 24 mm), two on the table, one half under another.
PILE = [phone("a", 0.00, 0.457, 0, 0.008), phone("b", 0.02, 0.462, 20, 0.016), phone("top", 0.03, 0.47, 40, 0.024),
        phone("c", -0.12, 0.40, 80, 0.008), phone("d", 0.12, 0.38, 10, 0.008), phone("e", -0.08, 0.55, 120, 0.008),
        phone("f", -0.03, 0.57, 100, 0.016)]
BY = {p["name"]: p for p in PILE}


class Scanner:
    """Stands in for cell.topness.WristPrescan: counts full and local scans, 7.5 s or 2.5 s of arm time each."""

    def __init__(self):
        self.calls, self.per_round, self.sim_s, self.rounds = [], [], 0.0, 0

    def __call__(self, reason="every_round"):
        self.calls.append(("full", reason, None))
        self._book(7.5)

    def local(self, x, y, reason="local"):
        self.calls.append(("local", reason, (x, y)))
        self._book(2.5)

    def _book(self, s):
        self.rounds += 1
        self.sim_s += s
        self.per_round.append({"sim_s": s})


def planner(**over):
    s = SortSettings(prescan_mode="triggered", **over)
    lines = []
    tp = PP.TriggeredPrescan(Scanner(), s, CENTRE, log=lines.append)
    return tp, lines


def fresh_plan(tp, dets, cap):
    tp.start_round()
    first = tp.choose(dets, dets, cap)
    return first


def ok_result(**kw):
    base = dict(ok=True, note="", skipped=False, dropped=False, unit_trip=False, unit_reason="", drop_segment="")
    base.update(kw)
    return SimpleNamespace(**base)


# --- the mode ---------------------------------------------------------------------------------------------------------
def test_prescan_mode_follows_the_old_boolean_and_the_new_field():
    assert prescan_mode(SortSettings()) == "off"
    assert prescan_mode(SortSettings(prescan=True)) == "every_round"
    assert prescan_mode(SortSettings(prescan=True, prescan_mode="triggered")) == "triggered"
    assert prescan_mode(SortSettings(prescan=True, prescan_mode="off")) == "off"
    assert set(PRESCAN_MODES) == {"off", "every_round", "triggered"}
    with pytest.raises(ValueError):
        prescan_mode(SortSettings(prescan_mode="sometimes"))


# --- the noise the thresholds are set from ----------------------------------------------------------------------------
def test_d435_noise_on_a_still_pile_stays_inside_every_threshold():
    """Twelve pairs of frames of the same pile: the patch means, the 40 mm cells and the top move by noise alone; none
    of it may trip a check. Also pins the numbers the thresholds were set from (patch std about 3 mm, cell about 6 mm)."""
    s = SortSettings()
    exact = render(PILE)
    dh, cells, tops = [], [], []
    for k in range(12):
        f1 = PP.HeightFrame(realsense_like(exact, "D435", np.random.default_rng(100 + 2 * k)), MODEL, CENTRE)
        f2 = PP.HeightFrame(realsense_like(exact, "D435", np.random.default_rng(101 + 2 * k)), MODEL, CENTRE)
        p = BY["c"]
        dh.append(f2.patch_mean(p["x"], p["y"], p["yaw"], p["length"], p["width"]) - f1.patch_mean(p["x"], p["y"], p["yaw"], p["length"], p["width"]))
        ok = f1.in_region & np.isfinite(f1.cells) & np.isfinite(f2.cells)
        cells.append((f2.cells - f1.cells)[ok])
        tops.append(np.nanmax(np.where(ok, f2.cells, np.nan)) - np.nanmax(np.where(ok, f1.cells, np.nan)))
    dh, cells, tops = np.array(dh) * 1000, np.concatenate(cells) * 1000, np.array(tops) * 1000
    assert 1.0 < dh.std() < 5.0 and np.abs(dh).max() < s.plan_height_tol_mm
    assert 3.0 < cells.std() < 8.0
    per_frame = (np.abs(cells) > s.plan_cell_change_mm).mean() * np.pi * 0.25 ** 2 / 0.04 ** 2     # changed cells per frame by noise
    assert per_frame * 0.0016 < s.plan_area_m2 / 3
    assert np.abs(tops).max() < s.plan_top_tol_mm


def test_still_pile_after_a_pick_raises_no_trigger():
    tp, lines = planner()
    dets = [det_of(BY[n]) for n in ("top", "d", "c", "e")]
    first = fresh_plan(tp, dets, capture(PILE, 1))
    assert first.path == "top" and tp.scans == 1 and tp.triggers["initial"] == 1
    tp.after_pick(first, ok_result())                                    # the top phone left: its footprint is masked
    after = [p for p in PILE if p["name"] != "top"]
    nxt = tp.choose(dets[1:], dets[1:], capture(after, 2))
    assert nxt is not None and nxt.path == "d" and tp.pending is None, lines
    tp.after_pick(nxt, ok_result())
    after = [p for p in after if p["name"] != "d"]
    assert tp.choose(dets[2:], dets[2:], capture(after, 3)).path == "c" and tp.scans == 1


# --- the plan ---------------------------------------------------------------------------------------------------------
def test_plan_keeps_the_ranking_free_first_then_the_flagged():
    s = SortSettings(prescan_mode="triggered")
    dets = [det_of(BY[n]) for n in ("top", "f", "d", "c")]
    flagged = {id(dets[1])}
    tp = PP.TriggeredPrescan(Scanner(), s, CENTRE, log=lambda m: None, flagged=lambda d: id(d) in flagged)
    fresh_plan(tp, dets, capture(PILE, 4))
    assert [round(e.x, 2) for e in tp.plan] == [0.03, 0.12, -0.12, -0.03]   # f (flagged) goes last
    assert [e.flagged for e in tp.plan] == [False, False, False, True]
    assert tp.plan[0].h0 == pytest.approx(0.024, abs=0.006)              # the expected top from the overhead patch
    everything = PP.TriggeredPrescan(Scanner(), s, CENTRE, log=lambda m: None, flagged=lambda d: True)
    fresh_plan(everything, dets, capture(PILE, 4))
    assert len(everything.plan) == 4 and not any(e.flagged for e in everything.plan)   # all flagged: the ranking as it is


def _cloud(scene):
    """A wrist-like cloud (3 mm grid, exact heights) of a list of phones, phones over the table only."""
    g = np.arange(-0.2, 0.2, 0.003)
    X, Y = np.meshgrid(CENTRE[0] + g, CENTRE[1] + g)
    Z = np.zeros_like(X)
    for p in scene:
        Z = np.where(PP.footprint_mask(X, Y, p["x"], p["y"], p["yaw"], p["length"] / 2, p["width"] / 2), np.maximum(Z, p["top"]), Z)
    keep = Z > 0.003
    return np.c_[X[keep], Y[keep], Z[keep]]


def test_a_flagged_entry_is_freed_when_the_phone_on_it_is_picked():
    under = phone("under", 0.0, 0.457, 0, 0.008)
    over = phone("over", 0.07, 0.457, 0, 0.017)                          # lies over the right half of `under`
    side = phone("side", -0.05, 0.60, 90, 0.008)
    scanner = Scanner()
    scanner.pts = _cloud([under, over, side])
    dets = [det_of(over), det_of(side), det_of(under)]
    lines = []
    tp = PP.TriggeredPrescan(scanner, SortSettings(prescan_mode="triggered"), CENTRE, log=lines.append,
                             flagged=lambda d: d.path == "under")
    first = fresh_plan(tp, dets, None)
    assert first.path == "over" and [e.flagged for e in tp.plan] == [False, False, True]
    tp.after_pick(det_of(side), ok_result())                             # a pick elsewhere frees nothing
    tp.current = None
    tp.plan[0].consumed = False
    assert tp.choose(dets, dets, None).path == "over"
    tp.after_pick(first, ok_result())                                    # `over` leaves: its face leaves the cloud
    assert tp.choose([dets[2]], [dets[2]], None).path == "under"
    assert tp.uncovered == 1 and any("freed by a pick" in l for l in lines)
    assert tp.pending is None and tp.scans == 1


def test_a_phone_the_loop_filtered_out_is_skipped_not_a_trigger():
    tp, _ = planner()
    dets = [det_of(BY[n]) for n in ("top", "d", "c")]
    first = fresh_plan(tp, dets, capture(PILE, 5))
    tp.after_pick(first, ok_result())
    after = [p for p in PILE if p["name"] != "top"]
    order = [dets[2]]                                                   # d is held by the loop's ledger: offered, not in the order
    assert tp.choose(order, dets[1:], capture(after, 6)).path == "c" and tp.pending is None


def test_an_undetected_but_unchanged_phone_is_passed_over_this_round():
    tp, _ = planner()
    dets = [det_of(BY[n]) for n in ("top", "d", "c")]
    first = fresh_plan(tp, dets, capture(PILE, 7))
    tp.after_pick(first, ok_result())
    after = [p for p in PILE if p["name"] != "top"]
    seen = [dets[2]]                                                    # the detector missed d this frame; its patch is unchanged
    assert tp.choose(seen, seen, capture(after, 8)).path == "c" and tp.pending is None
    assert not tp.plan[1].consumed                                      # d stays in the plan


# --- the cheap check's triggers ---------------------------------------------------------------------------------------
def test_target_changed_when_a_phone_lands_on_the_target():
    tp, lines = planner()
    dets = [det_of(BY[n]) for n in ("top", "d", "c")]
    first = fresh_plan(tp, dets, capture(PILE, 9))
    tp.after_pick(first, ok_result())
    d = BY["d"]
    landed = [p for p in PILE if p["name"] != "top"] + [phone("new", d["x"] + 0.005, d["y"], d["yaw"] + 5, 0.028)]   # two phones (20 mm) on d
    assert tp.choose(dets[1:], dets[1:], capture(landed, 10)) is None
    assert tp.pending == ("target_changed", (pytest.approx(d["x"]), pytest.approx(d["y"])))       # local, at the target
    tp.start_round()
    assert tp.scanner.calls[-1][0] == "local" and tp.local_scans == 1 and tp.triggers["target_changed"] == 1


def test_how_often_the_patch_check_sees_one_phone_land_on_the_target():
    """Ten frame pairs each: a 12 mm phone landing on the target is seen in most (30 pairs gave 26 of 30, an 8 mm one
    17 of 30); the still target never trips. The D435 ripple sets this, not the tolerance alone."""
    tol = SortSettings().plan_height_tol_mm / 1000
    d = BY["d"]
    ex0 = render(PILE)
    ex1 = render(PILE + [phone("new", d["x"] + 0.005, d["y"], d["yaw"] + 5, 0.020)])
    caught = still = 0
    for k in range(10):
        f0 = PP.HeightFrame(realsense_like(ex0, "D435", np.random.default_rng(1000 + k)), MODEL, CENTRE)
        f1 = PP.HeightFrame(realsense_like(ex1, "D435", np.random.default_rng(2000 + k)), MODEL, CENTRE)
        f2 = PP.HeightFrame(realsense_like(ex0, "D435", np.random.default_rng(3000 + k)), MODEL, CENTRE)
        h0 = f0.patch_mean(d["x"], d["y"], d["yaw"], d["length"], d["width"])
        caught += abs(f1.patch_mean(d["x"], d["y"], d["yaw"], d["length"], d["width"]) - h0) > tol
        still += abs(f2.patch_mean(d["x"], d["y"], d["yaw"], d["length"], d["width"]) - h0) > tol
    assert caught >= 7 and still == 0


def test_target_changed_when_the_target_box_turned():
    tp, lines = planner()
    dets = [det_of(BY[n]) for n in ("top", "d", "c")]
    first = fresh_plan(tp, dets, capture(PILE, 11))
    tp.after_pick(first, ok_result())
    after = [p for p in PILE if p["name"] != "top"]
    turned = [det_of(BY["d"], yaw=BY["d"]["yaw"] + 35), dets[2]]
    assert tp.choose(turned, turned, capture(after, 12)) is None and tp.pending[0] == "target_changed"
    assert "turned 35 deg" in lines[-1]


def test_target_gone_from_the_detections_and_its_patch_changed():
    tp, _ = planner()
    dets = [det_of(BY[n]) for n in ("top", "f", "c")]
    first = fresh_plan(tp, dets, capture(PILE, 13))
    tp.after_pick(first, ok_result())
    gone = [p for p in PILE if p["name"] not in ("top", "f")]            # f (a 16 mm stack) slid away
    assert tp.choose([dets[2]], [dets[2]], capture(gone, 14)) is None and tp.pending[0] == "target_changed"


def test_an_undetected_thin_target_is_never_picked_blind():
    """d (8 mm) slid away: its patch drop is at the edge of what the D435 sees; either the check fires or the plan passes
    over d to the next entry, but nothing is aimed at d's old place."""
    tp, _ = planner()
    dets = [det_of(BY[n]) for n in ("top", "d", "c")]
    first = fresh_plan(tp, dets, capture(PILE, 13))
    tp.after_pick(first, ok_result())
    gone = [p for p in PILE if p["name"] not in ("top", "d")]
    pick = tp.choose([dets[2]], [dets[2]], capture(gone, 14))
    assert (pick is None and tp.pending[0] == "target_changed") or pick.path == "c"


def test_top_moved_when_a_phone_lands_on_the_highest_stack():
    tp, _ = planner()
    dets = [det_of(BY[n]) for n in ("d", "c", "e")]                     # plan the table phones; the stack stays
    first = fresh_plan(tp, dets, capture(PILE, 15))
    tp.after_pick(first, ok_result())
    t = BY["top"]
    taller = [p for p in PILE if p["name"] != "d"] + [phone("new", t["x"], t["y"], t["yaw"], 0.036)]   # 12 mm more on the top
    assert tp.choose(dets[1:], dets[1:], capture(taller, 16)) is None
    reason, at = tp.pending
    assert reason == "top_moved" and at is not None                      # the top stayed in one place: a local rescan there
    assert math.hypot(at[0] - t["x"], at[1] - t["y"]) < 0.06


def test_area_changed_when_the_pile_slumps_is_a_full_rescan():
    tp, _ = planner()
    dets = [det_of(BY[n]) for n in ("d", "c", "e")]
    first = fresh_plan(tp, dets, capture(PILE, 17))
    tp.after_pick(first, ok_result())
    # the stack falls over and its phones end up as a new three-high heap 0.2 m away
    slumped = [p for p in PILE if p["name"] not in ("a", "b", "top", "d")] + [
        phone(f"s{i}", -0.15 + 0.01 * i, 0.38, 30 * i, 0.008 * (i + 1)) for i in range(3)]
    assert tp.choose(dets[1:], dets[1:], capture(slumped, 18)) is None
    assert tp.pending == ("area_changed", None)
    assert tp.last_check.area_m2 >= SortSettings().plan_area_m2


def test_area_change_in_one_place_is_a_local_rescan():
    tp, _ = planner()
    dets = [det_of(BY[n]) for n in ("c", "e")]
    first = fresh_plan(tp, dets, capture(PILE, 19))
    tp.after_pick(first, ok_result())
    # phones slide onto one spot by d: two little stacks side by side, 24 and 32 mm tall
    d = BY["d"]
    heap = [p for p in PILE if p["name"] != "c"] + [phone("h0", d["x"], d["y"], d["yaw"], 0.032),
                                                   phone("h1", d["x"] - 0.01, d["y"] + 0.07, d["yaw"] + 10, 0.024)]
    assert tp.choose(dets[1:], dets[1:], capture(heap, 20)) is None
    reason, at = tp.pending
    assert reason == "area_changed" and at is not None and math.hypot(at[0] - d["x"], at[1] - d["y"]) < 0.08


# --- the pick outcomes ------------------------------------------------------------------------------------------------
def _after_first(tp, res, seed=21):
    dets = [det_of(BY[n]) for n in ("top", "d", "c")]
    first = fresh_plan(tp, dets, capture(PILE, seed))
    tp.after_pick(first, res)
    return dets


def test_pick_failed_is_a_local_rescan_at_the_pick():
    tp, _ = planner()
    _after_first(tp, ok_result(ok=False, note="no grip"))
    assert tp.pending == ("pick_failed", (pytest.approx(BY["top"]["x"]), pytest.approx(BY["top"]["y"])))
    assert tp.fresh_failures == 1 and tp.plan_failures == 0


def test_nothing_at_the_hover_is_a_failed_pick_but_covered_is_not_a_trigger():
    tp, _ = planner()
    _after_first(tp, ok_result(ok=False, skipped=True, note="nothing seen at the hover (2 looks)"))
    assert tp.pending[0] == "pick_failed"
    tp2, lines = planner()
    dets = _after_first(tp2, ok_result(ok=False, skipped=True, note="covered (wrist view at the hover)"))
    assert tp2.pending is None and tp2.covered_skips == {"fresh": 1, "older": 0} and "no rescan" in lines[-1]
    nxt = tp2.choose(dets[1:], dets[1:], capture(PILE, 31))            # the pile did not change: the plan goes on
    assert nxt.path == "d" and tp2.pending is None


def test_a_preferred_neighbour_is_taken_before_the_plan_order():
    s = SortSettings(prescan_mode="triggered")
    dets = [det_of(BY[n]) for n in ("top", "d", "c")]
    tp = PP.TriggeredPrescan(Scanner(), s, CENTRE, log=lambda m: None, preferred=lambda d: d.path == "c")
    first = fresh_plan(tp, dets, capture(PILE, 32))
    tp.after_pick(first, ok_result(ok=False, skipped=True, note="covered (wrist view at the hover)"))
    assert tp.choose(dets[1:], dets[1:], capture(PILE, 33)).path == "c"


def test_unit_refused_and_dropped_are_full_rescans():
    tp, _ = planner()
    _after_first(tp, ok_result(ok=False, unit_trip=True, unit_reason="two faces"))
    assert tp.pending == ("unit_refused", None)
    tp2, _ = planner()
    _after_first(tp2, ok_result(ok=False, dropped=True, drop_segment="pad transit"))
    assert tp2.pending == ("dropped", None)


def test_landed_off_centre_still_left_the_pile():
    tp, _ = planner()
    _after_first(tp, ok_result(ok=False, note="landed 58 mm off the zone centre"))
    assert tp.pending is None and tp.mask.any()


def test_plan_exhausted_and_cap():
    tp, _ = planner()
    dets = [det_of(BY[n]) for n in ("top", "d")]
    first = fresh_plan(tp, dets, capture(PILE, 22))
    tp.after_pick(first, ok_result())
    tp.plan[1].consumed = True
    others = [det_of(BY["c"])]                                          # a phone the plan never had
    assert tp.choose(others, others, capture([p for p in PILE if p["name"] != "top"], 23)) is None
    assert tp.pending == ("plan_exhausted", None)
    capped, _ = planner(prescan_cap=1)
    dets = [det_of(BY[n]) for n in ("top", "d")]
    first = fresh_plan(capped, dets, capture(PILE, 24))
    capped.after_pick(first, ok_result())
    assert capped.choose(dets[1:], dets[1:], capture(PILE, 25)) is None and capped.pending == ("cap", None)


def test_no_trigger_before_the_first_pick_of_a_plan():
    tp, _ = planner()
    dets = [det_of(BY[n]) for n in ("top", "d")]
    fresh_plan(tp, dets, capture(PILE, 26))
    tp.current = None                                                   # the loop skipped the pick (no zone): no after_pick
    slumped = [phone("x", 0.1, 0.5, 0, 0.008)]
    assert tp.choose(dets, dets, capture(slumped, 27)) is not None and tp.pending is None


def test_stale_plan_event_when_a_later_plan_pick_fails_and_the_fresh_plan_ranks_another():
    tp, lines = planner()
    dets = [det_of(BY[n]) for n in ("top", "d", "c")]
    first = fresh_plan(tp, dets, capture(PILE, 28))
    tp.after_pick(first, ok_result())
    after = [p for p in PILE if p["name"] != "top"]
    nxt = tp.choose(dets[1:], dets[1:], capture(after, 29))
    tp.after_pick(nxt, ok_result(ok=False, note="no grip"))             # d, planned a scan ago, fails
    assert tp.plan_failures == 1 and tp.pending[0] == "pick_failed"
    tp.start_round()
    assert tp.choose([dets[2], dets[1]], [dets[2], dets[1]], capture(after, 30)).path == "c"   # the fresh scan ranks c first
    assert tp.stale_events == 1 and any("stale" in l for l in lines)


def test_summary_line_counts():
    tp, _ = planner()
    _after_first(tp, ok_result(ok=False, note="no grip"))
    tp.start_round()
    st = tp.stats(ok_picks=0)
    assert st["scans"] == 2 and st["local_scans"] == 1 and st["triggers"] == {"initial": 1, "pick_failed": 1}
    assert st["prescan_arm_s"] == pytest.approx(10.0)
    assert "2 scans (1 local)" in tp.summary(0)
    assert "every_round" in PP.every_round_summary(SimpleNamespace(rounds=4, sim_s=30.0), 4, 3)


# --- in the loop ------------------------------------------------------------------------------------------------------
from cell.arm_fake import FakeArm  # noqa: E402
from cell import geometry as G  # noqa: E402
from cell.perception import Perception  # noqa: E402
from cell.sorting import sort_pile  # noqa: E402


class PilePerception(Perception):
    """Phones in a list, the highest offered first; a phone is gone once the cup has released over a zone as many
    times as there are phones before it (the loop picks in list order). `fail_paths`: phones whose grip fails."""

    def __init__(self, dets, arm):
        self.dets, self.arm = dets, arm

    def releases(self):
        return sum(1 for c in self.arm.calls if (c.get("name") if isinstance(c, dict) else c[0]) == "set_vacuum_gripper"
                   and not (c.get("on") if isinstance(c, dict) else c[1].get("on")))

    def find_phones(self):
        return self.dets[self.releases():]

    def classify(self, det):
        return det.model


def _loop(mode, n=4):
    arm = FakeArm()
    arm.connect(); arm.motion_enable(True); arm.set_mode(0); arm.set_state(0)
    arm.object_under_cup = True
    dets = [Detection(f"p{i}", "alpha", CENTRE[0] + 0.05 * (i - 1.5), CENTRE[1], 0.008 * (n - i), 0.004, 0.0, True) for i in range(n)]
    scanner = Scanner()
    s = SortSettings(prescan=scanner, prescan_mode=mode)
    res = sort_pile(arm, PilePerception(dets, arm), G.drop_zones(), s, log=lambda m: None)
    return res, scanner


def test_sort_pile_triggered_scans_once_for_a_pile_that_holds_still():
    res, scanner = _loop("triggered")
    assert sum(r.ok for r in res) == 4 and scanner.rounds == 1 and res.prescan_planner.picks == 4


def test_sort_pile_every_round_and_off_unchanged():
    res, scanner = _loop("every_round")
    assert sum(r.ok for r in res) == 4 and scanner.rounds == 5 and res.prescan_planner is None   # the last round finds nothing
    res, scanner = _loop("off")
    assert sum(r.ok for r in res) == 4 and scanner.rounds == 0


def test_sort_pile_triggered_rescans_after_a_failed_grip():
    arm = FakeArm()
    arm.connect(); arm.motion_enable(True); arm.set_mode(0); arm.set_state(0)
    arm.object_under_cup = False                                        # every grip fails
    dets = [Detection(f"p{i}", "alpha", CENTRE[0] + 0.05 * i, CENTRE[1], 0.008, 0.004, 0.0, True) for i in range(2)]
    scanner = Scanner()
    s = SortSettings(prescan=scanner, prescan_mode="triggered", max_misses=1)
    res = sort_pile(arm, PilePerception(dets, arm), G.drop_zones(), s, log=lambda m: None)
    assert len(res) == 2 and not any(r.ok for r in res)
    assert [c[1] for c in scanner.calls] == ["initial", "pick_failed", "pick_failed"][:scanner.rounds]
    assert scanner.calls[1][0] == "local"
