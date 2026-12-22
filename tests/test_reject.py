"""The reject area (owner's decision of 2026-12-19): routing on the fake arm of a refused unit, a non-phone object gripped
with a sound hold and one without, the grid of flat set-downs, the clean-up's second try, and the accounting line."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from cell import geometry as G  # noqa: E402
from cell import unit_check as U  # noqa: E402
from cell import cleanup as CL  # noqa: E402
from cell.arm_fake import FakeArm  # noqa: E402
from cell.perception import Detection, Perception  # noqa: E402
from cell.sorting import SortSettings, sort_pile  # noqa: E402

ZONES = G.pad_layout()
REJECT = ZONES[G.REJECT_ZONE]


def ready():
    arm = FakeArm()
    arm.connect(); arm.motion_enable(True); arm.set_mode(0); arm.set_state(0)
    arm.object_under_cup = True
    return arm


class OneThing(Perception):
    """One detection in the pile at `start`; it lies wherever the cup last let go of it and is gone once on a zone."""
    def __init__(self, arm, start=G.PILE_CENTRE, n=1, strays=False):
        self.arm, self.start, self.n = arm, start, n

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
        for name, (zx, zy, _) in ZONES.items():
            if math.hypot(x - zx, y - zy) < (0.13 if name == G.REJECT_ZONE else 0.05):
                return []
        return [Detection("cam1:box0", None, x, y, 0.0158, 0.0079, 0.0, True, brand="apple", brand_confidence=0.99)]

    def classify(self, det):
        return det.brand


def run_unit(unit, zones=ZONES, **settings):
    arm = ready()

    def live(path):
        c, tcp = arm.get_position()
        d = Detection("held", None, tcp[0] / 1000, tcp[1] / 1000, tcp[2] / 1000 - 0.002, tcp[2] / 1000 - 0.006, 0.0, None)
        d.held_unit = U.HeldUnit(**unit)
        return d
    perc = OneThing(arm)
    lines = []
    res = sort_pile(arm, perc, zones, SortSettings(max_picks=6, expected_phones=2, **settings), log=lines.append,
                    zone_of=lambda d: d.brand, live=live)
    return res, perc, lines


def test_a_refused_unit_goes_straight_to_reject_not_back_to_the_pile():
    res, perc, lines = run_unit({"length_m": 0.146, "width_m": 0.140, "co_lifted": True})
    assert len(res) == 1 and res[0].ok and res[0].zone == G.REJECT_ZONE and res[0].rejected == "unit" and not res[0].unit_trip
    assert math.hypot(perc.where()[0] - REJECT[0], perc.where()[1] - REJECT[1]) < 0.01
    assert len(res.rejected) == 1 and res.rejected[0]["kind"] == "unit" and res.rejected[0]["phones"] >= 2
    assert not res.unit_routed and not res.operator_items
    assert any("to the reject area" in m for m in lines)
    assert any(m.startswith("RESULT accounting: placed 0 + rejected 2") and "= N 2" in m and m.endswith("reconciles") for m in lines), lines[-3:]


def test_a_marginal_thickness_refusal_gets_one_set_back_first_then_reject():
    L, W, T = U.MAX_LENGTH_M, U.MAX_WIDTH_M, U.MAX_THICKNESS_M
    marginal = {"length_m": L, "width_m": W, "thickness_m": T + U.THICKNESS_TOL_M + 0.0005, "co_lifted": False}
    assert U.marginal(U.HeldUnit(**marginal))
    res, _, _ = run_unit(marginal)
    assert [r.unit_trip for r in res] == [True, False]
    assert res[1].zone == G.REJECT_ZONE
    clear = dict(marginal, thickness_m=T + U.THICKNESS_TOL_M + 0.003)
    assert not U.marginal(U.HeldUnit(**clear))


def test_with_set_back_first_every_refusal_is_set_back_once_then_reject():
    # issue #158 (FMEA S4): the owner's A/B switch; off (decision 29) the same unit goes straight to the reject area
    unit = {"length_m": 0.146, "width_m": 0.140, "co_lifted": True}
    res, _, lines = run_unit(unit, unit_set_back_first=True)
    assert [r.unit_trip for r in res] == [True, False] and res[1].zone == G.REJECT_ZONE
    assert any("set back down in the pile" in m for m in lines)
    res, _, _ = run_unit(unit)
    assert len(res) == 1 and res[0].zone == G.REJECT_ZONE and not res[0].unit_trip


def test_without_a_reject_zone_the_old_rule_holds_set_back_then_unknown():
    zones = G.legacy_pad_layout()
    res, _, _ = run_unit({"length_m": 0.146, "width_m": 0.140, "co_lifted": True}, zones=zones)
    assert [r.unit_trip for r in res] == [True, False] and res[1].zone == "unknown"


def run_object(sound, rejects_before=0, n_picks=1):
    """A detection whose cup closes on a charger. `sound`: the hold is still there after the lift."""
    arm = ready()
    state = {"n": 0}

    def gripped():
        state["n"] += 1
        vac = [kw.get("on") for n, kw in arm.calls if n == "set_vacuum_gripper"]
        if not vac or not vac[-1]:
            return None
        z = arm.get_position()[1][2]
        return "/World/clutter/charger" if (sound or z < 100.0) else None      # unsound: the object stays on the table when the cup rises
    arm.gripped_object = gripped
    perc = OneThing(arm)
    lines = []
    res = sort_pile(arm, perc, ZONES, SortSettings(max_picks=n_picks, expected_phones=0), log=lines.append, zone_of=lambda d: d.brand,
                    identify=lambda held, current, intended: None)
    return res, perc, lines, arm


def test_a_sound_held_non_phone_is_carried_to_reject_and_set_down_flat():
    res, perc, lines, arm = run_object(sound=True)
    assert res[0].ok and res[0].zone == G.REJECT_ZONE and res[0].rejected == "non-phone" and res[0].phones == 0
    assert len(res.rejected) == 1 and res.rejected[0]["kind"] == "non-phone" and "charger" in res.rejected[0]["reason"]
    x, y = perc.where()
    assert math.hypot(x - REJECT[0], y - REJECT[1]) < 0.01
    sets = [kw for n, kw in arm.calls if n == "set_position"]
    place = [kw for kw in sets if abs(kw["x"] / 1000 - REJECT[0]) < 0.01 and abs(kw["y"] / 1000 - REJECT[1]) < 0.01]
    assert place and min(kw["z"] for kw in place) < 60            # lowered to the table, not dropped from the hover
    assert not res.operator_items and not res.non_phone_strays
    assert any(m.startswith("RESULT accounting: placed 0 + rejected 1 (0 phones in refused units, 1 non-phone objects)") and m.endswith("reconciles") for m in lines)


def test_an_unsound_hold_is_released_in_place_marked_a_stray_and_listed_after_the_clean_up_tries_again():
    res, perc, lines, arm = run_object(sound=False, n_picks=3)
    assert not res[0].ok and res[0].non_phone_stray and res[0].zone != G.REJECT_ZONE
    assert len(res.non_phone_strays) == 1 and not res.rejected
    assert res.cleanup_ran                                           # the clean-up tried it once more (the hold is again unsound)
    assert res.nonphone_operator == 1 and any("not a phone" in o for o in res.operator_items)
    assert any(m.startswith("RESULT accounting: placed 0 + rejected 0") and "non-phone 1" in m for m in lines), lines[-3:]


def test_the_reject_set_downs_move_over_a_grid_and_a_full_area_stops_taking_objects():
    spots = [G.reject_spot(k)[:2] for k in range(G.REJECT_CAPACITY)]
    assert len(set(spots)) == G.REJECT_CAPACITY
    from cell.sorting import reject_spot_of
    assert reject_spot_of(ZONES, 3)[:2] == pytest.approx(G.reject_spot(3)[:2])


def test_detections_in_the_reject_area_are_not_strays():
    d = Detection("x", None, REJECT[0], REJECT[1], 0.02, 0.01, 0.0, True)
    d._scan = "wrist"
    assert CL.not_a_phone_why(d, ZONES) == "in the reject area"
    assert CL.on_pad_of(d, ZONES) == G.REJECT_ZONE


# --- three pads per brand (owner, 2026-12-19) -------------------------------------
class ManyOfOneBrand(Perception):
    """n phones in the pile; a phone is gone from the view once the cup has let go of that many (set down)."""
    def __init__(self, arm, n, brand="apple"):
        self.arm, self.n, self.brand = arm, n, brand
        self.dets = [Detection(f"cam1:box{i}", None, G.PILE_CENTRE[0] + 0.02 * (i % 5), G.PILE_CENTRE[1] - 0.1 + 0.02 * (i // 5),
                               0.0158, 0.0079, 0.0, True, brand=brand, brand_confidence=0.99) for i in range(n)]

    def released(self):
        return sum(1 for nme, kw in self.arm.calls if nme == "set_vacuum_gripper" and not kw.get("on"))

    def find_phones(self):
        return self.dets[self.released():]

    def classify(self, det):
        return det.brand


def run_brand(n, cap=2, brand="apple"):
    arm = ready()
    lines = []
    res = sort_pile(arm, ManyOfOneBrand(arm, n, brand), ZONES, SortSettings(max_picks=n + 2, max_stack=cap, expected_phones=n, cleanup=False),
                    log=lines.append, zone_of=lambda d: d.brand)
    return res, lines


def test_a_brand_fills_its_pads_in_order_then_the_run_stops_with_pads_full():
    res, lines = run_brand(8, cap=2)                       # 3 pads x 2 = 6 fit; the seventh stops the run (issue #98)
    zones = [r.zone for r in res if r.ok]
    assert zones == ["apple-1", "apple-1", "apple-2", "apple-2", "apple-3", "apple-3"]
    assert res.stop_reason == "pads full for apple (code -915)" and res.pad_full == []
    assert any("STOP: pads full for apple (3 pad(s), 6 phones, limit 2 each)" in l for l in lines)
    assert len(res.operator_items) == 1 and "2 phone(s) left in the pile (2 apple)" in res.operator_items[0]
    assert res.accounting["placed"] == 6 and res.accounting["operator"] == 1 and res.accounting["unaccounted"] == 1


def test_the_default_stack_cap_is_8_per_pad_and_24_per_brand():
    assert SortSettings().max_stack == 8 and G.PADS_PER_BRAND == 3
    res, _ = run_brand(1, cap=SortSettings().max_stack)
    assert res[0].zone == "apple-1"


def test_pads_of_resolves_brands_plain_names_and_unknown_brands():
    from cell.sorting import pad_for, pads_of
    assert pads_of("samsung", ZONES) == ["samsung-1", "samsung-2", "samsung-3"]
    assert pads_of("alpha", {"alpha": (0, 0, 0)}) == ["alpha"] and pads_of("nope", ZONES) == []
    assert pad_for("apple", ZONES, {"apple-1": 8, "apple-2": 3}, 8) == "apple-2"
    assert pad_for("apple", ZONES, {"apple-1": 8, "apple-2": 8, "apple-3": 8}, 8) is None


def test_every_zone_plate_builds_on_a_stage_with_a_valid_prim_path():
    from pxr import Usd
    from cell import build as B
    stage = Usd.Stage.CreateInMemory()
    for name, (zx, zy, zyaw) in ZONES.items():
        path = B.zone_path(name)
        assert "-" not in path
        cube = B.box(stage, path, (*G.zone_size(name), 0.001), (zx, zy, 0.0005), (0.55, 0.65, 0.75), yaw=zyaw)
        assert cube.GetPrim().IsValid()
    assert len({str(p.GetPath()) for p in stage.Traverse() if str(p.GetPath()).startswith("/World/zones/")}) == len(ZONES)
