"""One capacity check, reservations before the lift, the no-destination outcome and the bounded second look (issue #75,
external review finding 6). The reviewer's cases are docs/review-2026-12-19/verification/cases/test_grip_routing_v1.py;
these are the fake-arm cases per route (style of tests/test_grip_release.py)."""
import math
from dataclasses import replace

import pytest

from cell import capacity as CAP
from cell import geometry as G
from cell import run_audit as RA
from cell import sorting as SO
from cell.arm import CODE_TCP_LIMIT, VACUUM_ON_EMPTY
from cell.arm_fake import FakeArm
from cell.perception import Detection
from cell.sorting import SortSettings, brand_zone_of, pick_and_place, sort_pile

ZONES = G.pad_layout()                      # three pads per brand, the unknown pads, the reject area
T = 0.826


@pytest.fixture
def arm():
    a = FakeArm()
    a.motion_enable(True)
    a.set_mode(0)
    a.set_state(0)
    a.object_under_cup = True
    a.auto_recover_allowed = False
    a.ft_reading = [0.] * 6
    return a


def vacuum_calls(a):
    return [kw.get("on") for n, kw in a.calls if n == "set_vacuum_gripper"]


def full(brand, cap, stacks=None):
    stacks = dict(stacks or {})
    for p in CAP.pads_of(brand, ZONES):
        stacks[p] = cap
    return stacks


def unsure_phone(path="phone0", x=G.PILE_CENTRE[0], y=G.PILE_CENTRE[1]):
    """A phone the overhead read as apple below the threshold: routed to the unknown pad, the station is wanted."""
    d = Detection(path, "iphone", x, y, .008, .004, 0., True, brand="apple", brand_confidence=0.55)
    d.brand_probs, d.brand_views = [[0.55, 0.25, 0.1, 0.05, 0.05]], ["cam1"]
    return d


def station_says(brand):
    def view(det, pose):
        det.brand, det.brand_confidence = brand, 0.99
        det.brand_views = list(det.brand_views or []) + ["station"]
        return det
    return view


def zone_of(d):
    return brand_zone_of(d, threshold=T)


def station_pick(a, stacks, s=None, reject_k=0, events=None):
    """One pick of an unsure phone with the station on, through sort_pile's reservation (cell.capacity.reserve)."""
    s = s or SortSettings(max_stack=2)
    s.station, s.station_threshold = True, T
    if events is not None:
        s.guard_hook = lambda kind, info: events.append((kind, info))
    det = unsure_phone()
    reserved = {}
    dest = SO.pick_destination(zone_of(det), ZONES, stacks, s, reserved)
    rsv = CAP.reserve(zone_of(det), dest.zone, ZONES, stacks, s, reserved, reject_used=reject_k)
    r = pick_and_place(a, det, ZONES[dest.zone], 0., s, zones=ZONES, stacks=stacks, zone_of=zone_of,
                       station_view=station_says("apple"), reject_k=reject_k, stack_tops={}, reservation=rsv, reserved=reserved)
    CAP.release(rsv, reserved)
    assert reserved == {}
    return r, rsv


# ----- the capacity function -----------------------------------------------------------------------------------------

def test_destination_for_never_returns_a_full_place():
    s = SortSettings(max_stack=2)
    assert CAP.destination_for("apple", ZONES, {}, s) == CAP.Destination("apple-1", CAP.PAD)
    st = {"apple-1": 2, "apple-2": 1}
    assert CAP.destination_for("apple", ZONES, st, s).zone == "apple-2"
    st = full("apple", 2)
    d = CAP.destination_for("apple", ZONES, st, s)
    assert d.zone == "unknown-1" and d.kind == CAP.FALLBACK and "every pad of apple is full" in d.why
    assert CAP.destination_for("apple", ZONES, st, s, fallback=False).zone is None
    st = full("unknown", 2, st)
    assert not CAP.destination_for("apple", ZONES, st, s).ok
    d = CAP.destination_for("apple", ZONES, st, s, allow_reject=True)
    assert d.zone == G.REJECT_ZONE and d.kind == CAP.REJECT
    d = CAP.destination_for("apple", ZONES, st, s, allow_reject=True, reject_used=G.REJECT_CAPACITY)
    assert d.zone is None and d.kind == CAP.NONE and "reject area is full" in d.why
    assert not CAP.destination_for("apple", ZONES, st, SortSettings(max_stack=2, reject_area=False), allow_reject=True).ok
    # no cap: always the first pad
    assert CAP.destination_for("apple", ZONES, {"apple-1": 99}, 0).zone == "apple-1"
    # a reserved slot counts as taken; a phone's own reservation is room for it
    assert CAP.destination_for("apple", ZONES, {"apple-1": 1}, s, {"apple-1": 1}).zone == "apple-2"
    own = CAP.Reservation("apple", "apple-1", "unknown-1")
    assert CAP.destination_for("apple", ZONES, {"apple-1": 1}, s, CAP.others({"apple-1": 1, "unknown-1": 1}, own)).zone == "apple-1"


@pytest.mark.parametrize("brand", ["apple", "samsung", "unknown"])
def test_no_full_pad_for_any_stack_state(brand):
    s = SortSettings(max_stack=2)
    for n in range(0, 7):
        st = {p: min(2, max(0, n - 2 * i)) for i, p in enumerate(CAP.pads_of(brand, ZONES) + CAP.pads_of("unknown", ZONES))}
        for reject_used in (0, G.REJECT_CAPACITY - 1, G.REJECT_CAPACITY):
            d = CAP.destination_for(brand, ZONES, st, s, allow_reject=True, reject_used=reject_used)
            if d.ok:
                assert CAP.has_room(d.zone, st, s, reject_used=reject_used), (n, d)


def test_reserve_holds_the_pad_and_a_fallback_and_release_gives_them_back():
    s = SortSettings(max_stack=2)
    reserved = {}
    r = CAP.reserve("apple", "apple-1", ZONES, {}, s, reserved)
    assert (r.primary, r.fallback) == ("apple-1", "unknown-1") and reserved == {"apple-1": 1, "unknown-1": 1}
    CAP.release(r, reserved)
    CAP.release(r, reserved)                       # idempotent
    assert reserved == {} and r.released
    # an unknown-pad phone's fallback is its own slot
    r = CAP.reserve("unknown", "unknown-1", ZONES, {}, s, reserved)
    assert r.fallback == "unknown-1" and reserved == {"unknown-1": 1}
    CAP.release(r, reserved)
    # unknown pads full: the fallback is a reject-area slot; that full too: no fallback
    st = full("unknown", 2)
    r = CAP.reserve("apple", "apple-1", ZONES, st, s, reserved)
    assert r.fallback == G.REJECT_ZONE
    CAP.release(r, reserved)
    r = CAP.reserve("apple", "apple-1", ZONES, st, s, reserved, reject_used=G.REJECT_CAPACITY)
    assert r.primary == "apple-1" and r.fallback is None
    CAP.release(r, reserved)
    # a full primary is not reserved
    r = CAP.reserve("apple", "apple-1", ZONES, {"apple-1": 2}, s, reserved)
    assert r.primary is None and r.fallback == "unknown-1"
    CAP.release(r, reserved)
    assert reserved == {}


# ----- the station: reclassification after the lift ------------------------------------------------------------------

def test_station_reclassification_to_a_full_brand_goes_to_the_reserved_fallback(arm):
    stacks = full("apple", 2, {p: 0 for p in ZONES})
    r, rsv = station_pick(arm, stacks)
    assert rsv.primary == "unknown-1" and rsv.fallback == "unknown-1"
    assert r.ok and r.station_used and r.zone == "unknown-1"
    assert all(stacks[p] == 2 for p in CAP.pads_of("apple", ZONES))       # never a full pad


def test_station_reclassification_with_the_unknown_pads_full_goes_to_the_reject_area(arm):
    stacks = full("unknown", 2, full("apple", 2, {p: 0 for p in ZONES}))
    # the routing before the pick: an unknown phone, every unknown pad full -> pads full, not picked
    assert not SO.pick_destination("unknown", ZONES, stacks, SortSettings(max_stack=2)).ok
    stacks["unknown-3"] = 1                        # one slot left on the unknown pads: picked for unknown-3
    s = SortSettings(max_stack=2)
    s.station, s.station_threshold = True, T
    reserved = {}
    rsv = CAP.reserve("unknown", "unknown-3", ZONES, stacks, s, reserved)
    assert (rsv.primary, rsv.fallback) == ("unknown-3", "unknown-3")

    def view(d, pose):                             # meanwhile unknown-3 filled (an unconfirmed count, say): apple is full too
        stacks["unknown-3"] = 2
        return station_says("apple")(d, pose)
    r = pick_and_place(arm, unsure_phone(), ZONES["unknown-3"], 0., s, zones=ZONES, stacks=stacks, zone_of=zone_of,
                       station_view=view, reject_k=0, stack_tops={}, reservation=rsv, reserved=reserved)
    assert r.ok and r.zone == G.REJECT_ZONE and r.rejected == "no-destination" and r.phones == 1
    assert "no pad below the cap" in r.note
    assert all(v <= 2 for k, v in stacks.items() if k != G.REJECT_ZONE)


@pytest.mark.parametrize("reject_area", [True, False])
def test_held_phone_with_no_destination_stops_with_the_vacuum_on_over_the_pick(arm, reject_area):
    """unknown-1 has one slot at the first look and fills while the phone is at the station; apple and the other unknown
    pads are full and the reject area is full (or off): no place at all. Never a full pad: stop, vacuum on."""
    s = SortSettings(max_stack=2, reject_area=reject_area)
    s.station, s.station_threshold = True, T
    events = []
    s.guard_hook = lambda kind, info: events.append((kind, info))
    stacks = full("unknown", 2, full("apple", 2, {p: 0 for p in ZONES}))
    stacks["unknown-1"] = 1

    def view(d, pose):
        stacks["unknown-1"] = 2
        return station_says("apple")(d, pose)
    r = pick_and_place(arm, unsure_phone(), ZONES["unknown-1"], 0., s, zones=ZONES, stacks=stacks, zone_of=zone_of,
                       station_view=view, reject_k=G.REJECT_CAPACITY, stack_tops={}, reserved={})
    assert r.stopped and not r.ok and r.fault_code == SO.CODE_NO_DESTINATION
    assert "no destination" in r.stop_reason and "held over the pick's hover" in r.stop_reason
    assert arm.vacuum_on and vacuum_calls(arm) == [True]          # no release anywhere
    c, p = arm.get_position()
    assert c == 0 and math.hypot(p[0] - G.PILE_CENTRE[0] * 1000, p[1] - G.PILE_CENTRE[1] * 1000) < 5. and abs(p[2] - s.hover_mm) < 5.
    assert all(v <= 2 for k, v in stacks.items() if k != G.REJECT_ZONE)
    assert "no_destination" in [k for k, _ in events]


# ----- the pick: routing before the lift -----------------------------------------------------------------------------

class Pile:
    """Phones of a brand in the pile; one is gone from the view each time the cup lets go."""
    def __init__(self, a, dets):
        self.a, self.dets = a, dets

    def find_phones(self):
        return self.dets[sum(1 for v in vacuum_calls(self.a) if v is False):]

    def pick_order(self):
        return self.find_phones()

    def classify(self, d):
        return d.brand


def apples(n):
    return [Detection(f"p{i}", "iphone", G.PILE_CENTRE[0] + .02 * i, G.PILE_CENTRE[1], .008, .004, 0., True, brand="apple", brand_confidence=0.99) for i in range(n)]


@pytest.mark.parametrize("zones", [ZONES, G.legacy_pad_layout()], ids=["three-pads", "legacy"])
def test_every_pad_and_unknown_full_means_no_pick_and_a_pads_full_stop(arm, zones):
    """issue #98 (owner, 2026-12-20): every pad of a known brand full stops the run before the pick, one operator item."""
    stacks = {k: 2 for k in zones}
    res = sort_pile(arm, Pile(arm, apples(1)), zones, SortSettings(max_stack=2, max_picks=3, expected_phones=1, cleanup=False),
                    stacks=stacks, zone_of=lambda d: d.brand, log=lambda m: None, live=lambda p: None)
    assert vacuum_calls(arm) == [] and not [c for c in arm.calls if c[0] == "set_position"]   # no motion at all
    assert res.stop_reason == "pads full for apple (code -915)" and res.stop_code == SO.CODE_PADS_FULL
    assert res.pad_full == [] and len(res.operator_items) == 1 and "pads full for apple" in res.operator_items[0]
    assert res.accounting["operator"] == 1 and res.accounting["unaccounted"] == 0
    assert res.reservations == [] and res.reserved == {}


def test_legacy_full_brand_pad_diverts_to_the_unknown_pad_before_the_pick(arm):
    zones = G.legacy_pad_layout()
    stacks = {k: 0 for k in zones}
    stacks["apple"] = 2
    res = sort_pile(arm, Pile(arm, apples(1)), zones, SortSettings(max_stack=2, max_picks=2, cleanup=False),
                    stacks=stacks, zone_of=lambda d: d.brand, log=lambda m: None, live=lambda p: None)
    assert res[0].ok and res[0].zone == "unknown" and stacks["apple"] == 2 and stacks["unknown"] == 1
    assert res.reservations[0]["primary"] == "unknown" and res.reservations[0]["released"]


def test_wrist_reroute_to_a_full_brand_with_no_fallback_abandons_before_the_grip(arm):
    stacks = full("unknown", 2, full("apple", 2, {p: 0 for p in ZONES}))
    det = Detection("p0", "x", .5, 0., .008, .004, 0., True, brand="samsung", brand_confidence=0.99)
    s = SortSettings(max_stack=2)
    r = pick_and_place(arm, det, ZONES["samsung-1"], 0., s, zones=ZONES, stacks=stacks, zone_of=lambda d: d.brand,
                       refine=lambda d: replace(d, brand="apple", wrist_seen=True, wrist_shift_mm=0.), stack_tops={})
    assert not r.ok and r.skipped and r.no_destination and "after the wrist view" in r.note
    assert vacuum_calls(arm) == []


def test_station_and_pick_agree_on_capacity(arm):
    stacks = {p: 0 for p in ZONES}
    stacks["apple-1"] = 2                             # apple-1 at the cap, apple-2 free
    s = SortSettings(max_stack=2)
    assert SO.pick_destination("apple", ZONES, stacks, s).zone == "apple-2"
    r, rsv = station_pick(arm, stacks, s)
    assert r.ok and r.station_used and r.zone == "apple-2"


def test_the_pile_and_the_clean_up_ask_the_same_function(arm, monkeypatch):
    from test_cleanup import world, run, on_pad
    calls = []
    real = SO.pick_destination
    monkeypatch.setattr(SO, "pick_destination", lambda *a, **k: calls.append(a[0]) or real(*a, **k))
    w, per, zones = world(n_pile=3)
    w.drop_carries = {1}                              # the second phone falls in transit: the clean-up finds it
    res, logs = run(w, per, zones, expected_phones=3, max_stack=2)
    assert sorted(on_pad(w, zones)) == ["/World/phones/p0", "/World/phones/p2"]   # the cap is two: the stray is not stacked on top
    assert any("clean-up: pads full for alpha" in m for m in logs)
    assert res.stop_reason == "pads full for alpha (code -915)"          # issue #98: the clean-up stops the same way
    assert res.pad_full == [] and sum("pads full for alpha" in o for o in res.operator_items) == 1
    assert not any("not picked up" in o for o in res.operator_items)
    assert res.accounting["placed"] == 2 and res.accounting["unaccounted"] == 0 and res.accounting["over"] == 0
    assert len(calls) >= 4                            # three pile picks and the clean-up's stray


# ----- the bounded second look ---------------------------------------------------------------------------------------

def phone(**kw):
    return replace(Detection("phone0", "bravo", .5, 0., .008, .004, 0., True), **kw)


def pick(a, s=None, **kw):
    return pick_and_place(a, phone(), G.drop_zones()["bravo"], 0., s or SortSettings(), **kw)


def looks(*answers):
    it = iter(answers)
    seen = []

    def refine(d):
        seen.append((d.x, d.y))
        return next(it)
    refine.seen = seen
    return refine


def test_second_look_sees_nothing_skips_without_vacuum(arm):
    first = phone(x=.55, wrist_seen=True, wrist_shift_mm=50.)
    gone = replace(first, wrist_seen=False)
    rf = looks(first, gone, gone)
    r = pick(arm, refine=rf)
    assert r.skipped and not r.ok and "no detection at the re-hover" in r.note and "2 looks" in r.note
    assert vacuum_calls(arm) == [] and len(rf.seen) == 3          # one look, then one look and one re-image at the new hover


@pytest.mark.parametrize("dx_mm, ok", [(30., False), (10., True)])
def test_second_look_beyond_the_bound_skips_within_it_picks(arm, dx_mm, ok):
    first = phone(x=.55, wrist_seen=True, wrist_shift_mm=50.)
    again = replace(first, x=.55 + dx_mm / 1000, wrist_seen=True)
    r = pick(arm, refine=looks(first, again), stack_tops={})
    if ok:
        assert r.ok and vacuum_calls(arm) == [True, False]
    else:
        assert r.skipped and not r.ok and "30 mm from the target (bound 15 mm)" in r.note and vacuum_calls(arm) == []


def test_second_look_bound_is_a_setting(arm):
    first = phone(x=.55, wrist_seen=True, wrist_shift_mm=50.)
    again = replace(first, x=.58, wrist_seen=True)
    r = pick(arm, SortSettings(relook_bound_mm=40.), refine=looks(first, again), stack_tops={})
    assert r.ok


def test_second_look_without_an_answer_skips(arm):
    first = phone(x=.55, wrist_seen=True, wrist_shift_mm=50.)
    r = pick(arm, refine=looks(first, None))
    assert r.skipped and "no wrist answer" in r.note and vacuum_calls(arm) == []


@pytest.mark.parametrize("dx_mm, ok", [(40., False), (5., True)])
def test_the_unit_check_turn_is_a_hover_change_with_its_own_look(arm, dx_mm, ok):
    s = SortSettings(unit_check=True)
    split = phone(wrist_seen=True, wrist_shift_mm=0.)
    split.wrist_split_applied, split.wrist_camera_xy, split.wrist_neighbour = True, (.56, 0.), (.43, 0.)
    rf = looks(split, replace(split, x=.5 + dx_mm / 1000))
    r = pick(arm, s, refine=rf, stack_tops={})
    assert len(rf.seen) == 2                                      # the look at the pick hover and the look after the turn
    if ok:
        assert r.ok and vacuum_calls(arm) == [True, False]
    else:
        assert r.skipped and "the turned hover" in r.note and vacuum_calls(arm) == []


@pytest.mark.parametrize("turn_back", [True, False])
def test_an_unverified_unit_check_turn_goes_back_to_the_hover_it_left(arm, turn_back):
    # issue #158 / #192 (FMEA S2): the half turn ends 10 mm off (ok code, not verified within hover_verify_mm)
    real = arm.set_position

    def set_position(*a, **k):
        c = real(*a, **k)
        yaw = k.get("yaw")
        if yaw is not None and abs(abs(float(yaw)) - 180.0) < 1.0:
            arm._settle()
            arm._position[0] += 10.0
            arm._target_position[0] += 10.0
        return c
    arm.set_position = set_position
    s = SortSettings(unit_check=True, turn_back_on_unverified=turn_back)
    split = phone(wrist_seen=True, wrist_shift_mm=0.)
    split.wrist_split_applied, split.wrist_camera_xy, split.wrist_neighbour = True, (.56, 0.), (.43, 0.)
    lines = []
    r = pick(arm, s, refine=looks(split, split), stack_tops={}, log=lines.append)
    if turn_back:
        assert r.ok and vacuum_calls(arm) == [True, False]
        assert any("half turn did not arrive verified" in m and "verified, the pick goes on un-turned" in m for m in lines)
    else:                                                         # the old behaviour: the gate stays shut, no grip
        assert not r.ok and "descent gate closed" in r.note and vacuum_calls(arm) == []


def test_first_look_within_moved_mm_needs_no_second_look(arm):
    rf = looks(phone(x=.51, wrist_seen=True, wrist_shift_mm=10.))
    r = pick(arm, refine=rf, stack_tops={})
    assert r.ok and len(rf.seen) == 1


# ----- reservations are released whatever the outcome ----------------------------------------------------------------

def spy_reserved(monkeypatch):
    """Capture the loop's reserved dict and what it holds while the pick runs."""
    box = {}
    real = CAP.reserve

    def reserve(*a, **k):
        r = real(*a, **k)
        box["dict"] = a[5]
        box["during"] = dict(a[5])
        return r
    monkeypatch.setattr(SO.CAP, "reserve", reserve)
    return box


def one(a, **kw):
    return sort_pile(a, Pile(a, apples(1)), ZONES, SortSettings(max_stack=8, max_picks=1, cleanup=False, **kw),
                     zone_of=lambda d: d.brand, log=lambda m: None, live=lambda p: None)


def test_reservation_released_on_place(arm, monkeypatch):
    box = spy_reserved(monkeypatch)
    res = one(arm)
    assert res[0].ok and box["during"] == {"apple-1": 1, "unknown-1": 1}
    assert res.reserved == {} and res.reservations[0]["outcome"] == "placed" and res.reservations[0]["released"]


def test_reservation_released_on_abandon(arm, monkeypatch):
    box = spy_reserved(monkeypatch)
    arm.set_position = lambda *a, **k: CODE_TCP_LIMIT        # every hover candidate refused
    res = one(arm)
    assert not res[0].ok and vacuum_calls(arm) == [] and box["during"]
    assert res.reserved == {} and res.reservations[0]["outcome"] == "abandoned" and res.reservations[0]["released"]


def test_reservation_released_on_drop(arm, monkeypatch):
    spy_reserved(monkeypatch)
    real = arm.get_vacuum_gripper
    arm.get_vacuum_gripper = lambda *a, **k: (0, VACUUM_ON_EMPTY) if arm.vacuum_on else real(*a, **k)
    res = one(arm)
    assert res[0].dropped and res.reserved == {} and res.reservations[0]["outcome"] == "dropped"


def test_reservation_released_on_reject(arm):
    stacks = {p: 0 for p in ZONES}
    stacks["unknown-1"] = 7
    det = unsure_phone()

    class P(Pile):
        def classify(self, d):
            return zone_of(d)
    s = SortSettings(max_stack=8, max_picks=1, cleanup=False, station=True, station_threshold=T)
    view = station_says("apple")

    def filling(d, pose):                         # apple full and unknown-1 filled meanwhile: the reject area
        for p in CAP.pads_of("apple", ZONES) + CAP.pads_of("unknown", ZONES):
            stacks[p] = 8
        return view(d, pose)
    res = sort_pile(arm, P(arm, [det]), ZONES, s, stacks=stacks, zone_of=zone_of, station_view=filling,
                    log=lambda m: None, live=lambda p: None)
    assert res[0].ok and res[0].rejected == "no-destination"
    assert res.rejected[0]["kind"] == "no-destination" and res.reserved == {}
    assert res.reservations[0]["outcome"] == "rejected" and res.reservations[0]["released"]
    assert all(v <= 8 for k, v in stacks.items() if k != G.REJECT_ZONE)


def test_reservation_released_on_stop(arm):
    stacks = {p: 0 for p in ZONES}
    det = unsure_phone()

    class P(Pile):
        def classify(self, d):
            return zone_of(d)
    s = SortSettings(max_stack=8, max_picks=1, cleanup=False, station=True, station_threshold=T, reject_area=False)

    def filling(d, pose):
        for p in CAP.pads_of("apple", ZONES) + CAP.pads_of("unknown", ZONES):
            stacks[p] = 8
        return station_says("apple")(d, pose)
    res = sort_pile(arm, P(arm, [det]), ZONES, s, stacks=stacks, zone_of=zone_of, station_view=filling,
                    log=lambda m: None, live=lambda p: None)
    assert res[0].stopped and res.stop_reason.startswith("fault: no destination") and res.stop_code == SO.CODE_NO_DESTINATION
    assert res.reserved == {} and res.reservations[0]["outcome"] == "stopped" and arm.vacuum_on


def test_the_accounting_counts_a_rejected_phone_once(arm):
    stacks = {p: 0 for p in ZONES}

    class P(Pile):
        def classify(self, d):
            return zone_of(d)
    s = SortSettings(max_stack=8, max_picks=2, cleanup=False, station=True, station_threshold=T, expected_phones=1)

    def filling(d, pose):
        for p in CAP.pads_of("apple", ZONES) + CAP.pads_of("unknown", ZONES):
            stacks[p] = 8
        return station_says("apple")(d, pose)
    res = sort_pile(arm, P(arm, [unsure_phone()]), ZONES, s, stacks=stacks, zone_of=zone_of, station_view=filling,
                    log=lambda m: None, live=lambda p: None)
    a = res.accounting
    assert a["placed"] == 0 and a["rejected_phones"] == 1 and a["unaccounted"] == 0 and a["over"] == 0


# ----- the auditor ---------------------------------------------------------------------------------------------------

def test_records_from_log_notes_a_no_destination_stop(tmp_path):
    log = tmp_path / "run.log"
    log.write_text('RESULT   guard {"kind": "no_destination", "brand": "apple", "why": "every pad of apple is full", "x_mm": 500.0}\n'
                   "RESULT pick 1: phone0 (iphone) -> unknown-1: STOPPED, 3.0 s, fault: no destination (code -914)\n")
    recs = RA.records_from_log(str(log))
    assert len(recs) == 1 and recs[0]["no_destination"] == "every pad of apple is full" and recs[0]["stopped"]
