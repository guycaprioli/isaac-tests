"""The grip state and the release check of the sorting loop (issue #73, external review finding 4).

The grip reads HOLDING / EMPTY / UNKNOWN (cell.sorting.grip_state); UNKNOWN is never a drop: after the lift or a carry it
stops the run with the phone treated as held. The vacuum goes off only after a verified set-down, and the release counts
(retreat, pad record, "released" event, placed result) only when the grip reads EMPTY afterwards. The reviewer's cases
are docs/review-2026-12-19/verification/cases/test_grip_routing_v1.py; these are the fake-arm cases per route.
"""
import math
from dataclasses import replace

import pytest

from cell import geometry as G
from cell import run_audit as RA
from cell.arm import CODE_NOT_CONNECTED, CODE_SUCTION_CUP_TOUT, CODE_TCP_LIMIT, VACUUM_OFF, VACUUM_ON_EMPTY, VACUUM_ON_HOLDING
from cell.arm_fake import FakeArm
from cell.perception import Detection
from cell import sorting as SO
from cell.sorting import SortSettings, pick_and_place, sort_pile

PAD = G.drop_zones()["bravo"]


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


def phone(**kw):
    return replace(Detection("phone0", "bravo", .5, 0., .008, .004, 0., True), **kw)


def pick(a, settings=None, det=None, **kwargs):
    return pick_and_place(a, det or phone(), PAD, 0., settings or SortSettings(), **kwargs)


def vacuum_calls(a):
    return [kw.get("on") for n, kw in a.calls if n == "set_vacuum_gripper"]


def at_pad(a, tol_mm=30.0):
    c, p = a.get_position()
    return c == 0 and math.hypot(p[0] - PAD[0] * 1000, p[1] - PAD[1] * 1000) < tol_mm


def low(a, s=None):
    c, p = a.get_position()
    return c == 0 and p[2] < (s or SortSettings()).hover_mm - 1.0


def failing_read(a, when):
    """get_vacuum_gripper answers (-1, -1) while when(a) holds, else the fake's own reading."""
    real = a.get_vacuum_gripper
    a.get_vacuum_gripper = lambda *args, **kw: (CODE_NOT_CONNECTED, -1) if when(a) else real(*args, **kw)


def hooked():
    events = []
    return events, SortSettings(guard_hook=lambda kind, info: events.append((kind, info)))


def kinds(events):
    return [k for k, _ in events]


# ----- the grip state ------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("reading, state", [
    ((0, VACUUM_ON_HOLDING), SO.HOLDING), ((0, VACUUM_ON_EMPTY), SO.EMPTY), ((0, VACUUM_OFF), SO.EMPTY),
    ((CODE_NOT_CONNECTED, -1), SO.UNKNOWN), ((CODE_NOT_CONNECTED, VACUUM_ON_HOLDING), SO.UNKNOWN), ((0, float("nan")), SO.UNKNOWN),
    ((0, None), SO.UNKNOWN), ((0, 7), SO.UNKNOWN), (None, SO.UNKNOWN), ((0,), SO.UNKNOWN)])
def test_grip_state_from_the_vacuum_reading(arm, reading, state):
    arm.get_vacuum_gripper = lambda *a, **k: reading
    assert SO.grip_state(arm) == state
    assert SO.still_holding(arm) == (state == SO.HOLDING)


def test_grip_state_read_that_raises_is_unknown_and_gripped_object_wins(arm):
    def boom(*a, **k):
        raise TimeoutError("no answer")
    arm.get_vacuum_gripper = boom
    assert SO.grip_state(arm) == SO.UNKNOWN
    arm.gripped_object = lambda: "/World/phones/p0"
    assert SO.grip_state(arm) == SO.HOLDING
    arm.gripped_object = lambda: None
    assert SO.grip_state(arm) == SO.EMPTY


def test_read_grip_re_reads_an_unknown_then_gives_up(arm):
    answers = iter([(-1, -1), (-1, -1), (0, 1)])
    arm.get_vacuum_gripper = lambda *a, **k: next(answers)
    assert SO.read_grip(arm, SortSettings(grip_read_retries=2)) == SO.HOLDING
    arm.get_vacuum_gripper = lambda *a, **k: (-1, -1)
    assert SO.read_grip(arm, SortSettings(grip_read_retries=2)) == SO.UNKNOWN


# ----- the lift ------------------------------------------------------------------------------------------------------

def test_vacuum_read_fails_at_the_lift_stops_with_the_phone_held(arm):
    failing_read(arm, lambda a: True)
    tops = {}
    r = pick(arm, stack_tops=tops)
    assert r.stopped and not r.dropped and not r.ok
    assert r.fault_code == SO.CODE_GRIP_UNKNOWN and "grip state unknown" in r.stop_reason and "lift" in r.stop_reason
    assert arm.vacuum_on and vacuum_calls(arm) == [True] and not tops
    assert not at_pad(arm)                               # no carry toward the pad


def test_a_transient_read_failure_at_the_lift_is_re_read(arm):
    n = {"bad": 2}

    def flaky(a):
        if a.vacuum_on and n["bad"] > 0:
            n["bad"] -= 1
            return True
        return False
    failing_read(arm, flaky)
    r = pick(arm, stack_tops={})
    assert r.ok and not r.dropped and not arm.vacuum_on


def test_an_empty_cup_after_the_lift_is_a_drop_at_the_lift(arm):
    real = arm.get_vacuum_gripper
    arm.get_vacuum_gripper = lambda *a, **k: (0, VACUUM_ON_EMPTY) if arm.vacuum_on else real(*a, **k)
    r = pick(arm, stack_tops={})
    assert r.dropped and r.drop_segment == "lift" and not arm.vacuum_on
    assert not at_pad(arm)


# ----- in transit ----------------------------------------------------------------------------------------------------

def test_vacuum_read_fails_after_the_pad_transit_stops_before_the_set_down(arm):
    failing_read(arm, lambda a: a.vacuum_on and at_pad(a))
    tops = {}
    r = pick(arm, stack_tops=tops)
    assert r.stopped and not r.dropped and r.fault_code == SO.CODE_GRIP_UNKNOWN and "pad transit" in r.stop_reason
    assert arm.vacuum_on and vacuum_calls(arm) == [True] and not tops
    assert at_pad(arm) and not low(arm)                  # at the pad hover: no set-down descent


def test_unknown_in_transit_never_starts_a_new_pick(arm):
    """sort_pile: the stop ends the run; nothing is picked under a phone that may still be on the cup."""
    failing_read(arm, lambda a: a.vacuum_on and at_pad(a))
    det = phone()

    class Two:
        def find_phones(self):
            return [det, phone(path="phone1", x=.45)]

        def pick_order(self):
            return self.find_phones()

        def classify(self, d):
            return d.model

    res = sort_pile(arm, Two(), G.drop_zones(), SortSettings(max_picks=3), log=lambda m: None)
    assert len(res) == 1 and res[0].stopped and "grip state unknown" in res.stop_reason
    assert vacuum_calls(arm) == [True] and arm.vacuum_on


# ----- the release ---------------------------------------------------------------------------------------------------

def test_confirmed_release_order_retreat_record_event(arm):
    events, s = hooked()
    tops = {}
    order = []
    real_set = arm.set_position

    def spy(**kw):
        order.append(("move", round(kw["z"])))
        return real_set(**kw)
    arm.set_position = spy
    s.guard_hook = lambda kind, info: (events.append((kind, info)), order.append((kind, None)))
    r = pick(arm, s, stack_tops=tops)
    assert r.ok and tops["bravo"] == pytest.approx(.008) and not arm.vacuum_on
    i = order.index(("released", None))
    assert order[i - 1] == ("move", round(s.hover_mm))   # the retreat came first
    assert kinds(events)[-1] == "released" and events[-1][1]["record_mm"] == pytest.approx(8.0)


def test_vacuum_read_fails_after_release_then_empty_at_the_hover_is_an_unconfirmed_release(arm):
    failing_read(arm, lambda a: not a.vacuum_on and at_pad(a) and low(a))
    events, s = hooked()
    tops, unsure = {}, {}
    r = pick(arm, s, stack_tops=tops, uncertain_pads=unsure)
    assert r.release_uncertain and not r.ok and not r.stopped and not r.dropped
    assert not tops and unsure == {"bravo": 1}
    assert "release_uncertain" in kinds(events) and "released" not in kinds(events)
    assert vacuum_calls(arm) == [True, False] and not low(arm)    # one off command, back at the hover


def test_vacuum_read_fails_after_release_and_at_the_hover_stops(arm):
    failing_read(arm, lambda a: not a.vacuum_on)
    events, s = hooked()
    tops, unsure = {}, {}
    r = pick(arm, s, stack_tops=tops, uncertain_pads=unsure)
    assert r.stopped and r.fault_code == SO.CODE_GRIP_UNKNOWN and "after the vacuum-off" in r.stop_reason
    assert not tops and not unsure and "released" not in kinds(events) and "release_uncertain" in kinds(events)


def test_vacuum_off_soft_code_is_sent_once_more(arm):
    real = arm.set_vacuum_gripper
    n = {"off": 0}

    def once_soft(on, **kw):
        if not on:
            n["off"] += 1
            if n["off"] == 1:
                arm._record("set_vacuum_gripper", on=on)
                return CODE_SUCTION_CUP_TOUT          # nothing switched
        return real(on, **kw)
    arm.set_vacuum_gripper = once_soft
    tops = {}
    r = pick(arm, stack_tops=tops)
    assert r.ok and vacuum_calls(arm) == [True, False, False] and not arm.vacuum_on and tops["bravo"] == pytest.approx(.008)


def test_vacuum_off_code_fails_twice_keeps_the_phone_lifts_and_stops(arm):
    real = arm.set_vacuum_gripper

    def never_off(on, **kw):
        if not on:
            arm._record("set_vacuum_gripper", on=on)
            return CODE_SUCTION_CUP_TOUT
        return real(on, **kw)
    arm.set_vacuum_gripper = never_off
    events, s = hooked()
    tops = {}
    r = pick(arm, s, stack_tops=tops)
    assert r.stopped and r.fault_code == SO.CODE_RELEASE_FAILED and "release failed" in r.stop_reason
    assert arm.vacuum_on and vacuum_calls(arm) == [True, False, False]
    assert not tops and "released" not in kinds(events) and "release_uncertain" not in kinds(events)
    c, p = arm.get_position()
    sd = [e for e in events if e[0] == "setdown"][0][1]
    assert p[2] == pytest.approx(sd["z_stop_mm"] + s.release_stuck_lift_mm, abs=0.5)   # the small lift, no retreat


def test_vacuum_off_ok_but_read_back_still_holding_lifts_and_stops(arm):
    arm.get_vacuum_gripper = lambda *a, **k: (0, VACUUM_ON_HOLDING)
    events, s = hooked()
    tops = {}
    r = pick(arm, s, stack_tops=tops)
    assert r.stopped and r.fault_code == SO.CODE_RELEASE_FAILED and "still reads holding" in r.stop_reason
    assert vacuum_calls(arm) == [True, False, False] and not tops and "released" not in kinds(events)
    assert low(arm)                                      # the 20 mm lift only, not the retreat to the hover


def test_vacuum_off_fault_stops_at_once_without_a_retry(arm):
    real = arm.set_vacuum_gripper
    arm.set_vacuum_gripper = lambda on, **kw: real(on, **kw) if on else CODE_NOT_CONNECTED
    events, s = hooked()
    tops = {}
    r = pick(arm, s, stack_tops=tops)
    assert r.stopped and r.fault_code == CODE_NOT_CONNECTED and not tops and "released" not in kinds(events)


# ----- the final descent ---------------------------------------------------------------------------------------------

def test_refused_final_descent_leaves_the_vacuum_on(arm):
    real = arm.set_position
    arm.set_position = lambda **kw: CODE_TCP_LIMIT if (arm.vacuum_on and at_pad(arm) and kw["z"] < 100) else real(**kw)
    tops = {}
    r = pick(arm, stack_tops=tops)
    assert r.stopped and r.refused_code == CODE_TCP_LIMIT and arm.vacuum_on and vacuum_calls(arm) == [True] and not tops


def test_set_down_that_times_out_off_target_leaves_the_vacuum_on(arm):
    """The unguarded path: a wait timeout (100) with no arrival reading used to fall through to the release."""
    real = arm.set_position

    def short(**kw):
        if arm.vacuum_on and at_pad(arm) and kw["z"] < 100:
            real(**{**kw, "z": kw["z"] + 30})            # stalled 30 mm above the target
            return SO.CODE_WAIT_FINISH_TIMEOUT
        return real(**kw)
    arm.set_position = short
    tops = {}
    r = pick(arm, stack_tops=tops)
    assert r.stopped and r.fault_code == SO.CODE_SETDOWN_UNVERIFIED and "set-down not verified" in r.stop_reason
    assert arm.vacuum_on and vacuum_calls(arm) == [True] and not tops and not low(arm)   # backed up to the hover


# ----- the wrist re-hover --------------------------------------------------------------------------------------------

def test_wrist_lost_after_rehover_abandons_without_vacuum(arm):
    first = phone(x=.55, wrist_seen=True, wrist_shift_mm=50.)
    looks = iter([first])
    r = pick(arm, refine=lambda d: next(looks, replace(first, wrist_seen=False)))
    assert r.skipped and not r.ok and "re-hover" in r.note and vacuum_calls(arm) == []


def test_wrist_seen_again_after_rehover_picks(arm):
    first = phone(x=.55, wrist_seen=True, wrist_shift_mm=50.)
    r = pick(arm, refine=lambda d: replace(first, wrist_seen=True), stack_tops={})
    assert r.ok and vacuum_calls(arm) == [True, False]


# ----- the unconfirmed pad -------------------------------------------------------------------------------------------

def test_unconfirmed_pad_plans_one_phone_higher_without_a_camera(arm):
    events, s = hooked()
    unsure = {"bravo": 1}
    r = pick(arm, s, stack_tops={}, uncertain_pads=unsure)
    plan = [i for k, i in events if k == "setdown_plan"][0]
    assert r.ok and plan["est_top_mm"] == pytest.approx(8.0) and "unconfirmed" in plan["source"]
    assert unsure == {"bravo": 1}                         # the count never includes it: the mark stays


def test_unconfirmed_pad_is_resolved_by_the_camera(arm):
    events, s = hooked()
    s.stack_top_fn = lambda pad: 0.016
    unsure = {"bravo": 1}
    tops = {}
    r = pick(arm, s, stack_tops=tops, uncertain_pads=unsure)
    plan = [i for k, i in events if k == "setdown_plan"][0]
    assert r.ok and plan["source"] == "camera" and plan["est_top_mm"] == pytest.approx(16.0)
    assert unsure == {} and tops["bravo"] == pytest.approx(.024)


def test_sort_pile_lists_an_unconfirmed_release_for_the_operator(arm):
    failing_read(arm, lambda a: not a.vacuum_on and at_pad(a) and low(a))
    det = phone()

    class One:
        def find_phones(self):
            return [] if False in vacuum_calls(arm) else [det]

        def pick_order(self):
            return self.find_phones()

        def classify(self, d):
            return d.model

    res = sort_pile(arm, One(), G.drop_zones(), SortSettings(max_picks=2, expected_phones=1, cleanup=False), log=lambda m: None,
                    live=lambda path: None)
    assert res[0].release_uncertain and res.pads_uncertain == {"bravo": 1} and res.stack_top_m == {}
    assert len(res.release_uncertain) == 1 and any("release not confirmed" in o for o in res.operator_items)
    assert res.accounting["placed"] == 0 and res.accounting["operator"] == 1 and res.accounting["unaccounted"] == 0
    assert not res.stop_reason


def test_records_from_log_notes_an_unconfirmed_release(tmp_path):
    log = tmp_path / "run.log"
    log.write_text('RESULT   guard {"kind": "setdown_plan", "pad": "bravo"}\n'
                   'RESULT   guard {"kind": "release_uncertain", "pad": "bravo", "x_mm": 1.0, "y_mm": 2.0}\n'
                   "RESULT pick 1: phone0 (bravo) -> bravo: RELEASE UNCONFIRMED, 3.0 s, release not confirmed\n")
    recs = RA.records_from_log(str(log))
    assert all("release_offset_mm" not in r for r in recs)
    assert len(recs) == 1 and recs[0]["release_uncertain"] and recs[0]["status"] == "RELEASE UNCONFIRMED"
