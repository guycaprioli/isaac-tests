"""Issue 204: the stop, press and hold faults of the 2026-12-23 review (docs/review-2026-12-23/), one test per fault.

Each of these fails on be2f85e. FMEA rows W4, W9, W12 and W14 to W20.
"""
import signal
import threading
import time

import pytest

from cell import geometry as G
from cell import guarded as GD
from cell import pick_one as P
from cell.arm import STATE_MOVING, STATE_PAUSED, STATE_STOPPED, tool_down_rpy
from cell.arm_fake import FakeArm
from cell.guarded import Outcome, guarded_descent
from cell.perception import Detection
from cell.sorting import SortSettings, pick_and_place
from tests.test_pick_one import Api, Rig, S


@pytest.fixture
def arm():
    a = FakeArm()
    a.motion_enable(True)
    a.set_mode(0)
    a.set_state(0)
    a.auto_recover_allowed = False
    a.ft_reading = [0.] * 6
    return a


def at(a, z, x=400.0, y=0.0):
    a.set_position(x, y, z, *tool_down_rpy(0.0), wait=True)
    a.calls.clear()
    return a


def surface(mm, k_n_per_mm=3.0):
    return lambda a: [0, 0, -k_n_per_mm * max(0.0, mm - a.get_position()[1][2]), 0, 0, 0]


def moves(a):
    return [kw["z"] for n, kw in a.calls if n == "set_position"]


def states(a):
    return [kw["state"] for n, kw in a.calls if n == "set_state"]


def suction_off(arm):
    """[(z, was a phone held)] at every suction-off from now on."""
    out, orig = [], arm.set_vacuum_gripper

    def put(on, **kw):
        if not on:
            out.append((arm.get_position()[1][2], arm.held))
        return orig(on, **kw)
    arm.set_vacuum_gripper = put
    return out


# --- the stop --------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("answer_s, ok", [(0.0, True), (0.05, True), (0.5, False)])
def test_run_on_during_the_stop_call_counts(arm, answer_s, ok):
    at(arm, 100).set_position(400, 0, 20, *tool_down_rpy(0.0), speed=25, wait=False)
    orig = arm.set_state

    def slow(state=0):
        if state == 4:
            arm.advance(answer_s)
        return orig(state)
    arm.set_state = slow
    assert GD.stop_verified(arm) is ok                          # 0.5 s at 25 mm/s is 12.5 mm of run-on


@pytest.mark.parametrize("speed", [10, 18, 25])
def test_a_slow_run_on_after_the_stop_is_not_rest(arm, speed):
    """The stop is accepted and the controller reads idle, but the arm goes on for 0.6 s."""
    at(arm, 100)
    pos, state, t0 = arm.get_position, arm.set_state, {}

    def put(st=0):
        t0.setdefault("t", arm.now())
        return state(st)

    def read(**kw):
        c, p = pos(**kw)
        if t0:
            p = [p[0], p[1], p[2] - speed * min(0.6, arm.now() - t0["t"])] + list(p[3:])
        return c, p
    arm.set_state, arm.get_position = put, read
    assert not GD.stop_verified(arm)


def test_the_allowed_run_on_grows_with_speed():
    assert GD.stop_drift_mm(10) == 3.0 and GD.stop_drift_mm(25) == 3.0 and GD.stop_drift_mm(80) == pytest.approx(8.0)


@pytest.mark.parametrize("state", [STATE_PAUSED, STATE_STOPPED])
@pytest.mark.parametrize("reading", range(1, 7))
def test_a_stop_by_a_person_is_never_cleared(tmp_path, state, reading):
    """The stop lands on the n-th force reading over the threshold, the one that confirms the contact included."""
    r = Rig(tmp_path)
    orig, force, n = r.arm.set_state, r.arm.force, {"k": 0, "sent": None}

    def read(_):
        f = force()
        if 4.0 * r.arm._under_mm() >= r.n.touch_force_n and not r.arm.vacuum_on:
            n["k"] += 1
            if n["k"] == reading:
                orig(state)
                n["sent"] = len(r.arm.calls)
        return f
    r.arm.ft_fn = read
    with pytest.raises(P.PickStop):
        r.go()
    after = r.arm.calls[n["sent"]:]
    assert ("set_state", {"state": 0}) not in after and not any(c == "set_position" for c, _ in after)
    assert not any(c == "set_vacuum_gripper" and kw["on"] for c, kw in after)


def test_a_stop_that_shows_after_ready_is_kept(arm):
    """The person's stop comes right after the program's own ready: the press does not follow."""
    at(arm, 60).ft_fn = surface(40)
    orig = arm.set_state

    def put(state=0):
        c = orig(state)
        if state == 0:
            orig(STATE_STOPPED)
        return c
    arm.set_state = put
    g = guarded_descent(arm, 400, 0, 20, 0, press_mm=2.0)
    assert g.outcome == Outcome.INTERRUPTED and moves(arm) == [20] and arm.get_state()[1] == STATE_STOPPED


def test_a_stop_during_the_holding_read_is_kept(arm):
    """The person's stop comes while the program reads the holding signal, which says the phone is gone."""
    at(arm, 60)

    def watch():
        if arm._position[2] < 50:
            arm.set_state(STATE_STOPPED)
            return "the phone came off"
        return ""
    g = guarded_descent(arm, 400, 0, 20, 0, watch=watch)
    assert g.outcome == Outcome.INTERRUPTED and 0 not in states(arm)


@pytest.mark.parametrize("state", [STATE_PAUSED, STATE_STOPPED])
def test_nothing_is_sent_to_a_paused_arm(tmp_path, state):
    r = Rig(tmp_path)
    at(r.arm, 60).set_state(state)
    r.arm.calls.clear()
    for go in (lambda: P.timed_move(r.arm, r.n, 400, 0, 30, 0, 40, "test"), lambda: P._creep_to_seal(r.arm, r.n, 400, 0, 2, 0),
               lambda: P.suction_on(r.arm, r.n)):
        with pytest.raises(P.PickStop, match="paused or stopped"):
            go()
    r.arm.set_ft_sensor_enable(1)
    assert guarded_descent(r.arm, 400, 0, 20, 0).outcome == Outcome.INTERRUPTED
    assert not [c for c, _ in r.arm.calls if c in ("set_position", "set_vacuum_gripper")] and 0 not in states(r.arm)


# --- the press -------------------------------------------------------------------------------------------------------

def test_no_press_when_the_force_is_at_the_limit(arm):
    at(arm, 60).ft_fn = lambda a: [0, 0, 15.0 if a.get_position()[1][2] <= 40 else 0.0, 0, 0, 0]
    g = guarded_descent(arm, 400, 0, 20, 0, press_mm=2.0, press_max_n=10.0)
    assert g.outcome == Outcome.CONTACT and g.press_mm == 0.0 and moves(arm) == [20] and "no press" in g.note


def test_no_press_without_a_force_reading(arm):
    at(arm, 60).ft_fn = surface(40)
    orig = arm.set_state

    def put(state=0):
        if state == 4:
            arm.ft_fn = lambda a: [0, 0, float("nan"), 0, 0, 0]
        return orig(state)
    arm.set_state = put
    g = guarded_descent(arm, 400, 0, 20, 0, press_mm=2.0)
    assert g.outcome == Outcome.LOST_FEEDBACK and moves(arm) == [20]


@pytest.mark.parametrize("tol", [0.5, 2.0])
def test_a_late_start_is_not_the_end_of_the_press(arm, tol):
    """The controller still says idle for a few reads after the press was sent."""
    at(arm, 60).ft_fn = surface(40, 1.0)
    read, move, n = arm.get_state, arm.set_position, {"moves": 0, "idle": 0}

    def send(**kw):
        n["moves"] += 1
        n["idle"] = 3 if n["moves"] == 2 else 0
        return move(**kw)

    def state():
        if n["idle"]:
            n["idle"] -= 1
            return 0, 2
        return read()
    arm.set_position, arm.get_state = send, state
    g = guarded_descent(arm, 400, 0, 20, 0, press_mm=2.0, press_max_n=10.0, speed=10, arrive_tol_mm=tol)
    assert g.outcome == Outcome.CONTACT and g.press_mm == pytest.approx(2.0, abs=0.1) and arm.get_state()[1] != STATE_MOVING


def test_one_idle_read_is_not_the_end_of_the_press(arm):
    at(arm, 60).ft_fn = surface(40, 1.0)
    read, move, n = arm.get_state, arm.set_position, {"moves": 0, "reads": 0}

    def send(**kw):
        n["moves"], n["reads"] = n["moves"] + 1, 0
        return move(**kw)

    def state():
        n["reads"] += 1
        return (0, 2) if n["moves"] == 2 and n["reads"] == 5 else read()
    arm.set_position, arm.get_state = send, state
    g = guarded_descent(arm, 400, 0, 20, 0, press_mm=2.0, press_max_n=10.0, speed=10)
    assert g.press_mm == pytest.approx(2.0, abs=0.1) and arm.get_state()[1] != STATE_MOVING


def test_a_press_that_never_starts_is_not_a_good_end(arm):
    at(arm, 60).ft_fn = surface(40)
    move, n = arm.set_position, {"moves": 0}

    def send(**kw):
        n["moves"] += 1
        return move(**kw) if n["moves"] == 1 else 0
    arm.set_position = send
    assert guarded_descent(arm, 400, 0, 20, 0, press_mm=2.0).outcome == Outcome.INTERRUPTED


# --- the one-phone program: the holding signal --------------------------------------------------------------------------

def unreadable(arm, when, reads=10 ** 6, code=3):
    """The holding signal does not answer while `when()` is true, for at most `reads` reads."""
    orig, n = arm.get_vacuum_gripper, {"k": 0}

    def get(hardware_version=1):
        v = orig(hardware_version)
        if when() and n["k"] < reads:
            n["k"] += 1
            return code, None
        return v
    arm.get_vacuum_gripper = get
    return n


WHERE = {"lift": lambda a: a.held and a.state == STATE_MOVING and 40 < a._position[2] < 90,
         "hang": lambda a: a.held and a.state != STATE_MOVING and a._position[2] > 99,
         "last 15 mm": lambda a: a.held and a._position[2] < 20 and a.lifted}


def with_lift(arm):
    arm.lifted, orig = False, arm._update

    def upd():
        orig()
        arm.lifted = arm.lifted or (arm.held and arm._position[2] > 90)
    arm._update = upd
    return arm


@pytest.mark.parametrize("touch", ["force", "seal"])
@pytest.mark.parametrize("where", list(WHERE))
def test_an_unreadable_signal_never_lets_the_phone_go(tmp_path, where, touch):
    r = Rig(tmp_path).set(touch=touch)
    with_lift(r.arm)
    off = suction_off(r.arm)
    unreadable(r.arm, lambda: WHERE[where](r.arm))
    with pytest.raises(P.PickStop, match="cannot be read"):
        r.go()
    assert not any(held for _, held in off) and r.picks()[0]["outcome"] == "stopped"
    assert "treat it as held" in r.picks()[0]["result"]["seen"]


def test_the_person_is_told_when_nobody_can_say_whether_a_phone_is_held(tmp_path, capsys):
    r = Rig(tmp_path)
    unreadable(r.arm, lambda: WHERE["hang"](r.arm))
    # the pretend arm's emergency stop lets go; the real one (SDK) only stops the motion
    r.arm.emergency_stop = lambda: r.arm.set_state(STATE_STOPPED)
    with pytest.raises(P.PickStop):
        r.go()
    assert "Treat the phone as held" in capsys.readouterr().out
    assert r.manifest()["extra"]["phone_on_cup_at_stop"] is None and r.arm.vacuum_on and r.arm.held


@pytest.mark.parametrize("where", list(WHERE))
def test_one_or_two_unreadable_reads_are_passed_over(tmp_path, where):
    r = Rig(tmp_path)
    with_lift(r.arm)
    n = unreadable(r.arm, lambda: WHERE[where](r.arm), reads=2)
    t, = r.go()
    assert n["k"] == 2 and t.outcome == "picked and put down"


@pytest.mark.parametrize("touch", ["force", "seal"])
def test_a_phone_lost_in_the_last_15_mm_is_not_a_success(tmp_path, touch):
    r = Rig(tmp_path).set(touch=touch)
    arm = with_lift(r.arm)
    orig = arm._update

    def upd():
        orig()
        if arm.lifted and arm.held and arm._position[2] < 18:
            arm.held = arm.present = arm.sealing = False
    arm._update = upd
    t, = r.go()
    assert t.outcome == "dropped while lowering" and t.placed_mm is None and not arm.vacuum_on


def test_mixed_empty_and_failed_reads_are_a_lost_phone(tmp_path):
    r = Rig(tmp_path)
    says = iter([None, 0, None, None, 0])
    r.arm.get_vacuum_gripper = lambda **kw: (lambda v: (3, None) if v is None else (0, v))(next(says))
    assert P.HoldWatch(r.arm, r.n).decide() == P.GONE


def test_no_answer_while_waiting_for_the_seal_is_not_no_seal(tmp_path):
    r = Rig(tmp_path)
    unreadable(r.arm, lambda: r.arm.vacuum_on and r.arm._position[2] < 20)
    with pytest.raises(P.PickStop, match="cannot be read"):
        r.go()


def test_the_seal_descent_needs_a_position_first(tmp_path):
    r = Rig(tmp_path).set(touch="seal")
    P._suction(r.arm, r.n, False)
    at(r.arm, 30)
    r.arm.get_position = lambda **kw: (3, [])
    with pytest.raises(P.PickStop, match="position cannot be read"):
        P._creep_to_seal(r.arm, r.n, 400, 0, 2, 0)
    assert not moves(r.arm)


def test_the_seal_descent_stops_without_a_signal(tmp_path):
    r = Rig(tmp_path).set(touch="seal")
    unreadable(r.arm, lambda: r.arm.vacuum_on and r.arm._position[2] < 25)
    with pytest.raises(P.PickStop, match="cannot be read"):
        r.go()
    assert r.arm.get_position()[1][2] > 20                      # it did not go on to the phone, let alone to the lower limit


# --- the one-phone program: arrival and faults ----------------------------------------------------------------------------

@pytest.mark.parametrize("state", [STATE_PAUSED, STATE_STOPPED])
def test_a_stopped_arm_at_its_goal_has_not_arrived(tmp_path, state):
    r = Rig(tmp_path)
    at(r.arm, 60)
    orig = r.arm.get_state

    def read():
        if r.arm.state == STATE_MOVING and r.arm._position[2] < 31.5:
            r.arm.set_state(state)
        return orig()
    r.arm.get_state = read
    with pytest.raises(P.PickStop, match="paused|stopped"):
        P.timed_move(r.arm, r.n, 400, 0, 30, 0, 40, "test")
    assert 0 not in states(r.arm)


def test_the_arm_is_stopped_before_the_record_is_written(tmp_path, monkeypatch):
    r = Rig(tmp_path)
    write, seen = r.rec.record_pick, []

    def record(*a, **kw):
        seen.append(r.arm.get_state()[1])
        return write(*a, **kw)
    r.rec.record_pick = record

    def cut(arm, *a, **kw):
        arm.set_position(400, 0, 30, *tool_down_rpy(0.0), speed=10, wait=False)
        raise KeyboardInterrupt()
    monkeypatch.setattr(P, "touch_down", cut)
    with pytest.raises(KeyboardInterrupt):
        r.go()
    assert seen == [STATE_STOPPED]


class LockedArm:
    """The SDK as far as Ctrl-C matters: one plain lock round every call, and exceptions swallowed inside it."""

    def __init__(self, during):
        self.lock, self.during, self.sent, self.stopped = threading.Lock(), during, [], threading.Event()

    def _send(self, name):
        with self.lock:
            try:
                self.sent.append(name)
                if name == self.during:
                    signal.raise_signal(signal.SIGINT)
                    time.sleep(0.02)
            except BaseException:
                return -1
        if name == "set_state 4":
            self.stopped.set()
        return 0

    def emergency_stop(self):
        self._send("set_state 4")


@pytest.mark.parametrize("during", ["get_position", None])
def test_ctrl_c_inside_a_controller_call_stops_the_arm(during):
    arm = LockedArm(during)
    old = signal.signal(signal.SIGINT, S.CtrlC(arm))
    try:
        with pytest.raises(KeyboardInterrupt):
            arm._send("get_position")
            assert during is None, "the call returned as if nothing had happened"
            signal.raise_signal(signal.SIGINT)
        assert arm.stopped.wait(1.0)
        arm._send("set_state")                                   # what the clean-up sends is not interrupted
        signal.raise_signal(signal.SIGINT)                       # nor by a second Ctrl-C, which only stops the arm again
        time.sleep(0.05)
        assert arm.sent.count("set_state 4") == 2
    finally:
        signal.signal(signal.SIGINT, old)


def test_a_stop_must_not_switch_suction_off(tmp_path):
    r, api = Rig(tmp_path), Api()
    got = P.apply_controller(r.arm, r.n, api, wait_s=0)
    assert api.v["tool_reset"] is False and got["suction_kept_at_stop"] is True
    with pytest.raises(P.Refused, match="suction_kept_at_stop"):
        P.apply_controller(r.arm, r.n, Api(tool_reset=1), wait_s=0)


# --- the sorting loop -----------------------------------------------------------------------------------------------------

def test_the_sorting_loop_does_not_retreat_after_an_unverified_stop(arm):
    arm.object_under_cup = True
    arm.ft_fn = lambda a: [0, 0, 0.0 if a._position[2] > 16 else float("nan"), 0, 0, 0]
    state, pos, n = arm.set_state, arm.get_position, {"bad": 0}

    def put(st=0):
        n["bad"] = 1 if st == 0 and arm._position[2] < 20 else n["bad"]
        return state(st)

    def read(**kw):
        if n["bad"] == 1:
            n["bad"] = 2
            return 3, []
        return pos(**kw)
    arm.set_state, arm.get_position = put, read
    r = pick_and_place(arm, Detection("p0", "bravo", .5, 0., .008, .004, 0., True), G.drop_zones()["bravo"], 0.,
                       SortSettings(guarded_pick=True))
    assert r.stopped and "lost feedback" in r.stop_reason and "left where it stopped" in r.stop_reason
    assert min(moves(arm)) == moves(arm)[-1]                    # nothing after the guarded descent
