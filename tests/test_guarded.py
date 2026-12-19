"""The F/T backstop (cell/guarded.py and its use in cell/sorting.py) on the fake arm's sensor stub."""
import math

from cell.arm_fake import FakeArm
from cell.guarded import guarded_descent
from cell.perception import Detection
from cell.sorting import SortSettings, pick_and_place
from cell import geometry as G

K = 3000.0            # N/m, the contact stiffness of the stub surfaces


def ready_fake():
    arm = FakeArm()
    arm.connect(); arm.motion_enable(True); arm.set_mode(0); arm.set_state(0)
    arm.object_under_cup = True
    return arm


def surface_stub(surface_mm, weight_n=0.0):
    """Fz = -K x penetration of the TCP below surface_mm, plus a constant load."""
    def fn(arm):
        z = arm.get_position()[1][2]
        pen = max(0.0, surface_mm - z) / 1000.0
        return [0.0, 0.0, -weight_n - K * pen, 0.0, 0.0, 0.0]
    return fn


def test_no_sensor_by_default():
    arm = ready_fake()
    assert not arm.has_ft_sensor()
    arm.ft_reading = [0, 0, 1.5, 0, 0, 0]
    assert arm.has_ft_sensor()
    arm.set_ft_sensor_zero()
    assert arm.get_ft_sensor_data() == (0, [0.0] * 6)


def test_guarded_descent_stops_at_a_contact():
    arm = ready_fake()
    arm.move_to_pose_mm(400, 0, 60, speed=200)
    arm.ft_fn = surface_stub(40.0, weight_n=2.0)       # a held 2 N load: the zero and the baseline take it out
    g = guarded_descent(arm, 400, 0, 20.0, 0.0, speed=25.0, threshold_n=3.0)
    assert g.tripped and not g.reached
    # 3 N at 3 N/mm is 1 mm under the surface, plus one 5 ms poll at 25 mm/s
    assert 38.5 <= g.z_contact_mm <= 39.2, g.z_contact_mm
    assert abs(g.z_stop_mm - g.z_contact_mm) < 0.01          # stopped where it tripped (no press)
    assert abs(g.baseline_n) < 1e-9 and g.peak_n > 3.0
    assert abs(g.early_mm - (g.z_contact_mm - 20.0)) < 1e-9
    assert arm.get_state()[1] != 1                            # not moving any more


def test_guarded_descent_reaches_its_end_with_no_contact():
    arm = ready_fake()
    arm.move_to_pose_mm(400, 0, 60, speed=200)
    arm.ft_fn = surface_stub(10.0)
    g = guarded_descent(arm, 400, 0, 30.0, 0.0)
    assert g.reached and not g.tripped and abs(g.z_stop_mm - 30.0) < 1e-6 and g.peak_n == 0.0 and g.early_mm == 0.0


def test_press_goes_on_until_the_press_force():
    arm = ready_fake()
    arm.move_to_pose_mm(400, 0, 60, speed=200)
    arm.ft_fn = surface_stub(40.0)
    g = guarded_descent(arm, 400, 0, 20.0, 0.0, threshold_n=3.0, press_mm=2.0, press_max_n=4.5)
    assert g.tripped and 0.3 < g.press_mm < 2.0                # 4.5 N at 3 N/mm: 1.5 mm in, 0.5 mm past the trip
    assert g.z_stop_mm < g.z_contact_mm


class Stack:
    """One pad whose phones lie messily: each adds 12 mm to the true top (the loop's estimate adds 8)."""
    def __init__(self, arm, zone, pitch_mm=12.0, pile_top_mm=None):
        self.arm, self.zone, self.pitch, self.pile_top = arm, zone, pitch_mm, pile_top_mm
        self.lowest_bottom = []          # phone bottom - true top at the lowest point of each set-down

    def placed(self):
        return sum(1 for c in self.arm.calls if c[0] == "set_vacuum_gripper" and not c[1].get("on"))

    def true_top(self):
        return self.placed() * self.pitch

    def fn(self, arm):
        x, y, z = arm.get_position()[1][:3]
        if arm.vacuum_on and math.hypot(x - self.zone[0] * 1000, y - self.zone[1] * 1000) < 5:
            pen = max(0.0, self.true_top() - (z - 8.0))          # the held phone's bottom is 8 mm under the TCP
            return [0, 0, -1.5 - K * pen / 1000.0, 0, 0, 0]
        if not arm.vacuum_on and self.pile_top is not None and math.hypot(x - 500.0, y) < 5:
            return [0, 0, -K * max(0.0, self.pile_top - z) / 1000.0, 0, 0, 0]
        return [0, 0, -1.5 if arm.vacuum_on else 0.0, 0, 0, 0]


def _det(i):
    return Detection(f"/World/phones/p{i}", "bravo", 0.5, 0.0, 0.008, 0.004, 0.0, True)


def _run(guarded, n=5):
    arm = ready_fake()
    zone = G.drop_zones()["bravo"]
    st = Stack(arm, zone)
    arm.ft_fn = st.fn
    lines, events = [], []
    s = SortSettings(guarded_setdown=guarded, guard_hook=lambda k, info: events.append((k, info)))
    stacks, tops = {"bravo": 0}, {}
    for i in range(n):
        true_top = st.true_top()
        res = pick_and_place(arm, _det(i), zone, stacks["bravo"] * 0.008, s, stacks=stacks, stack_tops=tops, log=lines.append)
        assert res.ok, res.note
        sd = [info for k, info in events if k == "setdown"][-1]
        st.lowest_bottom.append((sd["z_stop_mm"] - sd["carry_mm"]) - true_top)
        stacks["bravo"] += 1
    return st, events, lines, tops


def test_old_setdown_presses_into_a_messy_stack():
    st, events, lines, tops = _run(False)
    assert min(st.lowest_bottom) < -10.0                      # the fake has no physics: the old target lies inside the stack
    assert not any("EARLY CONTACT" in l for l in lines)


def test_guarded_setdown_trips_early_and_records_the_contact():
    st, events, lines, tops = _run(True)
    trips = [info for k, info in events if k == "setdown" and info["tripped"]]
    assert trips, lines
    assert min(st.lowest_bottom) > -1.5, st.lowest_bottom    # never more than the trip depth into the stack
    # the record has learnt from the trips: above count x thickness (40 mm), never above the true top plus a phone
    assert 5 * 8.0 < tops["bravo"] * 1000 <= st.true_top() + 8.0
    first = trips[0]
    assert first["z_contact_mm"] > first["z_target_mm"]       # an early contact is above the planned release height
    assert any("EARLY CONTACT" in l for l in lines)


def test_stack_top_fn_is_the_planned_top():
    arm = ready_fake()
    zone = G.drop_zones()["bravo"]
    arm.ft_reading = [0, 0, 0, 0, 0, 0]
    events = []
    s = SortSettings(guarded_setdown=True, stack_top_fn=lambda pad: 0.050 if pad == "bravo" else None,
                     guard_hook=lambda k, info: events.append((k, info)))
    res = pick_and_place(arm, _det(0), zone, 0.0, s, stacks={"bravo": 0}, stack_tops={})
    assert res.ok
    plan = [info for k, info in events if k == "setdown_plan"][0]
    assert plan["source"] == "camera" and abs(plan["est_top_mm"] - 50.0) < 1e-9
    assert abs(plan["z_target_mm"] - (50.0 + 10.0 + 8.0)) < 1e-6   # top + release drop + carry


def test_guarded_pick_stops_on_a_raised_phone_and_grips_there():
    arm = ready_fake()
    zone = G.drop_zones()["bravo"]
    st = Stack(arm, zone, pile_top_mm=14.0)                   # the phone's top is 6 mm above its estimate (8 mm)
    arm.ft_fn = st.fn
    events, lines = [], []
    s = SortSettings(guarded_pick=True, guard_hook=lambda k, info: events.append((k, info)))
    res = pick_and_place(arm, _det(0), zone, 0.0, s, stacks={"bravo": 0}, stack_tops={}, log=lines.append)
    assert res.ok, res.note
    pk = [info for k, info in events if k == "pick"][0]
    assert pk["tripped"] and 12.5 < pk["z_contact_mm"] < 13.5, pk
    assert pk["z_stop_mm"] >= pk["z_contact_mm"] - 2.0 - 1e-6       # the press is bounded by guarded_press_mm
    assert any("CONTACT at" in l for l in lines)


def test_guarded_pick_without_contact_grips_at_the_computed_height():
    arm = ready_fake()
    zone = G.drop_zones()["bravo"]
    arm.ft_reading = [0, 0, 0, 0, 0, 0]
    events = []
    s = SortSettings(guarded_pick=True, guard_hook=lambda k, info: events.append((k, info)))
    res = pick_and_place(arm, _det(0), zone, 0.0, s, stacks={"bravo": 0}, stack_tops={})
    assert res.ok
    pk = [info for k, info in events if k == "pick"][0]
    assert not pk["tripped"] and abs(pk["z_stop_mm"] - pk["grip_z_mm"]) < 1e-6


def test_implausible_trip_keeps_the_record():
    arm = ready_fake()
    zone = G.drop_zones()["bravo"]

    def fn(a):           # something hard 30 mm above the empty pad, far above any stack: a hanging object, not the stack
        x, y, z = a.get_position()[1][:3]
        if a.vacuum_on and math.hypot(x - zone[0] * 1000, y - zone[1] * 1000) < 5 and z - 8.0 < 30.0:
            return [0, 0, -500.0, 0, 0, 0]
        return [0, 0, 0, 0, 0, 0]
    arm.ft_fn = fn
    lines, events, tops = [], [], {}
    s = SortSettings(guarded_setdown=True, guard_hook=lambda k, info: events.append((k, info)))
    res = pick_and_place(arm, _det(0), zone, 0.0, s, stacks={"bravo": 0}, stack_tops=tops, log=lines.append)
    assert res.ok
    sd = [info for k, info in events if k == "setdown"][0]
    assert sd["tripped"] and sd["implausible"]
    assert any("implausible trip" in l for l in lines)
    assert abs(tops["bravo"] - 0.008) < 1e-9          # planned top 0 plus the phone, not the bogus contact
