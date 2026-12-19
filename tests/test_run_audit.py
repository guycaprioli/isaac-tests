"""Issue #52: the post-run auditor on synthetic states (cell/run_audit.py) and the recorder's bookkeeping on a fake
sim (cell/audit_sim.py, no stage)."""
import json
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from cell import run_audit as RA  # noqa: E402

PAD = (0.6, -0.2, 0.0)
SIZE = (0.15, 0.075, 0.008)          # a phone, m
PADS = {"apple": PAD}


def phone(x, y, z, yaw=0.0, tilt=0.0):
    return RA.Box.from_pose((x, y, z), SIZE, yaw_deg=yaw, tilt_deg=tilt)


def stack(n, x=PAD[0], y=PAD[1]):
    """n phones lying flat on each other, each 8 mm, resting on the table."""
    return {f"/World/phones/p{i}": phone(x, y, 0.004 + 0.008 * i) for i in range(n)}


def clean_records(n=3):
    recs = []
    for i in range(n):
        boxes = stack(i + 1)
        held = f"/World/phones/p{i}"
        recs.append({"pick": i + 1, "pad": "apple", "held": held, "target_xy": PAD[:2], "before_boxes": stack(i),
                     "stop_boxes": boxes, "release_boxes": boxes, "press_depth_mm": -3.5, "release_offset_mm": 4.0,
                     "phase_peaks_n": {"setdown": 6.0, "descend": 3.0, "transit pad": 12.0}, "pick_press_n": 4.0,
                     "grip_coaxial_n": 3.0, "grip_shear_n": 1.0, "release_impact_n": 2.0, "touchdown_mm_s": 250.0,
                     "codes": [0, 0, 0], "error_code": 0, "stopped": False})
    return recs


def clean_state(n=3):
    return RA.RunState(run="scenario-test-100", phones=stack(n), pads=PADS, pad_size=(0.22, 0.13), pad_counts={"apple": n})


# --- geometry -------------------------------------------------------------------------------------------------------
def test_box_penetration_separated_touching_and_overlapping():
    a = phone(0, 0, 0.004)
    assert RA.box_penetration(a, phone(0, 0, 0.012)) == pytest.approx(0.0, abs=1e-9)       # resting on it
    assert RA.box_penetration(a, phone(0, 0, 0.007)) == pytest.approx(0.005, abs=1e-6)     # pressed 5 mm in
    assert RA.box_penetration(a, phone(0.3, 0, 0.004)) == 0.0
    assert RA.box_penetration(a, phone(0, 0, 0.009, yaw=45.0)) == pytest.approx(0.003, abs=1e-6)


def test_table_penetration_and_tilt():
    assert RA.table_penetration(phone(0, 0, 0.004)) == pytest.approx(0.0, abs=1e-9)
    assert RA.table_penetration(phone(0, 0, 0.001)) == pytest.approx(0.003, abs=1e-6)
    assert phone(0, 0, 0.05, tilt=90).tilt_deg() == pytest.approx(90.0, abs=1e-6)
    assert phone(0, 0, 0.004).tilt_deg() == pytest.approx(0.0, abs=1e-6)


def test_filtered_peak_drops_a_single_step_spike_keeps_a_press():
    assert RA.filtered_peak([1, 2, 626, 3, 2], 2) == 3
    assert RA.filtered_peak([1, 500, 503, 480, 2], 2) == 500
    assert RA.filtered_peak([], 2) == 0.0
    assert RA.filtered_peak([-40, -41, 0], 2) == 40


# --- the four runs --------------------------------------------------------------------------------------------------
def test_clean_run_is_quiet():
    rep = RA.audit_run(clean_state(), clean_records(), RA.AuditSettings())
    assert rep.tripped == [], rep.result_lines()
    assert rep.column() == "ok"
    assert rep.result_lines()[0].startswith("RESULT audit: scenario-test-100: CLEAN")
    assert RA.open_issues(rep, dry_run=True) is None


def test_pressed_phone_trips_penetration_press_and_force():
    recs = clean_records()
    pressed = stack(3)
    pressed["/World/phones/p2"] = phone(PAD[0], PAD[1], 0.015)          # 5 mm into the phone under it at the stop
    recs[2].update(stop_boxes=pressed, press_depth_mm=5.0, phase_peaks_n={"setdown": 503.0})
    rep = RA.audit_run(clean_state(), recs)
    names = {c.name for c in rep.tripped}
    assert {"phone_penetration", "press_depth", "setdown_force"} <= names
    assert rep.checks["phone_penetration"].picks == [3]
    assert rep.checks["phone_penetration"].worst == pytest.approx(5.0, abs=0.01)
    assert rep.per_pick[3]["flags"] and 1 not in rep.flagged_picks()


def test_press_depth_without_force_is_not_a_press():
    recs = clean_records()
    recs[1].update(press_depth_mm=8.5, phase_peaks_n={"setdown guarded": 9.8})     # the phone rode up in the cup: deep but no force
    rep = RA.audit_run(clean_state(), recs)
    assert not rep.checks["press_depth"].tripped


def test_toppled_stack():
    st = clean_state()
    st.pad_counts = {"apple": 4}
    st.phones = {"/World/phones/p0": phone(PAD[0], PAD[1], 0.004),
                 "/World/phones/p1": phone(PAD[0] + 0.03, PAD[1], 0.04, tilt=90),     # on its edge on the pad
                 "/World/phones/p2": phone(PAD[0] + 0.25, PAD[1], 0.004),              # slid off the pad
                 "/World/phones/p3": phone(PAD[0] - 0.30, PAD[1], 0.004)}
    rep = RA.audit_run(st, clean_records(3) + [dict(clean_records(1)[0], pick=4, held="/World/phones/p3")])
    t = rep.checks["topple"]
    assert t.tripped and t.worst == 3            # one on edge + two counted phones missing from the footprint
    assert rep.pad_detail["apple"] == {"counted": 4, "on_pad": 2, "on_edge": ["p1"]}
    assert "topple" in rep.per_pick[4]["flags"]


def test_flung_phone():
    recs = clean_records()
    flung = dict(stack(2), **{"/World/phones/p2": phone(PAD[0] + 0.357, PAD[1], 0.004)})
    before = stack(2)
    after = dict(flung, **{"/World/phones/p1": phone(PAD[0] + 0.03, PAD[1], 0.012)})       # its neighbour pushed 30 mm
    recs[2].update(release_boxes=after, before_boxes=before, release_offset_mm=357.0)
    st = clean_state()
    st.phones = dict(after)
    st.phones["/World/phones/p2"] = phone(PAD[0] + 0.40, PAD[1], 0.004)                    # still sliding after the release
    rep = RA.audit_run(st, recs)
    assert rep.checks["release_offset"].picks == [3] and rep.checks["release_offset"].worst == 357.0
    assert rep.checks["neighbour_shift"].tripped and rep.checks["neighbour_shift"].worst == pytest.approx(30.0, abs=0.1)
    assert rep.checks["final_shift"].tripped and 3 in rep.checks["final_shift"].picks


def test_owner_force_checks_and_controller_faults():
    recs = clean_records()
    recs[0].update(pick_press_n=80.0, grip_coaxial_n=36.0, grip_shear_n=3.0, release_impact_n=45.0, touchdown_mm_s=1200.0)
    recs[1].update(stopped=True, error_code=31, codes=[0, 31])
    recs[2].update(setdown_fault="target (1, 2, 3)", timeouts=2, ceiling_events=["transit 9 would take link3 to 1.31 m"])
    rep = RA.audit_run(clean_state(), recs)
    for name in ("pick_press", "grip_load", "release_impact", "touchdown_speed"):
        assert rep.checks[name].picks == [1], name
    assert rep.checks["grip_load"].worst == pytest.approx(0.9)
    assert rep.checks["controller_error"].picks == [2]
    assert {"setdown_fault", "timeout", "link_ceiling"} <= set(rep.per_pick[3]["flags"])


def test_sidecar_and_frame_times(tmp_path):
    recs = clean_records()
    recs[1]["release_offset_mm"] = 120.0
    st = clean_state()
    st.marks, st.video_fps = {"poster": 10, "pick1": 240, "pick2": 480, "pick3": 720}, 24
    rep = RA.audit_run(st, recs)
    out = rep.write_sidecar(str(tmp_path / "x.audit.json"))
    d = json.load(open(out))
    assert d["format"] == "run-audit-v1" and not d["clean"]
    p2 = next(p for p in d["picks"] if p["pick"] == 2)
    assert p2["flags"] == ["release_offset"] and p2["frame_s"] == [10.0, 20.0]
    assert d["checks"]["release_offset"]["picks"] == [2]


# --- issues ---------------------------------------------------------------------------------------------------------
class FakeGh:
    def __init__(self, existing):
        self.existing, self.calls = existing, []

    def __call__(self, cmd, **kw):
        self.calls.append(cmd)

        class R:
            stdout, stderr, returncode = "", "", 0
        r = R()
        if cmd[1:3] == ["issue", "list"]:
            r.stdout = json.dumps(self.existing)
        elif cmd[1:3] == ["issue", "create"]:
            r.stdout = "https://github.com/o/r/issues/77\n"
        return r


def flagged_report():
    recs = clean_records()
    recs[2]["release_offset_mm"] = 357.0
    return RA.audit_run(clean_state(), recs)


def test_open_issues_creates_one_labelled_issue():
    gh = FakeGh([])
    res = RA.open_issues(flagged_report(), gh="gh", runner=gh, log=lambda m: None)
    assert res["action"] == "created" and res["number"] == 77
    create = [c for c in gh.calls if c[1:3] == ["issue", "create"]]
    assert len(create) == 1
    assert create[0][create[0].index("--label") + 1] == "run-audit"
    assert create[0][create[0].index("--title") + 1] == "run-audit: scenario-test-100"
    assert "release_offset" in create[0][create[0].index("--body") + 1]


def test_open_issues_dedupes_by_run_name():
    gh = FakeGh([{"number": 12, "title": "run-audit: scenario-test-100"}, {"number": 13, "title": "run-audit: scenario-test-1000"}])
    res = RA.open_issues(flagged_report(), gh="gh", runner=gh, log=lambda m: None)
    assert res == {"action": "exists", "title": "run-audit: scenario-test-100", "number": 12}
    assert not [c for c in gh.calls if c[1:3] == ["issue", "create"]]


def test_open_issues_dry_run_calls_nothing():
    gh = FakeGh([])
    res = RA.open_issues(flagged_report(), dry_run=True, runner=gh, log=lambda m: None)
    assert res["action"] == "dry_run" and "357" in res["body"] and gh.calls == []


# --- from a log -----------------------------------------------------------------------------------------------------
def test_records_from_log(tmp_path):
    g1 = {"kind": "setdown", "pad": "unknown", "held": "/World/phones/phone_07", "guarded": False, "peak_n": 930.93, "true_depth_mm": 52.83}
    g2 = {"kind": "released", "pad": "unknown", "held": "/World/phones/phone_07", "offset_mm": 357.0}
    lines = ["RESULT pick 1: cam1:box3 (?) -> apple: OK, 10.0 s, , stack 1",
             "RESULT   guard " + json.dumps(g1), "RESULT   guard " + json.dumps(g2),
             "RESULT   set-down fault: tcp 30 mm off",
             "RESULT pick 2: cam1:box5 (?) -> unknown: FAILED, 12.0 s, codes [0, 100, 0]; moves []",
             "RESULT pick 3: cam1:box3 (?) -> set back in the pile: NOT ONE PHONE, 12.9 s, not one phone (16.9 mm thick)",
             "RESULT pick 4: cam1:box3 (?) (aimed at cam1:box4) -> unknown: OK, 13.7 s, station detour 3.4 s, , stack 2"]
    p = tmp_path / "scenario-x-100.log"
    p.write_text("\n".join(lines) + "\n")
    recs = RA.records_from_log(str(p))
    assert [r["pick"] for r in recs] == [1, 2, 3, 4]
    assert recs[2]["status"] == "NOT ONE PHONE" and recs[3]["pad"] == "unknown" and recs[3]["status"] == "OK"
    assert recs[1]["press_depth_mm"] == 52.83 and recs[1]["release_offset_mm"] == 357.0
    assert recs[1]["phase_peaks_n"] == {"setdown": 930.93} and recs[1]["timeouts"] == 1 and recs[1]["setdown_fault"]
    rep = RA.audit_run(RA.state_from_log(str(p)), recs)
    assert rep.run == "scenario-x-100"
    assert {"press_depth", "release_offset", "setdown_force", "setdown_fault", "timeout"} <= {c.name for c in rep.tripped}


# --- the recorder's bookkeeping on a fake sim -------------------------------------------------------------------------
class FakeSim:
    def __init__(self):
        self.sim_time, self.grip_events, self.step_hook, self.f = 0.0, [], None, [0.0] * 6
        self._ft_row = 5

    def set_ft_sensor_enable(self, on):
        return 0

    def _ft_tool_raw(self):
        return list(self.f)

    def get_position(self):
        return 0, [600.0, -200.0, 60.0, 180, 0, 0]

    def step(self, n=1, f=None):
        for _ in range(n):
            if f is not None:
                self.f = list(f)
            self.sim_time += 1 / 60
            if self.step_hook:
                self.step_hook(self)


def test_recorder_phases_press_carry_release():
    from cell.audit_sim import AuditRecorder

    class Rec(AuditRecorder):
        z = 0.05

        def box(self, path):
            return phone(PAD[0], PAD[1], self.z)

        def centre(self, path):
            return np.array([PAD[0], PAD[1], self.z])

        def mass(self, path):
            return 0.2

    class S:
        guard_hook = None
    sim, settings = FakeSim(), S()
    rec = Rec(sim, None, phone_paths=lambda: ["/World/phones/p0"], pads=PADS).attach(settings)
    assert sim.step_hook == rec.on_step and rec.ft_ok
    log = rec.wrap_log(lambda m: None)
    sim.step(5, f=[0, 0, 0, 0, 0, 0])                     # at the hover, empty cup
    settings.guard_hook("pick_plan", {"x_mm": 0, "y_mm": 0})
    sim.step(10, f=[0, 0, 0, 0, 0, 0])
    sim.step(3, f=[0, 0, -12.0, 0, 0, 0])                 # the cup presses on the phone
    sim.step(1, f=[0, 0, -400.0, 0, 0, 0])                # a one-step spike
    log("RESULT   phase descend 1.20 s")
    sim.grip_events.append({"kind": "grip", "code": 0, "object": "/World/phones/p0"})
    sim.step(1, f=[0, 0, -2.0, 0, 0, 0])
    sim.step(2, f=[0, 0, -30.0, 0, 0, 0])                 # still pressing on the pile at the start of the lift
    for k in range(20):                                   # the carry, lifting at 0.3 m/s: weight plus a swing
        Rec.z = 0.05 + 0.005 * (k + 1)
        sim.step(1, f=[1.5, 0.5, -2.5, 0, 0, 0])
    log("RESULT   phase lift 1.10 s")
    settings.guard_hook("setdown_plan", {"pad": "apple", "x_mm": 600, "y_mm": -200, "held": "/World/phones/p0"})
    sim.step(3, f=[0, 0, -60.0, 0, 0, 0])
    log("RESULT   phase setdown 2.00 s")
    settings.guard_hook("setdown", {"pad": "apple", "x_mm": 600, "y_mm": -200, "z_stop_mm": 60.0, "held": "/World/phones/p0"})
    sim.grip_events.append({"kind": "release"})
    for k in range(40):                                   # the phone falls 30 mm, then rests
        Rec.z = max(0.004, 0.05 - 0.002 * k)
        sim.step(1, f=[0, 0, 0, 0, 0, 0])
    settings.guard_hook("released", {"pad": "apple", "x_mm": 600, "y_mm": -200, "held": "/World/phones/p0"})
    log("RESULT pick 1: cam1:box3 (?) -> apple: OK, 10.0 s, , stack 1")
    r = rec.records[0]
    assert r["pick"] == 1 and r["pad"] == "apple"
    assert r["phase_peaks_n"]["descend"] == pytest.approx(12.0)          # the spike is filtered out
    assert r["phase_peaks_n"]["setdown"] == pytest.approx(57.5, abs=0.6)
    assert r["pick_press_n"] == pytest.approx(12.0)
    assert r["grip_coaxial_n"] == pytest.approx(2.5) and r["grip_shear_n"] == pytest.approx(math.hypot(1.5, 0.5), abs=0.01)
    assert r["grip_press_at_lift_n"] == pytest.approx(30.0)
    assert r["grip_accel_load_n"] == pytest.approx(0.2 * 9.81, abs=0.01)
    assert r["touchdown_mm_s"] == pytest.approx(120.0, abs=1)
    assert r["release_offset_mm"] == pytest.approx(0.0, abs=0.1)
    st, recs = rec.finish("scenario-fake-1")
    assert sim.step_hook is None and st.phones and recs[0]["pick"] == 1


def test_records_round_trip(tmp_path):
    st, recs = clean_state(), clean_records()
    recs[2]["release_offset_mm"] = 357.0
    path = RA.save_records(str(tmp_path / "r.json"), st, recs)
    st2, recs2 = RA.load_records(path)
    a, b = RA.audit_run(st, recs), RA.audit_run(st2, recs2)
    assert a.to_json()["checks"] == b.to_json()["checks"]
    assert isinstance(recs2[0]["stop_boxes"]["/World/phones/p0"], RA.Box)
