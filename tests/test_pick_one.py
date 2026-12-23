"""The one-phone program (issue #189 step 1): one test per row of FMEA section W, on a pretend arm, camera and person."""
import importlib.util
import json
import os

import pytest

from cell import pick_one as P
from cell.arm import VACUUM_ON_EMPTY, VACUUM_ON_HOLDING, tool_down_rpy

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
spec = importlib.util.spec_from_file_location("pick_one_v1", os.path.join(ROOT, "pick-one-v1.py"))
S = importlib.util.module_from_spec(spec)
spec.loader.exec_module(S)
LOOK = (400.0, 0.0, 300.0)


class Api:
    """The SDK calls apply_controller makes; `lies` changes what reads back."""

    def __init__(self, **lies):
        self.v, self.lies = {}, lies

    def __getattr__(self, name):
        if name.startswith("set_"):
            return lambda *a, **k: (self.v.__setitem__(name[4:], a), 0)[1]
        raise AttributeError(name)

    @property
    def tcp_offset(self):
        return self.lies.get("tcp_offset", self.v["tcp_offset"][0])

    def config_tgpio_reset_when_stop(self, on_off):
        self.v["tool_reset"] = on_off
        return 0

    @property
    def gpio_reset_config(self):
        return [0, self.lies.get("tool_reset", int(self.v.get("tool_reset", 1)))]

    @property
    def tcp_load(self):
        return list(self.v["tcp_load"])

    def get_reduced_states(self):
        return 0, [self.lies.get("on", 1), self.v["reduced_tcp_boundary"][0], self.lies.get("cap", self.v["reduced_max_tcp_speed"][0]),
                   self.v["reduced_max_joint_speed"][0], [0] * 14, 1, 0]


class Rig:
    def __init__(self, tmp_path, clicks=1, camera_says=9.0, no_to=None, pose=LOOK, rpy=None, **arm):
        self.n = P.Numbers(dry=True)
        self.arm = S.PretendArm(self.n, **arm)
        self.arm.connect(); self.arm.motion_enable(True); self.arm.set_mode(0); self.arm.set_state(0)
        self.arm.set_position(*pose, *(rpy or tool_down_rpy(0.0)), wait=True)
        self.frames = S.PretendFrames(LOOK, camera_says_mm=camera_says)
        self.pixel = self.frames.pixel_of(400.0, 0.0, self.n.phone_nominal_mm)
        self.ui = S.PretendPerson(self.arm, [self.pixel] * clicks, quiet=True, no_to=no_to)
        self.root = str(tmp_path)
        self.rec = S.open_record(self.n, self.root, self.arm, False)
        self.arm.calls.clear()

    def set(self, **kw):
        for k, v in kw.items():
            self.n.table[k] = {**self.n.table[k], "value": v}
            self.n.table[k].pop("unset", None)
        return self

    def go(self):
        return S.session(self.arm, lambda: self.frames, self.n, self.rec, self.ui)

    def manifest(self):
        return json.load(open(os.path.join(self.rec.folder, "manifest.json")))

    def picks(self):
        d = os.path.join(self.rec.folder, "picks")
        return [json.load(open(os.path.join(d, f))) for f in sorted(os.listdir(d))]

    def moves(self):
        return [kw for name, kw in self.arm.calls if name == "set_position"]

    def suction_ons(self):
        return [kw for name, kw in self.arm.calls if name == "set_vacuum_gripper" and kw["on"]]


def test_one_phone_is_picked_and_put_down_and_recorded(tmp_path):
    r = Rig(tmp_path)
    t, = r.go()
    assert t.outcome == "picked and put down"
    assert t.touch.height_mm == pytest.approx(9.0, abs=1.5) and t.held_weight_n == pytest.approx(2.0, abs=0.5)
    assert r.arm._position[:3] == pytest.approx(list(LOOK), abs=0.5) and not r.arm.vacuum_on
    rec, = r.picks()
    assert rec["outcome"] == t.outcome and rec["result"]["touch"]["trace"] and rec["frames"]
    assert r.manifest()["status"] == "closed" and r.manifest()["end_kind"] == "normal"


def test_a_carry_puts_it_down_at_the_place(tmp_path):
    r = Rig(tmp_path).set(place_mm=[450.0, 60.0])
    t, = r.go()
    assert t.placed_mm == (450.0, 60.0) and r.arm.xy == pytest.approx((450.0, 60.0), abs=1.0)


def test_a_live_run_refuses_unset_numbers(monkeypatch, capsys):
    n = P.Numbers()
    assert {m.split(":")[0] for m in n.missing()} >= {"arm_ip", "table_z_mm", "pick_box_mm", "payload_kg", "tcp_length_checked"}
    with pytest.raises(P.Refused):
        n.table_z_mm
    monkeypatch.setattr(S, "RealArm", lambda *a, **k: pytest.fail("the arm was opened"))
    assert S.live() == 1
    assert "table_z_mm" in capsys.readouterr().out


def test_the_length_check_must_be_true():
    n = P.Numbers()
    n.table["tcp_length_checked"] = {**n.table["tcp_length_checked"], "value": False}
    n.table["tcp_length_checked"].pop("unset")
    assert any(m.startswith("tcp_length_checked") for m in n.missing())


def test_controller_settings_are_read_back(tmp_path):
    r = Rig(tmp_path)
    got = P.apply_controller(r.arm, r.n, Api(), wait_s=0)
    assert got["tcp_offset_mm"][2] == 191.1 and got["speed_cap_mm_s"] == 200.0


@pytest.mark.parametrize("lies", [{"tcp_offset": [0, 0, 0, 0, 0, 0]}, {"cap": 1000}, {"on": 0}])
def test_a_setting_that_reads_back_different_refuses(tmp_path, lies):
    r = Rig(tmp_path)
    with pytest.raises(P.Refused, match="did not keep"):
        P.apply_controller(r.arm, r.n, Api(**lies), wait_s=0)


def test_a_standing_error_refuses_and_is_not_cleared(tmp_path):
    r = Rig(tmp_path)
    r.arm.inject_error(31)
    with pytest.raises(P.Refused, match="error 31"):
        r.go()
    assert "clean_error" not in [c for c, _ in r.arm.calls] and not r.moves()


def test_a_tilted_or_low_start_pose_refuses(tmp_path):
    for i, kw in enumerate(({"rpy": (170.0, 0.0, 0.0)}, {"pose": (400.0, 0.0, 120.0)})):
        r = Rig(tmp_path / str(i), **kw)
        with pytest.raises(P.Refused):
            r.go()
        assert not r.moves()


def test_a_move_that_never_ends_is_stopped(tmp_path):
    r = Rig(tmp_path)
    r.arm.get_position = lambda **k: (0, [400.0, 0.0, 300.0, 180.0, 0.0, 0.0])
    r.arm.get_state = lambda: (0, 1)
    with pytest.raises(P.PickStop, match="not finished") as e:
        P.timed_move(r.arm, r.n, 400, 50, 300, 0, 80, "test")
    assert e.value.code == P.CODE_MOVE_TIMEOUT and ("set_state", {"state": 4}) in r.arm.calls


@pytest.mark.parametrize("says", [-5.0, 0.0, 16.5, 60.0])
def test_a_wrong_camera_height_does_not_change_the_descent(tmp_path, says):
    r = Rig(tmp_path, camera_says=says)
    t, = r.go()
    assert t.outcome == "picked and put down" and t.touch.height_mm == pytest.approx(9.0, abs=1.5)
    assert t.camera_height_mm == pytest.approx(says, abs=0.5)


def test_no_phone_means_no_suction(tmp_path):
    r = Rig(tmp_path)
    r.arm.present = False
    checks = 1                                          # the start check switches suction on once
    t, = r.go()
    assert t.outcome == "nothing touched" and len(r.suction_ons()) == checks
    assert min(m["z"] for m in r.moves()) >= r.n.table_z_mm + r.n.lowest_mm


def test_touching_the_table_is_not_a_phone(tmp_path):
    r = Rig(tmp_path, thick_mm=3.5)
    t, = r.go()
    assert t.outcome == "touched the table" and len(r.suction_ons()) == 1


def test_no_seal_lets_go_and_goes_back(tmp_path):
    r = Rig(tmp_path)
    r.arm.sealing = False
    t, = r.go()
    assert t.outcome == "no seal" and not r.arm.vacuum_on and r.arm._position[2] == pytest.approx(300.0)


def test_a_force_sensor_that_does_not_see_a_push_refuses(tmp_path):
    r = Rig(tmp_path)
    r.arm.ft_fn = lambda arm: [0.0] * 6
    with pytest.raises(P.Refused, match="push"):
        r.go()
    assert not r.moves()


@pytest.mark.parametrize("stuck", [VACUUM_ON_EMPTY, VACUUM_ON_HOLDING])
def test_a_stuck_holding_signal_refuses(tmp_path, stuck):
    r = Rig(tmp_path)
    r.arm.get_vacuum_gripper = lambda **k: (0, stuck)
    with pytest.raises(P.Refused):
        r.go()
    assert not r.moves()


def test_a_phone_lost_in_the_lift_is_recorded(tmp_path):
    r = Rig(tmp_path)
    r.arm.drop_above_mm = 50.0
    t, = r.go()
    assert t.outcome == "dropped in the lift" and not r.arm.vacuum_on and r.picks()[0]["outcome"] == t.outcome


def test_a_click_outside_the_pick_box_is_refused(tmp_path):
    r = Rig(tmp_path)
    r.ui.clicks = [r.frames.pixel_of(560.0, 0.0, 8.0)]
    assert r.go() == [] and not r.moves()
    assert any("outside the pick box" in h for h in r.ui.heard)


@pytest.mark.parametrize("error", [KeyboardInterrupt("Ctrl-C"), P.PickStop("fault", -952)])
def test_an_interrupt_stops_the_arm_and_closes_the_record(tmp_path, error):
    r = Rig(tmp_path)
    say = r.ui.say

    def cut(text):
        say(text)
        if text.startswith("Holding still"):
            raise error
    r.ui.say = cut
    with pytest.raises(type(error)):
        r.go()
    m = r.manifest()
    assert r.arm.state == 4 and m["status"] == "closed" and m["end_kind"] in ("stopped", "exception")
    assert r.picks()[0]["outcome"] == "stopped"


def test_the_seal_fallback_stops_on_the_holding_signal(tmp_path):
    r = Rig(tmp_path).set(touch="seal")
    r.arm.ft_fn = None                                  # no force sensor at all
    t, = r.go()
    assert t.outcome == "picked and put down" and t.touch.height_mm == pytest.approx(9.0, abs=1.0)


def test_the_seal_fallback_with_no_phone_stops_at_the_lower_limit(tmp_path):
    r = Rig(tmp_path).set(touch="seal")
    r.arm.ft_fn, r.arm.present = None, False
    t, = r.go()
    assert t.outcome == "nothing touched" and not r.arm.vacuum_on


@pytest.mark.parametrize("text", list(P.CHECKS))
def test_every_check_must_be_confirmed(tmp_path, text):
    r = Rig(tmp_path, no_to=text)
    with pytest.raises(P.Refused):
        r.go()
    assert not r.moves() and "motion_enable" not in [c for c, _ in r.arm.calls]


def test_no_to_a_try_means_no_motion(tmp_path):
    r = Rig(tmp_path, no_to=P.CHECK_EACH)
    assert r.go() == [] and not r.moves()


def test_the_setup_page_matches_the_numbers_file():
    want = P.Numbers().page().strip()
    got = open(os.path.join(ROOT, "docs", "one-phone-setup.md")).read().strip()
    assert got == want, "run: python pick-one-v1.py --page > docs/one-phone-setup.md"
