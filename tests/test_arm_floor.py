"""The software z floor in the arm wrappers (issue #118, FMEA E8, results/area-4-z-floor.md).

Every wrapper refuses a Cartesian TCP target below the floor at its x, y (the tabletop minus the margin; a pad or the
reject area at its own surface minus the margin) with CODE_FLOOR before anything is sent, and lets every legitimate
pick and set-down height through. Offline: FakeArm, a dry-run RealArm, a RealArm over a stub controller, ViamArm with a
mocked transport, and SimArm, MirrorArm and ViamMirrorArm with their Isaac parts stubbed. No GPU, no controller.
"""
import math
from unittest.mock import Mock

import pytest

from cell import geometry as G
from cell import motion_outcome as MO
from cell.arm import (CODE_CEILING, CODE_FLOOR, CODE_OK, DEFAULT_FLOOR_Z_M, FLOOR_MARGIN_M, TABLE_TOP_Z_M, Arm, FloorRegion,
                      floor_regions_for_zones, tool_down_rpy)
from cell.arm_fake import FakeArm
from cell.arm_mirror import MirrorArm
from cell.arm_mirror_viam import ViamMirrorArm
from cell.arm_real import RealArm
from cell.arm_sim import SimArm
from cell.arm_viam import ViamArm
from cell.perception import Detection
from cell.sorting import SortSettings, sort_pile

DOWN = tool_down_rpy(0.0)


def fake():
    a = FakeArm()
    a.motion_enable(True); a.set_mode(0); a.set_state(0)
    a.logs = []
    a.ceiling_log = a.logs.append
    return a


def dry_real():
    a = RealArm("192.0.2.10", dry_run=True)
    a.motion_enable(True); a.set_mode(0); a.set_state(0)
    a.logs = []
    a.ceiling_log = a.logs.append
    return a


def sent(a, name):
    return [k for k, _ in a.calls if k == name]


def mm(xy_m):
    return xy_m[0] * 1000.0, xy_m[1] * 1000.0


# ----- the setting and the code --------------------------------------------------------------------------------------
def test_default_is_the_table_top_minus_five_mm():
    assert TABLE_TOP_Z_M == 0.0 and FLOOR_MARGIN_M == 0.005
    assert DEFAULT_FLOOR_Z_M == pytest.approx(-0.005)
    assert fake().floor_z_m == DEFAULT_FLOOR_Z_M and dry_real().floor_z_m == DEFAULT_FLOOR_Z_M


def test_code_is_its_own_and_a_fault():
    taken = (-901, -902, -903, -904, -905, -906, -907, -911, -912, -913, -914, -915, -916, -917, -918, CODE_CEILING)
    assert CODE_FLOOR == -921 and CODE_FLOOR not in taken
    assert MO.classify(CODE_FLOOR) == MO.FAULT and MO.fault_kind(CODE_FLOOR) == "floor refusal"
    a = fake()
    with pytest.raises(MO.ControllerError) as e:
        MO.check(a, CODE_FLOOR, "pick descent", auto_recover=True)       # negative: auto-recovery does not apply
    assert "floor refusal" in e.value.stop_reason() and "-921" in e.value.stop_reason()


def test_set_floor_validates_and_none_switches_it_off():
    a = fake()
    a.set_floor_for_layout(log=lambda m: None)
    assert a.floor_regions
    a.set_floor(-0.01)                                                  # regions kept when not given
    assert a.floor_z_m == -0.01 and a.floor_regions
    a.set_floor(None)
    assert a.floor_z_m is None and a.floor_regions == ()
    assert a.floor_at_mm(0, 0) == (None, "")
    for bad in (math.nan, math.inf, "0", True):
        with pytest.raises(ValueError):
            a.set_floor(bad)
    with pytest.raises(ValueError):
        a.set_floor(0.0, regions=[("apple-1", 0, 0)])


def test_regions_follow_the_pad_layout():
    regs = {r.name: r for r in floor_regions_for_zones()}
    assert set(regs) == set(G.pad_layout())                             # 18 pads and the reject area
    for name, (x, y, yaw) in G.pad_layout().items():
        r = regs[name]
        assert (r.x, r.y, r.yaw_deg) == (x, y, yaw) and (r.long, r.short) == G.zone_size(name)
        assert r.z_m == pytest.approx(-0.005)
        assert r.contains_mm(*mm((x, y)))
    # the long side is where zone_size says: a pad is 170 mm along its yaw (radial), 90 mm across
    r = regs["apple-2"]
    c, s = math.cos(math.radians(r.yaw_deg)), math.sin(math.radians(r.yaw_deg))
    assert r.contains_mm((r.x + 0.084 * c) * 1000, (r.y + 0.084 * s) * 1000)
    assert r.contains_mm((r.x - 0.044 * s) * 1000, (r.y + 0.044 * c) * 1000)          # 44 mm across: inside
    assert not r.contains_mm((r.x - 0.047 * s) * 1000, (r.y + 0.047 * c) * 1000)      # 47 mm across: outside
    assert not r.contains_mm((r.x + 0.087 * c) * 1000, (r.y + 0.087 * s) * 1000)      # 87 mm along: outside


# ----- refusal below the floor, per region ----------------------------------------------------------------------------
def test_fake_below_the_table_floor_is_refused_and_nothing_moves():
    a = fake()
    assert a.move_to_pose_mm(300, 0, 100) == CODE_OK
    assert a.move_to_pose_mm(300, 0, -5.1) == CODE_FLOOR
    assert a.get_position()[1][2] == pytest.approx(100.0)
    line = a.logs[-1]
    assert "RESULT floor refused" in line and "-921" in line and "(table)" in line and "-5.0 mm floor" in line
    assert a.floor_refusals[-1] == {"what": "set_position", "z_mm": -5.1, "floor_mm": -5.0, "region": "table",
                                    "target": [300.0, 0.0, -5.1, 180.0, 0.0, 0.0]}
    assert a.move_to_pose_mm(300, 0, -5.0) == CODE_OK                    # at the floor passes


def test_fake_relative_and_partial_targets_are_resolved_first():
    a = fake()
    assert a.move_to_pose_mm(300, 0, 10) == CODE_OK
    assert a.set_position(z=-20, relative=True, wait=True) == CODE_FLOOR    # resolves to -10
    assert a.set_position(z=-12, wait=True) == CODE_FLOOR                   # absolute, the other fields kept
    assert a.set_position(z=-15, relative=True, wait=True) == CODE_OK       # -5
    assert a.get_position()[1][2] == pytest.approx(-5.0)


def test_every_pose_move_and_the_transit_target_are_checked():
    a = fake()
    assert a.move_joint_space_to_pose_mm(300, 0, -50) == CODE_FLOOR
    assert a.move_to_pose_rpy_mm(300, 0, -50, *DOWN) == CODE_FLOOR
    assert Arm.move_joint_space_to_pose_rpy_mm(a, 300, 0, -50, *DOWN) == CODE_FLOOR
    assert a.check_floor_poses([[300, 0, 20, *DOWN], [300, 0, -6, *DOWN]], "waypoints") == CODE_FLOOR   # any waypoint


def test_each_region_has_its_own_floor():
    a = fake()
    a.set_floor_for_layout(surfaces_m={"apple-1": 0.030, G.REJECT_ZONE: 0.012}, log=a.logs.append)
    assert "RESULT floor: TCP z floor -5.0 mm" in a.logs[-1] and "19 regions" in a.logs[-1] and "highest 25.0 mm" in a.logs[-1]
    zones = G.pad_layout()
    ax, ay = mm(zones["apple-1"])
    rx, ry = mm(zones[G.REJECT_ZONE])
    assert a.floor_at_mm(ax, ay) == (pytest.approx(25.0), "apple-1")
    assert a.floor_at_mm(rx, ry) == (pytest.approx(7.0), G.REJECT_ZONE)
    assert a.floor_at_mm(*mm(G.PILE_CENTRE)) == (pytest.approx(-5.0), "table")
    assert a.move_to_pose_mm(ax, ay, 24.9) == CODE_FLOOR and a.floor_refusals[-1]["region"] == "apple-1"
    assert a.move_to_pose_mm(ax, ay, 25.0) == CODE_OK
    assert a.move_to_pose_mm(rx, ry, 6.9) == CODE_FLOOR and a.floor_refusals[-1]["region"] == G.REJECT_ZONE
    assert a.move_to_pose_mm(rx, ry, 7.0) == CODE_OK
    sx, sy = mm(zones["samsung-1"])                                     # another pad keeps the table surface
    assert a.move_to_pose_mm(sx, sy, -4.0) == CODE_OK and a.move_to_pose_mm(sx, sy, -5.5) == CODE_FLOOR
    px, py = mm(G.PILE_CENTRE)                                          # off every region: the table floor
    assert a.move_to_pose_mm(px, py, -5.5) == CODE_FLOOR and a.floor_refusals[-1]["region"] == "table"


def test_overlapping_regions_take_the_highest_floor():
    a = fake()
    a.set_floor(-0.005, [FloorRegion("low", 0.3, 0.0, 0.0, 0.2, 0.2, 0.0), FloorRegion("high", 0.3, 0.0, 0.0, 0.1, 0.1, 0.02)])
    assert a.floor_at_mm(300, 0) == (pytest.approx(20.0), "high")
    assert a.floor_at_mm(380, 0) == (pytest.approx(0.0), "low")
    with pytest.raises(ValueError):
        FloorRegion("bad", 0, 0, 0, 0.0, 0.1, 0.0)


# ----- no refusal at legitimate heights (the evidence in the results file) -------------------------------------------
LEGIT_MM = {
    "cup grip, lowest in the logs (est top 6.4 + approach 2)": 8.4,
    "cup in-pick retry (1.5 lower)": 6.9,
    "jaw set-down, lowest in the logs (carry 1 + clearance 4)": 5.0,
    "jaw grip on a phone flat on the table (bottom + 1 mm)": 1.0,
    "jaw in-pick retry (1.5 lower; lowest the test suite commands)": -0.5,
    "an empty spot read as the table (cup at approach 2 mm)": 2.0,
}


@pytest.mark.parametrize("what", sorted(LEGIT_MM))
def test_legitimate_pick_and_setdown_heights_pass_everywhere(what):
    a = fake()
    a.set_floor_for_layout(log=lambda m: None)
    z = LEGIT_MM[what]
    places = [mm(G.PILE_CENTRE)] + [mm(v) for v in G.pad_layout().values()]
    places += [mm(G.reject_spot(k)) for k in range(G.REJECT_CAPACITY)]
    for x, y in places:
        assert a.move_to_pose_mm(x, y, z) == CODE_OK, (what, x, y, z)
    assert not a.__dict__.get("floor_refusals")


def test_set_floor_none_lets_a_script_go_lower():
    a = fake()
    assert a.move_to_pose_mm(300, 0, -100) == CODE_FLOOR
    a.set_floor(None)
    assert a.move_to_pose_mm(300, 0, -100) == CODE_OK
    a.set_ceiling(None)
    assert a.pose_limits_off()


# ----- sort_pile sets the floor at start -------------------------------------------------------------------------------
class EmptyPerception:
    def find_phones(self):
        return []

    def pick_order(self):
        return []

    def classify(self, det):
        return None


def test_sort_pile_sets_the_floor_at_start():
    a = fake()
    a.set_floor(None)                                                   # a script before it switched it off
    logs = []
    sort_pile(a, EmptyPerception(), G.pad_layout(), SortSettings(cleanup=False), log=logs.append)
    assert a.floor_z_m == pytest.approx(-0.005) and len(a.floor_regions) == len(G.pad_layout())
    assert any(l.startswith("RESULT floor: TCP z floor -5.0 mm") for l in logs)


def test_sort_pile_floor_fault_stops_the_run():
    """A pick whose grip height comes out below the floor (a height that failed low) is refused before anything is sent
    and stops the run as a fault with the floor's code."""
    a = fake()
    a.object_under_cup = True
    zones = G.drop_zones()
    det = Detection("/World/phones/p0", "bravo", 0.5, 0.0, -0.030, -0.034, 0.0, True)    # top read 30 mm under the table

    class One(EmptyPerception):
        def __init__(self):
            self.n = 0

        def find_phones(self):
            self.n += 1
            return [det] if self.n <= 2 else []

        def pick_order(self):
            return [det] if self.n <= 2 else []

        def classify(self, d):
            return d.model

    res = sort_pile(a, One(), zones, SortSettings(cleanup=False), log=lambda m: None)
    assert a.floor_refusals and a.floor_refusals[0]["z_mm"] < -5.0
    assert "-921" in (res.stop_reason or "")
    assert a.get_position()[1][2] >= -5.0


# ----- RealArm ---------------------------------------------------------------------------------------------------------
def test_real_dry_below_is_refused_and_nothing_is_sent():
    a = dry_real()
    assert a.move_to_pose_mm(300, 0, 100) == CODE_OK
    a.calls.clear()
    assert a.move_to_pose_mm(300, 0, -6) == CODE_FLOOR
    assert sent(a, "set_position") == [] and a.shadow.get_position()[1][2] == pytest.approx(100)
    assert a.shadow.floor_z_m is None                                   # the stand-in controller never refuses on its own
    assert a.set_position(z=-110, relative=True) == CODE_FLOOR and sent(a, "set_position") == []


def test_real_floor_is_checked_with_the_ceiling_off():
    a = dry_real()
    a.set_ceiling(None)
    assert a.move_to_pose_mm(300, 0, -6) == CODE_FLOOR
    a.set_floor(None)
    assert a.move_to_pose_mm(300, 0, -6) == CODE_OK


class StubAPI:
    def __init__(self):
        self.sent = []
        self.connected = True

    def get_servo_angle(self, servo_id=None, is_radian=False, is_real=False):
        return 0, [0.0] * 6

    def get_position(self, is_radian=False):
        return 0, [300.0, 0.0, 100.0, *DOWN]

    def get_inverse_kinematics(self, pose, input_is_radian=False, return_is_radian=False):
        self.sent.append("ik")
        return 0, [0.0] * 6

    def set_servo_angle(self, **kw):
        self.sent.append("set_servo_angle")
        return 0

    def set_position(self, **kw):
        self.sent.append("set_position")
        return 0


def live_real(api):
    a = RealArm("192.0.2.10", dry_run=True)
    a.dry_run, a._api, a._shadow = False, api, None
    a.ceiling_fail_closed = True
    a.logs = []
    a.ceiling_log = a.logs.append
    return a


def test_real_live_refuses_before_the_controller_gets_anything():
    api = StubAPI()
    a = live_real(api)
    assert a.set_position(z=-10) == CODE_FLOOR and api.sent == []
    assert a.move_joint_space_to_pose_mm(300, 0, -10) == CODE_FLOOR and api.sent == []      # before the IK
    assert a.set_position(z=-106, relative=True) == CODE_FLOOR and api.sent == []      # 100 - 106
    assert a.set_position(z=8.4) == CODE_OK and api.sent == ["set_position"]


# ----- ViamArm (mocked transport; Viam is retired, the same one-line pattern) -----------------------------------------
@pytest.fixture
def viam_arm():
    a = ViamArm(tool_length_mm=0.0)
    a.connected = lambda: True
    a.get_position = lambda is_radian=None: (0, [300.0, 0.0, 100.0, *DOWN])
    a._pose_from_tcp = Mock(return_value="pose")
    a._move_coro = Mock(return_value="coro")
    a._do = Mock(return_value=None)
    a.logs = []
    a.ceiling_log = a.logs.append
    yield a
    a._loop.call_soon_threadsafe(a._loop.stop)


def test_viam_below_is_refused_before_dispatch(viam_arm):
    a = viam_arm
    assert a.set_position(z=-10) == CODE_FLOOR
    a._do.assert_not_called()
    assert a.set_position(z=6.9) == CODE_OK and a._do.call_count == 1


# ----- SimArm, MirrorArm, ViamMirrorArm (Isaac parts stubbed: the check runs before any of them) ----------------------
def _bare(cls, logs):
    a = object.__new__(cls)
    a._record = lambda *args, **kw: None
    a.ceiling_log = logs.append
    return a


class _Boom:
    """Anything the wrapper would touch after the check: reaching it fails the test."""

    def __getattr__(self, name):
        raise AssertionError(f"reached {name} after a floor refusal")


def test_sim_set_position_refuses_below_the_floor():
    logs = []
    a = _bare(SimArm, logs)
    a._ready_code = lambda: CODE_OK
    a._finish_async = lambda: None
    a._tcp_pose_sdk = lambda: [300.0, 0.0, 100.0, *DOWN]
    a._pending_blend = None
    a._last_tcp_speed = _Boom()
    assert a.set_position(z=-10) == CODE_FLOOR and "RESULT floor refused" in logs[-1]
    assert a.set_position(z=-110, relative=True) == CODE_FLOOR


def test_sim_transit_target_refused_before_the_oracle():
    a = _bare(SimArm, [])
    a.oracle = _Boom()
    assert a.move_joint_space_to_pose_mm(300, 0, -10) == CODE_FLOOR


def test_mirror_set_position_refuses_before_the_controller():
    a = _bare(MirrorArm, [])
    api = StubAPI()
    a.api = api
    assert a.set_position(z=-10) == CODE_FLOOR and api.sent == []
    a.set_ceiling(None)                                                 # the floor alone still resolves and checks
    assert a.set_position(z=-110, relative=True) == CODE_FLOOR and api.sent == []


def test_viam_mirror_transit_refused_before_the_oracle():
    a = _bare(ViamMirrorArm, [])
    a.oracle = _Boom()
    a.api = StubAPI()
    assert a.move_joint_space_to_pose_mm(300, 0, -10) == CODE_FLOOR
