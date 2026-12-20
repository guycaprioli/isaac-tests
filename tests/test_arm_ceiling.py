"""The z ceiling in the arm wrappers (issue #66 layer 1, results/area-4-arm-ceiling.md).

Every wrapper refuses a target, a waypoint or a planned joint path above `ceiling_z_m` with CODE_CEILING before anything
is sent. Offline: FakeArm, a dry-run RealArm over FakeArm, a RealArm over a stub controller (the live path), ViamArm with
a mocked transport, and SimArm's path height on a synthetic chain. No GPU, no controller, no viam-server.
"""
import math
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from cell import link_watch as LW
from cell import motion_outcome as MO
from cell.arm import (CEILING_CLEARANCE_M, CODE_CEILING, CODE_OK, DEFAULT_CEILING_Z_M, QUAD_UNDERSIDE_Z_M, Arm,
                      pose_heights_mm, tool_down_rpy)
from cell.arm_fake import FakeArm
from cell.arm_real import RealArm
from cell.arm_viam import ViamArm

DOWN = tool_down_rpy(0.0)


def fake(**kw):
    a = FakeArm(**kw)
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


# ----- the setting ---------------------------------------------------------------------------------------------------
def test_default_is_the_quad_underside_minus_the_clearance():
    assert QUAD_UNDERSIDE_Z_M == 1.17 and CEILING_CLEARANCE_M == 0.05
    assert DEFAULT_CEILING_Z_M == pytest.approx(1.12)
    assert fake().ceiling_z_m == DEFAULT_CEILING_Z_M and dry_real().ceiling_z_m == DEFAULT_CEILING_Z_M


def test_set_ceiling_validates():
    a = fake()
    a.set_ceiling(1.0)
    assert a.ceiling_z_m == 1.0
    a.set_ceiling(None)
    assert a.ceiling_z_m is None
    for bad in (math.nan, math.inf, "1.1", True):
        with pytest.raises(ValueError):
            a.set_ceiling(bad)


def test_pose_heights_flange_follows_the_tool_axis():
    assert pose_heights_mm([0, 0, 1000, *DOWN], 200.0) == [("TCP", 1000.0), ("flange", pytest.approx(1200.0))]
    up = pose_heights_mm([0, 0, 1000, 0.0, 0.0, 0.0], 200.0)             # tool pointing up: the flange is below the TCP
    assert up[1][1] == pytest.approx(800.0)
    side = pose_heights_mm([0, 0, 1000, 180.0, 90.0, 0.0], 200.0)        # tool horizontal: same height
    assert side[1][1] == pytest.approx(1000.0)
    assert pose_heights_mm([0, 0, 1000, *DOWN]) == [("TCP", 1000.0)]    # no tool length: TCP only


def test_ceiling_code_is_a_fault_never_recovered():
    assert MO.classify(CODE_CEILING) == MO.FAULT and MO.fault_kind(CODE_CEILING) == "ceiling refusal"
    arm = Mock()
    arm.get_err_warn_code.return_value = (0, [0, 0])
    with pytest.raises(MO.ControllerError) as e:
        MO.check(arm, CODE_CEILING, "carry", auto_recover=True)          # negative: auto-recovery does not apply
    arm.recover.assert_not_called()
    assert "ceiling refusal" in e.value.stop_reason() and "-920" in e.value.stop_reason()
    assert CODE_CEILING not in (-901, -902, -903, -904, -905, -906, -907, -911, -912, -913, -914)


# ----- FakeArm -------------------------------------------------------------------------------------------------------
def test_fake_above_is_refused_and_the_arm_stays():
    a = fake()
    assert a.move_to_pose_mm(300, 0, 400) == CODE_OK
    assert a.move_to_pose_mm(300, 0, 1130) == CODE_CEILING
    assert a.get_position()[1][2] == pytest.approx(400)
    assert len(a.ceiling_refusals) == 1 and a.ceiling_refusals[0]["part"] == "TCP"
    assert a.ceiling_refusals[0]["z_mm"] == 1130.0 and a.ceiling_refusals[0]["ceiling_mm"] == 1120.0
    line = a.logs[-1]
    assert line.startswith("RESULT ceiling refused: set_position") and "1130.0 mm" in line and "1120.0 mm ceiling" in line
    assert "[300.0, 0.0, 1130.0" in line and "-920" in line


def test_fake_below_passes():
    a = fake()
    assert a.move_to_pose_mm(300, 0, 1100) == CODE_OK
    assert a.get_position()[1][2] == pytest.approx(1100) and not a.logs


def test_fake_boundary():
    a = fake()
    assert a.move_to_pose_mm(300, 0, 1120.0) == CODE_OK                  # at the ceiling passes
    assert a.move_to_pose_mm(300, 0, 1120.1) == CODE_CEILING            # 0.1 mm over does not
    a.set_ceiling(1.0)
    assert a.move_to_pose_mm(300, 0, 1000.0) == CODE_OK and a.move_to_pose_mm(300, 0, 1000.5) == CODE_CEILING


def test_fake_disabled_with_none():
    a = fake()
    a.set_ceiling(None)
    assert a.move_to_pose_mm(300, 0, 1250) == CODE_OK and not a.logs


def test_fake_relative_and_partial_targets():
    a = fake()
    assert a.move_to_pose_mm(300, 0, 1100) == CODE_OK
    assert a.set_position(z=30, relative=True, wait=True) == CODE_CEILING    # resolves to 1130
    assert a.set_position(z=1150, wait=True) == CODE_CEILING                # absolute, the other fields kept
    assert a.set_position(z=-400, relative=True, wait=True) == CODE_OK      # down is always allowed
    assert a.get_position()[1][2] == pytest.approx(700)


def test_fake_moving_down_from_above_the_ceiling_is_allowed():
    a = fake()
    a.set_ceiling(None)
    assert a.move_to_pose_mm(300, 0, 1200) == CODE_OK
    a.set_ceiling(DEFAULT_CEILING_Z_M)
    assert a.move_to_pose_mm(300, 0, 500) == CODE_OK                     # the line's top is where the arm already is


def test_fake_pose_helpers_are_refused_before_ik():
    a = fake()
    a.ik_fn = Mock(return_value=(0, [0.0] * 6))
    assert a.move_joint_space_to_pose_mm(300, 0, 1200) == CODE_CEILING
    assert a.move_to_pose_rpy_mm(300, 0, 1200, *DOWN) == CODE_CEILING
    assert Arm.move_joint_space_to_pose_rpy_mm(a, 300, 0, 1200, *DOWN) == CODE_CEILING
    a.ik_fn.assert_not_called()
    assert len(a.ceiling_refusals) == 3


def test_fake_flange_with_a_known_tool_length():
    a = fake()
    a.tool_length_mm = 200.0
    assert a.move_to_pose_mm(300, 0, 1000) == CODE_CEILING               # flange at 1200
    assert a.ceiling_refusals[-1]["part"] == "flange" and a.ceiling_refusals[-1]["z_mm"] == pytest.approx(1200.0)
    assert a.move_to_pose_mm(300, 0, 920) == CODE_OK                     # flange at 1120: at the ceiling


def hump_fk(q):
    """A test FK: the TCP rises over the middle of joint 1's travel (z 900 at 0 and 90 deg, 1200 at 45 deg)."""
    return [300.0, 0.0, 900.0 + 300.0 * math.sin(math.radians(2.0 * q[0])), *DOWN]


def test_fake_joint_path_over_the_ceiling_is_refused_though_both_ends_are_below():
    a = fake()
    a.fk_fn = hump_fk
    assert a.set_servo_angle(angle=[90, 0, 0, 0, 0, 0], wait=True) == CODE_CEILING
    assert a.get_servo_angle()[1][0] == 0.0
    r = a.ceiling_refusals[-1]
    # sampled every 2 deg of the largest joint's travel: the top at 45 deg falls between samples (1199.8 mm, 49% or 51%)
    assert r["what"] == "set_servo_angle" and r["z_mm"] == pytest.approx(1200.0, abs=0.5) and "% of the joint path" in a.logs[-1]
    a.set_ceiling(1.25)
    assert a.set_servo_angle(angle=[90, 0, 0, 0, 0, 0], wait=True) == CODE_OK


def rise_fk(q):
    """A test FK: the TCP height is 900 + 10 mm per degree of joint 2."""
    return [300.0, 0.0, 900.0 + 10.0 * q[1], *DOWN]


def test_fake_joint_move_down_from_over_the_ceiling_is_allowed_but_not_up():
    a = fake()
    a.fk_fn = rise_fk
    a.set_ceiling(None)
    assert a.set_servo_angle(angle=[0, 30, 0, 0, 0, 0], wait=True) == CODE_OK          # 1200 mm, a person's jog
    a.set_ceiling(DEFAULT_CEILING_Z_M)
    assert a.set_servo_angle(angle=[0, 35, 0, 0, 0, 0], wait=True) == CODE_CEILING     # higher still
    assert a.set_servo_angle(angle=[0, 25, 0, 0, 0, 0], wait=True) == CODE_CEILING     # lower, but the target is over (1150)
    assert a.set_servo_angle(angle=[0, 10, 0, 0, 0, 0], wait=True) == CODE_OK          # down to 1000: allowed, noted
    assert any("only comes down" in l for l in a.logs)
    a.fk_fn = hump_fk
    a.set_ceiling(None)
    assert a.set_servo_angle(angle=[30, 0, 0, 0, 0, 0], wait=True) == CODE_OK          # 1160 mm, below the hump's top (45 deg)
    a.set_ceiling(DEFAULT_CEILING_Z_M)
    assert a.set_servo_angle(angle=[90, 0, 0, 0, 0, 0], wait=True) == CODE_CEILING     # over the top of the hump (1200), then down
    assert a.set_servo_angle(angle=[0, 0, 0, 0, 0, 0], wait=True) == CODE_OK           # away from it, only down


def test_fake_joint_moves_without_fk_pass_with_one_note():
    a = fake()
    assert a.set_servo_angle(angle=[10, 0, 0, 0, 0, 0], wait=True) == CODE_OK
    assert a.set_servo_angle(angle=[20, 0, 0, 0, 0, 0], wait=True) == CODE_OK
    notes = [l for l in a.logs if "cannot compute joint-path heights" in l]
    assert len(notes) == 1 and "FakeArm" in notes[0]


# ----- RealArm, dry run ----------------------------------------------------------------------------------------------
def test_real_dry_above_is_refused_and_nothing_is_sent():
    a = dry_real()
    assert a.move_to_pose_mm(300, 0, 400) == CODE_OK
    a.calls.clear()
    assert a.move_to_pose_mm(300, 0, 1130) == CODE_CEILING
    assert sent(a, "set_position") == [] and a.shadow.get_position()[1][2] == pytest.approx(400)
    assert "RESULT ceiling refused" in a.logs[-1]


def test_real_dry_below_boundary_and_disabled():
    a = dry_real()
    assert a.move_to_pose_mm(300, 0, 1100) == CODE_OK and len(sent(a, "set_position")) == 1
    assert a.move_to_pose_mm(300, 0, 1120) == CODE_OK
    assert a.move_to_pose_mm(300, 0, 1120.1) == CODE_CEILING
    a.set_ceiling(None)
    assert a.move_to_pose_mm(300, 0, 1250) == CODE_OK
    assert a.shadow.ceiling_z_m is None                                 # the stand-in controller never refuses on its own


def test_real_dry_partial_and_relative_targets_are_resolved_first():
    a = dry_real()
    assert a.move_to_pose_mm(300, 0, 1100) == CODE_OK
    a.calls.clear()
    assert a.set_position(z=1130) == CODE_CEILING                       # absolute, x/y/rpy from the current pose
    assert [k for k, _ in a.calls] == ["get_position"]
    a.calls.clear()
    assert a.set_position(z=30, relative=True) == CODE_CEILING          # relative, resolved once
    assert [k for k, _ in a.calls] == ["get_position"]
    a.calls.clear()
    assert a.set_position(x=300, y=0, z=1000, roll=180, pitch=0, yaw=0, wait=True) == CODE_OK
    assert [k for k, _ in a.calls] == ["set_position"]                  # every field given: no read needed


def test_real_dry_joint_path_with_the_stub_fk():
    a = dry_real()
    a.shadow.fk_fn = hump_fk
    assert a.set_servo_angle(angle=[90, 0, 0, 0, 0, 0], wait=True) == CODE_CEILING
    assert sent(a, "set_servo_angle") == []
    assert a.set_servo_angle(angle=[10, 0, 0, 0, 0, 0], wait=True) == CODE_OK      # 900 -> 1003 mm
    assert a.set_servo_angle(servo_id=1, angle=80.0, relative=True, wait=True) == CODE_CEILING   # 10 -> 90 passes 45
    assert len(sent(a, "set_servo_angle")) == 1


def test_real_dry_joint_moves_without_fk_pass_with_one_note():
    a = dry_real()
    assert a.set_servo_angle(angle=[10, 0, 0, 0, 0, 0], wait=True) == CODE_OK
    assert a.set_servo_angle(servo_id=1, angle=5.0, wait=True) == CODE_OK
    assert len([l for l in a.logs if "cannot compute joint-path heights" in l]) == 1


# ----- RealArm over a stub controller (the hardware path: fail closed) -------------------------------------------------
class StubAPI:
    """The XArmAPI calls RealArm makes on hardware, with the controller's FK as a function."""

    def __init__(self, fk=hump_fk, fk_code=0):
        self.fk, self.fk_code, self.sent = fk, fk_code, []
        self.q = [0.0] * 6
        self.connected = True

    def get_servo_angle(self, servo_id=None, is_radian=False, is_real=False):
        return 0, list(self.q)

    def get_position(self, is_radian=False):
        return 0, [300.0, 0.0, 400.0, *DOWN]

    def get_forward_kinematics(self, angles, input_is_radian=False, return_is_radian=False):
        return (self.fk_code, self.fk(angles)) if self.fk_code == 0 else (self.fk_code, [0.0] * 6)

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
    a.ceiling_fail_closed = True                                         # what the constructor sets without dry_run
    a.logs = []
    a.ceiling_log = a.logs.append
    return a


def test_real_live_joint_path_uses_the_controller_fk():
    api = StubAPI()
    a = live_real(api)
    assert a.set_servo_angle(angle=[90, 0, 0, 0, 0, 0]) == CODE_CEILING
    assert "set_servo_angle" not in api.sent
    assert a.set_servo_angle(angle=[10, 0, 0, 0, 0, 0]) == CODE_OK and api.sent == ["set_servo_angle"]


def test_real_live_fails_closed_when_the_fk_does_not_answer():
    api = StubAPI(fk_code=1)
    a = live_real(api)
    assert a.set_servo_angle(angle=[10, 0, 0, 0, 0, 0]) == CODE_CEILING and api.sent == []
    assert "cannot be computed" in a.logs[-1]
    a.set_ceiling(None)
    assert a.set_servo_angle(angle=[10, 0, 0, 0, 0, 0]) == CODE_OK


def test_real_live_transit_target_refused_before_ik():
    api = StubAPI()
    a = live_real(api)
    assert a.move_joint_space_to_pose_mm(300, 0, 1200) == CODE_CEILING and api.sent == []


def test_real_tool_length_checks_the_flange():
    a = RealArm("192.0.2.10", dry_run=True, tool_length_mm=200.0)
    a.motion_enable(True); a.set_mode(0); a.set_state(0)
    a.ceiling_log = lambda m: None
    assert a.move_to_pose_mm(300, 0, 1000) == CODE_CEILING and a.ceiling_refusals[-1]["part"] == "flange"
    assert a.move_to_pose_mm(300, 0, 900) == CODE_OK


# ----- ViamArm (mocked transport) ------------------------------------------------------------------------------------
@pytest.fixture
def viam_arm():
    a = ViamArm(tool_length_mm=0.0)
    a.connected = lambda: True
    a.get_position = lambda is_radian=None: (0, [300.0, 0.0, 400.0, *DOWN])
    a.get_servo_angle = lambda servo_id=None, is_radian=None, is_real=False: (0, [0.0] * 6)
    a._pose_from_tcp = Mock(return_value="pose")
    a._move_coro = Mock(return_value="coro")
    a._do = Mock(return_value=None)
    a.logs = []
    a.ceiling_log = a.logs.append
    yield a
    a._loop.call_soon_threadsafe(a._loop.stop)


def test_viam_above_is_refused_before_dispatch(viam_arm):
    a = viam_arm
    assert a.set_position(z=1130) == CODE_CEILING
    a._do.assert_not_called()
    assert "ceiling refused" in a.last_error or "-920" in a.logs[-1]


def test_viam_below_boundary_disabled(viam_arm):
    a = viam_arm
    assert a.set_position(z=1100) == CODE_OK and a._do.call_count == 1
    assert a.set_position(z=1120) == CODE_OK and a.set_position(z=1120.1) == CODE_CEILING
    a.set_ceiling(None)
    assert a.set_position(z=1250) == CODE_OK and a._do.call_count == 3


def test_viam_flange_from_its_tool_length(viam_arm):
    a = viam_arm
    a.tool_length_mm = 200.0
    assert a.set_position(z=1000) == CODE_CEILING and a.ceiling_refusals[-1]["part"] == "flange"


def test_viam_joint_moves_pass_with_one_note(viam_arm, monkeypatch):
    pytest.importorskip("viam.proto.common")
    a = viam_arm
    a._apply_speed = Mock()
    a._arm = Mock()
    assert a.set_servo_angle(angle=[10, 0, 0, 0, 0, 0]) == CODE_OK
    assert len([l for l in a.logs if "ViamArm cannot compute joint-path heights" in l]) == 1


def test_viam_world_state_has_the_ceiling_slab(viam_arm):
    """Layer 2: the slab every planned move carries, its underside at the ceiling, following set_ceiling."""
    pytest.importorskip("viam.proto.common")
    a = viam_arm
    slabs = [g for g in a._static_geometries() if g.label == "ceiling"]
    assert len(slabs) == 1
    s = slabs[0]
    assert s.center.z - s.box.dims_mm.z / 2 == pytest.approx(1120.0) and s.box.dims_mm.x >= 2000 and s.box.dims_mm.y >= 2000
    assert any(g.label == "ceiling" for g in a.world_state().obstacles[0].geometries)
    a.set_ceiling(1.0)
    s = [g for g in a.world_state().obstacles[0].geometries if g.label == "ceiling"][0]
    assert s.center.z - s.box.dims_mm.z / 2 == pytest.approx(1000.0)
    a.set_ceiling(None)
    assert not [g for g in a.world_state().obstacles[0].geometries if g.label == "ceiling"]


# ----- SimArm: the whole arm by forward kinematics (synthetic chain) ---------------------------------------------------
def chain():
    """test_link_watch's chain: link 1 a 1 m arm up from a joint about y at the origin, link 2 0.5 m on top."""
    j1 = LW.Joint("j1", "base", "l1", LW.rt(), LW.rt(), (0, 1, 0), 0)
    j2 = LW.Joint("j2", "l1", "l2", LW.rt(None, (0, 0, 1.0)), LW.rt(), (0, 1, 0), 1)
    fk = LW.ChainFK("base", LW.rt(), [j1, j2])
    fk.parts["l1"] = ("l1", np.array([[0, 0, 0.0], [0, 0, 1.0]]))
    fk.parts["l2"] = ("l2", np.array([[0, 0, 0.0], [0, 0, 0.5]]))
    return fk


def test_sim_joint_path_top_is_every_links_highest_point():
    pytest.importorskip("pxr")
    from cell.arm_sim import SimArm
    me = SimpleNamespace(link_fk=chain)
    z, part, frac = SimArm.joint_path_top_mm(me, [0, 180, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0])
    assert z == pytest.approx(1500.0) and part == "l2" and frac == pytest.approx(1.0)
    z, part, frac = SimArm.joint_path_top_mm(me, [-90, 0, 0, 0, 0, 0], [90, 0, 0, 0, 0, 0])   # over the top mid-path
    assert z == pytest.approx(1500.0) and frac == pytest.approx(0.5)


def test_sim_refusal_through_the_base_check():
    """check_ceiling_joints on a FakeArm whose joint_path_top_mm is SimArm's over the synthetic chain."""
    pytest.importorskip("pxr")
    from cell.arm_sim import SimArm
    a = fake()
    a.ceiling_can_check_joints = lambda: True
    a.joint_path_top_mm = lambda q0, q1: SimArm.joint_path_top_mm(SimpleNamespace(link_fk=chain), q0, q1)
    assert a.check_ceiling_joints([90, 0, 0, 0, 0, 0], [90, 90, 0, 0, 0, 0]) == CODE_OK          # lying along x
    assert a.check_ceiling_joints([-90, 0, 0, 0, 0, 0], [90, 0, 0, 0, 0, 0]) == CODE_CEILING     # swings through 1.5 m
    assert a.ceiling_refusals[-1]["part"] == "l2"


# ----- layer 2 in the viam-server configs -------------------------------------------------------------------------------
def test_every_arm_config_has_the_static_ceiling_at_the_default():
    """The sim and bench configs with the arm carry the "ceiling" frame: a slab whose underside is DEFAULT_CEILING_Z_M."""
    import json
    from pathlib import Path
    root = Path(__file__).resolve().parent.parent / "viam"
    checked = []
    for f in sorted(root.glob("*.json")):
        comps = json.loads(f.read_text()).get("components", [])
        if not any(c.get("name") == "arm850" for c in comps):
            continue
        slab = [c for c in comps if c.get("name") == "ceiling"]
        assert len(slab) == 1, f"{f.name}: no ceiling frame"
        fr = slab[0]["frame"]
        g = fr["geometry"]
        assert fr["parent"] == "world" and g["type"] == "box" and g["x"] >= 2000 and g["y"] >= 2000
        assert fr["translation"]["z"] + g["translation"]["z"] - g["z"] / 2 == pytest.approx(DEFAULT_CEILING_Z_M * 1000), f.name
        checked.append(f.name)
    assert {"cell-local.json", "cell-local-real.json"} <= set(checked)
