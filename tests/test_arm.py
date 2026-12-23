"""Contract tests for cell.arm on FakeArm and RealArm(dry_run=True).

Run inside the Isaac venv: ``python -m pytest tests/test_arm.py -q``.
"""
import inspect
import logging
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from cell import arm as A                      # noqa: E402
from cell.arm import Arm, tool_down_rpy        # noqa: E402
from cell.arm_fake import FakeArm, HOME_POSITION_MM_DEG   # noqa: E402
from cell.arm_real import RealArm              # noqa: E402

try:
    from xarm.wrapper import XArmAPI
except ImportError:                            # pragma: no cover
    XArmAPI = None

SDK_SUBSET = [
    "connect", "disconnect", "motion_enable", "set_mode", "set_state", "get_state", "get_err_warn_code",
    "clean_error", "emergency_stop", "set_position", "get_position", "set_servo_angle", "get_servo_angle",
    "set_vacuum_gripper", "get_vacuum_gripper", "set_gripper_enable", "set_gripper_position",
    "get_gripper_position",
]


def ready(a):
    """The SDK's bring-up sequence."""
    assert a.motion_enable(True) == 0
    assert a.set_mode(0) == 0
    assert a.set_state(0) == 0
    return a


def fake_of(a):
    """The in-memory state behind either backend."""
    return a if isinstance(a, FakeArm) else a.shadow


@pytest.fixture(params=["fake", "real_dry"])
def arm(request):
    if request.param == "fake":
        return ready(FakeArm())
    return ready(RealArm("192.0.2.10", dry_run=True))


# ----- the interface matches XArmAPI -----------------------------------------
@pytest.mark.skipif(XArmAPI is None, reason="xarm-python-sdk not installed")
@pytest.mark.parametrize("name", SDK_SUBSET)
def test_signature_matches_sdk(name):
    sdk = inspect.signature(getattr(XArmAPI, name))
    ours = inspect.signature(getattr(Arm, name))
    sdk_names = [p for p in sdk.parameters if p != "self" and sdk.parameters[p].kind != inspect.Parameter.VAR_KEYWORD]
    our_names = [p for p in ours.parameters if p != "self" and ours.parameters[p].kind != inspect.Parameter.VAR_KEYWORD]
    takes_kwargs = any(p.kind == inspect.Parameter.VAR_KEYWORD for p in ours.parameters.values())
    missing = [n for n in sdk_names if n not in our_names]
    assert not missing or takes_kwargs, f"{name}: Arm lacks {missing}"
    shared = [n for n in sdk_names if n in our_names]
    assert shared == [n for n in our_names if n in shared], f"{name}: parameter order differs from the SDK"
    for n in shared:
        assert sdk.parameters[n].default == ours.parameters[n].default, f"{name}.{n}: default differs from the SDK"


@pytest.mark.parametrize("cls", [FakeArm, lambda: RealArm("x", dry_run=True)])
def test_backends_implement_every_method(cls):
    a = cls()
    for name in SDK_SUBSET + ["move_to_pose_mm", "connected"]:
        assert hasattr(a, name), name
    assert not inspect.isabstract(type(a))


def test_degrees_only():
    with pytest.raises(ValueError):
        FakeArm(is_radian=True)
    with pytest.raises(ValueError):
        RealArm("x", dry_run=True, is_radian=True)


# ----- bring-up, connection and readiness ------------------------------------
def test_bring_up_sequence(arm):
    assert arm.connected
    assert arm.get_state() == (0, A.STATE_SLEEPING)
    assert arm.get_err_warn_code() == (0, [0, 0])
    code, pos = arm.get_position()
    assert code == 0 and pos == pytest.approx(HOME_POSITION_MM_DEG)
    code, ang = arm.get_servo_angle()
    assert code == 0 and ang == [0.0] * 6


@pytest.mark.parametrize("make", [lambda: FakeArm(do_not_open=True), lambda: RealArm("x", dry_run=True, do_not_open=True)])
def test_not_connected_codes(make):
    a = make()
    assert not a.connected
    assert a.set_position(300, 0, 200, 180, 0, 0) == A.CODE_NOT_CONNECTED
    assert a.motion_enable(True) == A.CODE_NOT_CONNECTED
    code, _ = a.get_position()
    assert code == A.CODE_NOT_CONNECTED
    a.connect()
    assert a.connected
    a.disconnect()
    assert not a.connected


def test_motion_refused_until_enabled_and_in_motion_state():
    a = FakeArm()
    assert a.set_position(300, 0, 200, 180, 0, 0) == A.CODE_STATE_NOT_READY
    a.motion_enable(True)
    a.set_mode(0)
    assert a.set_position(300, 0, 200, 180, 0, 0) == A.CODE_STATE_NOT_READY
    a.set_state(0)
    assert a.set_position(300, 0, 200, 180, 0, 0, wait=True) == 0
    a.set_mode(1)
    assert a.set_servo_angle(angle=[0] * 6) == A.CODE_STATE_NOT_READY


# ----- units, return codes ---------------------------------------------------
def test_set_position_mm_deg_round_trip(arm):
    assert arm.set_position(x=400, y=-150, z=120.5, roll=180, pitch=0, yaw=45, speed=200, mvacc=2000, wait=True) == 0
    code, pos = arm.get_position()
    assert code == 0
    assert pos == pytest.approx([400, -150, 120.5, 180, 0, 45])


def test_set_position_none_keeps_last_value(arm):
    arm.set_position(400, 0, 200, 180, 0, 0, wait=True)
    assert arm.set_position(z=50, wait=True) == 0
    assert arm.get_position()[1] == pytest.approx([400, 0, 50, 180, 0, 0])


def test_set_position_relative(arm):
    arm.set_position(400, 0, 200, 180, 0, 0, wait=True)
    assert arm.set_position(x=10, y=-20, relative=True, wait=True) == 0
    assert arm.get_position()[1] == pytest.approx([410, -20, 200, 180, 0, 0])


@pytest.mark.parametrize("kw, code", [
    (dict(x=300, y=0, z=2000, roll=180, pitch=0, yaw=0), A.CODE_TCP_LIMIT),
    (dict(x=1500, y=0, z=200, roll=180, pitch=0, yaw=0), A.CODE_TCP_LIMIT),
    (dict(x=300, y=0, z=200, roll=180, pitch=0, yaw=0, speed=5000), A.CODE_OUT_OF_RANGE),
    (dict(x=300, y=0, z=200, roll=180, pitch=0, yaw=0, speed=0), A.CODE_OUT_OF_RANGE),
    (dict(x=300, y=0, z=200, roll=math.pi, pitch=0, yaw=0, is_radian=True), A.CODE_PARAM_ERROR),
    (dict(x=float("nan"), y=0, z=200, roll=180, pitch=0, yaw=0), A.CODE_PARAM_ERROR),
    (dict(x="300", y=0, z=200, roll=180, pitch=0, yaw=0), A.CODE_PARAM_ERROR),
])
def test_set_position_bad_calls_return_codes_and_do_not_move(arm, kw, code):
    before = arm.get_position()[1]
    assert arm.set_position(**kw) == code
    assert arm.get_position()[1] == before


def test_set_servo_angle_round_trip(arm):
    target = [30, -20, -40, 10, 60, 90]
    assert arm.set_servo_angle(angle=target, speed=50, mvacc=500, wait=True) == 0
    code, ang = arm.get_servo_angle()
    assert code == 0 and ang == pytest.approx(target)
    assert arm.set_servo_angle(servo_id=2, angle=-45, wait=True) == 0
    assert arm.get_servo_angle(servo_id=2) == (0, pytest.approx(-45))
    assert arm.get_servo_angle()[1][1] == pytest.approx(-45)


@pytest.mark.parametrize("kw, code", [
    (dict(angle=[0, 0, 10, 0, 0, 0]), A.CODE_JOINT_LIMIT),        # J3 max is 3.5
    (dict(angle=[0, 140, 0, 0, 0, 0]), A.CODE_JOINT_LIMIT),       # J2 max is 132
    (dict(servo_id=5, angle=130), A.CODE_JOINT_LIMIT),            # J5 max is 124
    (dict(angle=[0, 0, 0, 0, 0]), A.CODE_PARAM_ERROR),            # five joints
    (dict(angle=[0] * 6, is_radian=True), A.CODE_PARAM_ERROR),
    (dict(servo_id=7, angle=0), A.CODE_PARAM_ERROR),
    (dict(angle=[0] * 6, speed=1000), A.CODE_OUT_OF_RANGE),
])
def test_set_servo_angle_bad_calls(arm, kw, code):
    assert arm.set_servo_angle(**kw) == code
    assert arm.get_servo_angle()[1] == [0.0] * 6


def test_getters_return_code_first(arm):
    for getter in (arm.get_state, arm.get_err_warn_code, arm.get_position, arm.get_servo_angle,
                   arm.get_vacuum_gripper, arm.get_gripper_position):
        out = getter()
        assert isinstance(out, tuple) and len(out) == 2 and out[0] == 0, getter.__name__
    for setter in (arm.motion_enable, arm.set_mode, arm.set_state, arm.clean_error):
        assert isinstance(setter(), int), setter.__name__
    ready(arm)


# ----- tool-down pose --------------------------------------------------------
def test_tool_down_rpy_points_down_for_any_yaw():
    for yaw in (0, 37, -90, 180):
        roll, pitch, y = tool_down_rpy(yaw)
        assert (roll, pitch, y) == (180.0, 0.0, yaw)
        # R = Rz(yaw) Ry(pitch) Rx(roll); the tool z axis must be -z
        r, p, w = (math.radians(v) for v in (roll, pitch, y))
        rx = [[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]]
        ry = [[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]]
        rz = [[math.cos(w), -math.sin(w), 0], [math.sin(w), math.cos(w), 0], [0, 0, 1]]

        def mul(m, v):
            return [sum(m[i][k] * v[k] for k in range(3)) for i in range(3)]

        tool_z = mul(rz, mul(ry, mul(rx, [0, 0, 1])))
        assert tool_z == pytest.approx([0, 0, -1], abs=1e-12)


def test_move_to_pose_mm_fills_tool_down(arm):
    assert arm.move_to_pose_mm(500, 100, 20, yaw_deg=30, speed=300) == 0
    assert arm.get_position()[1] == pytest.approx([500, 100, 20, 180, 0, 30])
    name, kw = [c for c in arm.calls if c[0] == "set_position"][-1]
    sent = {k: kw[k] for k in ("x", "y", "z", "roll", "pitch", "yaw", "speed", "wait")}
    assert sent == dict(x=500, y=100, z=20, roll=180.0, pitch=0.0, yaw=30.0, speed=300, wait=True)


def test_move_to_pose_mm_without_tool_down_keeps_orientation(arm):
    arm.set_position(400, 0, 200, 170, 10, 5, wait=True)
    assert arm.move_to_pose_mm(450, 50, 100, tool_down=False) == 0
    assert arm.get_position()[1] == pytest.approx([450, 50, 100, 170, 10, 5])


def test_move_to_pose_mm_rejects_bad_numbers(arm):
    assert arm.move_to_pose_mm(float("inf"), 0, 100) == A.CODE_PARAM_ERROR
    assert arm.move_to_pose_mm(300, 0, 100, yaw_deg=None) == A.CODE_PARAM_ERROR
    assert arm.move_to_pose_mm(300, 0, 5000) == A.CODE_TCP_LIMIT


# ----- end effectors ---------------------------------------------------------
def test_vacuum_gripper_states(arm):
    f = fake_of(arm)
    assert arm.get_vacuum_gripper() == (0, A.VACUUM_OFF)
    assert arm.set_vacuum_gripper(True) == 0
    assert arm.get_vacuum_gripper() == (0, A.VACUUM_ON_EMPTY)
    f.object_under_cup = True
    assert arm.get_vacuum_gripper() == (0, A.VACUUM_ON_HOLDING)
    assert arm.set_vacuum_gripper(True, wait=True) == 0
    assert arm.set_vacuum_gripper(False) == 0
    assert arm.get_vacuum_gripper() == (0, A.VACUUM_OFF)
    f.object_under_cup = False
    assert arm.set_vacuum_gripper(True, wait=True, timeout=1) == A.CODE_SUCTION_CUP_TOUT


def test_finger_gripper(arm):
    assert arm.set_gripper_position(400) == A.CODE_STATE_NOT_READY
    assert arm.set_gripper_enable(True) == 0
    assert arm.set_gripper_position(400, wait=True) == 0
    assert arm.get_gripper_position() == (0, 400)
    assert arm.set_gripper_position(900) == A.CODE_PARAM_ERROR
    assert arm.set_gripper_position(0, auto_enable=True) == 0


# ----- error state handling --------------------------------------------------
def test_error_blocks_motion_until_cleared_and_re_enabled(arm):
    f = fake_of(arm)
    f.inject_error(22)   # collision
    assert arm.get_err_warn_code() == (0, [22, 0])
    assert arm.set_position(300, 0, 200, 180, 0, 0) == A.CODE_HAS_ERROR
    assert arm.set_servo_angle(angle=[0] * 6) == A.CODE_HAS_ERROR
    assert arm.motion_enable(True) == A.CODE_HAS_ERROR
    assert arm.set_state(0) == A.CODE_HAS_ERROR
    assert arm.clean_error() == 0
    assert arm.get_err_warn_code() == (0, [0, 0])
    # as the SDK documents: enable and set state again after clean_error
    assert arm.set_position(300, 0, 200, 180, 0, 0) == A.CODE_STATE_NOT_READY
    assert arm.motion_enable(True) == 0
    assert arm.set_state(0) == 0
    assert arm.set_position(300, 0, 200, 180, 0, 0, wait=True) == 0


def test_emergency_stop_halts_and_needs_re_enable():
    a = ready(FakeArm())
    a.set_position(200, 0, 140.5, 180, 0, 0, wait=True)
    assert a.set_position(x=1000, speed=100) == 0       # 800 mm at 100 mm/s: 8 s, not waited
    a.advance(2)
    assert a.get_state() == (0, A.STATE_MOVING)
    a.emergency_stop()
    assert a.get_state() == (0, A.STATE_STOPPED)
    x = a.get_position()[1][0]
    assert 200 < x < 1000 and x == pytest.approx(400)
    a.advance(10)
    assert a.get_position()[1][0] == pytest.approx(400)    # stays put
    assert a.set_position(x=500) == A.CODE_STATE_NOT_READY
    assert a.motion_enable(True) == 0 and a.set_state(0) == 0
    assert a.set_position(x=500, wait=True) == 0
    assert a.get_vacuum_gripper() == (0, A.VACUUM_OFF)


def test_emergency_stop_dry_run_logs(caplog):
    a = ready(RealArm("192.0.2.10", dry_run=True))
    with caplog.at_level(logging.INFO, logger="cell.arm_real"):
        a.emergency_stop()
    assert any("emergency_stop" in r.getMessage() for r in caplog.records)
    assert a.get_state() == (0, A.STATE_STOPPED)


# ----- the fake's time model -------------------------------------------------
def test_fake_time_model_and_wait_timeout():
    a = ready(FakeArm())
    a.set_position(200, 0, 140.5, 180, 0, 0, wait=True)
    assert a.set_position(x=700, speed=100) == 0           # 5 s
    assert a.get_state() == (0, A.STATE_MOVING)
    a.advance(2.5)
    assert a.get_position()[1][0] == pytest.approx(450)
    a.advance(2.5)
    assert a.get_state() == (0, A.STATE_SLEEPING)
    assert a.get_position()[1][0] == pytest.approx(700)
    assert a.set_position(x=200, speed=100, wait=True, timeout=1) == A.CODE_WAIT_FINISH_TIMEOUT
    assert a.get_position()[1][0] == pytest.approx(600)
    assert a.set_servo_angle(angle=[90, 0, 0, 0, 0, 0], speed=45) == 0   # 2 s
    a.advance(1)
    assert a.get_servo_angle(servo_id=1) == (0, pytest.approx(45))


def test_fake_realtime_clock_sleeps():
    import time
    a = ready(FakeArm(realtime=True))
    a.set_position(200, 0, 140.5, 180, 0, 0, wait=True)
    t0 = time.monotonic()
    assert a.set_position(x=220, speed=200, wait=True) == 0    # 20 mm at 200 mm/s = 0.1 s
    assert time.monotonic() - t0 >= 0.09


# ----- RealArm specifics -----------------------------------------------------
def test_real_dry_run_never_touches_sdk(caplog):
    a = RealArm("192.0.2.10", dry_run=True)
    assert a.api is None and isinstance(a.shadow, FakeArm)
    with caplog.at_level(logging.INFO, logger="cell.arm_real"):
        ready(a)
        assert a.move_to_pose_mm(400, 0, 50) == 0
    msgs = [r.getMessage() for r in caplog.records]
    assert any("dry run set_position" in m and "'roll': 180.0" in m for m in msgs)
    assert [c[0] for c in a.calls] == ["motion_enable", "set_mode", "set_state", "set_position"]


def test_real_refuses_bad_units_before_sending(caplog):
    a = ready(RealArm("192.0.2.10", dry_run=True))
    n = len(a.calls)
    with caplog.at_level(logging.ERROR, logger="cell.arm_real"):
        assert a.set_position(300, 0, 200, math.pi, 0, 0, is_radian=True) == A.CODE_PARAM_ERROR
        assert a.set_servo_angle(angle=[0, 0, 50, 0, 0, 0]) == A.CODE_JOINT_LIMIT
    assert len(a.calls) == n
    assert sum("refused" in r.getMessage() for r in caplog.records) == 2


@pytest.mark.skipif(XArmAPI is None, reason="xarm-python-sdk not installed")
def test_real_passes_through_to_sdk_without_hardware():
    a = RealArm("192.0.2.10", do_not_open=True)      # builds XArmAPI, opens nothing
    assert isinstance(a.api, XArmAPI) and not a.connected
    assert a.set_position(300, 0, 200, 180, 0, 0) == A.CODE_NOT_CONNECTED
    code, _ = a.get_position()
    assert code == A.CODE_NOT_CONNECTED
    assert a.move_to_pose_mm(300, 0, 200) == A.CODE_NOT_CONNECTED
    assert a.api.default_is_radian is False


# ----- a sorting-program-shaped sequence runs on both -----------------------
def pick_and_place(a, pick_xy, place_xy, hover=120, pick_z=15):
    """A program written against XArmAPI: only contract calls, degrees and mm."""
    if a.move_to_pose_mm(pick_xy[0], pick_xy[1], hover) != 0:
        return False
    if a.move_to_pose_mm(pick_xy[0], pick_xy[1], pick_z, speed=50) != 0:
        return False
    if a.set_vacuum_gripper(True, wait=True, timeout=2) != 0:
        return False
    a.move_to_pose_mm(pick_xy[0], pick_xy[1], hover)
    a.move_to_pose_mm(place_xy[0], place_xy[1], hover, yaw_deg=90)
    a.move_to_pose_mm(place_xy[0], place_xy[1], pick_z + 10, yaw_deg=90, speed=50)
    a.set_vacuum_gripper(False)
    return a.move_to_pose_mm(place_xy[0], place_xy[1], hover, yaw_deg=90) == 0


def test_pick_and_place_runs_on_both_backends(arm):
    fake_of(arm).object_under_cup = True
    assert pick_and_place(arm, (450, 200), (-300, 400))
    assert arm.get_position()[1] == pytest.approx([-300, 400, 120, 180, 0, 90])
    assert arm.get_vacuum_gripper() == (0, A.VACUUM_OFF)
    fake_of(arm).object_under_cup = False
    assert not pick_and_place(arm, (450, 200), (-300, 400))   # nothing to grip: program sees the code


# ----- area 4: the wrist branch rule for straight lines -------------------------------------
def test_nearest_branch_takes_the_wrist_twin_when_the_arm_is_in_that_family():
    # the controller's solution (J4 0, J5 -44) and the arm sitting in the twin family (J4 180, J5 +44)
    cur = [135, -45, -89, 180, 44, -90]
    q = [135, -45, -89, 0, -44, 90]
    out = A.nearest_branch(q, cur)
    assert list(out) == [135, -45, -89, 180, 44, -90]
    # with the flip forbidden the twin is still right: it is the family the arm is already in
    assert list(A.nearest_branch(q, cur, allow_flip=False)) == [135, -45, -89, 180, 44, -90]


def test_nearest_branch_without_flip_never_changes_wrist_family():
    cur = [135, -45, -89, 0, -44, 170]
    # a solution that, unwrapped, would be nearest as the twin only through J6: the family must hold
    q = [135, -45, -89, 0, -44, -170]
    out = A.nearest_branch(q, cur, allow_flip=False)
    assert abs(out[3] - cur[3]) <= 90 and not A.wrist_half_turn(cur, out)
    assert out[5] == 190.0           # J6 unwrapped toward the current value, no half turn


def test_wrist_half_turn_flags_joint_4_or_6_turning_more_than_a_quarter():
    assert A.wrist_half_turn([0, 0, 0, 0, -44, 0], [0, 0, 0, 180, 44, 180])
    assert A.wrist_half_turn([0, 0, 0, 0, -44, 0], [0, 0, 0, 0, -44, 95])
    assert not A.wrist_half_turn([0, 0, 0, 0, -44, 0], [0, 0, 0, 30, -40, -60])


def test_inverse_kinematics_default_says_not_ready():
    arm = FakeArm(); arm.connect()
    code, q = arm.inverse_kinematics(500, 0, 150, 180, 0, 0)
    assert code == A.CODE_NOT_READY and q is None


# ----- issue #158 (FMEA S3): no joint-1 sweep across the station's side -------------------------
def test_j1_crosses_only_strictly_inside_the_move():
    assert A.j1_crosses(-276.0, -54.0, -90.0) and A.j1_crosses(84.0, -126.0, -90.0)
    assert not A.j1_crosses(84.0, -54.0, -90.0) and not A.j1_crosses(84.0, 234.0, -90.0)
    assert not A.j1_crosses(-90.0, -126.0, -90.0) and not A.j1_crosses(270.0, 234.0, -90.0)   # from the line itself
    assert A.j1_crosses(-100.0, 280.0, -90.0)                                                    # once round: crosses 270


def test_nearest_branch_with_a_cut_takes_the_way_round_that_does_not_cross_it():
    pile = [84.1, -22.5, -53.9, 0.0, -31.6, -5.4]
    google_1 = [-126.0, -17.7, -47.4, 0.0, -29.7, 28.0]
    motorola_1 = [-54.0, -17.7, -47.4, 0.0, -29.7, 9.5]
    assert A.nearest_branch(motorola_1, pile, j1_cut=-90.0)[0] == -54.0          # east of the pile: the short way, east
    assert A.nearest_branch(google_1, pile, j1_cut=-90.0)[0] == 234.0            # west: round by the west, not the south
    assert A.nearest_branch(google_1, pile)[0] == 234.0                          # (the old rule agrees here)
    # wound up at the pile (the #158 diagnosis run): the short way east would pass -360, the old rule turns through the
    # south; with the cut there is no branch inside the limits that avoids it, so the old answer stands (the loop raises
    # the transit over the station instead, FMEA S3)
    wound = [-275.9] + pile[1:]
    assert A.nearest_branch(motorola_1, wound)[0] == -54.0
    assert A.nearest_branch(motorola_1, wound, j1_cut=-90.0)[0] == -54.0
    # back to the pile from the east side with the cut: never through the south
    east = [-54.0] + motorola_1[1:]
    assert A.nearest_branch(pile, east, j1_cut=-90.0)[0] == 84.1
    # a short move across the south (pad to pad, as the clean-up may ask) goes round the other way instead
    assert A.nearest_branch(google_1, east)[0] == -126.0                         # the old rule: 72 deg through the south
    assert A.nearest_branch(google_1, east, j1_cut=-90.0)[0] == 234.0
