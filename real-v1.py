"""First contact with the real UFACTORY 850 through the xArm SDK (docs/arm-day.md section C).

Two passes. The dry run comes first and always: ``RealArm(ip, dry_run=True)`` logs every call
and answers from an in-memory FakeArm, so the script's own path is exercised with no
controller. Then, only with ``LIVE=1``, the live pass: ``RealArm(ip)`` over ``XArmAPI`` with
the SDK defaults, reads only (version, state, error and warning codes, joint angles, servo
feedback, the TCP pose, the controller's FK/IK round trip for the zero pose and the plan's
IK check pose, TCP offset and load, collision sensitivity, reduced-mode settings), each
compared with the Docker simulator's answers from arm-docker-v1 (results/control-stack.md),
the client-side refusals (-6 TCP envelope, -7 joint limit, -8 speed; they never reach the
controller) and, last, one motion: joint 1 by +5 degrees at 10 deg/s with wait, and back.
Ctrl-C at any point calls emergency_stop() and exits.

    python real-v1.py                       dry run only
    LIVE=1 python real-v1.py                dry run, then the live pass with the one move
    LIVE=1 NO_MOVE=1 python real-v1.py      live pass, reads only
Environment: ARM_IP (default 127.0.0.1, the Docker simulator; the real controller's address on
arm day), SIMULATOR=1 adds the flags UFACTORY recommends for the simulator (baud_checkset=False,
check_joint_limit=False; its serial number is blank). The real arm must not need them. The
move is refused unless the controller reports state 2 (idle), no error and the arm within 1
degree of where the script found it, and it is done with the e-stop person at the button.
Controller lock (~/.cell-locks/controller) for the live pass: it moves the arm.
"""
import json
import logging
import math
import os
import signal
import sys
import time

import numpy as np

from cell import calibration as C
from cell.arm import tool_down_rpy, CODE_TCP_LIMIT, CODE_JOINT_LIMIT, CODE_OUT_OF_RANGE
from cell.arm_real import RealArm

IP = os.environ.get("ARM_IP", "127.0.0.1")
LIVE = os.environ.get("LIVE") == "1"
NO_MOVE = os.environ.get("NO_MOVE") == "1"
SIMULATOR = os.environ.get("SIMULATOR") == "1"
MOVE_DEG, MOVE_SPEED, MOVE_ACC = 5.0, 10.0, 50.0

# The Docker controller simulator's answers (arm-docker-v1.log, firmware v2.4.0, type 12 = 850).
KNOWN = {
    "version": "6,12, ,XX0000,v2.4.0",
    "zero_pose": [150.0, 0.0, 238.0, 180.0, 0.0, 0.0],          # the flange at all joints zero (zero TCP offset); roll 180 or -180
    "ik_pose": [500.0, 100.0, 150.0, *tool_down_rpy(30.0)],
    "ik_joints": [11.31, -46.76, -57.36, 0.0, -10.6, -18.69],
    "codes": {"tcp_envelope": CODE_TCP_LIMIT, "joint_limit": CODE_JOINT_LIMIT, "speed": CODE_OUT_OF_RANGE},
    "vacuum_state_no_device": -1,
}


def say(msg):
    print("RESULT " + msg, flush=True)


def compare(label, got, want, tol=None):
    """Print got against want; numbers within tol (or exact) are 'match'."""
    if tol is None:
        ok = got == want
    else:
        try:
            g = np.asarray(got, dtype=float).reshape(-1)
            w = np.asarray(want, dtype=float).reshape(-1)
            ok = g.shape == w.shape and bool(np.all(np.abs(g - w) <= tol))
        except Exception:
            ok = False
    say(f"{label}: {got}  (simulator: {want}) -> {'match' if ok else 'DIFFERS'}")
    return ok


def angle_diff(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


def run_pass(arm, live):
    """Everything but the move. Returns the joint angles read (for the move's guard)."""
    tag = "live" if live else "dry run"
    t0 = time.time()
    arm.connect()
    say(f"[{tag}] connected to {IP}: {arm.connected} in {time.time() - t0:.2f} s")
    api = arm.api
    T_off = np.eye(4)
    if api is not None:
        code, ver = api.get_version()
        compare(f"[{tag}] version (code {code})", str(ver).strip(), KNOWN["version"])
        say(f"[{tag}] device type {api.device_type}, axes {api.axis}, sn {api.sn!r}")
        # The SDK's tcp_offset, tcp_load and collision_sensitivity properties are filled from the
        # controller's report stream, which starts about a second after connecting; read too early
        # they are the SDK's zero defaults (seen on the simulator: [0, 0, 0, ...] at once, the real
        # [0, 0, 200, ...] at 1.5 s). Wait for the first report.
        t_rep = time.time()
        while time.time() - t_rep < 3.0 and not getattr(api, "_arm", None) is None and not api.connected:
            time.sleep(0.1)
        time.sleep(1.5)
        say(f"[{tag}] report stream settled {time.time() - t_rep:.1f} s after connect")
        T_off = C.matrix_from_xarm_pose(api.tcp_offset)
    else:
        say(f"[{tag}] version: not on the Arm contract, no SDK in a dry run (shadow FakeArm answers the rest)")
    code, state = arm.get_state()
    say(f"[{tag}] get_state: code {code}, state {state} ({ {1: 'moving', 2: 'sleeping/idle', 3: 'paused', 4: 'stopped'}.get(state, '?')})")
    code, ew = arm.get_err_warn_code()
    say(f"[{tag}] error/warn codes: code {code}, error {ew[0]}, warn {ew[1]}")
    t = time.perf_counter(); code, q = arm.get_servo_angle(); dt_poll = (time.perf_counter() - t) * 1000
    q = list(q)[:6] if code == 0 else []
    say(f"[{tag}] joints (deg): code {code}, {np.round(q, 3).tolist()}; poll {dt_poll:.2f} ms")
    code, qr = arm.get_servo_angle(is_real=True)
    say(f"[{tag}] servo feedback is_real=True: code {code}, {np.round(list(qr)[:6], 3).tolist() if code == 0 else qr} "
        f"(the simulator left these at zero; the arm should match the joints above)")
    code, pose = arm.get_position()
    say(f"[{tag}] TCP pose (mm, deg): code {code}, {np.round(pose, 2).tolist()}")
    if api is not None:
        # zero pose through the controller's own kinematics, no motion
        code, fk0 = api.get_forward_kinematics([0.0] * 6, input_is_radian=False, return_is_radian=False)
        if code == 0:
            fk0 = [float(v) for v in fk0[:6]]
            # FK reports the TCP; take the controller's TCP offset back off to get the flange, which
            # is what the simulator's zero-pose answer and the Isaac model's link6 are.
            fl0 = C.xarm_pose_from_matrix(C.matrix_from_xarm_pose(fk0) @ C.invert(T_off))
            fl0c = fl0[:3] + [abs(fl0[3])] + fl0[4:]          # roll -180 and 180 are the same orientation
            ok = np.allclose(fl0c[:3], KNOWN["zero_pose"][:3], atol=0.05) and np.allclose(fl0c[3:], KNOWN["zero_pose"][3:], atol=0.05)
            say(f"[{tag}] FK of all joints zero: TCP {np.round(fk0, 2).tolist()}, flange {np.round(fl0, 2).tolist()} "
                f"(simulator flange: {KNOWN['zero_pose']}, roll +-180 alike) -> {'match' if ok else 'DIFFERS'}")
            code, q0 = api.get_inverse_kinematics(fk0, input_is_radian=False, return_is_radian=False)
            if code == 0:
                q0 = [float(v) for v in q0[:6]]
                err = max(angle_diff(a, 0.0) for a in q0)
                say(f"[{tag}] IK of that pose: {np.round(q0, 3).tolist()}, round trip {err:.3f} deg from zero ({'ok' if err < 0.1 else 'DIFFERS'})")
            else:
                say(f"[{tag}] IK of the zero pose refused: code {code}")
        else:
            say(f"[{tag}] get_forward_kinematics refused: code {code}")
        # The plan's IK check pose is a flange pose (the simulator had no TCP offset on Dec 17):
        # ask for the TCP that puts the flange there.
        ik_tcp = C.xarm_pose_from_matrix(C.matrix_from_xarm_pose(KNOWN["ik_pose"]) @ T_off)
        code, qik = api.get_inverse_kinematics(ik_tcp, input_is_radian=False, return_is_radian=False)
        if code == 0:
            compare(f"[{tag}] IK of flange {[round(v, 1) for v in KNOWN['ik_pose']]} (TCP {[round(v, 1) for v in ik_tcp]})",
                    np.round([float(v) for v in qik[:6]], 2).tolist(), KNOWN["ik_joints"], tol=0.1)
        else:
            say(f"[{tag}] IK of the plan's check pose refused: code {code}")
        say(f"[{tag}] TCP offset (mm, deg): {api.tcp_offset}  (the simulator carries 200 mm set by an earlier session or the Viam cup frame; "
            f"expect zero on a fresh arm, then set_tcp_offset to the measured cup)")
        say(f"[{tag}] TCP load: {api.tcp_load} (kg, centre mm)")
        say(f"[{tag}] collision sensitivity: {api.collision_sensitivity} (0 off .. 5; vendor default 3 on hardware)")
        code, rm = api.get_reduced_mode()
        code2, rs = api.get_reduced_states()
        if code2 == 0 and isinstance(rs, (list, tuple)) and len(rs) >= 4:
            say(f"[{tag}] reduced mode {rm} (code {code}); boundary x[{rs[1][1]}, {rs[1][0]}] y[{rs[1][3]}, {rs[1][2]}] z[{rs[1][5]}, {rs[1][4]}] mm, "
                f"max tcp {rs[2]} mm/s, max joint {rs[3]} deg/s" + (f", joint ranges {rs[4]}, boundary on {rs[5]}, rebound on {rs[6]}" if len(rs) >= 7 else ""))
        else:
            say(f"[{tag}] reduced mode {rm} (code {code}); get_reduced_states code {code2}: {rs}")
        try:
            say(f"[{tag}] state report: mode {api.mode}, state {api.state}, error {api.error_code}, warn {api.warn_code}, "
                f"motor enabled {getattr(api, 'motor_enable_states', '?')}")
        except Exception as exc:
            say(f"[{tag}] state report unavailable ({exc})")
    # client-side refusals: the range checks in cell.arm run before anything is sent, no motion
    c1 = arm.set_position(x=2000, y=0, z=200, roll=180, pitch=0, yaw=0, wait=True)
    c2 = arm.set_servo_angle(angle=[0, 0, 10, 0, 0, 0], wait=True)
    c3 = arm.set_position(x=300, y=0, z=200, roll=180, pitch=0, yaw=0, speed=5000, wait=True)
    compare(f"[{tag}] refusal codes (TCP envelope, joint limit, speed)", [c1, c2, c3],
            [KNOWN["codes"]["tcp_envelope"], KNOWN["codes"]["joint_limit"], KNOWN["codes"]["speed"]])
    code, vac = arm.get_vacuum_gripper()
    say(f"[{tag}] vacuum gripper state: code {code}, {vac} (simulator without a device: {KNOWN['vacuum_state_no_device']}; -1 off, 0 on empty, 1 holding)")
    return q


def do_move(arm, q_seen):
    """Joint 1 by +MOVE_DEG at MOVE_SPEED with wait, then back. Guarded."""
    code, state = arm.get_state()
    _, ew = arm.get_err_warn_code()
    c, q = arm.get_servo_angle()
    q = list(q)[:6]
    if code != 0 or state != 2 or ew[0] != 0:
        say(f"[live] move refused by the script: state {state}, error {ew[0]} (need idle and clear)")
        return
    if not q_seen or max(angle_diff(a, b) for a, b in zip(q, q_seen)) > 1.0:
        say(f"[live] move refused by the script: the arm moved since it was read ({np.round(q, 2).tolist()} vs {np.round(q_seen, 2).tolist()})")
        return
    say(f"[live] bring-up: motion_enable {arm.motion_enable(True)}, set_mode {arm.set_mode(0)}, set_state {arm.set_state(0)}")
    target = q[0] + MOVE_DEG
    for label, angle in (("out", target), ("back", q[0])):
        t = time.perf_counter()
        code = arm.set_servo_angle(servo_id=1, angle=angle, speed=MOVE_SPEED, mvacc=MOVE_ACC, wait=True)
        dt = time.perf_counter() - t
        c2, q2 = arm.get_servo_angle()
        at_return = q2[0]
        # Did wait=True really wait? Poll until joint 1 stops changing (the Docker simulator
        # returned 3 degrees early once) and report the extra settle time.
        t_settle = time.perf_counter()
        last = q2[0]
        while time.perf_counter() - t_settle < 5.0:
            time.sleep(0.05)
            c2, q2 = arm.get_servo_angle()
            if abs(q2[0] - last) < 1e-3 and angle_diff(q2[0], angle) < 0.05:
                break
            last = q2[0]
        settle = time.perf_counter() - t_settle
        c3, p2 = arm.get_position()
        _, ew = arm.get_err_warn_code()
        say(f"[live] joint 1 {label} to {angle:.2f} deg at {MOVE_SPEED:.0f} deg/s: code {code}, wait returned after {dt:.2f} s "
            f"(nominal {MOVE_DEG / MOVE_SPEED:.1f} s plus ramps) at {at_return:.3f} deg ({angle_diff(at_return, angle):.3f} off); "
            f"settled {settle:.2f} s later at {q2[0]:.3f} deg ({angle_diff(q2[0], angle):.3f} off), "
            f"TCP {np.round(p2[:3], 1).tolist() if c3 == 0 else '?'}, error {ew[0]}")
        if code != 0:
            say("[live] stopping after a non-zero move code; the error, if any, is left standing")
            return


def main():
    logging.basicConfig(level=logging.INFO, format="%(name)s %(levelname)s %(message)s", stream=sys.stderr)
    arm = RealArm(IP, dry_run=True)
    arm.shadow.motion_enable(True); arm.shadow.set_mode(0); arm.shadow.set_state(0)
    q = run_pass(arm, live=False)
    say(f"[dry run] {len(arm.calls)} calls logged, none sent")
    arm.disconnect()
    if not LIVE:
        say("dry run done; LIVE=1 for the live pass (controller lock, e-stop person at the button)")
        return
    kwargs = {"baud_checkset": False, "check_joint_limit": False} if SIMULATOR else {}
    say(f"[live] XArmAPI({IP!r}{', ' + ', '.join(f'{k}={v}' for k, v in kwargs.items()) if kwargs else ''})")
    arm = RealArm(IP, **kwargs)

    def on_sigint(signum, frame):
        say("[live] Ctrl-C: emergency_stop()")
        try:
            arm.emergency_stop()
        finally:
            sys.exit(130)

    signal.signal(signal.SIGINT, on_sigint)
    q = run_pass(arm, live=True)
    if NO_MOVE:
        say("[live] NO_MOVE=1: reads only, no motion")
    else:
        try:
            do_move(arm, q)
        except Exception as exc:
            # The SDK raised before or during the move: on the simulator with the SDK defaults this
            # is ValueError in _is_out_of_joint_range (blank serial number; SIMULATOR=1 avoids it).
            say(f"[live] move raised {type(exc).__name__}: {exc}; emergency_stop() in case anything was sent")
            arm.emergency_stop()
            _, ew = arm.get_err_warn_code()
            say(f"[live] after the stop: state {arm.get_state()}, error {ew[0]}")
    arm.disconnect()
    say("done.")


if __name__ == "__main__":
    main()
