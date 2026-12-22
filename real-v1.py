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
move (do_move, issue #70) checks every SDK status before using the value. It sends no motion
unless fresh reads show state 2 (idle), error 0 and warn 0 and six finite joint angles within
1 degree of where the script found it, and motion_enable, set_mode(0) and set_state(0) each
return 0; it stops at the first failure and names it. The return move is sent only when joint 1
has converged within 5 s of the outward move and a fresh read shows idle with no error or
warning; otherwise the arm is left where it is for the operator. Every call is printed as a
command trace. The dry run also drives do_move against a scripted MockSDK, nominal and with
each fault, and stops before the live pass if the guard misbehaves. Done with the e-stop
person at the button.
Controller lock (~/.cell-locks/controller) for the live pass: it moves the arm.
Run record (issue #140, FMEA U2/U3): the live pass writes a `first-contact` record through cell.recorder under
data/real/<date>/<batch>/ (manifest with the tree, the arm's firmware and serial, the first-motion outcome and its
command trace, the stop reason), finalised on a normal end, a refusal, Ctrl-C and an exception; a record that cannot be
opened refuses the live pass. `main(record_root=...)` also records the dry run (tests).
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
from cell import recorder as REC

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


# First-motion guard (issue #70, review finding 1). Every SDK status is checked before its value
# is used; a failed prerequisite sends no motion; after the outward move the return is sent only
# when joint 1 has measurably converged within the deadline and a fresh state read shows the arm
# idle with no error or warning. Otherwise the arm is left where it is for the operator.
STATE_IDLE = 2              # get_state: sleeping/idle, the SDK's ready state
START_TOL_DEG = 1.0         # the arm must be within this of where run_pass found it
ARRIVE_TOL_DEG = 0.05       # joint 1 within this of the target counts as arrived
STILL_DEG = 1e-3            # and changing by less than this between two fresh reads
HOLD_TOL_DEG = 0.5          # joints 2-6 must stay within this of their start during the move
SETTLE_S = 5.0              # wall-clock deadline for that convergence after wait=True returns
BRINGUP_PAUSE_S = 0.3       # pause after set_state(0) before re-reading the controller
MOTION_CALLS = ("set_servo_angle", "set_position", "move_joint_space_to_pose_mm", "set_position_aa",
                "vc_set_joint_velocity", "vc_set_cartesian_velocity", "move_gohome", "reset")


class Traced:
    """Wraps the arm so every call made by do_move is recorded as (name, args, result)."""

    def __init__(self, arm):
        self._arm = arm
        self.trace = []

    def __getattr__(self, name):
        fn = getattr(self._arm, name)

        def call(*args, **kwargs):
            entry = {"call": name, "args": list(args), **kwargs}
            self.trace.append(entry)
            out = fn(*args, **kwargs)
            entry["result"] = out
            return out
        return call

    def motion_requests(self):
        return [e for e in self.trace if e["call"] in MOTION_CALLS]


def _fmt(v):
    if isinstance(v, float):
        return f"{v:.3f}"
    if isinstance(v, (list, tuple)):
        return "[" + ", ".join(_fmt(x) for x in v) + "]"
    return repr(v)


def format_trace(trace):
    out = []
    for e in trace:
        args = [_fmt(a) for a in e.get("args", [])] + [f"{k}={_fmt(v)}" for k, v in e.items()
                                                       if k not in ("call", "args", "result")]
        line = f"{e['call']}({', '.join(args)}) -> {_fmt(e.get('result'))}"
        if out and out[-1][0] == line:
            out[-1][1] += 1                       # collapse repeated identical polls
        else:
            out.append([line, 1])
    return [line if n == 1 else f"{line}  (x{n})" for line, n in out]


def six_finite(q):
    """Six finite floats from q, or None."""
    try:
        vals = [float(v) for v in list(q)[:6]]
    except (TypeError, ValueError):
        return None
    if len(vals) != 6 or not all(math.isfinite(v) for v in vals):
        return None
    return vals


def read_joints(arm):
    """(angles, None) from a fresh get_servo_angle, or (None, why). A non-zero status means the
    SDK handed back its cached values, so they are not used at all."""
    code, q = arm.get_servo_angle()
    if code != 0:
        return None, f"get_servo_angle returned code {code} (stale or cached angles {q})"
    vals = six_finite(q)
    if vals is None:
        return None, f"get_servo_angle did not give six finite angles: {q}"
    return vals, None


def read_ready(arm):
    """None if a fresh get_state says idle and a fresh get_err_warn_code says no error and no
    warning; else the reason, naming the prerequisite."""
    code, state = arm.get_state()
    if code != 0:
        return f"get_state returned code {code} (state {state} not fresh)"
    code, ew = arm.get_err_warn_code()
    if code != 0:
        return f"get_err_warn_code returned code {code} (codes {ew} not fresh)"
    try:
        err, warn = int(ew[0]), int(ew[1])
    except (TypeError, ValueError, IndexError):
        return f"get_err_warn_code gave no error/warn pair: {ew}"
    if err != 0 or warn != 0:
        return f"controller reports error {err}, warn {warn} (need both 0)"
    if state != STATE_IDLE:
        return f"controller state {state}, need {STATE_IDLE} (idle)"
    return None


def converge(arm, target, q_start, settle_s, clock, sleep):
    """Poll joint 1 until two consecutive fresh reads are within ARRIVE_TOL_DEG of target and
    within STILL_DEG of each other, joints 2-6 holding still, before the deadline.
    Returns (q, None) or (last q, why)."""
    t_end = clock() + settle_s
    last = None
    while True:
        q, why = read_joints(arm)
        if why:
            return last, f"invalid feedback while settling: {why}"
        drift = max(angle_diff(a, b) for a, b in zip(q[1:], q_start[1:]))
        if drift > HOLD_TOL_DEG:
            return q, f"joints 2-6 moved {drift:.3f} deg (limit {HOLD_TOL_DEG})"
        if last is not None and abs(q[0] - last[0]) < STILL_DEG and angle_diff(q[0], target) < ARRIVE_TOL_DEG:
            return q, None
        last = q
        if clock() >= t_end:
            return q, (f"missed the {settle_s:.1f} s settling deadline: joint 1 at {q[0]:.3f} deg, "
                       f"{angle_diff(q[0], target):.3f} off the target {target:.3f}")
        sleep(0.05)


def do_move(arm, q_seen, *, settle_s=None, clock=None, sleep=None, tag="live"):
    """Joint 1 by +MOVE_DEG at MOVE_SPEED with wait, then back. Guarded (issue #70).

    Returns a report dict: outcome ("done", "refused": nothing sent, "stopped": the outward move
    was sent and the arm is left where it is), reason, motion_requests and the command trace.
    """
    settle_s = SETTLE_S if settle_s is None else settle_s
    clock = clock or time.perf_counter
    sleep = sleep or time.sleep
    t = Traced(arm)

    def finish(outcome, reason=""):
        n = len(t.motion_requests())
        if outcome == "refused":
            say(f"[{tag}] move refused by the script: {reason}; no motion sent")
        elif outcome == "stopped":
            say(f"[{tag}] no automatic return: {reason}; the arm is left where it is "
                f"({n} motion request(s) sent), the operator recovers")
        say(f"[{tag}] first motion {outcome}: {n} motion request(s); command trace:")
        for line in format_trace(t.trace):
            say(f"[{tag}]   {line}")
        return {"outcome": outcome, "reason": reason, "motion_requests": n, "trace": t.trace}

    # 1. prerequisites, every status checked before its value is used
    q_ref = six_finite(q_seen) if q_seen else None
    if q_ref is None:
        return finish("refused", f"prerequisite 'starting pose': no six finite angles from the read pass ({q_seen})")
    why = read_ready(t)
    if why:
        return finish("refused", f"prerequisite 'controller ready': {why}")
    q, why = read_joints(t)
    if why:
        return finish("refused", f"prerequisite 'joint angles': {why}")
    off = max(angle_diff(a, b) for a, b in zip(q, q_ref))
    if off > START_TOL_DEG:
        return finish("refused", f"prerequisite 'starting pose': the arm moved {off:.3f} deg since it was read "
                                 f"({np.round(q, 2).tolist()} vs {np.round(q_ref, 2).tolist()}; limit {START_TOL_DEG})")

    # 2. bring-up, stop at the first command that does not return 0
    for label, call in (("motion_enable(True)", lambda: t.motion_enable(True)),
                        ("set_mode(0)", lambda: t.set_mode(0)),
                        ("set_state(0)", lambda: t.set_state(0))):
        code = call()
        if code != 0:
            return finish("refused", f"prerequisite 'bring-up {label}': returned {code}")
    say(f"[{tag}] bring-up: motion_enable, set_mode(0), set_state(0) all returned 0")
    sleep(BRINGUP_PAUSE_S)
    why = read_ready(t)
    if why:
        return finish("refused", f"prerequisite 'controller ready after bring-up': {why}")
    q, why = read_joints(t)
    if why:
        return finish("refused", f"prerequisite 'joint angles after bring-up': {why}")
    off = max(angle_diff(a, b) for a, b in zip(q, q_ref))
    if off > START_TOL_DEG:
        return finish("refused", f"prerequisite 'starting pose after bring-up': {off:.3f} deg off (limit {START_TOL_DEG})")

    # 3. out, verify, back
    q_start = q
    for label, angle in (("out", q_start[0] + MOVE_DEG), ("back", q_start[0])):
        t0 = clock()
        code = t.set_servo_angle(servo_id=1, angle=angle, speed=MOVE_SPEED, mvacc=MOVE_ACC, wait=True)
        dt = clock() - t0
        if code != 0:
            return finish("stopped", f"joint 1 {label} returned code {code}; the error, if any, is left standing")
        t_settle = clock()
        q2, why = converge(t, angle, q_start, settle_s, clock, sleep)
        settle = clock() - t_settle
        if why:
            return finish("stopped", f"joint 1 {label}: {why}")
        why = read_ready(t)
        if why:
            return finish("stopped", f"joint 1 {label}: after the move {why}")
        c3, p2 = t.get_position()
        say(f"[{tag}] joint 1 {label} to {angle:.2f} deg at {MOVE_SPEED:.0f} deg/s: code {code}, wait returned after {dt:.2f} s "
            f"(nominal {MOVE_DEG / MOVE_SPEED:.1f} s plus ramps); converged {settle:.2f} s later at {q2[0]:.3f} deg "
            f"({angle_diff(q2[0], angle):.3f} off), idle, no error; "
            f"TCP {np.round(list(p2)[:3], 1).tolist() if c3 == 0 else '?'}")
    return finish("done")


class MockSDK:
    """A scripted controller for the dry run of do_move: wait=True moves put joint 1 where it was
    sent, on a virtual clock. ``fault`` injects one failure (see DRY_RUN_CASES)."""

    def __init__(self, q, fault="none"):
        self.q = list(q)
        self.fault = fault
        self.t = 0.0
        self.moves = 0

    def clock(self):
        return self.t

    def sleep(self, s):
        self.t += s

    def get_state(self):
        return (0, 4 if self.fault == "state_stopped" else 2)

    def get_err_warn_code(self):
        if self.fault == "fault_after_out" and self.moves >= 1:
            return (0, [31, 0])
        return (0, [0, 0])

    def get_servo_angle(self):
        if self.fault == "stale_angles":
            return (-1, list(self.q))
        if self.fault == "nonfinite":
            return (0, [float("nan")] + self.q[1:])
        return (0, list(self.q))

    def motion_enable(self, enable):
        return 1 if self.fault == "enable" else 0

    def set_mode(self, mode):
        return 1 if self.fault == "mode" else 0

    def set_state(self, state):
        return 1 if self.fault == "state" else 0

    def set_servo_angle(self, servo_id=None, angle=None, **kw):
        self.moves += 1
        self.t += MOVE_DEG / MOVE_SPEED
        self.q[0] = angle - (3.0 if self.fault == "no_settle" else 0.0)
        return 0

    def get_position(self):
        return (0, [150.0, 0.0, 238.0, 180.0, 0.0, 0.0])


# fault -> motion requests do_move may send (2 only on the nominal path)
DRY_RUN_CASES = {"none": 2, "stale_angles": 0, "nonfinite": 0, "state_stopped": 0, "enable": 0, "mode": 0,
                 "state": 0, "no_settle": 1, "fault_after_out": 1}


def dry_run_first_motion(q_seen):
    """Exercise do_move's decision logic against MockSDK for every case in DRY_RUN_CASES."""
    q0 = six_finite(q_seen) if q_seen else None
    q0 = q0 or [0.0] * 6
    results = {}
    for fault, want in DRY_RUN_CASES.items():
        sdk = MockSDK(q0, fault)
        rep = do_move(sdk, q0, clock=sdk.clock, sleep=sdk.sleep, tag=f"dry run {fault}")
        ok = rep["motion_requests"] == want and (rep["outcome"] == "done") == (fault == "none")
        results[fault] = ok
        say(f"[dry run] first motion with fault {fault!r}: {rep['outcome']}, {rep['motion_requests']} motion request(s) "
            f"(expected {want}) -> {'ok' if ok else 'WRONG'}")
    return results


def open_record(arm, root, tag):
    """The pass's run record (issue #140), or None with the reason said (the caller refuses a live pass without one)."""
    try:
        return REC.Recorder.open(root, input_count=0, kind="first-contact", arm=arm, log=print,
                                 extra={"script": "real-v1.py", "pass": tag, "ip": IP, "simulator": SIMULATOR, "no_move": NO_MOVE})
    except REC.RecordRefused as exc:
        say(f"[{tag}] run record refused: {exc}")
        return None


def close_record(rec, arm, rep, extra=None):
    """Finalise the pass's record on every end: the arm's identity, the first-motion outcome and trace, the stop."""
    exc = sys.exc_info()[1]
    try:
        rec.manifest["arm"] = REC.arm_identity(arm)
    except Exception:
        pass
    if rep is not None:
        rec.manifest["extra"]["first_motion"] = {"outcome": rep["outcome"], "reason": rep["reason"],
                                                 "motion_requests": rep["motion_requests"], "trace": format_trace(rep["trace"])}
    rec.manifest["extra"].update(extra or {})
    reason = "" if rep is None or rep["outcome"] == "done" else f"first motion {rep['outcome']}: {rep['reason']}"
    rec.finish(None, exception=exc, stop_reason=reason)


def main(record_root=None):
    logging.basicConfig(level=logging.INFO, format="%(name)s %(levelname)s %(message)s", stream=sys.stderr)
    arm = RealArm(IP, dry_run=True)
    arm.shadow.motion_enable(True); arm.shadow.set_mode(0); arm.shadow.set_state(0)
    rec = open_record(arm, record_root, "dry run") if record_root else None
    dry = {}
    try:
        q = run_pass(arm, live=False)
        say(f"[dry run] {len(arm.calls)} calls logged, none sent")
        arm.disconnect()
        dry = dry_run_first_motion(q)
    finally:
        if rec is not None:
            close_record(rec, arm, None, {"dry_run_cases": dry})
    if not all(dry.values()):
        say(f"[dry run] first-motion guard misbehaved on {[k for k, v in dry.items() if not v]}; stopping before the live pass")
        sys.exit(1)
    if not LIVE:
        say("dry run done; LIVE=1 for the live pass (controller lock, e-stop person at the button)")
        return
    kwargs = {"baud_checkset": False, "check_joint_limit": False} if SIMULATOR else {}
    say(f"[live] XArmAPI({IP!r}{', ' + ', '.join(f'{k}={v}' for k, v in kwargs.items()) if kwargs else ''})")
    arm = RealArm(IP, **kwargs)
    rec = open_record(arm, record_root or REC.DEFAULT_ROOT, "live")
    if rec is None:
        say("[live] no run record: no live pass (FMEA U2)")
        sys.exit(1)

    def on_sigint(signum, frame):
        say("[live] Ctrl-C: emergency_stop()")
        try:
            arm.emergency_stop()
        finally:
            sys.exit(130)

    signal.signal(signal.SIGINT, on_sigint)
    rep = None
    try:
        q = run_pass(arm, live=True)
        if NO_MOVE:
            say("[live] NO_MOVE=1: reads only, no motion")
        else:
            try:
                rep = do_move(arm, q)
            except Exception as exc:
                # The SDK raised before or during the move: on the simulator with the SDK defaults this
                # is ValueError in _is_out_of_joint_range (blank serial number; SIMULATOR=1 avoids it).
                say(f"[live] move raised {type(exc).__name__}: {exc}; emergency_stop() in case anything was sent")
                arm.emergency_stop()
                _, ew = arm.get_err_warn_code()
                say(f"[live] after the stop: state {arm.get_state()}, error {ew[0]}")
                rep = {"outcome": "stopped", "reason": f"move raised {type(exc).__name__}: {exc}; emergency stop", "motion_requests": None, "trace": []}
    finally:
        close_record(rec, arm, rep)
    arm.disconnect()
    say("done.")


if __name__ == "__main__":
    main()
