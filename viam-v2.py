"""ViamArm, the arm contract over Viam, against the Docker 850 through viam-server.
Checks the pose conversion against the xArm SDK, a joint move, a TCP move and the error
path. ~/env_viam/bin/python viam-v2.py (viam-server from viam/cell-local.json running)."""
import time, math
from cell.arm_viam import ViamArm, rpy_to_orientation_vector, orientation_vector_to_rpy
from cell.arm import tool_down_rpy

arm = ViamArm(tool_length_mm=200.0)          # the controller still carries the 200 mm TCP offset
arm.connect()
print(f"RESULT connected {arm.connected()}; state {arm.get_state()}; err {arm.get_err_warn_code()}", flush=True)
code, q = arm.get_servo_angle(); print(f"RESULT joints {[round(v, 2) for v in q]}", flush=True)
code, p = arm.get_position(); print(f"RESULT TCP via Viam {[round(v, 1) for v in p]}", flush=True)
try:
    from xarm.wrapper import XArmAPI
    sdk = XArmAPI("127.0.0.1", baud_checkset=False, check_joint_limit=False)
    c, ps = sdk.get_position()
    print(f"RESULT TCP via SDK  {[round(v, 1) for v in ps]}; largest difference {max(abs((a - b + 180) % 360 - 180) for a, b in zip(p, ps)):.2f} (angles wrapped)", flush=True)
except Exception as exc:
    sdk = None; print("RESULT no SDK comparison:", exc)
# round trip of the conversion
for rpy in ((180, 0, 0), (180, 0, 37), (-170, 10, -120), (90, -30, 45)):
    ov = rpy_to_orientation_vector(*rpy); back = orientation_vector_to_rpy(ov.o_x, ov.o_y, ov.o_z, math.degrees(ov.theta))
    d = max(abs((a - b + 180) % 360 - 180) for a, b in zip(rpy, back))
    print(f"RESULT rpy {rpy} -> ov ({ov.o_x:.3f}, {ov.o_y:.3f}, {ov.o_z:.3f}, {math.degrees(ov.theta):.1f}) -> back within {d:.4f} deg", flush=True)
# the simulator's joint 6 sits at 360 deg from earlier runs, on the edge of its range, which
# Viam's planner refuses: bring it to 0 first (same pose family, the loop's nearest_branch does this)
if abs(q[5]) > 180:
    code = arm.set_servo_angle(angle=q[:5] + [q[5] - 360 * round(q[5] / 360)], speed=120, mvacc=1100, wait=True)
    c0, q = arm.get_servo_angle(); c0, p = arm.get_position()
    print(f"RESULT joint 6 unwound: code {code}, joints {[round(v, 2) for v in q]}", flush=True)
# joint move
t = time.perf_counter(); code = arm.set_servo_angle(angle=[q[0] + 15] + q[1:], speed=90, mvacc=900, wait=True)
c2, q2 = arm.get_servo_angle()
print(f"RESULT set_servo_angle +15 J1: code {code} in {time.perf_counter() - t:.2f} s, landed {q2[0] - q[0]:.2f} deg", flush=True)
# TCP move: 60 mm up, tool down, yaw kept
t = time.perf_counter(); code = arm.set_position(x=p[0], y=p[1], z=p[2] + 60, roll=180, pitch=0, yaw=p[5], speed=250, mvacc=2500, wait=True)
c3, p3 = arm.get_position()
print(f"RESULT set_position +60 z: code {code} in {time.perf_counter() - t:.2f} s, now {[round(v, 1) for v in p3]} ({getattr(arm, 'last_error', '')[:120]})", flush=True)
if sdk is not None:
    c, ps = sdk.get_position(); print(f"RESULT SDK agrees: {[round(v, 1) for v in ps]}", flush=True)
# a move through the contract's shared helpers
t = time.perf_counter(); code = arm.move_to_pose_mm(p[0], p[1], p[2], yaw_deg=p[5], speed=250, mvacc=2500)
print(f"RESULT move_to_pose_mm back down: code {code} in {time.perf_counter() - t:.2f} s", flush=True)
code = arm.set_vacuum_gripper(True); c, st = arm.get_vacuum_gripper(); arm.set_vacuum_gripper(False)
print(f"RESULT vacuum on: code {code}, state {st} ({getattr(arm, 'last_error', '')[:100]})", flush=True)
print(f"RESULT recover: {arm.recover()}", flush=True)
by = {}
for n, s in arm.calls: by.setdefault(n, []).append(s * 1000)
print("RESULT latency ms (median): " + ", ".join(f"{k} {sorted(v)[len(v) // 2]:.1f}" for k, v in by.items()), flush=True)
arm.disconnect(); print("RESULT done.", flush=True)
