"""Control stack step 1: the real SDK (RealArm) against UFACTORY's Docker controller.

The container `uf_software` runs the vendor's controller simulation with the
850 model (`/xarm_scripts/xarm_start.sh 6 12`). This script connects with
xarm-python-sdk through cell.arm_real.RealArm at 127.0.0.1 and checks the
things the sim and the plan assumed: the pose at all joints zero and its
roll/pitch/yaw convention, move timing at given speeds, the codes for out-of
range calls, and the controller's own inverse kinematics on a tool-down pose.
Run in the Isaac venv: python arm-docker-v1.py 2>&1 | tee arm-docker-v1.log | grep RESULT
"""
import math, time
import numpy as np
from cell.arm_real import RealArm
from cell.arm import tool_down_rpy

IP = "127.0.0.1"
arm = RealArm(IP, baud_checkset=False, check_joint_limit=False)   # as UFACTORY recommends for the simulator (empty SN)
t0 = time.time()
arm.connect()
print(f"RESULT connected to {IP}: {arm.connected} after {time.time() - t0:.1f} s", flush=True)
api = arm.api
try:
    code, ver = api.get_version()
    print(f"RESULT version: code {code}, {ver}", flush=True)
except Exception as exc:
    print(f"RESULT version: unavailable ({exc})", flush=True)
try:
    print(f"RESULT device type {api.device_type}, axis {api.axis}, sn {getattr(api, 'sn', '?')}", flush=True)
except Exception as exc:
    print(f"RESULT device info unavailable ({exc})", flush=True)

print(f"RESULT bring-up: motion_enable {arm.motion_enable(True)}, set_mode {arm.set_mode(0)}, set_state {arm.set_state(0)}, "
      f"get_state {arm.get_state()}, err/warn {arm.get_err_warn_code()}", flush=True)
code, q = arm.get_servo_angle()
print(f"RESULT joints now (deg): code {code}, {np.round(q, 2).tolist()}", flush=True)
code, pose = arm.get_position()
print(f"RESULT pose now (mm, deg): code {code}, {np.round(pose, 2).tolist()}", flush=True)

# All joints zero: the SDK's own initial pose is [201.5, 0, 140.5, 180, 0, 0].
t = time.time()
code = arm.set_servo_angle(angle=[0, 0, 0, 0, 0, 0], speed=50, mvacc=500, wait=True)
code2, pose0 = arm.get_position()
print(f"RESULT zero pose: move code {code} in {time.time() - t:.1f} s; get_position code {code2} -> {np.round(pose0, 2).tolist()} "
      f"(expected [201.5, 0, 140.5, 180, 0, 0] if the sim's frame constants are right)", flush=True)

# Inverse kinematics from the controller for a tool-down pose, if exposed.
try:
    target = [500.0, 100.0, 150.0, *tool_down_rpy(30.0)]
    code, angles = api.get_inverse_kinematics(target, input_is_radian=False, return_is_radian=False)
    print(f"RESULT controller IK for {target}: code {code}, joints {np.round(angles, 2).tolist() if code == 0 else angles}", flush=True)
    if code == 0:
        code, fk = api.get_forward_kinematics(angles, input_is_radian=False, return_is_radian=False)
        print(f"RESULT controller FK of that: code {code}, {np.round(fk, 2).tolist() if code == 0 else fk}", flush=True)
except Exception as exc:
    print(f"RESULT controller IK unavailable ({exc})", flush=True)

# Timed moves at the speeds the sim used.
for (x, y, z, yaw, sp, acc) in ((500, 100, 150, 30, 250, 2500), (500, 100, 60, 30, 80, 1000), (500, 100, 150, 30, 80, 1000),
                                (-400, 550, 150, 36, 250, 2500), (-400, 550, 30, 36, 80, 1000), (-400, 550, 150, 36, 250, 2500)):
    t = time.time()
    code = arm.move_to_pose_mm(x, y, z, yaw_deg=yaw, speed=sp, mvacc=acc, wait=True)
    c2, p = arm.get_position()
    err = math.dist(p[:3], (x, y, z)) if c2 == 0 else float("nan")
    print(f"RESULT move to ({x}, {y}, {z}) yaw {yaw} at {sp} mm/s: code {code}, {time.time() - t:.2f} s, "
          f"arrived {err:.1f} mm off, rpy {np.round(p[3:], 1).tolist() if c2 == 0 else '?'}", flush=True)

# Near-base tool-down pose the sim's IK could not reach: what does the controller say?
for (x, y) in ((325, 2), (250, 0), (200, 0)):
    t = time.time()
    code = arm.move_to_pose_mm(x, y, 80, yaw_deg=157, speed=150, mvacc=1500, wait=True)
    c2, p = arm.get_position()
    print(f"RESULT near-base ({x}, {y}, 80) yaw 157: code {code}, {time.time() - t:.2f} s, arrived {math.dist(p[:3], (x, y, 80)) if c2 == 0 else float('nan'):.1f} mm off; "
          f"err/warn {arm.get_err_warn_code()}", flush=True)
    if arm.get_err_warn_code()[1][0]:
        arm.clean_error(); arm.motion_enable(True); arm.set_state(0)

# Out-of-range and bad calls: which codes does the controller give?
print(f"RESULT codes: out of envelope {arm.set_position(x=2000, y=0, z=200, roll=180, pitch=0, yaw=0, wait=True)}, "
      f"joint limit {arm.set_servo_angle(angle=[0, 0, 10, 0, 0, 0], wait=True)}, "
      f"speed too high {arm.set_position(x=300, y=0, z=200, roll=180, pitch=0, yaw=0, speed=5000, wait=True)}", flush=True)
print(f"RESULT vacuum: set on {arm.set_vacuum_gripper(True, wait=False)}, state {arm.get_vacuum_gripper()}, set off {arm.set_vacuum_gripper(False)}", flush=True)
arm.set_servo_angle(angle=[0, 0, 0, 0, 0, 0], speed=50, mvacc=500, wait=True)
arm.disconnect()
print("RESULT done.", flush=True)
