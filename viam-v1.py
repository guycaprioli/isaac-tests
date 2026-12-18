"""Control stack step: Viam against the UFACTORY Docker controller.

Talks to a locally configured viam-server (~/viam/config/cell-local.json, no
cloud account) that runs the viam:ufactory module built from source, with
the xArm850 arm component pointed at the Docker controller on 127.0.0.1.
Reads the joints through Viam and through the xArm SDK at the same moment,
moves the arm through Viam, and times the round trips. Runs in ~/env_viam
(viam-sdk) with xarm-python-sdk importable from the Isaac venv's site dir if
present; the SDK comparison is skipped when it is not.
"""
import asyncio, time, math, sys, os
from viam.robot.client import RobotClient
from viam.rpc.dial import DialOptions
from viam.components.arm import Arm, JointPositions

ADDRESS = os.environ.get("VIAM_ADDRESS", "127.0.0.1:8080")
ARM = os.environ.get("VIAM_ARM", "arm850")

try:
    from xarm.wrapper import XArmAPI
except ImportError:
    XArmAPI = None


async def main():
    opts = RobotClient.Options(dial_options=DialOptions(insecure=True, disable_webrtc=True), refresh_interval=0)
    robot = await RobotClient.at_address(ADDRESS, opts)
    names = [f"{n.subtype}/{n.name}" for n in robot.resource_names]
    print(f"RESULT viam resources: {names}", flush=True)
    status = await robot.get_machine_status()
    bad = [r for r in status.resources if r.name.name == ARM and r.error]
    if bad:
        print(f"RESULT arm {ARM} not ready: {bad[0].error[:200]}", flush=True)
        await robot.close(); return
    arm = Arm.from_robot(robot, ARM)
    sdk = None
    if XArmAPI is not None:
        sdk = XArmAPI("127.0.0.1", baud_checkset=False, check_joint_limit=False)
        sdk.motion_enable(True); sdk.set_mode(0); sdk.set_state(0)
    # read latency and agreement
    ts = []
    for _ in range(20):
        t = time.perf_counter(); jp = await arm.get_joint_positions(); ts.append((time.perf_counter() - t) * 1000)
    q_viam = list(jp.values)
    print(f"RESULT get_joint_positions: {sorted(ts)[len(ts) // 2]:.1f} ms median over 20; joints {[round(v, 2) for v in q_viam]}", flush=True)
    if sdk is not None:
        code, q_sdk = sdk.get_servo_angle()
        diff = max(abs(a - b) for a, b in zip(q_viam, q_sdk[:6]))
        print(f"RESULT xArm SDK says {[round(v, 2) for v in q_sdk[:6]]}; largest difference {diff:.2f} deg", flush=True)
    t = time.perf_counter(); pose = await arm.get_end_position(); t_pose = (time.perf_counter() - t) * 1000
    print(f"RESULT get_end_position {t_pose:.1f} ms: x {pose.x:.1f} y {pose.y:.1f} z {pose.z:.1f} mm, o ({pose.o_x:.3f}, {pose.o_y:.3f}, {pose.o_z:.3f}) theta {pose.theta:.1f}", flush=True)
    if sdk is not None:
        code, p = sdk.get_position()
        print(f"RESULT xArm SDK TCP {[round(v, 1) for v in p[:3]]} mm, rpy {[round(v, 1) for v in p[3:]]}", flush=True)
    # a joint move through Viam, timed, then back
    target = list(q_viam); target[0] += 20.0; target[3] += 15.0
    t = time.perf_counter()
    await arm.move_to_joint_positions(JointPositions(values=target))
    t_move = time.perf_counter() - t
    jp2 = await arm.get_joint_positions()
    err = max(abs(a - b) for a, b in zip(jp2.values, target))
    print(f"RESULT move_to_joint_positions (+20 deg J1, +15 deg J4): {t_move:.2f} s, landed within {err:.2f} deg", flush=True)
    if sdk is not None:
        code, q_sdk = sdk.get_servo_angle()
        print(f"RESULT xArm SDK after the move: {[round(v, 2) for v in q_sdk[:6]]}", flush=True)
    moving = await arm.is_moving()
    t = time.perf_counter()
    await arm.move_to_joint_positions(JointPositions(values=q_viam))
    print(f"RESULT back to start: {time.perf_counter() - t:.2f} s; is_moving after {moving}", flush=True)
    try:
        r = await arm.do_command({"get_state": True})
        print(f"RESULT do_command get_state: {r}", flush=True)
    except Exception as exc:
        print(f"RESULT do_command get_state failed: {exc}", flush=True)
    print("RESULT done.", flush=True)
    await robot.close()
    if sdk is not None:
        sdk.disconnect()

asyncio.run(main())
