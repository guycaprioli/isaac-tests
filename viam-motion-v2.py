"""Viam motion service with the tool and the cell declared: the cup capsule as a frame child of
the arm, the tables and the frame as obstacles (ViamArm.world_state). Checks that the cup's pose
is the TCP, that a box the flange would clear but the tool would hit is planned over, and that a
pick-height descend next to the declared table still plans. ~/env_viam/bin/python viam-motion-v2.py"""
import asyncio, time, math
import numpy as np
from viam.robot.client import RobotClient
from viam.rpc.dial import DialOptions
from viam.components.arm import Arm
from viam.services.motion import MotionClient
from viam.proto.common import Pose, PoseInFrame, WorldState, GeometriesInFrame, Geometry, RectangularPrism, Vector3
from viam.proto.service.motion import Constraints, LinearConstraint
from cell.arm_viam import ViamArm

ARM = "arm850"


def tool_down(x, y, z, yaw=0.0):
    return Pose(x=x, y=y, z=z, o_x=0, o_y=0, o_z=-1, theta=180.0 - yaw)


async def sample_during(arm, coro, period=0.05):
    samples, done = [], asyncio.Event()

    async def sampler():
        while not done.is_set():
            p = await arm.get_end_position(); samples.append((p.x, p.y, p.z)); await asyncio.sleep(period)
    t0 = time.perf_counter(); task = asyncio.create_task(sampler())
    try:
        res = await coro
    except Exception as exc:
        res = f"failed: {str(exc)[:140]}"
    finally:
        done.set(); await task
    return res, samples, time.perf_counter() - t0


async def main():
    opts = RobotClient.Options(dial_options=DialOptions(insecure=True, disable_webrtc=True), refresh_interval=0)
    robot = await RobotClient.at_address("127.0.0.1:8080", opts)
    arm = Arm.from_robot(robot, ARM)
    motion = MotionClient.from_robot(robot, "builtin")
    await arm.do_command({"clear_error": True}); await arm.do_command({"set_speed": 40.0}); await arm.do_command({"set_acceleration": 400.0})
    helper = ViamArm(); ws = helper.world_state()
    print(f"RESULT world state: {helper.n_obstacles} obstacles (2 table tops, {helper.n_obstacles - 2} frame pipes)", flush=True)
    flange = await motion.get_pose(ARM, "world")
    cup = await motion.get_pose("cup", "world")
    print(f"RESULT frame system: flange ({flange.pose.x:.1f}, {flange.pose.y:.1f}, {flange.pose.z:.1f}), cup ({cup.pose.x:.1f}, {cup.pose.y:.1f}, {cup.pose.z:.1f}): "
          f"cup is {flange.pose.z - cup.pose.z:.1f} mm below the flange (the TCP, tool 200)", flush=True)
    linear = Constraints(linear_constraint=[LinearConstraint(line_tolerance_mm=2.0, orientation_tolerance_degs=2.0)])

    async def go(pose, label, constraints=None, world_state=None):
        res, samples, dt = await sample_during(arm, motion.move(ARM, PoseInFrame(reference_frame="world", pose=pose), world_state=world_state, constraints=constraints))
        end = await arm.get_end_position()
        miss = math.dist((end.x, end.y, end.z), (pose.x, pose.y, pose.z))
        zmin = min((s[2] for s in samples), default=float("nan"))
        print(f"RESULT {label}: {res} in {dt:.2f} s, landed {miss:.1f} mm off, lowest flange z on the way {zmin:.0f} mm", flush=True)
        return res, samples

    # 1. a transit with the cell declared (tables, frame)
    await go(tool_down(630, 84, 350, 54), "transit to pile hover with the cell declared", world_state=ws)
    # 2. a lateral move along the pile row with a block on the straight line: 200 x 200 x 180 mm at (430, 84).
    #    The flange (z 350) clears it; the cup, 200 mm below, would not: the planner must lift or go round.
    block = Geometry(center=Pose(x=430, y=84, z=90, o_z=1), box=RectangularPrism(dims_mm=Vector3(x=200, y=200, z=180)), label="block")
    ws_block = WorldState(obstacles=[GeometriesInFrame(reference_frame="world", geometries=list(ws.obstacles[0].geometries) + [block])])
    res, s = await go(tool_down(230, 84, 350, 54), "400 mm lateral with a 180 mm block under the line, unconstrained", world_state=ws_block)
    over = [p for p in s if abs(p[0] - 430) < 100]
    if over:
        zlo = min(p[2] for p in over); ydev = max(abs(p[1] - 84) for p in over)
        print(f"RESULT near the block the flange stayed above z {zlo:.0f} mm (cup tip {zlo - 200:.0f}, block top 180) and swung {ydev:.0f} mm sideways", flush=True)
    res, s = await go(tool_down(630, 84, 350, 54), "back along the same line, linear constraint (must fail: the line goes through the block)", constraints=linear, world_state=ws_block)
    if "failed" in str(res):
        res, s = await go(tool_down(630, 84, 350, 54), "back along the same line, unconstrained", world_state=ws_block)
    # 3. descend to pick height next to the declared table (TCP 10 mm = flange 210), straight line
    await go(tool_down(630, 84, 210, 54), "descend to TCP 10 mm with the table declared, linear", constraints=linear, world_state=ws)
    await go(tool_down(630, 84, 350, 54), "lift, linear", constraints=linear, world_state=ws)
    await go(tool_down(500, 0, 450, 0), "park", world_state=ws)
    await robot.close(); print("RESULT done.", flush=True)

asyncio.run(main())
