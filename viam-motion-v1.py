"""Viam motion service on the Docker 850: pose in the world frame, straight-line moves under a
linear constraint (how straight, how long), and a transit planned round an obstacle. The arm's
end position is sampled through Viam during each move to measure the path. Flange poses (the
motion service moves the arm frame; the 200 mm tool points down, so flange z = TCP z + 200).
~/env_viam/bin/python viam-motion-v1.py with viam-server on any cell-local*.json."""
import asyncio, time, math
import numpy as np
from viam.robot.client import RobotClient
from viam.rpc.dial import DialOptions
from viam.components.arm import Arm
from viam.services.motion import MotionClient
from viam.proto.common import Pose, PoseInFrame, WorldState, GeometriesInFrame, Geometry, RectangularPrism, Vector3
from viam.proto.service.motion import Constraints, LinearConstraint

ARM = "arm850"


def tool_down(x, y, z, yaw=0.0):
    return Pose(x=x, y=y, z=z, o_x=0, o_y=0, o_z=-1, theta=180.0 - yaw)


async def sample_during(arm, coro, period=0.05):
    """Run coro while sampling the end position; returns (result, samples, seconds)."""
    samples = []
    done = asyncio.Event()

    async def sampler():
        while not done.is_set():
            p = await arm.get_end_position()
            samples.append((time.perf_counter(), p.x, p.y, p.z))
            await asyncio.sleep(period)
    t0 = time.perf_counter()
    task = asyncio.create_task(sampler())
    try:
        res = await coro
    finally:
        done.set(); await task
    return res, samples, time.perf_counter() - t0


def line_deviation(samples, a, b):
    a, b = np.array(a, float), np.array(b, float)
    d = b - a; L = np.linalg.norm(d)
    if L < 1e-6 or not samples:
        return 0.0
    u = d / L
    devs = []
    for _, x, y, z in samples:
        p = np.array([x, y, z]) - a
        devs.append(np.linalg.norm(p - np.dot(p, u) * u))
    return float(max(devs))


async def main():
    opts = RobotClient.Options(dial_options=DialOptions(insecure=True, disable_webrtc=True), refresh_interval=0)
    robot = await RobotClient.at_address("127.0.0.1:8080", opts)
    arm = Arm.from_robot(robot, ARM)
    motion = MotionClient.from_robot(robot, "builtin")
    await arm.do_command({"clear_error": True})
    await arm.do_command({"set_speed": 40.0}); await arm.do_command({"set_acceleration": 400.0})
    pif = await motion.get_pose(ARM, "world")
    p = pif.pose
    print(f"RESULT get_pose in world: ({p.x:.1f}, {p.y:.1f}, {p.z:.1f}) mm, o ({p.o_x:.2f}, {p.o_y:.2f}, {p.o_z:.2f}) theta {p.theta:.1f}", flush=True)
    linear = Constraints(linear_constraint=[LinearConstraint(line_tolerance_mm=2.0, orientation_tolerance_degs=2.0)])

    async def go(pose, label, constraints=None, world_state=None):
        start = await arm.get_end_position()
        ok, samples, dt = await sample_during(arm, motion.move(ARM, PoseInFrame(reference_frame="world", pose=pose),
                                                               world_state=world_state, constraints=constraints))
        end = await arm.get_end_position()
        dev = line_deviation(samples, (start.x, start.y, start.z), (end.x, end.y, end.z))
        miss = math.dist((end.x, end.y, end.z), (pose.x, pose.y, pose.z))
        print(f"RESULT {label}: ok {ok} in {dt:.2f} s, {len(samples)} samples, landed {miss:.1f} mm from target, "
              f"max deviation from the straight line {dev:.1f} mm", flush=True)
        return samples

    # 1. to the pile hover (flange z 350 = TCP 150), unconstrained
    await go(tool_down(630, 84, 350, 54), "transit to pile hover, unconstrained")
    # 2. descend 130 mm: unconstrained (joint-interpolated by the module) vs linear constraint
    await go(tool_down(630, 84, 220, 54), "descend 130 mm, unconstrained")
    await go(tool_down(630, 84, 350, 54), "lift 130 mm, unconstrained")
    await go(tool_down(630, 84, 220, 54), "descend 130 mm, linear constraint 2 mm / 2 deg", linear)
    await go(tool_down(630, 84, 350, 54), "lift 130 mm, linear constraint", linear)
    # 3. a 300 mm lateral line at hover height
    await go(tool_down(330, 84, 350, 54), "300 mm lateral, unconstrained")
    await go(tool_down(630, 84, 350, 54), "300 mm lateral back, linear constraint", linear)
    # 4. an obstacle between the pile and the alpha zone: a wall 0.05 m thick, 0.5 m wide, 0.5 m tall
    from cell import geometry as G
    zx, zy, zyaw = G.drop_zones()["alpha"]           # on the 0.68 m arc, about (-0.18, 0.66)
    zone = tool_down(zx * 1000, zy * 1000, 350, zyaw)
    # a wall across the straight path from the pile (0.63, 0.08) to the zone, 0.05 m thick, 0.6 m wide, 0.5 m tall
    wall = Geometry(center=Pose(x=250, y=400, z=250, o_z=1), box=RectangularPrism(dims_mm=Vector3(x=600, y=50, z=500)), label="wall")
    ws = WorldState(obstacles=[GeometriesInFrame(reference_frame="world", geometries=[wall])])
    s_free = await go(zone, "transit pile -> alpha zone, no obstacle")
    await go(tool_down(630, 84, 350, 54), "back to pile hover")
    s_wall = await go(zone, "transit pile -> alpha zone, wall at y=0.4 declared", world_state=ws)
    # how close did each path come to the wall's slab?
    def wall_gap(samples):
        g = []
        for _, x, y, z in samples:
            dx = max(0, abs(x - 250) - 300); dy = max(0, abs(y - 400) - 25); dz = max(0, abs(z - 250) - 250)
            g.append(math.sqrt(dx * dx + dy * dy + dz * dz))
        return min(g) if g else float("nan")
    print(f"RESULT nearest the wall slab the flange came: without obstacle {wall_gap(s_free):.0f} mm, with it declared {wall_gap(s_wall):.0f} mm "
          f"(the 200 mm tool hangs below the flange; the planner knows only the arm's own geometry)", flush=True)
    await go(tool_down(500, 0, 450, 0), "park")
    await robot.close()
    print("RESULT done.", flush=True)

asyncio.run(main())
