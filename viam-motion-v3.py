"""Live obstacles from the overhead point cloud (PLAN-v2 Area 5 step 6): an undeclared box stands
on the table in the Isaac publisher's scene (viam-cam-pub-v2.py BOX=0.325,0.50,0.20,0.20,0.18:
inside cam1's footprint, which ends at y = -0.18 on the table, and north of the pile square);
nothing in the Viam config knows it. A 550 mm lateral along x at flange z 350 (cup tip at 150,
box top at 180) is planned twice: with ViamArm.live_obstacles off the planner sees only the declared cell
and the flange stays at 350 (the cup would go through the box); with it on, the cloud puts the
box in the WorldState and the planner lifts or swings round. Also times the refresh (fetch,
cluster) and checks the box's size against the truth.
~/env_viam/bin/python viam-motion-v3.py   with viam-server on cell-local-vision.json and the publisher running."""
import asyncio, math, os, time
import numpy as np
from viam.robot.client import RobotClient
from viam.rpc.dial import DialOptions
from viam.components.arm import Arm
from viam.services.motion import MotionClient
from viam.proto.common import Pose, PoseInFrame
from viam.proto.service.motion import Constraints, LinearConstraint
from cell.arm_viam import ViamArm
from cell import obstacles as O

ARM = "arm850"
BOX = [float(v) for v in os.environ.get("BOX", "0.325,0.50,0.20,0.20,0.18").split(",")]
START, END = (50, 500, 350), (600, 500, 350)          # along x over the box; the TCP disc at the start (r 140) clears the box
CUP_MM = 200.0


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
    helper = ViamArm(); helper.connect()
    static = helper.world_state()
    print(f"RESULT declared cell: {helper.n_obstacles} obstacles; live obstacles {'on' if helper.live_obstacles else 'off'} by default", flush=True)
    linear = Constraints(linear_constraint=[LinearConstraint(line_tolerance_mm=2.0, orientation_tolerance_degs=2.0)])

    async def go(pose, label, constraints=None, world_state=None):
        res, samples, dt = await sample_during(arm, motion.move(ARM, PoseInFrame(reference_frame="world", pose=pose), world_state=world_state, constraints=constraints))
        end = await arm.get_end_position()
        miss = math.dist((end.x, end.y, end.z), (pose.x, pose.y, pose.z))
        near = [p for p in samples if abs(p[0] - BOX[0] * 1000) < 120]
        zlo = min((p[2] for p in near), default=float("nan"))
        xdev = max((abs(p[1] - BOX[1] * 1000) for p in near), default=float("nan"))   # sideways: off the line in y
        print(f"RESULT {label}: {res} in {dt:.2f} s, landed {miss:.1f} mm off; over the box the flange's lowest z was {zlo:.0f} mm "
              f"(cup tip {zlo - CUP_MM:.0f}, box top {BOX[4] * 1000:.0f}) and it went {xdev:.0f} mm sideways", flush=True)
        return res, zlo, xdev

    await go(tool_down(*START), "to the start, declared cell only", world_state=static)

    # 1. live obstacles off: the planner cannot know the box
    _, z_off, x_off = await go(tool_down(*END), "500 mm lateral, live obstacles OFF", world_state=static)
    await go(tool_down(*START), "back to the start (declared cell only)", world_state=static)

    # 2. live obstacles on: refresh, show the boxes, plan again
    helper.live_obstacles = True
    boxes = helper.refresh_live_obstacles()
    e = helper.live_log[-1]
    print(f"RESULT live refresh: {e['n_points']} points, {e['n_boxes']} boxes in {e['total_ms']:.0f} ms (fetch {e['fetch_ms']:.0f}, cluster {e['cluster_ms']:.0f}); {O.describe(boxes)}", flush=True)
    if e["error"]:
        print(f"RESULT live refresh error: {e['error']}", flush=True)
    truth = BOX
    hit = [b for b in boxes if b.contains_xy(truth[0], truth[1])]
    if hit:
        b = hit[0]
        print(f"RESULT box found: centre off by ({(b.x - truth[0]) * 1000:+.0f}, {(b.y - truth[1]) * 1000:+.0f}) mm, size {b.sx * 1000:.0f} x {b.sy * 1000:.0f} x {b.sz * 1000:.0f} "
              f"against {truth[2] * 1000:.0f} x {truth[3] * 1000:.0f} x {truth[4] * 1000:.0f} plus a 20 mm margin each side; top {b.z_top * 1000:.1f} mm against {truth[4] * 1000:.0f}", flush=True)
    else:
        print("RESULT box NOT found in the cloud", flush=True)
    ws_live = helper.world_state()
    print(f"RESULT world state with live obstacles: {len(ws_live.obstacles[0].geometries)} geometries ({helper.n_obstacles} declared + {len(boxes)} live)", flush=True)
    _, z_on, x_on = await go(tool_down(*END), "500 mm lateral, live obstacles ON", world_state=ws_live)
    res, _, _ = await go(tool_down(*START), "back along the line, linear constraint, live ON (must fail: the line goes through the box)", constraints=linear, world_state=ws_live)
    if "failed" in str(res):
        await go(tool_down(*START), "back to the start, unconstrained, live ON", world_state=ws_live)
    clear = (z_on - CUP_MM) >= BOX[4] * 1000 or x_on > BOX[3] * 1000 / 2 + 15
    print(f"RESULT verdict: live OFF lowest cup tip {z_off - CUP_MM:.0f} mm (box top {BOX[4] * 1000:.0f}): {'THROUGH the box' if z_off - CUP_MM < BOX[4] * 1000 and x_off < BOX[3] * 1000 / 2 else 'clear'}; "
          f"live ON lowest cup tip {z_on - CUP_MM:.0f} mm, {x_on:.0f} mm sideways: {'CLEAR' if clear else 'NOT clear'}", flush=True)

    # 3. the cost of a refresh, repeated
    for _ in range(10):
        helper.refresh_live_obstacles()
    ok = [x for x in helper.live_log if x["error"] is None] or [{"total_ms": float("nan"), "fetch_ms": float("nan"), "cluster_ms": float("nan"), "over_budget": False}]
    tot = sorted(x["total_ms"] for x in ok); fetch = sorted(x["fetch_ms"] for x in ok); clus = sorted(x["cluster_ms"] for x in ok)
    print(f"RESULT refresh cost over {len(ok)}: total median {tot[len(tot) // 2]:.0f} ms, max {tot[-1]:.0f}; fetch median {fetch[len(fetch) // 2]:.0f}, cluster median {clus[len(clus) // 2]:.0f}; "
          f"budget {helper.live_budget_s * 1000:.0f} ms, {sum(x['over_budget'] for x in ok)} over", flush=True)
    print(f"RESULT {helper.live_summary()}", flush=True)

    # 4. a transit through ViamArm itself refreshes on its own (live_obstacles on, plan_transits)
    n0 = len(helper.live_log)
    code = helper.set_position(x=START[0], y=START[1], z=START[2] + 50, roll=180, pitch=0, yaw=0, linear=False, timeout=30)
    print(f"RESULT ViamArm transit with live on: code {code}, {len(helper.live_log) - n0} refresh before it ({helper.live_log[-1]['total_ms']:.0f} ms)", flush=True)
    await go(tool_down(500, 0, 450, 0), "park", world_state=static)
    helper.disconnect()
    await robot.close(); print("RESULT done.", flush=True)

asyncio.run(main())
