"""PLAN-v2 area 4 step 3: what the controller's C60 limit ("linear speed exceeds limit in
ServoJ mode") actually is through Viam, and which transit cap keeps the loop clean.

Runs the loop's real transits, tool down at the 150 mm hover (flange z 350): pile hover to each
brand pad hover and back, through viam-server and the ufactory module on the Docker 850, at
joint speeds 40, 60, 80, 100 and 120 deg/s (do_command set_speed, acceleration 10x), in three
ways: MODES=planned (the motion service with the cell declared, ViamArm.plan_transits on),
module (the arm's move_to_position: the motion service with nothing declared, the module's
joint interpolation at 100 Hz), and direct (move_to_joint_positions with extra {"direct": true}:
the module's mode-0 point-to-point move, the controller's own planner, to the joints the first
pass found at each hover). Per move: time, the controller error if any, and the peak Cartesian
speed of the flange from get_end_position sampled at 20 Hz (as viam-motion-v1 did). Clears
every error it causes (clear_error) and leaves viam-server as it found it.

~/env_viam/bin/python viam-speed-v1.py   with viam-server on cell-local-vision and the
controller lock held. SPEEDS=40,60,80,100,120 MODES=planned,module,direct REPEAT=1.
Writes viam-speed-v1.json.
"""
import asyncio, json, math, os, time
import numpy as np
from viam.robot.client import RobotClient
from viam.rpc.dial import DialOptions
from viam.components.arm import Arm, JointPositions
from viam.services.motion import MotionClient
from viam.proto.common import Pose, PoseInFrame
from cell import geometry as G
from cell.arm_viam import ViamArm

ARM = "arm850"
SPEEDS = [float(v) for v in os.environ.get("SPEEDS", "40,60,80,100,120").split(",")]
MODES = os.environ.get("MODES", "planned,module,direct").split(",")
REPEAT = int(os.environ.get("REPEAT", "1"))
HOVER_FLANGE_Z = 350.0            # TCP 150 + the 200 mm tool
PILE = (G.PILE_CENTRE[0] * 1000, G.PILE_CENTRE[1] * 1000, 54.0)
OUT = os.path.dirname(os.path.abspath(__file__))


def tool_down(x, y, z, yaw=0.0):
    return Pose(x=x, y=y, z=z, o_x=0, o_y=0, o_z=-1, theta=180.0 - yaw)


async def sample_during(arm, coro, period=0.05, timeout=40.0):
    """Run coro while sampling the flange position; (result or error text, samples, seconds)."""
    samples, done = [], asyncio.Event()

    async def sampler():
        while not done.is_set():
            try:
                p = await arm.get_end_position()
                samples.append((time.perf_counter(), p.x, p.y, p.z))
            except Exception:
                pass
            await asyncio.sleep(period)
    t0 = time.perf_counter()
    task = asyncio.create_task(sampler())
    try:
        res = await asyncio.wait_for(coro, timeout)
        err = ""
    except asyncio.TimeoutError:
        res, err = None, f"timeout after {timeout:.0f} s"
    except Exception as exc:
        res, err = None, str(exc)[:200]
    finally:
        done.set(); await task
    return res, err, samples, time.perf_counter() - t0


def peak_speed(samples, window=2):
    """Peak flange speed (mm/s) from the samples, each velocity over `window` sample intervals
    (100 ms at 20 Hz) so a late sample does not read as a spike."""
    if len(samples) < window + 1:
        return 0.0, 0.0
    v = []
    for i in range(window, len(samples)):
        t0, *p0 = samples[i - window]; t1, *p1 = samples[i]
        dt = t1 - t0
        if dt > 1e-3:
            v.append(math.dist(p0, p1) / dt)
    if not v:
        return 0.0, 0.0
    return float(max(v)), float(np.mean(sorted(v)[len(v) // 2:]))


def path_length(samples):
    return sum(math.dist(samples[i - 1][1:], samples[i][1:]) for i in range(1, len(samples)))


async def main():
    opts = RobotClient.Options(dial_options=DialOptions(insecure=True, disable_webrtc=True), refresh_interval=0)
    robot = await RobotClient.at_address("127.0.0.1:8080", opts)
    arm = Arm.from_robot(robot, ARM)
    motion = MotionClient.from_robot(robot, "builtin")
    helper = ViamArm(); ws = helper.world_state()
    await arm.do_command({"clear_error": True})

    async def error_code():
        try:
            r = await arm.do_command({"get_error": True})
            e = r.get("error", r.get("error_code", 0))
            return int(e[0]) if isinstance(e, (list, tuple)) else int(e or 0)
        except Exception:
            return -1

    async def set_speed(deg_s):
        await arm.do_command({"set_speed": float(deg_s)}); await arm.do_command({"set_acceleration": float(deg_s) * 10.0})

    async def recover():
        """Clear the controller error and wait until the module reads none (its own recovery
        re-enables the servos; on the simulator that can take a few seconds)."""
        code = await error_code()
        t0 = time.perf_counter()
        while (code or code == -1) and time.perf_counter() - t0 < 30.0:
            try:
                await asyncio.wait_for(arm.do_command({"clear_error": True}), 20.0)
            except Exception as exc:
                print(f"RESULT clear_error: {str(exc)[:120]}", flush=True)
            await asyncio.sleep(1.5)
            code = await error_code()
        return code

    pads = G.brand_zones()
    stops = [("pile", PILE)] + [(name, (zx * 1000, zy * 1000, zyaw)) for name, (zx, zy, zyaw) in pads.items()]
    legs = []
    frm_of = {}
    for name, (x, y, yaw) in stops[1:]:
        legs.append(("pile", name, (x, y, yaw)))
        legs.append((name, "pile", PILE))
        frm_of[name] = "pile"
    joints_at = {}
    rows = []
    t_wall = time.time()

    async def go(mode, label, dest, speed):
        x, y, yaw = dest
        pose = tool_down(x, y, HOVER_FLANGE_Z, yaw)
        if mode == "planned":
            coro = motion.move(ARM, PoseInFrame(reference_frame="world", pose=pose), world_state=ws)
        elif mode == "module":
            coro = arm.move_to_position(pose)
        elif mode == "direct":
            q = joints_at.get(label)
            if q is None:
                return None
            coro = arm.move_to_joint_positions(JointPositions(values=q), extra={"direct": True})
        else:
            raise SystemExit(f"unknown mode {mode}")
        before = await arm.get_end_position()
        res, err, samples, dt = await sample_during(arm, coro)
        code = await error_code()
        end = await arm.get_end_position()
        miss = math.dist((end.x, end.y, end.z), (x, y, HOVER_FLANGE_Z))
        vpk, vflat = peak_speed(samples)
        row = {"mode": mode, "speed_deg_s": speed, "to": label, "s": round(dt, 2), "error_code": code, "error": err,
               "peak_mm_s": round(vpk, 0), "cruise_mm_s": round(vflat, 0), "path_mm": round(path_length(samples), 0),
               "chord_mm": round(math.dist((before.x, before.y, before.z), (x, y, HOVER_FLANGE_Z)), 0), "landed_mm": round(miss, 1), "samples": len(samples)}
        if code == 0 and not err and miss < 5.0:
            jp = await arm.get_joint_positions()
            joints_at.setdefault(label, [float(v) for v in jp.values])
        rows.append(row)
        print(f"RESULT {mode:8s} {speed:5.0f} deg/s -> {label:9s}: {dt:5.2f} s, peak {vpk:5.0f} mm/s (cruise {vflat:4.0f}), path {row['path_mm']:.0f} of chord {row['chord_mm']:.0f} mm, "
              f"landed {miss:.1f} mm off, error {code} {err}", flush=True)
        if code or err:
            row["cascade"] = bool(dt < 0.35 and vpk < 700)       # failed before it moved: the previous error, not this leg's speed
            await recover()
            # go to the leg's end at a safe speed so the next leg is the same transit
            await set_speed(30.0)
            for attempt in range(3):
                r2, e2, _, _ = await sample_during(arm, motion.move(ARM, PoseInFrame(reference_frame="world", pose=pose), world_state=ws))
                if not e2:
                    break
                await recover()
            await set_speed(speed)
            if row["cascade"] and not row.get("retried"):
                row["retried"] = True
                print(f"RESULT   (failed before moving: the previous error; the leg is repeated)", flush=True)
                # back to the leg's start, then once more
                start_label = frm_of.get(label, "pile")
                sx, sy, syaw = dict(stops)[start_label]
                await set_speed(30.0)
                await sample_during(arm, motion.move(ARM, PoseInFrame(reference_frame="world", pose=tool_down(sx, sy, HOVER_FLANGE_Z, syaw)), world_state=ws))
                await set_speed(speed)
                return await go(mode, label, dest, speed)
        return row

    # the first pass seeds the joint targets for the direct mode: a slow planned visit to every stop
    await set_speed(30.0)
    for name, dest in stops:
        await go("planned", name, dest, 30.0)
    for mode in MODES:
        for speed in SPEEDS:
            await set_speed(speed)
            for _ in range(REPEAT):
                for frm, to, dest in legs:
                    await go(mode, to, dest, speed)
            errs = [r for r in rows if r["mode"] == mode and r["speed_deg_s"] == speed and (r["error_code"] or r["error"]) and not r.get("cascade")]
            clean = [r for r in rows if r["mode"] == mode and r["speed_deg_s"] == speed and not (r["error_code"] or r["error"])]
            print(f"RESULT {mode} at {speed:.0f} deg/s: {len(errs)} errors in {len(legs) * REPEAT} transits; clean legs mean {np.mean([r['s'] for r in clean]) if clean else float('nan'):.2f} s, "
                  f"peak {max([r['peak_mm_s'] for r in clean]) if clean else float('nan'):.0f} mm/s; "
                  f"errors tripped at peak {[r['peak_mm_s'] for r in errs]} mm/s", flush=True)
    await set_speed(40.0)
    await go("planned", "pile", PILE, 40.0)
    await recover()
    with open(os.path.join(OUT, "viam-speed-v1.json"), "w") as f:
        json.dump(rows, f, indent=1)
    print(f"RESULT done: {len(rows)} moves, {(time.time() - t_wall) / 60:.1f} min; viam-speed-v1.json", flush=True)
    await robot.close()

asyncio.run(main())
