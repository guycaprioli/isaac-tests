"""The z ceiling refusal in the sim, v3 (issue #66 layer 1, the GPU check; results/area-4-arm-ceiling.md).

v1 and v2 never tried a joint move the sim refuses. v1 read the controller's FK for q_up [0,-10,-90,0,100,0] as the
flange (1111.8 mm, tool up, so the cup near 1312 mm). But the Docker controller's FK already carries a 200 mm tool
(all joints zero gives z 38 mm, against the flange's 238 mm that SimArm.SDK_ZERO_FLANGE_M pins), while the SDK's
tcp_offset attribute reads 0. So 1111.8 mm is the cup, and the stage agrees (TCP 1110.1 mm). v2's candidates on the
stage peaked at 1089 mm. v3 takes two joint sets whose controller FK puts the TCP well over the ceiling:
[0,0,-100,0,100,0] (TCP 1248.2 mm) and [0,10,-120,0,110,0] (TCP 1281.8 mm), checks them on the stage, and probes:
- a joint move to the higher one: refused (-920), no motion;
- the same with the link_watch detection at 1.17 m installed: refused by the wrapper; the detection (which runs on
  the planned transit before the refusal check) logs the crossing beside it;
- with the ceiling off (None): runs, the detection logs the crossing;
- back down to a low joint set from over the ceiling: allowed (the move only comes down).
Prints RESULT lines; HEADLESS=1 as usual. Run under scripts/with-gpu-lock.sh.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
app = SimulationApp({"headless": HEADLESS, "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import time
import numpy as np
import omni.timeline, omni.usd
from pxr import UsdGeom
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.prims import Articulation
from isaacsim.storage.native import get_assets_root_path
from cell import build as B
from cell import link_watch as LW
from cell.arm import CODE_CEILING, DEFAULT_CEILING_Z_M
from cell.arm_sim import SimArm

stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.ensure_physics_scene(stage)
root = get_assets_root_path()
stage_utils.add_reference_to_stage(usd_path=root + "/Isaac/Robots/Ufactory/uf850/uf850.usd", path="/World/uf850")
arm = Articulation("/World/uf850")
link6 = stage.GetPrimAtPath("/World/uf850/link6")
sim = SimArm(app, stage, arm, link6, tool_length=0.20)
omni.timeline.get_timeline_interface().play()
app.update(); app.update()
arm.set_dof_max_efforts(np.full((1, arm.num_dofs), 1000.0))
for _ in range(60):
    app.update()
sim.calibrate_zero()
B.build_cell(stage)
sim.run(1.0)
sim.connect(); sim.motion_enable(True); sim.set_mode(0); sim.set_state(0)
print(f"RESULT ceiling: SimArm ceiling_z_m {sim.ceiling_z_m} m (default {DEFAULT_CEILING_Z_M}), tool {sim.ceiling_tool_length_mm():.0f} mm", flush=True)

results = []


def probe(label, fn, expect):
    n0 = len(getattr(sim, "ceiling_refusals", []))
    p0 = sim.get_position()[1]
    q0 = sim.get_servo_angle()[1]
    t0 = time.perf_counter()
    code = fn()
    dt = time.perf_counter() - t0
    p1 = sim.get_position()[1]
    q1 = sim.get_servo_angle()[1]
    moved_mm = float(np.linalg.norm(np.subtract(p1[:3], p0[:3])))
    moved_deg = float(np.max(np.abs(np.subtract(q1[:6], q0[:6]))))
    refusals = getattr(sim, "ceiling_refusals", [])[n0:]
    what = f"; refused: {refusals[-1]['part']} at {refusals[-1]['z_mm']:.1f} mm" if refusals else ""
    ok = (code == CODE_CEILING) == (expect == "refused")
    results.append(ok)
    print(f"RESULT probe {label}: code {code} ({'as expected' if ok else 'NOT as expected'}: {expect}), TCP moved {moved_mm:.1f} mm, "
          f"joints moved {moved_deg:.1f} deg, {dt * 1000:.0f} ms wall{what}; TCP now z {p1[2]:.1f} mm", flush=True)
    return code


probe("line to TCP (300, 0, 400)", lambda: sim.move_to_pose_mm(300, 0, 400, speed=200, mvacc=2000), "runs")
probe("line to TCP (300, 0, 1130): TCP over the ceiling", lambda: sim.move_to_pose_mm(300, 0, 1130, speed=200, mvacc=2000), "refused")
probe("line to TCP (300, 0, 1000) tool down: flange at 1200", lambda: sim.move_to_pose_mm(300, 0, 1000, speed=200, mvacc=2000), "refused")
probe("line to TCP (300, 0, 920) tool down: flange at 1120, the boundary", lambda: sim.move_to_pose_mm(300, 0, 920, speed=200, mvacc=2000), "runs")
probe("line back down to (300, 0, 400)", lambda: sim.move_to_pose_mm(300, 0, 400, speed=200, mvacc=2000), "runs")

q_low = [0.0, 0.0, -60.0, 0.0, 60.0, 0.0]
q_up = [0.0, -10.0, -90.0, 0.0, 100.0, 0.0]          # controller FK (with its 200 mm tool): TCP (513.3, 0, 1111.8), rpy (0, 0, -180)
CEIL_MM = DEFAULT_CEILING_Z_M * 1000
probe("joint move to q_low", lambda: sim.set_servo_angle(angle=q_low, speed=60, mvacc=600, wait=True), "runs")

# v1's q_up on the stage, beside the controller's FK for the same joints
top = sim.joint_path_top_mm(q_low, q_up)
probe("joint move to v1's q_up", lambda: sim.set_servo_angle(angle=q_up, speed=60, mvacc=600, wait=True),
      "refused" if top[0] > CEIL_MM else "runs")
p = sim.get_position()[1]
print(f"RESULT q_up on the stage: TCP ({p[0]:.1f}, {p[1]:.1f}, {p[2]:.1f}) mm, rpy ({p[3]:.1f}, {p[4]:.1f}, {p[5]:.1f}) deg, "
      f"path top {top[1]} at {top[0]:.1f} mm; controller FK for the same joints (200 mm tool): TCP (513.3, 0.0, 1111.8), rpy (0, 0, -180)", flush=True)
probe("joint move back to q_low", lambda: sim.set_servo_angle(angle=q_low, speed=60, mvacc=600, wait=True), "runs")

candidates = [[0.0, 0.0, -100.0, 0.0, 100.0, 0.0], [0.0, 10.0, -120.0, 0.0, 110.0, 0.0]]   # controller FK TCP z 1248.2, 1281.8 mm
tops = []
for q in candidates:
    t = sim.joint_path_top_mm(q_low, q)
    end_t = sim.joint_path_top_mm(q, q)
    tops.append((t, end_t, q))
    print(f"RESULT candidate {q}: path top {t[1]} at {t[0]:.1f} mm ({t[2]:.0%} of the path), at the target {end_t[0]:.1f} mm", flush=True)
(t_over, end_over, q_over) = max(tops, key=lambda r: r[1][0])
print(f"RESULT over-the-ceiling joint set: {q_over}, {end_over[1]} at {end_over[0]:.1f} mm at the target "
      f"({end_over[0] - CEIL_MM:.1f} mm over the {CEIL_MM:.0f} mm ceiling)", flush=True)
probe(f"joint move to {q_over} (over the ceiling)", lambda: sim.set_servo_angle(angle=q_over, speed=60, mvacc=600, wait=True),
      "refused" if end_over[0] > CEIL_MM else "runs")

# The detection (SortSettings.ceiling_z_m = 1.17, cell.link_watch) beside the refusal
chk = LW.install_ceiling(sim, 1.17, raise_on_cross=False)
probe("the same with the link_watch detection at 1.17 installed", lambda: sim.set_servo_angle(angle=q_over, speed=60, mvacc=600, wait=True),
      "refused" if end_over[0] > CEIL_MM else "runs")
print(f"RESULT detection: {chk.summary()}", flush=True)
sim.set_ceiling(None)
probe("the same with the ceiling off (None): runs, the detection logs the crossing",
      lambda: sim.set_servo_angle(angle=q_over, speed=60, mvacc=600, wait=True), "runs")
print(f"RESULT detection: {chk.summary()}", flush=True)
p = sim.get_position()[1]
print(f"RESULT over the ceiling on the stage: TCP z {p[2]:.1f} mm", flush=True)
sim.set_ceiling(DEFAULT_CEILING_Z_M)
probe("joint move back to q_low from over the ceiling (only down: allowed)",
      lambda: sim.set_servo_angle(angle=q_low, speed=60, mvacc=600, wait=True), "runs")
q_high = q_up
t0 = time.perf_counter()
for _ in range(20):
    sim.joint_path_top_mm(q_low, q_high)
print(f"RESULT cost: joint_path_top_mm {1000 * (time.perf_counter() - t0) / 20:.1f} ms per 30-degree joint move (stage FK, every 2 deg)", flush=True)
print(f"RESULT ceiling-sim-v3: {sum(results)}/{len(results)} probes as expected; {len(getattr(sim, 'ceiling_refusals', []))} refusals", flush=True)
print("RESULT done.", flush=True)
app.close()
