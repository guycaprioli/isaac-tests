"""The z ceiling refusal in the sim (issue #66 layer 1, the GPU check; results/area-4-arm-ceiling.md).

Builds the cell with the 850 and a SimArm (200 mm cup), leaves the arm's ceiling at its default
(cell.arm.DEFAULT_CEILING_Z_M, 1.12 m) and probes it:
- straight lines: a TCP target over the ceiling (refused, the TCP stays), a tool-down target whose flange would be over
  it (refused), the boundary, a target under it (runs);
- joint moves, checked by forward kinematics on the stage's links and tool (SimArm.joint_path_top_mm): the joint set
  whose controller FK puts the flange at 1112 mm with the tool pointing up (the cup over the ceiling: refused, no
  motion), a high joint set under it, a routine low one;
- the old detection (cell.link_watch.CeilingCheck, SortSettings.ceiling_z_m) still logs alongside the refusal;
- the cost of the joint-path check per move.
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
q_up = [0.0, -10.0, -90.0, 0.0, 100.0, 0.0]          # controller FK: flange (513, 0, 1112), tool pointing up
q_high = [0.0, -20.0, -80.0, 0.0, 100.0, 0.0]        # controller FK: flange (677, 0, 920), tilted up 20 deg
for label, q in (("joint move to q_low", q_low), ("joint move to q_up (tool up, cup over the ceiling)", q_up),
                 ("joint move to q_high (high, tool tilted up)", q_high)):
    top = sim.joint_path_top_mm(sim.get_servo_angle()[1][:6], q)
    print(f"RESULT path top for {label}: {top[1]} at {top[0]:.1f} mm, {top[2]:.0%} of the path (ceiling {DEFAULT_CEILING_Z_M * 1000:.0f} mm)", flush=True)
    probe(label, lambda q=q: sim.set_servo_angle(angle=q, speed=60, mvacc=600, wait=True), "refused" if top[0] > DEFAULT_CEILING_Z_M * 1000 else "runs")

# The detection (SortSettings.ceiling_z_m = 1.17, cell.link_watch) beside the refusal: both see the q_up transit
chk = LW.install_ceiling(sim, 1.17, raise_on_cross=False)
probe("q_up again with the link_watch detection at 1.17 installed", lambda: sim.set_servo_angle(angle=q_up, speed=60, mvacc=600, wait=True), "refused")
print(f"RESULT detection: {chk.summary()}", flush=True)
sim.set_ceiling(None)
probe("q_up with the ceiling off (None): runs, the detection logs the crossing", lambda: sim.set_servo_angle(angle=q_up, speed=60, mvacc=600, wait=True), "runs")
print(f"RESULT detection: {chk.summary()}", flush=True)
sim.set_ceiling(DEFAULT_CEILING_Z_M)
probe("joint move back to q_low from over the ceiling (only down: allowed)", lambda: sim.set_servo_angle(angle=q_low, speed=60, mvacc=600, wait=True), "runs")

t0 = time.perf_counter()
for _ in range(20):
    sim.joint_path_top_mm(q_low, q_high)
print(f"RESULT cost: joint_path_top_mm {1000 * (time.perf_counter() - t0) / 20:.1f} ms per 30-degree joint move (stage FK, every 2 deg)", flush=True)
print(f"RESULT ceiling-sim-v1: {sum(results)}/{len(results)} probes as expected; {len(getattr(sim, 'ceiling_refusals', []))} refusals", flush=True)
print("RESULT done.", flush=True)
app.close()
