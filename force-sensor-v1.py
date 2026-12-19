"""Area 4, force set-down: checks of the F/T sensor model and the guarded descent in Isaac.

1. noise: the zeroed reading at rest at the hover, 1 s (quantised to 0.4 N).
2. block: a guarded descent of the bare cup (cup_contact on, compliant bellows) onto a static block
   whose top is known; the stop height against the top.
3. static load: grip a phone of known mass, lift, hold: the tool-axis reading change against m g.
4. held set-down: a guarded descent with the phone on the cup onto the block; the held phone's
   lowest point at contact against the block top.
5. async: a guarded descent with nothing under it reaches its planned end.

HEADLESS=1. Prints RESULT lines; tests/test_force_sim.py runs it (ISAAC_SIM_TESTS=1) and checks them.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
app = SimulationApp({"headless": HEADLESS})

import math
import numpy as np
import omni.timeline, omni.usd
from pxr import UsdGeom, UsdPhysics
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.prims import Articulation
from isaacsim.storage.native import get_assets_root_path
from cell import geometry as G
from cell import build as B
from cell import phones as P
from cell.arm_sim import SimArm
from cell.guarded import guarded_descent, fz

stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.ensure_physics_scene(stage)
root = get_assets_root_path()
stage_utils.add_reference_to_stage(usd_path=root + "/Isaac/Robots/Ufactory/uf850/uf850.usd", path="/World/uf850")
arm = Articulation("/World/uf850")
link6 = stage.GetPrimAtPath("/World/uf850/link6")
sim = SimArm(app, stage, arm, link6, tool_length=0.20, cup_contact=True)
B.build_cell(stage)
BX, BY, BTOP = 0.10, 0.45, 0.050
B.box(stage, "/World/block", (0.08, 0.08, BTOP), (BX, BY, BTOP / 2), (0.6, 0.3, 0.2), collide=True)
PX, PY = -0.10, 0.45
model = P.get_model(P.MODELS[0])
P.spawn_phone(stage, "/World/phones/p0", model, (PX, PY, model.size_m[2] / 2 + 0.002), 0.0, True, 0)
omni.timeline.get_timeline_interface().play()
app.update(); app.update()
for _ in range(60):
    app.update()
sim.connect(); sim.motion_enable(True); sim.set_mode(0); sim.set_state(0)
print(f"RESULT drives tuned: {sim.drives_tuned}", flush=True)
sim.set_ft_sensor_enable(1)
print(f"RESULT sensor row {sim._ft_row} of {list(sim.arm.link_names)}, joint frame rotation {sim._ft_Rj}", flush=True)
HOVER = 150.0


def hover(x, y):
    sim.move_joint_space_to_pose_mm(x * 1000, y * 1000, HOVER, yaw_deg=0.0, speed_deg_s=60, mvacc_deg_s2=600)
    sim.run(0.5)


def samples(seconds):
    out = []
    for _ in range(int(seconds * 60)):
        sim.step_once()
        out.append(sim.get_ft_sensor_data()[1])
    return np.array(out)


# 1. noise at rest
hover(BX, BY)
raw = sim.get_ft_sensor_data(is_raw=True)[1]
print(f"RESULT raw reading at the hover (tool frame, N / N.m): {[round(v, 2) for v in raw]}", flush=True)
sim.set_ft_sensor_zero()
a = samples(1.0)
print(f"RESULT noise at rest 1 s: Fz mean {a[:, 2].mean():+.2f} N, max |Fz| {np.abs(a[:, 2]).max():.2f} N, "
      f"max |Fxy| {np.abs(a[:, :2]).max():.2f} N, max |T| {np.abs(a[:, 3:]).max():.3f} N.m", flush=True)

# 2. bare cup onto the block
sim.move_to_pose_mm(BX * 1000, BY * 1000, BTOP * 1000 + 20.0, yaw_deg=0.0, speed=250, mvacc=2500)
g = guarded_descent(sim, BX * 1000, BY * 1000, BTOP * 1000 - 10.0, 0.0, speed=25.0, threshold_n=3.0, trace=True)
print(f"RESULT block: tripped {g.tripped}, contact tcp {g.z_contact_mm} mm, stop {g.z_stop_mm:.2f} mm, block top {BTOP * 1000:.1f} mm, "
      f"stop - top {g.z_stop_mm - BTOP * 1000:+.2f} mm, peak {g.peak_n:.1f} N, baseline {g.baseline_n:+.1f} N, {g.samples} samples, {g.t_s:.2f} s", flush=True)
print(f"RESULT block trace (z mm, dFz N), last 12: {g.trace[-12:]}", flush=True)
sim.run(0.5)
print(f"RESULT block: held 0.5 s after the stop, Fz {fz(sim) - g.baseline_n:+.1f} N, tcp {sim.get_position()[1][2]:.2f} mm", flush=True)
sim.move_to_pose_mm(BX * 1000, BY * 1000, HOVER, yaw_deg=0.0, speed=250, mvacc=2500)

# 3. static load: grip the phone, lift, hold
hover(PX, PY)
sim.set_ft_sensor_zero()
sim.run(0.2)
f0 = samples(0.5)[:, 2].mean()
top = model.size_m[2]
c1 = sim.move_to_pose_mm(PX * 1000, PY * 1000, top * 1000 + 2.0, yaw_deg=0.0, speed=80, mvacc=1000)
gc = sim.set_vacuum_gripper(True, wait=True, timeout=1.5)
held = sim.gripped_object()
sim.move_to_pose_mm(PX * 1000, PY * 1000, HOVER, yaw_deg=0.0, speed=80, mvacc=1000)
sim.run(1.0)
f1 = samples(1.0)[:, 2]
mg = model.mass_kg * 9.81
print(f"RESULT static load: grip code {gc}, held {held}, phone {model.name} {model.mass_kg * 1000:.0f} g = {mg:.2f} N; "
      f"tool-axis change {f1.mean() - f0:+.2f} N (|change| - m g = {abs(f1.mean() - f0) - mg:+.2f} N), spread {f1.min() - f0:+.2f}..{f1.max() - f0:+.2f} N", flush=True)

# 4. held set-down onto the block
hang = (sim.get_position()[1][2] / 1000) - top        # tcp above the phone's bottom, assuming the phone sits on the cup
carry_mm = top * 1000 + 0.0
hover(BX, BY)
c_tcp = sim.get_position()[1][2]
ph = sim._phone_xyz(held)
carry_mm = c_tcp - (ph[2] - top * 1000 / 2) if ph else top * 1000
sim.move_to_pose_mm(BX * 1000, BY * 1000, BTOP * 1000 + carry_mm + 20.0, yaw_deg=0.0, speed=250, mvacc=2500)
g2 = guarded_descent(sim, BX * 1000, BY * 1000, BTOP * 1000 + carry_mm - 10.0, 0.0, speed=25.0, threshold_n=3.0)
low = (g2.z_contact_mm - carry_mm) if g2.z_contact_mm is not None else float("nan")
print(f"RESULT held set-down: carry {carry_mm:.1f} mm, tripped {g2.tripped}, contact tcp {g2.z_contact_mm}, phone bottom at contact {low:.2f} mm, "
      f"block top {BTOP * 1000:.1f}, bottom - top {low - BTOP * 1000:+.2f} mm, peak {g2.peak_n:.1f} N, still held {sim.gripped_object() == held}", flush=True)
sim.set_vacuum_gripper(False)
sim.run(0.5)
sim.move_to_pose_mm(BX * 1000, BY * 1000, HOVER, yaw_deg=0.0, speed=250, mvacc=2500)

# 5. nothing under it
hover(PX, PY + 0.1)
sim.move_to_pose_mm(PX * 1000, (PY + 0.1) * 1000, 60.0, yaw_deg=0.0, speed=250, mvacc=2500)
g3 = guarded_descent(sim, PX * 1000, (PY + 0.1) * 1000, 40.0, 0.0)
print(f"RESULT free descent: reached {g3.reached}, tripped {g3.tripped}, stop {g3.z_stop_mm:.2f} mm (planned 40.0), peak {g3.peak_n:.1f} N, {g3.t_s:.2f} s", flush=True)
app.close()
