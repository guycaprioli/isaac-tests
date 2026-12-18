"""Where does the mirror's lag come from? Timing of each stage of the pathway
controller -> SDK poll -> replay -> Isaac drive -> Isaac joint, on one move.

Also tries physics at 30 steps per second instead of 60, which lets the
simulation run faster than wall time with the cameras paused. No cameras.
Needs the uf_software container. HEADLESS=1.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
app = SimulationApp({"headless": HEADLESS})

import math, time
import numpy as np
import omni.timeline, omni.usd
from pxr import Usd, UsdGeom, Gf, PhysxSchema, UsdPhysics
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.prims import Articulation
from isaacsim.storage.native import get_assets_root_path
from cell import geometry as G
from cell import build as B
from cell.arm_mirror import MirrorArm

stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
scene = B.ensure_physics_scene(stage)
root = get_assets_root_path()
stage_utils.add_reference_to_stage(usd_path=root + "/Isaac/Robots/Ufactory/uf850/uf850.usd", path="/World/uf850")
arm = Articulation("/World/uf850")
link6 = stage.GetPrimAtPath("/World/uf850/link6")
mirror = MirrorArm(app, stage, arm, link6, tool_visual=False, gripper=False, sim=True)
omni.timeline.get_timeline_interface().play()
app.update(); app.update()
for _ in range(60):
    app.update()
B.build_cell(stage, collide=False)
mirror.connect(); mirror.recover()
api = mirror.api

def median_ms(fn, n=50):
    ts = []
    for _ in range(n):
        t = time.time(); fn(); ts.append((time.time() - t) * 1000)
    return float(np.median(ts))

# A. one simulation step, physics only
print(f"RESULT A step: app.update() median {median_ms(app.update, 120):.1f} ms (physics {1000 / 60:.1f} ms of simulated time per step)", flush=True)
# B. SDK poll and command latency
print(f"RESULT B poll: get_servo_angle median {median_ms(lambda: api.get_servo_angle(), 100):.2f} ms; get_position {median_ms(lambda: api.get_position(), 100):.2f} ms", flush=True)
api.set_servo_angle(angle=[0, -30, -60, 0, 0, 0], speed=60, mvacc=600, wait=True)
q0 = api.get_servo_angle()[1][0]
t_cmd = time.time(); api.set_servo_angle(angle=[20, -30, -60, 0, 0, 0], speed=60, mvacc=600, wait=False)
while abs(api.get_servo_angle()[1][0] - q0) < 0.05:
    pass
print(f"RESULT B command: controller starts moving {1000 * (time.time() - t_cmd):.0f} ms after set_servo_angle returns", flush=True)
api.set_servo_angle(angle=[0, -30, -60, 0, 0, 0], speed=60, mvacc=600, wait=True)
mirror.run(1.0)

# C. Isaac drive response to a 5 deg target step on joint 1 (mirror paused)
mirror.mirroring = False
q = arm.get_dof_positions().numpy()[0].copy(); tgt = q.copy(); tgt[0] += math.radians(5)
arm.set_dof_position_targets(tgt[None]); frames = 0
while math.degrees(abs(arm.get_dof_positions().numpy()[0][0] - tgt[0])) > 0.2 and frames < 300:
    app.update(); frames += 1
print(f"RESULT C drive: Isaac joint 1 reaches a 5 deg step within 0.2 deg after {frames} frames ({frames / 60:.2f} s simulated)", flush=True)
arm.set_dof_position_targets(q[None])
for _ in range(60): app.update()
mirror.mirroring = True
mirror._samples = []; mirror._replay_origin = None
mirror._last_applied = mirror._controller_angles()

def end_to_end(label):
    """Command a 40 deg joint-1 move at 60 deg/s; log controller, applied target and Isaac joint against wall time."""
    rows = []
    q_start = api.get_servo_angle()[1][0]
    t0 = time.time()
    api.set_servo_angle(angle=[q_start + 40, -30, -60, 0, 0, 0], speed=60, mvacc=600, wait=False)
    while time.time() - t0 < 6.0:
        mirror._step()
        c = api.get_servo_angle()[1][0]
        a = mirror._last_applied[0] if mirror._last_applied is not None else float("nan")
        m = math.degrees(arm.get_dof_positions().numpy()[0][0])
        rows.append((time.time() - t0, mirror.sim_time, c, a, m))
        if time.time() - t0 > 2.0 and abs(m - (q_start + 40)) < 0.3 and not mirror.replay_pending():
            break
    rows = np.array(rows)
    def t_at(col, frac):
        target = q_start + 40 * frac
        idx = np.argmax(rows[:, col] >= target) if np.any(rows[:, col] >= target) else len(rows) - 1
        return rows[idx, 0]
    print(f"RESULT {label}: controller reaches 50 % at {t_at(2, 0.5):.2f} s, applied target at {t_at(3, 0.5):.2f} s, Isaac joint at {t_at(4, 0.5):.2f} s; "
          f"controller done at {t_at(2, 0.99):.2f} s, Isaac done at {t_at(4, 0.99):.2f} s; "
          f"real-time factor {(rows[-1, 1] - rows[0, 1]) / (rows[-1, 0] - rows[0, 0]):.2f}; steps {len(rows)} in {rows[-1, 0]:.2f} s wall", flush=True)
    api.set_servo_angle(angle=[q_start, -30, -60, 0, 0, 0], speed=60, mvacc=600, wait=True)
    mirror.run(2.5)

end_to_end("D mirror at 60 steps/s")
# E. physics at 30 steps per second: each app.update() advances 1/30 s of simulated time
try:
    physx = PhysxSchema.PhysxSceneAPI.Apply(scene)
    physx.CreateTimeStepsPerSecondAttr().Set(30)
    import cell.arm_sim as AS
    AS.DT = 1.0 / 30.0
    for _ in range(30): app.update()
    print(f"RESULT E step at 30/s: app.update() median {median_ms(app.update, 120):.1f} ms", flush=True)
    end_to_end("E mirror at 30 steps/s")
    arm.set_dof_position_targets(np.radians([0, -30, -60, 0, 0, 0])[None])
    for _ in range(60): app.update()
    q_err = math.degrees(np.max(np.abs(arm.get_dof_positions().numpy()[0] - np.radians([0, -30, -60, 0, 0, 0]))))
    print(f"RESULT E drive at 30/s: holds a pose within {q_err:.2f} deg after 2 s", flush=True)
except Exception as exc:
    print(f"RESULT E failed: {exc}", flush=True)
mirror.disconnect()
print("RESULT done.", flush=True)
app.close()
