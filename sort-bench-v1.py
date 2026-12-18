"""Phase 2 step 6: the sorting loop over several random piles, one Isaac session.

Each layout: spawn a pile, settle, sort it with cell.sorting.sort_pile through
the SimArm, remove the phones, next seed. Reports per-layout and overall
success rate and cycle times. LAYOUTS=5 N_PHONES=10 HEADLESS=1.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
LAYOUTS = int(os.environ.get("LAYOUTS", "5"))
N_PHONES = int(os.environ.get("N_PHONES", "10"))
app = SimulationApp({"headless": HEADLESS, "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import math, time
import numpy as np
import omni.timeline, omni.usd
from pxr import Usd, UsdGeom, Gf
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.prims import Articulation
from isaacsim.storage.native import get_assets_root_path
from cell import geometry as G
from cell import build as B
from cell import phones as P
from cell.arm_sim import SimArm
from cell.perception import GroundTruthPerception
from cell.sorting import SortSettings, sort_pile, summarize

OUT = os.path.dirname(os.path.abspath(__file__))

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
B.build_cell(stage)
zones = G.drop_zones()
cx, cy, cz = G.OVERHEAD_CAMERAS[G.PILE_CAMERA]
B.camera(stage, f"/World/{G.PILE_CAMERA}", G.D435_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(cx, cy, cz)))
rig = B.CameraRig({G.PILE_CAMERA: f"/World/{G.PILE_CAMERA}", "wrist": sim.wrist_camera_path()})
sim.connect(); sim.motion_enable(True); sim.set_mode(0); sim.set_state(0)
print(f"RESULT IK oracle: {'attached' if sim.attach_ik_oracle() else 'not available, straight-line transits'}", flush=True)
perception = GroundTruthPerception(stage)
settings = SortSettings(fast=(float(os.environ.get("FAST_MM_S", "250")), float(os.environ.get("FAST_MM_S2", "2500"))),
                        slow=(float(os.environ.get("SLOW_MM_S", "80")), float(os.environ.get("SLOW_MM_S2", "1000"))),
                        transit_deg_s=float(os.environ.get("TRANSIT_DEG_S", "60")), transit_deg_s2=float(os.environ.get("TRANSIT_DEG_S2", "600")))
print(f"RESULT speeds: transit {settings.fast[0]:.0f} mm/s, approach {settings.slow[0]:.0f} mm/s, joint transit {settings.transit_deg_s:.0f} deg/s", flush=True)

all_results = []
t_wall = time.time()
for layout in range(LAYOUTS):
    rng = np.random.default_rng(100 + layout)
    prims = P.random_pile(stage, N_PHONES, G.PILE_SIZE, rng, centre=G.PILE_CENTRE)
    sim.run(4.0)
    t0 = sim.sim_time
    if layout == 0:
        rig.save(sim._step, OUT, "sort-bench-v1-layout0-before")
    results = sort_pile(sim, perception, zones, settings, log=lambda m: print(f"{m}  [layout {layout}]", flush=True) if m.startswith("RESULT pick") or m.startswith("RESULT skip") else None)
    left = [d for d in perception.find_phones() if math.hypot(d.x - G.PILE_CENTRE[0], d.y - G.PILE_CENTRE[1]) < G.PILE_SIZE]
    print(f"RESULT layout {layout}: {summarize(results)}; {len(left)} left in the pile; {sim.sim_time - t0:.0f} s simulated", flush=True)
    all_results.extend(results)
    for p in prims:
        stage.RemovePrim(p.GetPath())
    # sorted phones in the zones go too, so every layout starts clean
    zone_root = stage.GetPrimAtPath("/World/phones")
    if zone_root:
        for p in list(zone_root.GetChildren()):
            stage.RemovePrim(p.GetPath())
    sim.run(0.5)
    sim.move_to_pose_mm(600, 0, 250, yaw_deg=0, speed=250, mvacc=2500)

print(f"RESULT overall: {LAYOUTS} layouts x {N_PHONES} phones: {summarize(all_results)}; {(time.time() - t_wall) / 60:.1f} min wall", flush=True)
fails = [r for r in all_results if not r.ok]
for r in fails[:20]:
    print(f"RESULT failure: {r.path} ({r.model}): {r.note}", flush=True)
print("RESULT done.", flush=True)
app.close()
