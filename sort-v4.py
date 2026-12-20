"""Phase 2 step 4 with camera perception: overhead masks + depth locate, wrist depth inspects.

Only the overhead camera over the pile and the wrist camera exist, and they
render only when an image is taken (cell.build.CameraRig), so the simulation
runs near real time. Drives are damped (SimArm.tune_drives). Ground-truth
perception for now. N_PHONES=10 MAX_PICKS=30 SEED=5 HEADLESS=1.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
N_PHONES = int(os.environ.get("N_PHONES", "10"))
MAX_PICKS = int(os.environ.get("MAX_PICKS", "30"))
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
from cell.perception_vision import SegmentationPerception, WristDepthRefiner
from cell.sorting import SortSettings, sort_pile, summarize

OUT = os.path.dirname(os.path.abspath(__file__))
TAG = "v4"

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
for _ in range(60):
    app.update()
B.build_cell(stage)
zones = G.drop_zones()
for name, (zx, zy, zyaw) in zones.items():
    B.box(stage, f"/World/zones/{name}", (G.DROP_ZONE_SIZE[0], G.DROP_ZONE_SIZE[1], 0.001), (zx, zy, 0.0005), (0.55, 0.65, 0.75), yaw=zyaw)
cx, cy, cz = G.OVERHEAD_CAMERAS[G.PILE_CAMERA]
B.camera(stage, f"/World/{G.PILE_CAMERA}", G.OVERHEAD_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(cx, cy, cz)))
rig = B.CameraRig({G.PILE_CAMERA: f"/World/{G.PILE_CAMERA}", "wrist": sim.wrist_camera_path()},
                  annotators=("rgb", "distance_to_image_plane", "instance_segmentation", "semantic_segmentation"))

sim.connect(); sim.motion_enable(True); sim.set_mode(0); sim.set_state(0)
print(f"RESULT IK oracle (UFACTORY controller at 127.0.0.1): {'attached' if sim.attach_ik_oracle() else 'not available, straight-line transits'}", flush=True)
k, d = sim.tune_drives()
print(f"RESULT drives: stiffness {np.round(k).astype(int).tolist()}, damping {np.round(d).astype(int).tolist()}", flush=True)
rng = np.random.default_rng(int(os.environ.get("SEED", "5")))
prims = P.random_pile(stage, N_PHONES, G.PILE_SIZE, rng, centre=G.PILE_CENTRE)
sim.run(4.0)
perception = SegmentationPerception(stage, rig, sim._step)     # overhead camera, masks as the detector stand-in
truth = GroundTruthPerception(stage)
refiner = WristDepthRefiner(stage, rig, sim._step)
t_w0, t_s0 = time.time(), sim.sim_time
rig.save(sim._step, OUT, f"sort-{TAG}-before")
print(f"RESULT start: {N_PHONES} phones at {G.PILE_CENTRE}, cameras {list(rig.rps)} rendered on demand", flush=True)
stacks = {name: 0 for name in zones}
results = sort_pile(sim, perception, zones, SortSettings(max_picks=MAX_PICKS), log=lambda m: print(m, flush=True), stacks=stacks,
                    refine=lambda d: refiner.refine(d))
rig.save(sim._step, OUT, f"sort-{TAG}-after")
left = [d for d in truth.find_phones() if math.hypot(d.x - G.PILE_CENTRE[0], d.y - G.PILE_CENTRE[1]) < G.PILE_SIZE]
wall = time.time() - t_w0
print(f"RESULT summary: {summarize(results)} (simulated time); {len(left)} phones still in the pile; stacks {stacks}; "
      f"real-time factor {(sim.sim_time - t_s0) / wall:.2f} over {wall / 60:.1f} min wall", flush=True)
for r in results:
    if not r.ok:
        print(f"RESULT failure detail: {r.path} ({r.model}): {r.note}", flush=True)
print("RESULT done.", flush=True)
app.close()
