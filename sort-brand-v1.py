"""PLAN-v2 area 1 step 2: sort-v4 with brand zones and an unknown bin.

Same cell, cameras and loop as sort-v4.py (overhead masks + depth locate, wrist
depth inspects, ground-truth labels), but the pads are the six brand zones of
cell.geometry.pad_layout() and the sort key is cell.sorting.brand_zone_of on
the ground-truth brand (not scored, so nothing lands in unknown until a
classifier supplies brand_confidence; THRESHOLD sets the cut for when it does).

PHONE_SET=catalogue piles the 20 catalogue models (cell.catalogue, when it
exists; else the eight stand-ins, which all sort to "other").
N_PHONES=10 MAX_PICKS=30 SEED=5 THRESHOLD=0.8 HEADLESS=1.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
N_PHONES = int(os.environ.get("N_PHONES", "10"))
MAX_PICKS = int(os.environ.get("MAX_PICKS", "30"))
PHONE_SET = os.environ.get("PHONE_SET", "standins")
THRESHOLD = float(os.environ.get("THRESHOLD", "0.8"))
app = SimulationApp({"headless": HEADLESS, "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import math, time
from functools import partial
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
from cell.sorting import SortSettings, brand_lookup, brand_zone_of, sort_pile, summarize

OUT = os.path.dirname(os.path.abspath(__file__))
TAG = "brand-v1"


def phone_set(name):
    """The models to pile: the catalogue when asked for and importable, else the stand-ins."""
    if name == "catalogue":
        try:
            from cell import catalogue as C
            models = list(getattr(C, "MODELS", ()))
            if models:
                return models, "catalogue"
            print("RESULT phone set: cell.catalogue has no MODELS, using the eight stand-ins", flush=True)
        except ImportError:
            print("RESULT phone set: cell.catalogue not importable, using the eight stand-ins", flush=True)
    return list(P.MODELS), "standins"


MODELS, SET_NAME = phone_set(PHONE_SET)
LOOKUP = brand_lookup(MODELS)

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
zones = G.pad_layout()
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
prims = P.random_pile(stage, N_PHONES, G.PILE_SIZE, rng, centre=G.PILE_CENTRE, models=MODELS)
sim.run(4.0)
perception = SegmentationPerception(stage, rig, sim._step)     # overhead camera, masks as the detector stand-in
truth = GroundTruthPerception(stage)
refiner = WristDepthRefiner(stage, rig, sim._step)
t_w0, t_s0 = time.time(), sim.sim_time
rig.save(sim._step, OUT, f"sort-{TAG}-before")
piled = {}
for d in truth.find_phones():
    piled[d.brand or "?"] = piled.get(d.brand or "?", 0) + 1
print(f"RESULT start: {N_PHONES} phones ({SET_NAME}, {len(MODELS)} models) at {G.PILE_CENTRE}, by brand {piled}; "
      f"zones {list(zones)}; threshold {THRESHOLD}; cameras {list(rig.rps)} rendered on demand", flush=True)
zone_of = partial(brand_zone_of, lookup=LOOKUP, threshold=THRESHOLD)
stacks = {name: 0 for name in zones}
results = sort_pile(sim, perception, zones, SortSettings(max_picks=MAX_PICKS), log=lambda m: print(m, flush=True), stacks=stacks,
                    refine=lambda d: refiner.refine(d), zone_of=zone_of)
rig.save(sim._step, OUT, f"sort-{TAG}-after")
left = [d for d in truth.find_phones() if math.hypot(d.x - G.PILE_CENTRE[0], d.y - G.PILE_CENTRE[1]) < G.PILE_SIZE]
wall = time.time() - t_w0
print(f"RESULT summary: {summarize(results)} (simulated time); {len(left)} phones still in the pile; stacks {stacks}; "
      f"unknown bin {stacks.get(G.UNKNOWN_ZONE, 0)}; real-time factor {(sim.sim_time - t_s0) / wall:.2f} over {wall / 60:.1f} min wall", flush=True)
# the check that matters for brand sorting: every phone sits on the pad of its own brand
wrong = []
for d in truth.find_phones():
    for name, (px, py, _) in zones.items():
        if math.hypot(d.x - px, d.y - py) < G.DROP_ZONE_SIZE[0] / 2 and name != zone_of(d):
            wrong.append((d.path, d.model, d.brand, name))
print(f"RESULT brand check: {len(wrong)} phones on the wrong pad" + (f": {wrong}" if wrong else ""), flush=True)
for r in results:
    if not r.ok:
        print(f"RESULT failure detail: {r.path} ({r.model} -> {r.zone}): {r.note}", flush=True)
print("RESULT done.", flush=True)
app.close()
