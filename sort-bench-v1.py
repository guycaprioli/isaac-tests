"""Phase 2 step 6: the sorting loop over several random piles, one Isaac session.

Each layout: spawn a pile, settle, sort it with cell.sorting.sort_pile through
the SimArm, remove the phones, next seed. Reports per-layout and overall
success rate and cycle times. LAYOUTS=5 N_PHONES=10 HEADLESS=1.

ZONES=brand sorts into the six brand pads (cell.geometry.brand_zones) by the
ground-truth brand with cell.sorting.brand_zone_of (THRESHOLD=0.8); the default
ZONES=model is the Phase 2 layout. PHONE_SET=catalogue piles the 20 catalogue
models when cell.catalogue exists, else the eight stand-ins.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
LAYOUTS = int(os.environ.get("LAYOUTS", "5"))
N_PHONES = int(os.environ.get("N_PHONES", "10"))
ZONES = os.environ.get("ZONES", "model")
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
from cell.sorting import SortSettings, brand_lookup, brand_zone_of, sort_pile, summarize

OUT = os.path.dirname(os.path.abspath(__file__))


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
if ZONES == "brand":
    zones = G.brand_zones()
    zone_of = partial(brand_zone_of, lookup=brand_lookup(MODELS), threshold=THRESHOLD)
else:
    zones = G.drop_zones()
    zone_of = None            # sort_pile's default: the model name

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
for name, (zx, zy, zyaw) in zones.items():
    B.box(stage, f"/World/zones/{name}", (G.DROP_ZONE_SIZE[0], G.DROP_ZONE_SIZE[1], 0.001), (zx, zy, 0.0005), (0.55, 0.65, 0.75), yaw=zyaw)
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
print(f"RESULT layout: zones {ZONES} {list(zones)}; phones {SET_NAME} ({len(MODELS)} models)" + (f"; threshold {THRESHOLD}" if ZONES == "brand" else ""), flush=True)

all_results = []
t_wall = time.time()
for layout in range(LAYOUTS):
    rng = np.random.default_rng(100 + layout)
    prims = P.random_pile(stage, N_PHONES, G.PILE_SIZE, rng, centre=G.PILE_CENTRE, models=MODELS)
    sim.run(4.0)
    t0 = sim.sim_time
    if layout == 0:
        rig.save(sim._step, OUT, "sort-bench-v1-layout0-before")
    results = sort_pile(sim, perception, zones, settings, log=lambda m: print(f"{m}  [layout {layout}]", flush=True) if m.startswith("RESULT pick") or m.startswith("RESULT skip") else None,
                        zone_of=zone_of)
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
    print(f"RESULT failure: {r.path} ({r.model} -> {r.zone}): {r.note}", flush=True)
print("RESULT done.", flush=True)
app.close()
