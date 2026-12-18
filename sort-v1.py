"""Phase 2 step 4: the sorting loop, in the sim, through the SDK-shaped interface.

Drop a pile of phone stand-ins, then repeat: look (perception stub, ground
truth for now), pick the highest uncovered phone with the suction cup, carry
it to its model's drop zone, release, re-scan. Reports success per pick and
cycle times. N_PHONES=12 HEADLESS=1 as usual; saves sort-v1-<view>-<stage>.png.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
N_PHONES = int(os.environ.get("N_PHONES", "12"))
MAX_PICKS = int(os.environ.get("MAX_PICKS", "40"))
app = SimulationApp({"headless": HEADLESS, "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import math, time
import numpy as np
import omni.timeline, omni.usd
import omni.replicator.core as rep
from pxr import Usd, UsdGeom, Gf
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.prims import Articulation
from isaacsim.storage.native import get_assets_root_path
from cell import geometry as G
from cell import build as B
from cell import phones as P
from cell.arm_sim import SimArm
from cell.perception import GroundTruthPerception

OUT = os.path.dirname(os.path.abspath(__file__))
TAG = "v1"
HOVER_MM = 150.0
FAST, SLOW = (250, 2500), (80, 1000)      # (mm/s, mm/s^2) for transit and for approach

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
for name, (zx, zy, zyaw) in zones.items():       # painted drop zones
    B.box(stage, f"/World/zones/{name}", (G.DROP_ZONE_SIZE[0], G.DROP_ZONE_SIZE[1], 0.001), (zx, zy, 0.0005),
          (0.55, 0.65, 0.75), yaw=zyaw)

cams = {}
for name, pos in G.OVERHEAD_CAMERAS.items():
    cams[name] = B.camera(stage, f"/World/{name}", G.D435_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(*pos)))
cams["oblique"] = B.camera(stage, "/World/view_oblique", 60.0, B.look_at((1.3, -2.0, 1.4), (0.0, 0.0, 0.05)))
views = {}
for name, (cam, op) in cams.items():
    rp = rep.create.render_product(str(cam.GetPath()), G.CAMERA_RES)
    rgb = rep.AnnotatorRegistry.get_annotator("rgb"); rgb.attach([rp])
    views[name] = rgb

rng = np.random.default_rng(int(os.environ.get("SEED", "5")))
prims = P.random_pile(stage, N_PHONES, G.PILE_SIZE, rng, centre=G.PILE_CENTRE)
sim.run(4.0)
perception = GroundTruthPerception(stage)


def snapshot(label):
    sim.run(0.5)                      # let the renderer catch up with the physics before saving
    for name, rgb in views.items():
        B.save_rgb(rgb, os.path.join(OUT, f"sort-{TAG}-{name}-{label}.png"))


snapshot("before")
sim.connect(); sim.motion_enable(True); sim.set_mode(0); sim.set_state(0)
print(f"RESULT start: {N_PHONES} phones in the pile, {len(zones)} drop zones at {G.DROP_ZONE_RADIUS:.2f} m", flush=True)

stacks = {name: 0 for name in zones}
results = []
picks = 0
while picks < MAX_PICKS:
    order = perception.pick_order()
    if not order:
        break
    det = order[0]
    model = perception.classify(det) or "unknown"
    if model not in zones:
        print(f"RESULT skip {det.path}: no zone for model {model}", flush=True)
        break
    zx, zy, zyaw = zones[model]
    px, py, ptop = det.pick_point()
    t_start = sim.sim_time
    picks += 1
    ok = True
    codes = []
    codes.append(sim.move_to_pose_mm(px * 1000, py * 1000, HOVER_MM, yaw_deg=det.yaw_deg, speed=FAST[0], mvacc=FAST[1]))
    codes.append(sim.move_to_pose_mm(px * 1000, py * 1000, ptop * 1000 + 2.0, yaw_deg=det.yaw_deg, speed=SLOW[0], mvacc=SLOW[1]))
    grip = sim.set_vacuum_gripper(True, wait=True, timeout=1.5)
    if grip != 0:                                   # one retry a little lower
        codes.append(sim.move_to_pose_mm(px * 1000, py * 1000, ptop * 1000 + 0.5, yaw_deg=det.yaw_deg, speed=SLOW[0], mvacc=SLOW[1]))
        grip = sim.set_vacuum_gripper(True, wait=True, timeout=1.5)
    codes.append(grip)
    held = sim.gripped_object()
    codes.append(sim.move_to_pose_mm(px * 1000, py * 1000, HOVER_MM, yaw_deg=det.yaw_deg, speed=SLOW[0], mvacc=SLOW[1]))
    if grip != 0 or held != det.path:
        sim.set_vacuum_gripper(False)
        ok = False
        results.append((det.path, model, False, sim.sim_time - t_start, f"grip code {grip}, held {held}"))
        print(f"RESULT pick {picks}: {det.path} ({model}) FAILED to grip: code {grip}, held {held}", flush=True)
        continue
    place_z = stacks[model] * det.thickness + det.thickness + 0.004
    codes.append(sim.move_to_pose_mm(zx * 1000, zy * 1000, HOVER_MM, yaw_deg=zyaw, speed=FAST[0], mvacc=FAST[1]))
    codes.append(sim.move_to_pose_mm(zx * 1000, zy * 1000, place_z * 1000, yaw_deg=zyaw, speed=SLOW[0], mvacc=SLOW[1]))
    codes.append(sim.set_vacuum_gripper(False))
    sim.run(0.3)
    codes.append(sim.move_to_pose_mm(zx * 1000, zy * 1000, HOVER_MM, yaw_deg=zyaw, speed=FAST[0], mvacc=FAST[1]))
    cycle = sim.sim_time - t_start
    # where did it land?
    d2 = next((d for d in perception.find_phones() if d.path == det.path), None)
    err = math.hypot(d2.x - zx, d2.y - zy) * 1000 if d2 else float("nan")
    landed = d2 is not None and err < 40 and d2.z_centre < place_z + 0.02
    if landed:
        stacks[model] += 1
    ok = ok and landed and all(c == 0 for c in codes)
    results.append((det.path, model, ok, cycle, f"{err:.0f} mm off the zone centre, codes {codes}"))
    print(f"RESULT pick {picks}: {det.path} ({model}) -> zone {model}: {'OK' if ok else 'PROBLEM'}, {cycle:.1f} s, "
          f"{err:.0f} mm off centre, stack {stacks[model]}, codes {codes}", flush=True)

snapshot("after")
done = [r for r in results if r[2]]
left = perception.find_phones()
in_pile = [d for d in left if math.hypot(d.x - G.PILE_CENTRE[0], d.y - G.PILE_CENTRE[1]) < G.PILE_SIZE]
cycles = [r[3] for r in done]
print(f"RESULT summary: {len(done)} of {len(results)} picks succeeded; {len(in_pile)} phones still in the pile; "
      f"mean cycle {np.mean(cycles) if cycles else float('nan'):.1f} s (min {min(cycles) if cycles else 0:.1f}, max {max(cycles) if cycles else 0:.1f}), "
      f"{3600 / np.mean(cycles) if cycles else 0:.0f} phones/hour at these speeds; stacks {stacks}", flush=True)
for r in results:
    if not r[2]:
        print(f"RESULT failure detail: {r[0]} ({r[1]}): {r[4]}", flush=True)
print("RESULT done.", flush=True)
app.close()
