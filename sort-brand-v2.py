"""PLAN-v2 area 1 steps 4 and 6: sort-brand-v1 with the brand classifier in the loop and the
under-view station.

Same cell, cameras and loop as sort-brand-v1.py, but the brand now comes from
cell.brand.BrandClassifier (classify-v1's resnet18, calibrated): the overhead crop of each
detection scores it, the wrist crop at the hover adds a second view, and when the fused
confidence is still below the threshold the lifted phone is carried over the station
(cell.build.station, an up-looking camera in a box) for a third view of its underside before
the pad is chosen. Ground-truth brand is kept only for scoring. STATION=0 turns the detour
off (two views, unknown for anything unsure). Reports phones per pad, the unknown count,
detours fired and their mean seconds, phones on the wrong pad against truth, and cycle time,
each split by face up and face down in the pile.

PHONE_SET=catalogue N_PHONES=10 MAX_PICKS=30 SEED=5 STATION=1 HEADLESS=1 LIGHT=4000
THRESHOLD=<calibration json> STATION_RULE=fused|any_view (when the detour fires, see
cell.sorting.wants_station). View weights in the fusion: cell.brand.VIEW_WEIGHTS.
CLASSIFIER=runs/classify-v1 picks the classifier folder (runs/classify-v2 has the "screen"
class, which fuse() maps to unknown); logs and images of a non-default folder carry its name.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
N_PHONES = int(os.environ.get("N_PHONES", "10"))
MAX_PICKS = int(os.environ.get("MAX_PICKS", "30"))
PHONE_SET = os.environ.get("PHONE_SET", "catalogue")
STATION = os.environ.get("STATION", "1") == "1"
STATION_RULE = os.environ.get("STATION_RULE", "fused")
LIGHT = float(os.environ.get("LIGHT", "4000"))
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
from cell.brand import BrandClassifier
from cell.perception import GroundTruthPerception
from cell.perception_vision import SegmentationPerception, StationView, WristBrandRefiner, WristDepthRefiner
from cell.sorting import SortSettings, brand_zone_of, sort_pile, summarize

OUT = os.path.dirname(os.path.abspath(__file__))
CLASSIFIER = os.environ.get("CLASSIFIER", "runs/classify-v1")
TAG = "brand-v2" + ("" if STATION else "-nostation") + ("" if os.path.basename(CLASSIFIER.rstrip("/")) == "classify-v1" else "-" + os.path.basename(CLASSIFIER.rstrip("/")))


def phone_set(name):
    if name == "catalogue":
        from cell import catalogue as C
        return list(C.CATALOGUE), "catalogue"
    return list(P.MODELS), "standins"


MODELS, SET_NAME = phone_set(PHONE_SET)
clf = BrandClassifier.from_dir(CLASSIFIER)
THRESHOLD = float(os.environ.get("THRESHOLD", clf.threshold))
clf.threshold = THRESHOLD

stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.ensure_physics_scene(stage)
root = get_assets_root_path()
stage_utils.add_reference_to_stage(usd_path=root + "/Isaac/Robots/Ufactory/uf850/uf850.usd", path="/World/uf850")
arm = Articulation("/World/uf850")
link6 = stage.GetPrimAtPath("/World/uf850/link6")
sim = SimArm(app, stage, arm, link6, tool_length=0.20)
DROP_RATE = float(os.environ.get("DROP_RATE", "0"))          # carries that let go of the phone (drop injection, PLAN.md 2026-12-18)
if DROP_RATE > 0:
    sim.set_drops(DROP_RATE, int(os.environ.get("SEED", "5")))
    print(f"RESULT drop injection: rate {DROP_RATE}", flush=True)
omni.timeline.get_timeline_interface().play()
app.update(); app.update()
for _ in range(60):
    app.update()
B.build_cell(stage)
zones = G.pad_layout()
for name, (zx, zy, zyaw) in zones.items():
    B.box(stage, f"/World/zones/{name}", (G.DROP_ZONE_SIZE[0], G.DROP_ZONE_SIZE[1], 0.001), (zx, zy, 0.0005), (0.55, 0.65, 0.75), yaw=zyaw)
st = B.station(stage, light_intensity=LIGHT)          # the box stands in both runs; only the detour is switched
cx, cy, cz = G.OVERHEAD_CAMERAS[G.PILE_CAMERA]
B.camera(stage, f"/World/{G.PILE_CAMERA}", G.OVERHEAD_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(cx, cy, cz)))
rig = B.CameraRig({G.PILE_CAMERA: f"/World/{G.PILE_CAMERA}", "wrist": sim.wrist_camera_path(), B.STATION_CAMERA_NAME: st["camera"]},
                  annotators=("rgb", "distance_to_image_plane", "instance_segmentation", "semantic_segmentation"))

sim.connect(); sim.motion_enable(True); sim.set_mode(0); sim.set_state(0)
print(f"RESULT IK oracle (UFACTORY controller at 127.0.0.1): {'attached' if sim.attach_ik_oracle() else 'not available, straight-line transits'}", flush=True)
k, d = sim.tune_drives()
rng = np.random.default_rng(int(os.environ.get("SEED", "5")))
prims = P.random_pile(stage, N_PHONES, G.PILE_SIZE, rng, centre=G.PILE_CENTRE, models=MODELS)
sim.run(4.0)
perception = SegmentationPerception(stage, rig, sim._step, brand_classifier=clf)
truth = GroundTruthPerception(stage)
depth_refiner = WristDepthRefiner(stage, rig, sim._step)
brand_refiner = WristBrandRefiner(stage, rig, sim._step, clf)
station_view = StationView(stage, rig, sim._step, clf, save_dir=OUT, tag=f"sort-{TAG}-station")


def refine(det):
    """One wrist capture for both refiners: depth for the pick, RGB for the brand."""
    data = depth_refiner.capture()
    det = depth_refiner.refine(det, data=data)
    before = det.brand_confidence
    det = brand_refiner.refine_brand_from_wrist(det, data=data)
    print(f"RESULT   wrist brand: {'+'.join(det.brand_views or [])} -> {det.brand} "
          f"{'?' if det.brand_confidence is None else f'{det.brand_confidence:.2f}'} (overhead alone {'?' if before is None else f'{before:.2f}'}; "
          f"box {tuple(round(v) for v in brand_refiner.last_box) if brand_refiner.last_box else None})", flush=True)
    return det


t_w0, t_s0 = time.time(), sim.sim_time
rig.save(sim._step, OUT, f"sort-{TAG}-before", names=[G.PILE_CAMERA])
truth_by_path = {d.path: d for d in truth.find_phones()}
piled = {}
for d in truth_by_path.values():
    piled[d.brand or "?"] = piled.get(d.brand or "?", 0) + 1
n_up = sum(1 for d in truth_by_path.values() if d.face_up)
first = perception.find_phones()
print(f"RESULT start: {N_PHONES} phones ({SET_NAME}, {len(MODELS)} models) at {G.PILE_CENTRE}, by brand {piled}, {n_up} face up; "
      f"zones {list(zones)}; station {'on, rule ' + STATION_RULE if STATION else 'off'}; classifier {CLASSIFIER} classes {clf.brands}; threshold {THRESHOLD:.3f}, temperature {clf.temperature:.2f}, "
      f"view weights {clf.view_weights}; "
      f"cameras {list(rig.rps)} rendered on demand", flush=True)
for d in sorted(first, key=lambda d: d.path):
    t = truth_by_path.get(d.path)
    print(f"RESULT   overhead: {d.path} {d.model} truth {t.brand if t else '?'} {'face up' if t and t.face_up else 'face down'}"
          f"{' covered' if d.covered else ''}: {d.brand} {d.brand_confidence if d.brand_confidence is None else round(d.brand_confidence, 2)}", flush=True)
zone_of = partial(brand_zone_of, lookup=None, threshold=THRESHOLD)
stacks = {name: 0 for name in zones}
settings = SortSettings(max_picks=MAX_PICKS, station=STATION, station_threshold=THRESHOLD, station_rule=STATION_RULE)
results = sort_pile(sim, perception, zones, settings, log=lambda m: print(m, flush=True), stacks=stacks,
                    refine=refine, zone_of=zone_of, station_view=station_view.view)
rig.save(sim._step, OUT, f"sort-{TAG}-after", names=[G.PILE_CAMERA])
wall = time.time() - t_w0
after = {d.path: d for d in truth.find_phones()}
left = [d for d in after.values() if math.hypot(d.x - G.PILE_CENTRE[0], d.y - G.PILE_CENTRE[1]) < G.PILE_SIZE]
print(f"RESULT summary: {summarize(results)} (simulated time); {len(left)} phones still in the pile; stacks {stacks}; "
      f"real-time factor {(sim.sim_time - t_s0) / wall:.2f} over {wall / 60:.1f} min wall; classifier crops {clf.calls}", flush=True)


def pad_of(d):
    for name, (px, py, _) in zones.items():
        if math.hypot(d.x - px, d.y - py) < G.DROP_ZONE_SIZE[0] / 2:
            return name
    return None


# Scoring against truth: every placed phone, the pad it sits on, its true brand, how it lay in the pile.
placed, wrong, unknown = [], [], []
for path, d in after.items():
    pad = pad_of(d)
    if pad is None:
        continue
    t = truth_by_path[path]
    placed.append((path, t.model, t.brand, t.face_up, pad))
    if pad == G.UNKNOWN_ZONE:
        unknown.append((path, t.model, t.brand, t.face_up))
    elif pad != (t.brand if t.brand in zones else "other"):
        wrong.append((path, t.model, t.brand, t.face_up, pad))
by_pad = {}
for _, _, _, _, pad in placed:
    by_pad[pad] = by_pad.get(pad, 0) + 1
ok = [r for r in results if r.ok]
det_res = [r for r in results if r.station_used]
cyc = [r.cycle_s for r in ok]
up = {p for p, d in truth_by_path.items() if d.face_up}
print(f"RESULT pads: {by_pad}; {len(placed)} phones placed, {len(unknown)} unknown "
      f"({sum(1 for u in unknown if u[3])} face up, {sum(1 for u in unknown if not u[3])} face down), "
      f"{len(wrong)} on the wrong pad" + (f": {[(w[1], w[2], 'up' if w[3] else 'down', w[4]) for w in wrong]}" if wrong else ""), flush=True)
print(f"RESULT unknown: {[(u[1], u[2], 'up' if u[3] else 'down') for u in unknown]}", flush=True)
print(f"RESULT detours: {len(det_res)} of {len(results)} picks ({sum(1 for r in det_res if r.path in up)} face up, "
      f"{sum(1 for r in det_res if r.path not in up)} face down), mean {np.mean([r.detour_s for r in det_res]) if det_res else float('nan'):.1f} s, "
      f"brands after the station {[(r.model, r.brand, None if r.brand_confidence is None else round(r.brand_confidence, 2), r.zone) for r in det_res]}", flush=True)
print(f"RESULT cycle: mean {np.mean(cyc) if cyc else float('nan'):.1f} s over {len(ok)} good picks; with detour "
      f"{np.mean([r.cycle_s for r in ok if r.station_used]) if any(r.station_used for r in ok) else float('nan'):.1f} s, without "
      f"{np.mean([r.cycle_s for r in ok if not r.station_used]) if any(not r.station_used for r in ok) else float('nan'):.1f} s", flush=True)
views = {}
for r in results:
    views[r.brand_views] = views.get(r.brand_views, 0) + 1
print(f"RESULT views per pick: {views}", flush=True)
for r in results:
    if not r.ok:
        print(f"RESULT failure detail: {r.path} ({r.model} -> {r.zone}): {r.note}", flush=True)
print("RESULT done.", flush=True)
app.close()
