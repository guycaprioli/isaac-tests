"""PLAN-v2 area 3 step 3: the sorting loop on detector perception.

sort-brand-v2's cell and loop (brand zones, the brand classifier on the overhead and wrist
crops, the under-view station for unsure phones), with the overhead perception taken from
the one-class phone detector instead of the simulator's instance masks:
cell.perception_detector.DetectorPerception turns each detector box plus the depth image
into a phone (centre, yaw, height, covered); cell.loop_detector.DetectorLoop wires it to
the loop. The detector runs in its own process from the gputest venv (cell.detector_worker
over pipes; the Isaac venv has no ultralytics), on the CPU by default (36 ms a frame;
DETECTOR_DEVICE=0 for the GPU). The wrist camera at the hover refines height, tilt, yaw and
centre (WristDepthRefiner) and now also says whether something lies on the phone, and three
failure handlers in cell.sorting act on it: nothing seen at the hover (re-image once, then
skip), a phone that moved since the overhead image (wrist centre more than 15 mm off: trust
the wrist, re-hover), and a grip on the wrong phone (kept from sort-v4). Detector detections
are numbered per frame, so the loop tells phones apart by position (SortSettings.match_mm);
the hang of the held phone under the cup is measured by the wrist camera (held_phone), not
read from the simulator.

DEPTH_NOISE=realsense puts cell.depth_noise.realsense_like on both live depth streams (D435
on the overhead, D405 on the wrist) before perception sees them. At that noise the overhead
is trusted for the centre and a height rank only (DetectorPerception noisy_policy "locate":
box-interior mask, tilt 0, covered False) and the wrist decides height, tilt and covered.
Ground truth is read only for scoring (pads against true brands, phones left) and to map the
simulator's "object under the cup" report to a detection (identify), which stands in for the
real arm's "the cup holds a phone".

WRIST_SPLIT=1 (default): at the hover the wrist depth is split round the aim (Area 3 step 5 at
the wrist): a coplanar touching neighbour, which the overhead at D435 noise cannot part from the
target (and may have boxed with it), is separated and the pick re-centred on the piece under
the aimed point (SortSettings.wrist_split); WRIST_SPLIT=0 runs the plain refiner of step 3.

N_PHONES=10 MAX_PICKS=30 SEED=5 HEADLESS=1 STATION=1 STATION_RULE=fused LIGHT=4000
DEPTH_NOISE=none|realsense DETECTOR=runs/phone-detector-v2/weights/best.pt CONF=0.25
DETECTOR_DEVICE=cpu|0 NOISY_MASK=box|colour MOVE_TEST=0|1 (teleport the first target 30 mm
after the overhead image, to exercise the moved-phone handler) WRIST_SPLIT=1|0
TAG=<log and image name>.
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
DEPTH_NOISE = os.environ.get("DEPTH_NOISE", "none")
NOISE = DEPTH_NOISE not in ("", "none", "0")
DETECTOR = os.environ.get("DETECTOR", "runs/phone-detector-v2/weights/best.pt")
CONF = float(os.environ.get("CONF", "0.25"))
DETECTOR_DEVICE = os.environ.get("DETECTOR_DEVICE", "cpu")
NOISY_MASK = os.environ.get("NOISY_MASK", "box")
MOVE_TEST = os.environ.get("MOVE_TEST", "0") == "1"
WRIST_SPLIT = os.environ.get("WRIST_SPLIT", "1") == "1"
SEED = int(os.environ.get("SEED", "5"))
TAG = os.environ.get("TAG", "v5" + ("-noise" if NOISE else "") + ("-nostation" if not STATION else "") + ("-move" if MOVE_TEST else "")
                     + ("-nosplit" if not WRIST_SPLIT else ""))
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
from cell.loop_detector import DetectorLoop
from cell.perception import GroundTruthPerception
from cell.perception_vision import StationView
from cell.sorting import SortSettings, brand_zone_of, sort_pile, summarize

OUT = os.path.dirname(os.path.abspath(__file__))


def phone_set(name):
    if name == "catalogue":
        from cell import catalogue as C
        return list(C.CATALOGUE), "catalogue"
    return list(P.MODELS), "standins"


def say(m):
    print(m, flush=True)


MODELS, SET_NAME = phone_set(PHONE_SET)
clf = BrandClassifier()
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
omni.timeline.get_timeline_interface().play()
app.update(); app.update()
for _ in range(60):
    app.update()
B.build_cell(stage)
zones = G.pad_layout()
for name, (zx, zy, zyaw) in zones.items():
    B.box(stage, f"/World/zones/{name}", (G.DROP_ZONE_SIZE[0], G.DROP_ZONE_SIZE[1], 0.001), (zx, zy, 0.0005), (0.55, 0.65, 0.75), yaw=zyaw)
st = B.station(stage, light_intensity=LIGHT)
cx, cy, cz = G.OVERHEAD_CAMERAS[G.PILE_CAMERA]
B.camera(stage, f"/World/{G.PILE_CAMERA}", G.OVERHEAD_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(cx, cy, cz)))
rig = B.CameraRig({G.PILE_CAMERA: f"/World/{G.PILE_CAMERA}", "wrist": sim.wrist_camera_path(), B.STATION_CAMERA_NAME: st["camera"]},
                  annotators=("rgb", "distance_to_image_plane"))

sim.connect(); sim.motion_enable(True); sim.set_mode(0); sim.set_state(0)
say(f"RESULT IK oracle (UFACTORY controller at 127.0.0.1): {'attached' if sim.attach_ik_oracle() else 'not available, straight-line transits'}")
k, d = sim.tune_drives()
rng = np.random.default_rng(SEED)
prims = P.random_pile(stage, N_PHONES, G.PILE_SIZE, rng, centre=G.PILE_CENTRE, models=MODELS)
sim.run(4.0)

truth = GroundTruthPerception(stage)
loop = DetectorLoop(stage, rig, sim._step, sim, truth, classifier=clf, weights=DETECTOR, conf=CONF, device=DETECTOR_DEVICE,
                    noise=NOISE, seed=SEED, noisy_mask=NOISY_MASK, log=say, wrist_split=WRIST_SPLIT)
perception = loop.perception
station_view = StationView(stage, rig, sim._step, clf, save_dir=OUT, tag=f"sort-{TAG}-station")

if MOVE_TEST:
    moved_once = [False]

    def shove(det):
        """Exercise the moved-phone handler: push the first target 30 mm along x after the overhead image."""
        if moved_once[0]:
            return
        t, _ = loop.nearest_truth(det.x, det.y)
        xf = UsdGeom.Xformable(stage.GetPrimAtPath(t.path))
        for op in xf.GetOrderedXformOps():
            if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
                v = op.Get()
                op.Set(Gf.Vec3d(v[0] + 0.03, v[1], v[2]))
        sim.run(0.5)
        moved_once[0] = True
        say(f"RESULT   MOVE_TEST: {t.path} shoved 30 mm along x after the overhead image")

    loop.before_refine = shove

SETTINGS = SortSettings(max_picks=MAX_PICKS, station=STATION, station_threshold=THRESHOLD, station_rule=STATION_RULE,
                        place_yaw_choice=os.environ.get("PLACE_YAW_CHOICE", "1") == "1",     # area 4: the per-pad set-down yaw (0 = the yaw as the pad gives it)
                        **loop.settings_kwargs())
t_w0, t_s0 = time.time(), sim.sim_time
rig.save(sim._step, OUT, f"sort-{TAG}-before", names=[G.PILE_CAMERA])
truth_by_path = {d.path: d for d in truth.find_phones()}
piled = {}
for d in truth_by_path.values():
    piled[d.brand or "?"] = piled.get(d.brand or "?", 0) + 1
n_up = sum(1 for d in truth_by_path.values() if d.face_up)
first = perception.find_phones()
say(f"RESULT start: seed {SEED}, {N_PHONES} phones ({SET_NAME}, {len(MODELS)} models) at {G.PILE_CENTRE}, by brand {piled}, {n_up} face up; "
    f"zones {list(zones)}; station {'on, rule ' + STATION_RULE if STATION else 'off'}; threshold {THRESHOLD:.3f}; {loop.describe()}; "
    f"cameras {list(rig.rps)} rendered on demand")
lines, summary = loop.first_frame_report(first, N_PHONES)
for line in lines:
    say(line)
if summary:
    say(summary)
zone_of = partial(brand_zone_of, lookup=None, threshold=THRESHOLD)
stacks = {name: 0 for name in zones}
results = sort_pile(sim, perception, zones, SETTINGS, log=say, stacks=stacks, zone_of=zone_of, station_view=station_view.view, **loop.hooks())
rig.save(sim._step, OUT, f"sort-{TAG}-after", names=[G.PILE_CAMERA])
wall = time.time() - t_w0
after = {d.path: d for d in truth.find_phones()}
final = perception.find_phones()
for d in sorted(final, key=lambda d: -d.z_top):
    t, dist = loop.nearest_truth(d.x, d.y)
    say(f"RESULT   final frame: {d.path} at ({d.x:.3f}, {d.y:.3f}) top {d.z_top * 1000:.1f} mm{' covered' if d.covered else ''} conf {d.confidence:.2f}: "
        f"{t.model + (' covered' if t.covered else '') if t and dist < 0.05 else 'no phone within 50 mm'}")
say("RESULT final boxes (index, fate, mode, conf, pixel centre): "
    + str([(r['index'], r.get('reason') or 'kept', r.get('mode'), round(r['box'].conf, 2),
            (round((r['box'].x0 + r['box'].x1) / 2), round((r['box'].y0 + r['box'].y1) / 2))) for r in perception.last]))
for d in after.values():
    if math.hypot(d.x - G.PILE_CENTRE[0], d.y - G.PILE_CENTRE[1]) < G.PILE_SIZE:
        say(f"RESULT   truth left: {d.path} {d.model} at ({d.x:.3f}, {d.y:.3f}) top {d.z_top * 1000:.1f} mm tilt {d.tilt_deg:.0f}{' covered' if d.covered else ''}")
left = [d for d in after.values() if math.hypot(d.x - G.PILE_CENTRE[0], d.y - G.PILE_CENTRE[1]) < G.PILE_SIZE]
say(f"RESULT summary: {summarize(results)} (simulated time); {len(left)} phones still in the pile; stacks {stacks}; "
    f"real-time factor {(sim.sim_time - t_s0) / wall:.2f} over {wall / 60:.1f} min wall; classifier crops {clf.calls}")
say(f"RESULT perception: {loop.stats()}")


def pad_of(d):
    for name, (px, py, _) in zones.items():
        if math.hypot(d.x - px, d.y - py) < G.DROP_ZONE_SIZE[0] / 2:
            return name
    return None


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
skipped = [r for r in results if r.skipped]
det_res = [r for r in results if r.station_used]
cyc = [r.cycle_s for r in ok]
say(f"RESULT pads: {by_pad}; {len(placed)} phones placed, {len(unknown)} unknown "
    f"({sum(1 for u in unknown if u[3])} face up, {sum(1 for u in unknown if not u[3])} face down), "
    f"{len(wrong)} on the wrong pad" + (f": {[(w[1], w[2], 'up' if w[3] else 'down', w[4]) for w in wrong]}" if wrong else ""))
say(f"RESULT unknown: {[(u[1], u[2], 'up' if u[3] else 'down') for u in unknown]}")
on_pads = {p for p, _, _, _, _ in placed}
say("RESULT unplaced: " + ("; ".join(f"{p} {truth_by_path[p].model} at ({d.x:.3f}, {d.y:.3f}, z {d.z_centre * 1000:.0f} mm)"
                                     for p, d in after.items() if p not in on_pads) or "none"))
say(f"RESULT detours: {len(det_res)} of {len(results) - len(skipped)} picks, mean {np.mean([r.detour_s for r in det_res]) if det_res else float('nan'):.1f} s, "
    f"brands after the station {[(r.brand, None if r.brand_confidence is None else round(r.brand_confidence, 2), r.zone) for r in det_res]}")
say(f"RESULT cycle: mean {np.mean(cyc) if cyc else float('nan'):.1f} s over {len(ok)} good picks; with detour "
    f"{np.mean([r.cycle_s for r in ok if r.station_used]) if any(r.station_used for r in ok) else float('nan'):.1f} s, without "
    f"{np.mean([r.cycle_s for r in ok if not r.station_used]) if any(not r.station_used for r in ok) else float('nan'):.1f} s; "
    f"skips {len(skipped)} ({sum(r.cycle_s for r in skipped):.1f} s in all)")
views = {}
for r in results:
    views[r.brand_views] = views.get(r.brand_views, 0) + 1
say(f"RESULT views per pick: {views}")
for r in results:
    if not r.ok:
        say(f"RESULT failure detail: {r.path} -> {r.zone}: {'skipped: ' if r.skipped else ''}{r.note}")
loop.close()
say("RESULT done.")
app.close()
