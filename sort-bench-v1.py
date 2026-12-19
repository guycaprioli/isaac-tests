"""Phase 2 step 6: the sorting loop over several random piles, one Isaac session.

Each layout: spawn a pile, settle, sort it with cell.sorting.sort_pile through
the SimArm, remove the phones, next seed. Reports per-layout and overall
success rate and cycle times. LAYOUTS=5 N_PHONES=10 HEADLESS=1.

ZONES=brand sorts into the six brand pads (cell.geometry.pad_layout) by the
ground-truth brand with cell.sorting.brand_zone_of (THRESHOLD=0.8); the default
ZONES=model is the Phase 2 layout. PHONE_SET=catalogue piles the 20 catalogue
models when cell.catalogue exists, else the eight stand-ins.

PERCEPTION=detector (PLAN-v2 area 3 step 3) runs the same layouts on the detector
perception of sort-v5.py instead of ground truth: cell.loop_detector.DetectorLoop
(detector boxes plus depth on the overhead, the wrist refiner with the covered
check, the brand classifier on the crops, the three hover failure handlers), brand
zones, STATION=1 adds the under-view detour, DEPTH_NOISE=realsense puts D435 and
D405 noise on the live depth. Scores the pads against the true brands per layout.
DETECTOR=runs/phone-detector-v2/weights/best.pt CONF=0.25 DETECTOR_DEVICE=cpu.
CLASSIFIER=runs/classify-v1 picks the brand classifier folder (runs/classify-v2 has the
"screen" class; the threshold comes from its calibration file unless THRESHOLD is set),
STATION_RULE=fused|any_view when the detour fires, SEED0=100 the seed of layout 0 (layout n
uses SEED0 + n). With the detector every pick gets a record (truth brand and face from the
prim the cup held, views used, fused confidence, detour, pad chosen, right, wrong or
unknown, the fault class of a failure) as a "RESULT record" line and in
sort-bench-v1-<tag>-picks.json, and the run ends with per-brand unknown and wrong-pad
rates, detour rates face up against face down and the failure list, set-down faults
(after the grip; the Area 4 issue) counted apart from the rest.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
LAYOUTS = int(os.environ.get("LAYOUTS", "5"))
N_PHONES = int(os.environ.get("N_PHONES", "10"))
ZONES = os.environ.get("ZONES", "model")
PHONE_SET = os.environ.get("PHONE_SET", "standins")
PERCEPTION = os.environ.get("PERCEPTION", "truth")
DETECTOR = PERCEPTION == "detector"
STATION = os.environ.get("STATION", "0") == "1"
DEPTH_NOISE = os.environ.get("DEPTH_NOISE", "none")
NOISE = DEPTH_NOISE not in ("", "none", "0")
SEED0 = int(os.environ.get("SEED0", "100"))
CLASSIFIER = os.environ.get("CLASSIFIER", "runs/classify-v1")
STATION_RULE = os.environ.get("STATION_RULE", "fused")
BLENDED = os.environ.get("BLENDED", "0") == "1"          # area 4 step 2: the blended approach (SortSettings.blended_approach)
LIFT_FAST = os.environ.get("LIFT_FAST", "0") == "1"      # and the lift at the fast speed (SortSettings.lift_fast)
if DETECTOR:
    ZONES, PHONE_SET = "brand", os.environ.get("PHONE_SET", "catalogue")
app = SimulationApp({"headless": HEADLESS, "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import json, math, time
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
clf = None
if DETECTOR:
    from cell.brand import BrandClassifier
    from cell.loop_detector import DetectorLoop
    from cell.perception_vision import StationView
    clf = BrandClassifier.from_dir(CLASSIFIER)
    clf.threshold = float(os.environ.get("THRESHOLD", clf.threshold))
THRESHOLD = clf.threshold if clf is not None else float(os.environ.get("THRESHOLD", "0.8"))
TAG = os.environ.get("TAG") or "-".join(([os.path.basename(CLASSIFIER.rstrip("/")), "station" if STATION else "nostation"] if DETECTOR else [PERCEPTION])
                                        + (["noise"] if NOISE else []) + ([f"seed{SEED0}"] if SEED0 != 100 else [])
                                        + (["blended"] if BLENDED else []) + (["liftfast"] if LIFT_FAST else []))


class PickRecorder:
    """Keeps, per pick, what the loop's hooks saw so the record can carry the truth: the prim the
    cup held (identify) and the detection aimed at (refine). sort_pile logs one "RESULT pick"
    line per PickResult, which closes the pick."""

    def __init__(self, identify, refine):
        self._identify, self._refine = identify, refine
        self.held, self.aimed, self.per_pick = None, None, []

    def identify(self, held, current, intended):
        if held is not None and str(held).startswith("/World/phones/"):
            self.held = held
        return self._identify(held, current, intended)

    def refine(self, det):
        if self.aimed is None:
            self.aimed = (det.x, det.y)
        return self._refine(det)

    def on_log(self, m):
        if m.startswith("RESULT pick "):
            self.per_pick.append((self.held, self.aimed))
            self.held, self.aimed = None, None


def fault_of(r):
    """The failure class of a PickResult: set-down (every failure after the grip returns with a
    codes list; the Area 4 set-down issue), grip, approach, wrong object, or a skip."""
    if r.ok:
        return ""
    if r.skipped:
        return "skipped: covered" if "covered" in r.note else "skipped: not seen"
    if r.note.startswith("codes"):
        return "set-down"
    if r.note.startswith("no grip"):
        return "grip"
    if r.note.startswith("could not reach"):
        return "approach"
    if r.note.startswith("cup closed on"):
        return "wrong object"
    return "other"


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
    zones = G.pad_layout()
    # with the detector the brand comes from the classifier's views, never from the model name
    zone_of = partial(brand_zone_of, lookup=None if DETECTOR else brand_lookup(MODELS), threshold=THRESHOLD)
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
DROP_RATE = float(os.environ.get("DROP_RATE", "0"))          # carries that let go of the phone (drop injection, PLAN.md 2026-12-18)
if DROP_RATE > 0:
    sim.set_drops(DROP_RATE, SEED0)
    print(f"RESULT drop injection: rate {DROP_RATE}", flush=True)
omni.timeline.get_timeline_interface().play()
app.update(); app.update()
arm.set_dof_max_efforts(np.full((1, arm.num_dofs), 1000.0))
for _ in range(60):
    app.update()
B.build_cell(stage)
for name, (zx, zy, zyaw) in zones.items():
    B.box(stage, f"/World/zones/{name}", (G.zone_size(name)[0], G.zone_size(name)[1], 0.001), (zx, zy, 0.0005), (0.55, 0.65, 0.75), yaw=zyaw)
cx, cy, cz = G.OVERHEAD_CAMERAS[G.PILE_CAMERA]
B.camera(stage, f"/World/{G.PILE_CAMERA}", G.D435_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(cx, cy, cz)))
cams = {G.PILE_CAMERA: f"/World/{G.PILE_CAMERA}", "wrist": sim.wrist_camera_path()}
if DETECTOR:
    st = B.station(stage, light_intensity=float(os.environ.get("LIGHT", "4000")))
    cams[B.STATION_CAMERA_NAME] = st["camera"]
rig = B.CameraRig(cams, annotators=("rgb", "distance_to_image_plane") if DETECTOR else ("rgb",))
if os.environ.get("DRIVES") == "untuned":        # results/area-4-drives.md: the asset's own drives, for the comparison
    sim.tune_drives = lambda *a, **k: None
sim.connect(); sim.motion_enable(True); sim.set_mode(0); sim.set_state(0)
_k, _d = (a.numpy()[0] for a in sim.arm.get_dof_gains())
print(f"RESULT drives: tuned {sim.drives_tuned}; stiffness {np.round(_k, 0).tolist()}; damping {np.round(_d, 1).tolist()}; "
      f"max effort {np.round(sim.arm.get_dof_max_efforts().numpy()[0], 0).tolist()}", flush=True)
print(f"RESULT IK oracle: {'attached' if sim.attach_ik_oracle() else 'not available, straight-line transits'}", flush=True)
truth = GroundTruthPerception(stage)
perception, hooks, station_view, loop = truth, {}, None, None
if DETECTOR:
    sim.tune_drives()
    loop = DetectorLoop(stage, rig, sim._step, sim, truth, classifier=clf, weights=os.environ.get("DETECTOR", "runs/phone-detector-v2/weights/best.pt"),
                        conf=float(os.environ.get("CONF", "0.25")), device=os.environ.get("DETECTOR_DEVICE", "cpu"), noise=NOISE, seed=0,
                        log=lambda m: None)
    perception, hooks = loop.perception, loop.hooks()
    station_view = StationView(stage, rig, sim._step, clf).view
settings = SortSettings(fast=(float(os.environ.get("FAST_MM_S", "250")), float(os.environ.get("FAST_MM_S2", "2500"))),
                        slow=(float(os.environ.get("SLOW_MM_S", "80")), float(os.environ.get("SLOW_MM_S2", "1000"))),
                        transit_deg_s=float(os.environ.get("TRANSIT_DEG_S", "60")), transit_deg_s2=float(os.environ.get("TRANSIT_DEG_S2", "600")),
                        station=STATION and DETECTOR, station_threshold=THRESHOLD, station_rule=STATION_RULE,
                        place_yaw_choice=os.environ.get("PLACE_YAW_CHOICE", "1") == "1",     # area 4: the per-pad set-down yaw (0 = the yaw as the pad gives it)
                        blended_approach=BLENDED, lift_fast=LIFT_FAST,
                        **(loop.settings_kwargs() if loop else {}))
recorder = None
if loop is not None:
    recorder = PickRecorder(hooks["identify"], hooks["refine"])
    hooks["identify"], hooks["refine"] = recorder.identify, recorder.refine
    hooks.update(loop.scan_hooks())        # the clean-up pass after drops (cell.sorting, PLAN.md 2026-12-18)
settings.expected_phones = N_PHONES
if DROP_RATE > 0:       # the clean-up's own carries can drop too; CLEANUP_DROP_RATE sets how often (default: the same rate)
    settings.on_cleanup_start = lambda: setattr(sim, "drop_rate", float(os.environ.get("CLEANUP_DROP_RATE", DROP_RATE)))
print(f"RESULT speeds: transit {settings.fast[0]:.0f} mm/s, approach {settings.slow[0]:.0f} mm/s, joint transit {settings.transit_deg_s:.0f} deg/s; "
      f"approach {'blended (fast to ' + f'{settings.blend_slow_mm:.0f}' + ' mm above, slow below)' if BLENDED else 'one slow line'}, lift {'fast' if LIFT_FAST else 'slow'}", flush=True)


def seal_summary(events):
    """The cup's record over a layout: grips that sealed, grips that timed out, cups opened for
    overhanging the face, and releases that found no cup sealed (the phone was already gone)."""
    grips = [e for e in events if e.get("kind") == "grip"]
    rels = [e for e in events if e.get("kind") == "release"]
    return (f"grips {len(grips)}: sealed {sum(1 for e in grips if e.get('code') == 0)}, timed out {sum(1 for e in grips if e.get('code') not in (0, None))}, "
            f"overhang {sum(e.get('overhang', 0) for e in grips)}, on other {sum(e.get('on_other', 0) for e in grips)}; "
            f"releases {len(rels)}, empty {sum(1 for e in rels if e.get('cups_at_release', 1) == 0)}")
print(f"RESULT layout: zones {ZONES} {list(zones)}; phones {SET_NAME} ({len(MODELS)} models)" + (f"; threshold {THRESHOLD:.3f}" if ZONES == "brand" else "")
      + (f"; perception detector: {loop.describe()}; station {'on, rule ' + STATION_RULE if settings.station else 'off'}; "
         f"classifier {CLASSIFIER} classes {clf.brands}, temperature {clf.temperature:.2f}" if loop else "; perception ground truth"), flush=True)
print(f"RESULT seeds: layouts {LAYOUTS} x {N_PHONES} phones, seeds {SEED0} to {SEED0 + LAYOUTS - 1}; tag {TAG}", flush=True)


def pad_of(d):
    for name, (px, py, _) in zones.items():
        if math.hypot(d.x - px, d.y - py) < G.DROP_ZONE_SIZE[0] / 2:
            return name
    return None


def score_pads(truth_before):
    """(placed, wrong, unknown) of the phones now on a pad, against their true brands."""
    placed, wrong, unknown = 0, [], []
    for d in truth.find_phones():
        pad = pad_of(d)
        if pad is None:
            continue
        t = truth_before.get(d.path, d)
        placed += 1
        if pad == G.UNKNOWN_ZONE:
            unknown.append(t.model)
        elif pad != (t.brand if t.brand in zones else "other"):
            wrong.append((t.model, t.brand, pad))
    return placed, wrong, unknown

def expected_pad(brand):
    return brand if brand in zones else "other"


def record_picks(layout, results, truth_before):
    """One record per PickResult of a layout, with the truth of the phone the cup held (or, for a
    pick that never gripped, the phone nearest the aimed point within 50 mm)."""
    out = []
    for i, r in enumerate(results):
        held, aimed = recorder.per_pick[i] if i < len(recorder.per_pick) else (None, None)
        t = truth_before.get(held) if held else None
        if t is None and aimed is not None:
            cand, dist = loop.nearest_truth(*aimed)
            t = truth_before.get(cand.path) if cand is not None and dist < 0.05 else None
        verdict = "?"
        if r.skipped:
            verdict = "skipped"
        elif r.zone == G.UNKNOWN_ZONE:
            verdict = "unknown"
        elif t is not None:
            verdict = "right" if r.zone == expected_pad(t.brand) else "wrong"
        rec = {"layout": layout, "pick": i + 1, "path": r.path, "held": held, "truth_model": t.model if t else None,
               "truth_brand": t.brand if t else None, "face": (None if t is None else ("up" if t.face_up else "down")),
               "views": r.brand_views, "confidence": r.brand_confidence, "brand": r.brand, "detour": r.station_used,
               "detour_s": r.detour_s, "pad": r.zone, "verdict": verdict, "ok": r.ok, "skipped": r.skipped,
               "cycle_s": r.cycle_s, "fault": fault_of(r), "note": r.note}
        out.append(rec)
        conf = "?" if r.brand_confidence is None else f"{r.brand_confidence:.2f}"
        print(f"RESULT record: layout {layout} pick {i + 1}: {rec['truth_model'] or '?'} {rec['truth_brand'] or '?'} face {rec['face'] or '?'}; "
              f"views {r.brand_views or '-'} -> {r.brand or '?'} {conf}; detour {'yes ' + f'{r.detour_s:.1f} s' if r.station_used else 'no'}; "
              f"pad {r.zone}: {verdict}; {'OK' if r.ok else 'FAILED ' + rec['fault']} {r.cycle_s:.1f} s", flush=True)
    return out


def pct(n, d):
    return f"{100.0 * n / d:.0f}%" if d else "-"


def report_records(recs, pad_scores):
    """The benchmark's answer lines from the per-pick records and the per-layout pad scores."""
    picks = [r for r in recs if not r["skipped"]]
    scored = [r for r in picks if r["truth_brand"]]
    print(f"RESULT picks: {sum(1 for r in picks if r['ok'])} of {len(picks)} succeeded, {sum(1 for r in recs if r['skipped'])} skipped at the hover; "
          f"{len(scored)} picks matched to a phone", flush=True)
    chosen = {}
    for r in picks:
        if r["ok"]:
            chosen[r["pad"]] = chosen.get(r["pad"], 0) + 1
    placed = sum(p[0] for p in pad_scores)
    unknown_t = [u for p in pad_scores for u in p[2]]
    wrong_t = [w for p in pad_scores for w in p[1]]
    print(f"RESULT pads: chosen {dict(sorted(chosen.items()))}; by truth {placed} placed on a pad, {len(unknown_t)} on unknown {unknown_t}, "
          f"{len(wrong_t)} on a wrong pad {wrong_t}", flush=True)
    for brand in G.BRAND_ZONES:
        rs = [r for r in scored if expected_pad(r["truth_brand"]) == brand]
        if not rs:
            continue
        unk = sum(1 for r in rs if r["verdict"] == "unknown"); wrong = sum(1 for r in rs if r["verdict"] == "wrong")
        print(f"RESULT brand {brand}: {len(rs)} picks ({sum(1 for r in rs if r['face'] == 'up')} face up); unknown {unk} ({pct(unk, len(rs))}), "
              f"wrong pad {wrong} ({pct(wrong, len(rs))}), detours {sum(1 for r in rs if r['detour'])}", flush=True)
    for face in ("up", "down"):
        rs = [r for r in scored if r["face"] == face]
        det = [r for r in rs if r["detour"]]
        print(f"RESULT detours face {face}: {len(det)} of {len(rs)} picks ({pct(len(det), len(rs))}), "
              f"unknown {sum(1 for r in rs if r['verdict'] == 'unknown')}, wrong {sum(1 for r in rs if r['verdict'] == 'wrong')}", flush=True)
    det = [r for r in picks if r["detour"]]
    okp = [r for r in picks if r["ok"]]
    print(f"RESULT detours: {len(det)} of {len(picks)} picks, mean {np.mean([r['detour_s'] for r in det]) if det else float('nan'):.1f} s "
          f"({min(r['detour_s'] for r in det) if det else float('nan'):.1f} to {max(r['detour_s'] for r in det) if det else float('nan'):.1f})", flush=True)
    with_d = [r["cycle_s"] for r in okp if r["detour"]]; without = [r["cycle_s"] for r in okp if not r["detour"]]
    print(f"RESULT cycle: all {np.mean([r['cycle_s'] for r in okp]) if okp else float('nan'):.1f} s over {len(okp)} good picks; "
          f"with detour {np.mean(with_d) if with_d else float('nan'):.1f} s ({len(with_d)}), without {np.mean(without) if without else float('nan'):.1f} s ({len(without)})", flush=True)
    fails = [r for r in picks if not r["ok"]]
    setdown = [r for r in fails if r["fault"] == "set-down"]
    print(f"RESULT failures: {len(fails)} of {len(picks)} picks: {len(setdown)} set-down (after the grip, Area 4), "
          f"{len(fails) - len(setdown)} other {[(r['fault'], r['truth_model'], r['pad']) for r in fails if r['fault'] != 'set-down']}", flush=True)
    for r in fails:
        print(f"RESULT failure: layout {r['layout']} pick {r['pick']}: {r['truth_model']} ({r['truth_brand']}, face {r['face']}) -> {r['pad']}: {r['fault']}; {r['note'][:160]}", flush=True)
    views = {}
    for r in picks:
        views[r["views"]] = views.get(r["views"], 0) + 1
    print(f"RESULT views per pick: {views}", flush=True)
    return {"picks": len(picks), "ok": sum(1 for r in picks if r["ok"]), "skipped": sum(1 for r in recs if r["skipped"]), "chosen": chosen,
            "placed_by_truth": placed, "unknown_by_truth": unknown_t, "wrong_by_truth": wrong_t, "detours": len(det),
            "detour_s_mean": float(np.mean([r["detour_s"] for r in det])) if det else None,
            "cycle_with_detour": float(np.mean(with_d)) if with_d else None, "cycle_without": float(np.mean(without)) if without else None,
            "setdown_faults": len(setdown), "other_faults": len(fails) - len(setdown)}


all_results, records, pad_scores = [], [], []
t_wall = time.time()
for layout in range(LAYOUTS):
    rng = np.random.default_rng(SEED0 + layout)
    prims = P.random_pile(stage, N_PHONES, G.PILE_SIZE, rng, centre=G.PILE_CENTRE, models=MODELS)
    sim.run(4.0)
    t0 = sim.sim_time
    truth_before = {d.path: d for d in truth.find_phones()}
    if layout == 0:
        rig.save(sim._step, OUT, "sort-bench-v1-layout0-before")
    if loop is not None:
        first = perception.find_phones()
        _, first_line = loop.first_frame_report(first, N_PHONES)
        print(f"{first_line or 'RESULT first frame: no detections'}  [layout {layout}]", flush=True)
    phases = {}
    n_events0 = len(sim.grip_events)

    def log(m, layout=layout):
        if recorder is not None:
            recorder.on_log(m)
        if m.startswith("RESULT   phase "):
            parts = m.split()
            phases.setdefault(" ".join(parts[2:-2]), []).append(float(parts[-2]))
        if m.startswith(("RESULT pick", "RESULT skip", "RESULT   set-down fault", "RESULT   dropped", "RESULT clean-up", "RESULT   clean-up",
                         "RESULT   stray", "RESULT operator")):
            print(f"{m}  [layout {layout}]", flush=True)
    results = sort_pile(sim, perception, zones, settings, log=log,
                        zone_of=zone_of, station_view=station_view, **hooks)
    print(f"RESULT phases layout {layout}: " + "; ".join(f"{k} {np.mean(v):.2f} s ({len(v)})" for k, v in sorted(phases.items())), flush=True)
    print(f"RESULT seals layout {layout}: {seal_summary(sim.grip_events[n_events0:])}", flush=True)
    left = [d for d in truth.find_phones() if math.hypot(d.x - G.PILE_CENTRE[0], d.y - G.PILE_CENTRE[1]) < G.PILE_SIZE]
    pads = ""
    if DETECTOR:
        placed, wrong, unknown = score_pads(truth_before)
        pad_scores.append((placed, wrong, unknown))
        pads = f"; pads: {placed} placed, {len(unknown)} unknown {unknown}, {len(wrong)} wrong {wrong}"
        records.extend(record_picks(layout, results, truth_before))
        recorder.per_pick = []
    if results.drops or results.cleanup_ran:
        print(f"RESULT drops layout {layout}: injected {len(sim.drop_events)}, detected {len(results.drops)}, strays found {results.strays_found}, "
              f"re-sorted {results.strays_sorted}, operator items {len(results.operator_items)}, clean-up {results.cleanup_log}", flush=True)
    print(f"RESULT layout {layout}: {summarize(results)}; {len(left)} left in the pile; {sim.sim_time - t0:.0f} s simulated{pads}", flush=True)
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
ok = [r for r in all_results if r.ok]
if loop is not None:
    print(f"RESULT cycle: with detour {np.mean([r.cycle_s for r in ok if r.station_used]) if any(r.station_used for r in ok) else float('nan'):.1f} s "
          f"({sum(1 for r in ok if r.station_used)} picks), without {np.mean([r.cycle_s for r in ok if not r.station_used]) if any(not r.station_used for r in ok) else float('nan'):.1f} s "
          f"({sum(1 for r in ok if not r.station_used)} picks)", flush=True)
    print(f"RESULT perception: {loop.stats()}", flush=True)
    summary = report_records(records, pad_scores)
    with open(os.path.join(OUT, f"sort-bench-v1-{TAG}-picks.json"), "w") as fh:
        json.dump({"tag": TAG, "layouts": LAYOUTS, "n_phones": N_PHONES, "seed0": SEED0, "classifier": CLASSIFIER, "threshold": THRESHOLD,
                   "station": settings.station, "station_rule": STATION_RULE, "depth_noise": DEPTH_NOISE, "summary": summary, "records": records}, fh, indent=1)
    loop.close()
fails = [r for r in all_results if not r.ok]
for r in fails[:20]:
    print(f"RESULT failure: {r.path} ({r.model} -> {r.zone}): {'skipped: ' if r.skipped else ''}{r.note}", flush=True)
print("RESULT done.", flush=True)
app.close()
