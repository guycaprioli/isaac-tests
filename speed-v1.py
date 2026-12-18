"""PLAN-v2 area 4 step 1: the SDK speed sweep through the SDK mirror.

UFACTORY's controller (the Docker simulator, mode 0: the controller plans every move itself)
runs the sorting loop's moves through cell.arm_mirror.MirrorArm while Isaac Sim mirrors the
joint angles and supplies the physics, the cup and the phones. The loop's three speed knobs
are swept toward the 850's limits, each setting on the same piles (LAYOUTS x N_PHONES
catalogue phones, brand pads, ground-truth perception), and per setting the run records:
picks placed, the wall cycle, the controller's own motion time per pick (MirrorArm's
`ctrl_s`, without Isaac's replay catch-up), controller errors (the codes, read before the loop
clears them), set-down faults, and the Isaac side's drops and flings (a phone no longer held
after the lift, a phone set down off its pad, a phone left neither in a zone nor in the pile,
a phone flung off the table).

Settings (SWEEP=all, the default): the joint transit 60, 90, 120, 150 deg/s (acceleration
10x capped at the SDK's 1100 deg/s^2) at the loop's default lines (250 mm/s) and slow speed
(80 mm/s); then the Cartesian lines 150 and 400 mm/s at the best transit (the fastest with no
controller error and every pick placed, else the one with the fewest failures); then the slow
(approach and set-down) speed 150 mm/s at that transit and 400 mm/s lines. SETTINGS overrides
the list: "transit/lines/slow,..." e.g. SETTINGS=60/250/80,120/250/80. The sweep stops at the
first setting whose every attempted pick had a controller error.

Needs the uf_software container running the 850 and viam-server stopped (the ufactory module
clears controller errors on its own). Hold the GPU and controller locks.
HEADLESS=1 LAYOUTS=2 N_PHONES=8 SEED0=100 MAX_PICKS=12 TAG=v1. Writes speed-v1-<tag>.json.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
LAYOUTS = int(os.environ.get("LAYOUTS", "2"))
N_PHONES = int(os.environ.get("N_PHONES", "8"))
SEED0 = int(os.environ.get("SEED0", "100"))
MAX_PICKS = int(os.environ.get("MAX_PICKS", "12"))
SWEEP = os.environ.get("SWEEP", "all")
SETTINGS_ENV = os.environ.get("SETTINGS", "")
TAG = os.environ.get("TAG", "v1")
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
from cell.arm_mirror import MirrorArm
from cell.perception import GroundTruthPerception
from cell.sorting import CODES_SOFT, SortSettings, brand_lookup, brand_zone_of, sort_pile, summarize

OUT = os.path.dirname(os.path.abspath(__file__))
SDK_JOINT_ACC_CAP = 1100.0          # 1146 is the SDK's cap; 1200 is refused with -8 (results/phase-2-sorting.md)


def cart_acc(v):
    return max(1000.0, 10.0 * v)


def setting(transit, lines, slow):
    return {"transit_deg_s": float(transit), "transit_deg_s2": min(10.0 * transit, SDK_JOINT_ACC_CAP),
            "lines_mm_s": float(lines), "lines_mm_s2": cart_acc(lines), "slow_mm_s": float(slow), "slow_mm_s2": cart_acc(slow),
            "name": f"t{transit:.0f}/f{lines:.0f}/s{slow:.0f}"}


def parse_settings(text):
    out = []
    for item in text.split(","):
        t, f, s = (float(v) for v in item.strip().split("/"))
        out.append(setting(t, f, s))
    return out


try:
    from cell import catalogue as C
    MODELS = list(C.MODELS)
    SET_NAME = "catalogue"
except ImportError:
    MODELS, SET_NAME = list(P.MODELS), "standins"
zones = G.brand_zones()
zone_of = partial(brand_zone_of, lookup=brand_lookup(MODELS), threshold=0.8)

stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.ensure_physics_scene(stage)
root = get_assets_root_path()
stage_utils.add_reference_to_stage(usd_path=root + "/Isaac/Robots/Ufactory/uf850/uf850.usd", path="/World/uf850")
arm = Articulation("/World/uf850")
link6 = stage.GetPrimAtPath("/World/uf850/link6")
mirror = MirrorArm(app, stage, arm, link6, ip="127.0.0.1", tool_length=0.20, sim=True)   # the Docker simulator: the loop may clear its errors
omni.timeline.get_timeline_interface().play()
app.update(); app.update()
arm.set_dof_max_efforts(np.full((1, arm.num_dofs), 1000.0))
for _ in range(60):
    app.update()
mirror.connect()
mirror.recover()
print(f"RESULT controller: err/warn {mirror.get_err_warn_code()}, state {mirror.get_state()}, connected {mirror.connected}", flush=True)
B.build_cell(stage)
for name, (zx, zy, zyaw) in zones.items():
    B.box(stage, f"/World/zones/{name}", (G.DROP_ZONE_SIZE[0], G.DROP_ZONE_SIZE[1], 0.001), (zx, zy, 0.0005), (0.55, 0.65, 0.75), yaw=zyaw)
truth = GroundTruthPerception(stage)


def park():
    """Between layouts: a joint-space move to the park pose (a straight line from the far pads
    to it crosses the base and the controller refuses it with its self-collision error 22), the
    controller cleared first and after, outside the sweep's error count."""
    if mirror.get_err_warn_code()[1][0]:
        _recover()
    c = mirror.move_joint_space_to_pose_mm(500, 0, 250, yaw_deg=0, speed_deg_s=60, mvacc_deg_s2=600)
    if c != 0 or mirror.get_err_warn_code()[1][0]:
        print(f"RESULT park: code {c}, err/warn {mirror.get_err_warn_code()}; cleared", flush=True)
        _recover()
        mirror.run(0.5)


_recover = mirror.recover
park()
print(f"RESULT layout: brand pads {list(zones)}; phones {SET_NAME} ({len(MODELS)} models); {LAYOUTS} layouts x {N_PHONES} phones, seeds {SEED0} to {SEED0 + LAYOUTS - 1}; ground truth", flush=True)

# --- the controller errors the loop clears: read the code first -----------------------------
controller_errors = []


def counting_recover():
    c, ew = mirror.get_err_warn_code()
    controller_errors.append(int(ew[0]) if c == 0 and ew else -1)
    return _recover()


mirror.recover = counting_recover


def in_a_zone(d):
    hx, hy = G.DROP_ZONE_SIZE[0] / 2 + 0.03, G.DROP_ZONE_SIZE[1] / 2 + 0.03
    for zx, zy, zyaw in zones.values():
        c, sn = math.cos(math.radians(zyaw)), math.sin(math.radians(zyaw))
        dx, dy = d.x - zx, d.y - zy
        if abs(c * dx + sn * dy) <= hx and abs(-sn * dx + c * dy) <= hy:
            return True
    return False


def in_the_pile(d):
    return math.hypot(d.x - G.PILE_CENTRE[0], d.y - G.PILE_CENTRE[1]) < G.PILE_SIZE


def isaac_side(prims):
    """Where the layout's phones ended: flung (off the table or in the air), lost (neither on a
    pad nor in the pile), on a pad, in the pile."""
    flung, lost, on_pad, in_pile = 0, 0, 0, 0
    for prim in prims:
        if not prim.IsValid():
            continue
        p = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
        if not all(math.isfinite(v) for v in p) or abs(p[2]) > 0.5 or math.hypot(p[0], p[1]) > 2.5:
            flung += 1
            continue
        d = next((x for x in truth.find_phones() if x.path == str(prim.GetPath())), None)
        if d is None:
            lost += 1
        elif in_a_zone(d):
            on_pad += 1
        elif in_the_pile(d):
            in_pile += 1
        else:
            lost += 1
    return {"flung": flung, "lost": lost, "on_pad": on_pad, "in_pile": in_pile}


def run_setting(st):
    s = SortSettings(max_picks=MAX_PICKS, fast=(st["lines_mm_s"], st["lines_mm_s2"]), slow=(st["slow_mm_s"], st["slow_mm_s2"]),
                     transit_deg_s=st["transit_deg_s"], transit_deg_s2=st["transit_deg_s2"])
    print(f"RESULT === setting {st['name']}: transit {s.transit_deg_s:.0f} deg/s {s.transit_deg_s2:.0f} deg/s^2, lines {s.fast[0]:.0f} mm/s "
          f"{s.fast[1]:.0f} mm/s^2, slow {s.slow[0]:.0f} mm/s {s.slow[1]:.0f} mm/s^2", flush=True)
    rec = {**st, "layouts": [], "picks": 0, "ok": 0, "cycle_s": [], "ctrl_s": [], "controller_errors": [], "move_codes": [],
           "setdown_faults": 0, "drop_lift": 0, "drop_carry": 0, "flung": 0, "lost": 0, "wall_s": 0.0, "picks_with_error": 0,
           "max_backlog_s": 0.0, "max_mirror_lag_deg": 0.0, "fails": []}
    t_wall = time.time()
    n_err0 = len(controller_errors)
    for layout in range(LAYOUTS):
        rng = np.random.default_rng(SEED0 + layout)
        prims = P.random_pile(stage, N_PHONES, G.PILE_SIZE, rng, centre=G.PILE_CENTRE, models=MODELS)
        mirror.run(4.0)
        mirror.max_backlog_s, mirror.max_mirror_error_deg = 0.0, 0.0
        marks = {"moves0": len(mirror.moves), "holding_none": 0, "faults": 0}
        per_pick = []

        def log(m):
            if m.startswith("RESULT try"):
                marks["moves0"] = len(mirror.moves)
                marks["holding_none"] = 0
                marks["faults"] = 0
            elif m.startswith("RESULT   after lift: holding None"):
                marks["holding_none"] += 1
            elif m.startswith("RESULT   set-down fault"):
                marks["faults"] += 1
                print(f"{m}  [{st['name']} layout {layout}]", flush=True)
            elif m.startswith("RESULT pick"):
                mv = mirror.moves[marks["moves0"]:]
                per_pick.append({"ctrl_s": float(np.nansum([x.get("ctrl_s", float('nan')) for x in mv])) if mv else float("nan"),
                                 "codes": [x.get("code") for x in mv], "holding_none": marks["holding_none"], "faults": marks["faults"]})
                print(f"{m}  [{st['name']} layout {layout}]", flush=True)

        n_err_layout = len(controller_errors)
        results = sort_pile(mirror, truth, zones, s, log=log, zone_of=zone_of)
        side = isaac_side(prims)
        attempted = [r for r in results if not r.skipped]
        lay = {"layout": layout, "summary": summarize(results), "ok": sum(1 for r in attempted if r.ok), "attempted": len(attempted),
               "controller_errors": controller_errors[n_err_layout:], **side}
        for i, r in enumerate(attempted):
            pp = per_pick[i] if i < len(per_pick) else {"ctrl_s": float("nan"), "codes": [], "holding_none": 0, "faults": 0}
            rec["cycle_s"].append(r.cycle_s)
            rec["ctrl_s"].append(pp["ctrl_s"])
            rec["move_codes"].extend(c for c in pp["codes"] if c)
            if any(c is not None and c > 0 and c not in CODES_SOFT for c in pp["codes"]):
                rec["picks_with_error"] += 1
            rec["setdown_faults"] += pp["faults"]
            rec["drop_lift"] += pp["holding_none"]
            if "landed" in r.note:
                rec["drop_carry"] += 1
            if not r.ok:
                rec["fails"].append(f"layout {layout} {r.path} {r.note[:120]}")
        rec["picks"] += len(attempted); rec["ok"] += lay["ok"]
        rec["flung"] += side["flung"]; rec["lost"] += side["lost"]
        rec["max_backlog_s"] = max(rec["max_backlog_s"], mirror.max_backlog_s)
        rec["max_mirror_lag_deg"] = max(rec["max_mirror_lag_deg"], mirror.max_mirror_error_deg)
        rec["layouts"].append(lay)
        print(f"RESULT {st['name']} layout {layout}: {lay['summary']}; controller errors {lay['controller_errors']}; isaac side {side}", flush=True)
        for p in prims:
            if p.IsValid():
                stage.RemovePrim(p.GetPath())
        zone_root = stage.GetPrimAtPath("/World/phones")
        if zone_root:
            for p in list(zone_root.GetChildren()):
                stage.RemovePrim(p.GetPath())
        mirror.run(0.5)
        park()
    rec["controller_errors"] = controller_errors[n_err0:]
    rec["wall_s"] = time.time() - t_wall
    cyc = rec["cycle_s"]; ctrl = [v for v in rec["ctrl_s"] if math.isfinite(v)]
    rec["cycle_mean_s"] = float(np.mean(cyc)) if cyc else float("nan")
    rec["ctrl_mean_s"] = float(np.mean(ctrl)) if ctrl else float("nan")
    rec["every_pick_errored"] = bool(rec["picks"]) and rec["picks_with_error"] >= rec["picks"]
    print(f"RESULT setting {st['name']}: {rec['ok']} of {rec['picks']} picks placed; cycle {rec['cycle_mean_s']:.1f} s wall "
          f"({min(cyc) if cyc else float('nan'):.1f} to {max(cyc) if cyc else float('nan'):.1f}), controller motion {rec['ctrl_mean_s']:.1f} s a pick; "
          f"controller errors {len(rec['controller_errors'])} {sorted(set(rec['controller_errors']))}; set-down faults {rec['setdown_faults']}; "
          f"drops: at the lift {rec['drop_lift']}, off the pad {rec['drop_carry']}, lost {rec['lost']}, flung {rec['flung']}; "
          f"worst replay backlog {rec['max_backlog_s']:.1f} s, mirror lag {rec['max_mirror_lag_deg']:.1f} deg; {rec['wall_s'] / 60:.1f} min", flush=True)
    for f in rec["fails"]:
        print(f"RESULT   failure: {f}", flush=True)
    return rec


def clean(rec):
    return len(rec["controller_errors"]) == 0 and rec["ok"] == rec["picks"] and rec["setdown_faults"] == 0 and rec["flung"] == 0 and rec["lost"] == 0


def best_of(recs):
    good = [r for r in recs if clean(r)]
    if good:
        return max(good, key=lambda r: r["transit_deg_s"])
    return min(recs, key=lambda r: (r["picks"] - r["ok"] + len(r["controller_errors"]), -r["transit_deg_s"]))


all_recs = []
stop_reason = ""


def save():
    with open(os.path.join(OUT, f"speed-{TAG}.json"), "w") as fh:
        json.dump({"tag": TAG, "layouts": LAYOUTS, "n_phones": N_PHONES, "seed0": SEED0, "stop": stop_reason, "settings": all_recs}, fh, indent=1, default=str)


def sweep(settings_list):
    global stop_reason
    for st in settings_list:
        if any(r["name"] == st["name"] for r in all_recs):
            continue
        rec = run_setting(st)
        all_recs.append(rec)
        save()
        if rec["every_pick_errored"]:
            stop_reason = f"every pick at {st['name']} had a controller error ({sorted(set(rec['controller_errors']))})"
            print(f"RESULT stop: {stop_reason}", flush=True)
            return False
    return True


t_all = time.time()
if SETTINGS_ENV:
    sweep(parse_settings(SETTINGS_ENV))
else:
    go = sweep([setting(t, 250, 80) for t in (60, 90, 120, 150)])
    if go:
        best = best_of(all_recs)
        print(f"RESULT best transit: {best['name']} ({'clean' if clean(best) else 'fewest failures'})", flush=True)
        bt = best["transit_deg_s"]
        go = sweep([setting(bt, f, 80) for f in (150, 400)])
    if go:
        cands = [r for r in all_recs if r["transit_deg_s"] == bt]
        bl = best_of(cands)
        bf = bl["lines_mm_s"] if clean(bl) else 250.0
        print(f"RESULT best lines at transit {bt:.0f}: {bf:.0f} mm/s", flush=True)
        sweep([setting(bt, bf, 150)])

print("RESULT table: setting | placed | cycle s wall | controller motion s | controller errors | set-down faults | drops (lift, pad, lost, flung) | backlog s", flush=True)
for r in all_recs:
    print(f"RESULT row: {r['name']} | {r['ok']}/{r['picks']} | {r['cycle_mean_s']:.1f} | {r['ctrl_mean_s']:.1f} | {len(r['controller_errors'])} {sorted(set(r['controller_errors']))} | "
          f"{r['setdown_faults']} | {r['drop_lift']}, {r['drop_carry']}, {r['lost']}, {r['flung']} | {r['max_backlog_s']:.1f}", flush=True)
first_break = next((r for r in all_recs if not clean(r)), None)
if first_break:
    what = []
    if first_break["controller_errors"]:
        what.append(f"controller errors {sorted(set(first_break['controller_errors']))}")
    if first_break["ok"] < first_break["picks"]:
        what.append(f"{first_break['picks'] - first_break['ok']} picks failed")
    if first_break["setdown_faults"]:
        what.append(f"{first_break['setdown_faults']} set-down faults")
    if first_break["flung"] or first_break["lost"]:
        what.append(f"{first_break['flung']} flung, {first_break['lost']} lost")
    print(f"RESULT first break: {first_break['name']}: {', '.join(what)}", flush=True)
else:
    print("RESULT first break: none of the settings broke anything", flush=True)
save()
mirror.recover = _recover
park()
print(f"RESULT controller at the end: err/warn {mirror.get_err_warn_code()}, state {mirror.get_state()}; {(time.time() - t_all) / 60:.1f} min in all", flush=True)
mirror.disconnect()
print("RESULT done.", flush=True)
app.close()
