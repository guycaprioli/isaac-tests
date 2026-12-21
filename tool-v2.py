"""PLAN-v2 area 8 step 5: the UFACTORY end effectors on the sort-bench layouts.

One Isaac session per tool: TOOL=cup30 | vacuum5 | fingers | bio (| vacuum5_dp15) runs
LAYOUTS=3 piles of N_PHONES=8 catalogue phones (seeds 100, 101, 102: sort-bench-v1's),
ground-truth perception and brand, the six brand pads, through cell.sorting.sort_pile on a
SimArm built with that cell.tools.ToolSpec, and writes tool-v2-<tool>.json with one
record per pick: the target's condition at the try (flat, tilted, stacked), success,
cycle time, the note, and the tool's grip events (cups sealed, overhang releases, cups
left at the release; jaw opening at the close, blocked closes, retries).

TOOL=table reads every tool-v2-*.json and prints the tool x condition table as markdown
(no simulator, no GPU lock). HEADLESS=1 for the runs.
"""
import glob
import json
import os
import sys

TOOL = os.environ.get("TOOL", "cup30")
OUT = os.path.dirname(os.path.abspath(__file__))
LAYOUTS = int(os.environ.get("LAYOUTS", "3"))
N_PHONES = int(os.environ.get("N_PHONES", "8"))
THRESHOLD = float(os.environ.get("THRESHOLD", "0.8"))

sys.path.insert(0, OUT)
from cell import tools as T   # noqa: E402

CONDITIONS = ("flat", "tilted", "stacked")


def condition_of(det):
    """flat: on the table within 5 deg; tilted: on the table, more; stacked: its lowest point
    more than 3 mm up, so it rests on another phone (any tilt)."""
    z_min = det.z_centre - max(det.z_max - det.z_centre, det.thickness / 2)
    if z_min > 0.003:
        return "stacked"
    return "tilted" if det.tilt_deg > 5.0 else "flat"


# ----- the table --------------------------------------------------------------------
def summarize_tool(records):
    out = {}
    for cond in CONDITIONS + ("all",):
        rs = [r for r in records if cond == "all" or r["condition"] == cond]
        ok = [r for r in rs if r["ok"]]
        cyc = [r["cycle_s"] for r in ok]
        out[cond] = {"n": len(rs), "ok": len(ok), "rate": (len(ok) / len(rs)) if rs else None,
                     "cycle": (sum(cyc) / len(cyc)) if cyc else None}
    return out


def failure_modes(tool, records):
    spec = T.TOOLS[tool]
    n = len(records)
    notes = [r["note"] for r in records if not r["ok"]]
    modes = {"picks": n, "failed": len(notes),
             "could_not_reach": sum("could not reach" in m for m in notes),
             "no_grip": sum("no grip" in m for m in notes),
             "landed_off": sum("landed" in m for m in notes),
             "wider_than_stroke": sum("wider than" in m for m in notes),
             "other_failures": sum(not any(k in m for k in ("could not reach", "no grip", "landed", "wider than")) for m in notes),
             "retries": 0, "approach_z_mm": None}
    if spec.kind == "cup":
        grips = [e for r in records for e in r["events"] if e.get("kind") == "grip"]
        first = [next((e for e in r["events"] if e.get("kind") == "grip"), None) for r in records]
        first = [e for e in first if e]
        rel = [next((e for e in reversed(r["events"]) if e.get("kind") == "release"), None) for r in records if r["ok"]]
        rel = [e for e in rel if e]
        modes.update({
            "retries": sum(max(0, sum(e.get("kind") == "grip" for e in r["events"]) - 1) for r in records),
            "cups_sealed_at_grip_mean": (sum(e["sealed"] for e in first) / len(first)) if first else None,
            "picks_with_overhang_release": sum(1 for e in first if e.get("overhang", 0) > 0),
            "cups_released_for_overhang": sum(e.get("overhang", 0) for e in grips),
            "cup_on_other_than_phone": sum(e.get("on_other", 0) for e in grips),
            "cups_at_release_mean": (sum(e["cups_at_release"] for e in rel) / len(rel)) if rel else None,
            "picks_losing_cups_in_carry": sum(1 for r in records if r["ok"] and _cups_lost(r)),
        })
    else:
        closes = [e for r in records for e in r["events"] if e.get("kind") == "close"]
        held = [e for e in closes if e.get("holding")]
        modes.update({
            "retries": sum(max(0, sum(e.get("kind") == "close" for e in r["events"]) - 1) for r in records),
            "closes": len(closes), "closes_holding": len(held), "closes_blocked_empty": sum(1 for e in closes if e.get("blocked") and not e.get("holding")),
            "closes_fully_shut": sum(1 for e in closes if not e.get("blocked")),
            "opening_at_hold_mean_mm": (sum(e["opening_mm"] for e in held) / len(held)) if held else None,
            "approach_z_mm": (sum(r["approach_z_mm"] for r in records) / n) if n else None,
        })
    return modes


def _cups_lost(r):
    g = next((e for e in r["events"] if e.get("kind") == "grip"), None)
    rel = next((e for e in reversed(r["events"]) if e.get("kind") == "release"), None)
    return g is not None and rel is not None and rel["cups_at_release"] < g["sealed"]


def print_table():
    files = sorted(glob.glob(os.path.join(OUT, "tool-v2-*.json")))
    data = {}
    for f in files:
        with open(f) as fh:
            d = json.load(fh)
        data[d["tool"]] = d
    order = [t for t in ("cup30", "vacuum5", "vacuum5_dp15", "fingers", "bio") if t in data] + [t for t in data if t not in T.TOOLS]
    head = "| Tool | " + " | ".join(f"{c}: picks ok / tried (rate), cycle" for c in CONDITIONS) + " | all | failures |"
    print(head)
    print("|" + "---|" * (len(CONDITIONS) + 3))
    for tool in order:
        recs = data[tool]["records"]
        s = summarize_tool(recs)
        cells = []
        for c in CONDITIONS + ("all",):
            v = s[c]
            if v["n"] == 0:
                cells.append("-")
            else:
                cyc = f", {v['cycle']:.1f} s" if v["cycle"] is not None else ""
                cells.append(f"{v['ok']} / {v['n']} ({100 * v['rate']:.0f} %){cyc}")
        m = failure_modes(tool, recs)
        fm = []
        if m["could_not_reach"]:
            fm.append(f"{m['could_not_reach']} blocked descend")
        if m["no_grip"]:
            fm.append(f"{m['no_grip']} no grip")
        if m["landed_off"]:
            fm.append(f"{m['landed_off']} landed off")
        if m["wider_than_stroke"]:
            fm.append(f"{m['wider_than_stroke']} wider than stroke")
        if m["other_failures"]:
            fm.append(f"{m['other_failures']} other")
        if m["retries"]:
            fm.append(f"{m['retries']} grip retries")
        if "cups_sealed_at_grip_mean" in m and m["cups_sealed_at_grip_mean"] is not None:
            fm.append(f"{m['cups_sealed_at_grip_mean']:.1f} cups sealed at the grip, {m['cups_at_release_mean'] if m['cups_at_release_mean'] is None else round(m['cups_at_release_mean'], 1)} at the release; "
                      f"{m['picks_with_overhang_release']} picks lost cups to overhang ({m['cups_released_for_overhang']} cups), {m['cup_on_other_than_phone']} cup closes on something else, "
                      f"{m['picks_losing_cups_in_carry']} picks lost a cup in the carry")
        if "closes" in m:
            fm.append(f"{m['closes_holding']} of {m['closes']} closes held a phone, {m['closes_blocked_empty']} stopped on something that was not one, {m['closes_fully_shut']} shut on nothing; "
                      f"opening at the hold {m['opening_at_hold_mean_mm'] if m['opening_at_hold_mean_mm'] is None else round(m['opening_at_hold_mean_mm'], 1)} mm; approach TCP {m['approach_z_mm']:.1f} mm over the table")
        print(f"| {tool} | " + " | ".join(cells) + " | " + "; ".join(fm) + " |")
    for tool in order:
        d = data[tool]
        print(f"\n{tool}: {d['describe']}; oracle {d['oracle']}; {d['layouts']} layouts x {d['n_phones']} phones, {d['wall_min']:.1f} min wall; log {d.get('log', '?')}")
        for r in d["records"]:
            if not r["ok"]:
                print(f"  failure: layout {r['layout']} {r['path']} ({r['model']}, {r['condition']}, {r['width_mm']:.0f} mm wide, tilt {r['tilt_deg']:.0f}): {r['note'][:160]}")


if TOOL == "table":
    print_table()
    sys.exit(0)

# ----- the run ----------------------------------------------------------------------
spec = T.TOOLS[TOOL]
from isaacsim import SimulationApp   # noqa: E402

HEADLESS = os.environ.get("HEADLESS") == "1"
app = SimulationApp({"headless": HEADLESS, "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import math, time   # noqa: E402
from functools import partial   # noqa: E402
import numpy as np   # noqa: E402
import omni.timeline, omni.usd   # noqa: E402
from pxr import UsdGeom, Gf   # noqa: E402
import isaacsim.core.experimental.utils.stage as stage_utils   # noqa: E402
from isaacsim.core.experimental.prims import Articulation   # noqa: E402
from isaacsim.storage.native import get_assets_root_path   # noqa: E402
from cell import geometry as G   # noqa: E402
from cell import build as B   # noqa: E402
from cell import phones as P   # noqa: E402
from cell import catalogue as C   # noqa: E402
from cell.arm_sim import SimArm   # noqa: E402
from cell.perception import GroundTruthPerception   # noqa: E402
from cell.sorting import SortSettings, brand_lookup, brand_zone_of, sort_pile, summarize   # noqa: E402

MODELS = list(C.CATALOGUE)
zones = G.pad_layout()
zone_of = partial(brand_zone_of, lookup=brand_lookup(MODELS), threshold=THRESHOLD)

stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.ensure_physics_scene(stage)
root = get_assets_root_path()
stage_utils.add_reference_to_stage(usd_path=root + "/Isaac/Robots/Ufactory/uf850/uf850.usd", path="/World/uf850")
arm = Articulation("/World/uf850")
link6 = stage.GetPrimAtPath("/World/uf850/link6")
sim = SimArm(app, stage, arm, link6, tool=spec)
omni.timeline.get_timeline_interface().play()
app.update(); app.update()
arm.set_dof_max_efforts(np.full((1, arm.num_dofs), 1000.0))
for _ in range(60):
    app.update()
B.build_cell(stage)
for name, (zx, zy, zyaw) in zones.items():
    B.box(stage, f"/World/zones/{name}", (G.DROP_ZONE_SIZE[0], G.DROP_ZONE_SIZE[1], 0.001), (zx, zy, 0.0005), (0.55, 0.65, 0.75), yaw=zyaw)
cx, cy, cz = G.OVERHEAD_CAMERAS[G.PILE_CAMERA]
B.camera(stage, f"/World/{G.PILE_CAMERA}", G.OVERHEAD_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(cx, cy, cz)))
rig = B.CameraRig({G.PILE_CAMERA: f"/World/{G.PILE_CAMERA}", "wrist": sim.wrist_camera_path()})
sim.connect(); sim.motion_enable(True); sim.set_mode(0); sim.set_state(0)
oracle = "attached" if sim.attach_ik_oracle() else "not available, straight-line transits"
print(f"RESULT tool: {T.describe(spec)}", flush=True)
print(f"RESULT IK oracle: {oracle}", flush=True)
if spec.kind == "jaws":
    sim.set_gripper_enable(True)
    sim.set_gripper_position(spec.open_pulses, wait=True)
    print(f"RESULT jaws built: opening {sim.jaw_opening_mm():.1f} mm (stroke {spec.stroke_mm:.0f}), arm dofs {arm.num_dofs}", flush=True)
    sim.set_gripper_position(spec.closed_pulses, wait=True)
    print(f"RESULT jaws shut on nothing: {sim.jaw_opening_mm():.1f} mm, holding {T.jaw_holding(sim.jaw_opening_mm(), spec)}", flush=True)
    sim.set_gripper_position(spec.open_pulses, wait=True)
perception = GroundTruthPerception(stage)
settings = SortSettings()
print(f"RESULT layout: zones brand {list(zones)}; phones catalogue ({len(MODELS)} models); {LAYOUTS} layouts x {N_PHONES} phones; seeds {[100 + i for i in range(LAYOUTS)]}", flush=True)

records = []
t_wall = time.time()
snapshot = {}
tries = []


class Watch(GroundTruthPerception):
    def pick_order(self):
        order = super().pick_order()
        snapshot.clear()
        snapshot.update({d.path: d for d in order})
        return order


perception = Watch(stage)


def log(layout):
    def f(m):
        if m.startswith("RESULT try"):
            path = m.split(":")[1].split()[0]
            d = snapshot.get(path)
            tries.append({"path": path, "condition": condition_of(d) if d else "?", "tilt_deg": d.tilt_deg if d else float("nan"),
                          "width_mm": d.width * 1000 if d else float("nan"), "z_top_mm": d.z_top * 1000 if d else float("nan"),
                          "approach_z_mm": (T.jaw_approach_z(d.z_top, d.thickness, spec) * 1000 if spec.kind == "jaws" else d.z_top * 1000 + settings.approach_mm) if d else float("nan"),
                          "events_before": len(sim.grip_events)})
        if m.startswith("RESULT pick") or m.startswith("RESULT skip") or m.startswith("RESULT try"):
            print(f"{m}  [layout {layout}]", flush=True)
    return f


def save():
    with open(os.path.join(OUT, f"tool-v2-{TOOL}.json"), "w") as fh:
        json.dump({"tool": TOOL, "describe": T.describe(spec), "spec": {k: (list(v) if isinstance(v, tuple) else v) for k, v in spec.__dict__.items()},
                   "oracle": oracle, "layouts": LAYOUTS, "n_phones": N_PHONES, "wall_min": (time.time() - t_wall) / 60,
                   "log": f"tool-v2-{TOOL}.log", "records": records}, fh, indent=1)


all_results = []
for layout in range(LAYOUTS):
    rng = np.random.default_rng(100 + layout)
    prims = P.random_pile(stage, N_PHONES, G.PILE_SIZE, rng, centre=G.PILE_CENTRE, models=MODELS)
    sim.run(4.0)
    t0 = sim.sim_time
    if layout == 0:
        rig.save(sim._step, OUT, f"tool-v2-{TOOL}-layout0-before")
    tries.clear()
    results = sort_pile(sim, perception, zones, settings, log=log(layout), zone_of=zone_of)
    if layout == 0:
        rig.save(sim._step, OUT, f"tool-v2-{TOOL}-layout0-after")
    left = [d for d in perception.find_phones() if math.hypot(d.x - G.PILE_CENTRE[0], d.y - G.PILE_CENTRE[1]) < G.PILE_SIZE]
    print(f"RESULT layout {layout}: {summarize(results)}; {len(left)} left in the pile; {sim.sim_time - t0:.0f} s simulated", flush=True)
    for i, r in enumerate(results):
        tr = tries[i] if i < len(tries) else {}
        ev_from = tr.get("events_before", 0)
        ev_to = tries[i + 1]["events_before"] if i + 1 < len(tries) else len(sim.grip_events)
        records.append({"tool": TOOL, "layout": layout, "path": r.path, "model": r.model, "zone": r.zone, "ok": r.ok, "cycle_s": r.cycle_s,
                        "note": r.note, "codes": r.codes, "condition": tr.get("condition", "?"), "tilt_deg": tr.get("tilt_deg", float("nan")),
                        "width_mm": tr.get("width_mm", float("nan")), "z_top_mm": tr.get("z_top_mm", float("nan")),
                        "approach_z_mm": tr.get("approach_z_mm", float("nan")), "events": sim.grip_events[ev_from:ev_to]})
    all_results.extend(results)
    save()
    for p in prims:
        stage.RemovePrim(p.GetPath())
    zone_root = stage.GetPrimAtPath("/World/phones")
    if zone_root:
        for p in list(zone_root.GetChildren()):
            stage.RemovePrim(p.GetPath())
    sim.run(0.5)
    if spec.kind == "jaws":
        sim.set_gripper_position(spec.open_pulses, wait=True)
    else:
        sim.set_vacuum_gripper(False)
    sim.move_to_pose_mm(600, 0, 250, yaw_deg=0, speed=250, mvacc=2500)

save()
s = summarize_tool(records)
print(f"RESULT overall {TOOL}: {LAYOUTS} layouts x {N_PHONES} phones: {summarize(all_results)}; {(time.time() - t_wall) / 60:.1f} min wall", flush=True)
for cond in CONDITIONS:
    v = s[cond]
    if v["n"]:
        print(f"RESULT {TOOL} {cond}: {v['ok']} of {v['n']} ({100 * v['rate']:.0f} %)" + (f", mean cycle {v['cycle']:.1f} s" if v["cycle"] else ""), flush=True)
print(f"RESULT {TOOL} failure modes: {json.dumps(failure_modes(TOOL, records))}", flush=True)
for r in records:
    if not r["ok"]:
        print(f"RESULT failure: layout {r['layout']} {r['path']} ({r['model']}, {r['condition']}): {r['note'][:200]}", flush=True)
print("RESULT done.", flush=True)
app.close()
