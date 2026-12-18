"""PLAN-v2 area 4, the set-down fault: tool-down set-downs at every pad (brand and model
layouts) at 8 yaws through SimArm with the controller as IK oracle, the way the sorting loop
does them (joint-space transit from a pile hover to the pad hover, straight line down to the
set-down height, straight line back up). Logs per set-down the oracle's joint chain, joint 5
and its distance from zero, the settle error, the time and the code, and sums the faults
(code 100 or more than 10 mm short), so the "near the wrist singularity" failure of
results/phase-2-sorting.md can be seen and fixed.

HEADLESS=1 YAWS=8 PADS=all|brand|model PLACE_Z=15 (TCP mm) SEED=0 (the pile yaw per cycle)
FIX=1 (default; FIX=0 runs the set-down yaw as the pad gives it, the pre-area-4 behaviour).
HOLD=1 grips a flat phone at the pile centre first and carries it through every set-down (the
loop always holds one; the pick descend is then skipped and the set-down height allows for it).
Writes setdown-v1.json next to the log. Needs the Docker controller for the IK oracle.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
YAWS = int(os.environ.get("YAWS", "8"))
PADS = os.environ.get("PADS", "all")
PLACE_Z = float(os.environ.get("PLACE_Z", "15"))
SEED = int(os.environ.get("SEED", "0"))
FIX = os.environ.get("FIX", "1") == "1"
HOLD = os.environ.get("HOLD", "0") == "1"          # grip one phone first and carry it through every set-down (never released)
app = SimulationApp({"headless": HEADLESS, "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import json, math, time
import numpy as np
import omni.timeline, omni.usd
from pxr import UsdGeom
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.prims import Articulation
from isaacsim.storage.native import get_assets_root_path
from cell import geometry as G
from cell import build as B
from cell import phones as P
from cell.arm_sim import SimArm
from cell.sorting import SortSettings, place_yaw_for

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
sim.connect(); sim.motion_enable(True); sim.set_mode(0); sim.set_state(0)
oracle = sim.attach_ik_oracle()
print(f"RESULT IK oracle: {'attached' if oracle else 'NOT available: the loop never runs this way, stop'}", flush=True)
if not oracle:
    app.close(); raise SystemExit(1)

pads = {}
if PADS in ("all", "brand"):
    pads.update({f"brand:{k}": v for k, v in G.brand_zones().items()})
if PADS in ("all", "model"):
    pads.update({f"model:{k}": v for k, v in G.drop_zones().items()})
s = SortSettings()
rng = np.random.default_rng(SEED)
px, py = G.PILE_CENTRE
held = None
if HOLD:
    model = P.get_model(P.MODELS[0])
    prim = P.spawn_phone(stage, "/World/phones/held", model, (px, py, model.size_m[2] / 2 + 0.02), 0.0, True, 0)
    sim.run(2.0)
    top = model.size_m[2]
    sim.move_joint_space_to_pose_mm(px * 1000, py * 1000, s.hover_mm, yaw_deg=0.0, speed_deg_s=s.transit_deg_s, mvacc_deg_s2=s.transit_deg_s2)
    sim.move_to_pose_mm(px * 1000, py * 1000, top * 1000 + s.approach_mm, yaw_deg=0.0, speed=s.slow[0], mvacc=s.slow[1])
    g = sim.set_vacuum_gripper(True, wait=True, timeout=s.suction_timeout_s)
    sim.move_to_pose_mm(px * 1000, py * 1000, s.hover_mm, yaw_deg=0.0, speed=s.slow[0], mvacc=s.slow[1])
    held = sim.gripped_object()
    PLACE_Z = s.place_clearance_m * 1000 + top * 1000 + 4.0          # stack 0 + clearance + thickness + a hang allowance
    print(f"RESULT holding: grip code {g}, object {held}, set-down TCP z {PLACE_Z:.1f} mm", flush=True)
rows = []
t_wall = time.time()


def joints():
    return [round(float(v), 1) for v in np.degrees(sim._q())]


def knot_stats(info):
    if not info or not info.get("knots"):
        return {}
    k = np.array(info["knots"])
    d = np.abs(np.diff(k, axis=0)) if len(k) > 1 else np.zeros((1, 6))
    return {"n": info["n"], "fallback": info.get("fallback"), "j5_min_abs": round(float(np.min(np.abs(k[:, 4]))), 1),
            "j5_start": round(float(k[0, 4]), 1), "j5_end": round(float(k[-1, 4]), 1),
            "step_j4_max": round(float(d[:, 3].max()), 1), "step_j6_max": round(float(d[:, 5].max()), 1),
            "step_max": round(float(d.max()), 1), "j4_end": round(float(k[-1, 3]), 1), "j6_end": round(float(k[-1, 5]), 1)}


for name, (zx, zy, zyaw) in pads.items():
    for k in range(YAWS):
        pile_yaw = float(rng.uniform(-180.0, 180.0))
        want_yaw = zyaw + 360.0 * k / YAWS                     # the yaw the loop would ask for, before any choice
        want_yaw = (want_yaw + 180.0) % 360.0 - 180.0
        row = {"pad": name, "k": k, "pile_yaw": round(pile_yaw, 1), "want_yaw": round(want_yaw, 1)}
        # the pick side: transit to the pile hover, descend, lift (as the loop does before a carry)
        c1 = sim.move_joint_space_to_pose_mm(px * 1000, py * 1000, s.hover_mm, yaw_deg=pile_yaw, speed_deg_s=s.transit_deg_s, mvacc_deg_s2=s.transit_deg_s2)
        c2 = c3 = 0
        if not HOLD:
            c2 = sim.move_to_pose_mm(px * 1000, py * 1000, 20.0, yaw_deg=pile_yaw, speed=s.slow[0], mvacc=s.slow[1])
            c3 = sim.move_to_pose_mm(px * 1000, py * 1000, s.hover_mm, yaw_deg=pile_yaw, speed=s.slow[0], mvacc=s.slow[1])
        row["pick_codes"] = [c1, c2, c3]
        row["q_pile"] = joints()
        # the place side
        place_yaw = place_yaw_for(sim, zx * 1000, zy * 1000, want_yaw, s) if FIX else want_yaw
        row["place_yaw"] = round(place_yaw, 1)
        c4 = sim.move_joint_space_to_pose_mm(zx * 1000, zy * 1000, s.hover_mm, yaw_deg=place_yaw, speed_deg_s=s.transit_deg_s, mvacc_deg_s2=s.transit_deg_s2)
        row["transit_code"] = c4
        row["transit_s"] = round(sim.moves[-1].get("sim_s", 0.0), 2)
        row["q_hover"] = joints()
        sim.last_oracle = None; sim.last_settle = None
        t0 = sim.sim_time
        c5 = sim.move_to_pose_mm(zx * 1000, zy * 1000, PLACE_Z, yaw_deg=place_yaw, speed=s.slow[0], mvacc=s.slow[1])
        mv = sim.moves[-1]
        row["setdown_code"] = c5
        row["setdown_short_mm"] = round(float(mv.get("pos_err_mm") or 0.0), 1)
        row["setdown_s"] = round(sim.sim_time - t0, 2)
        row["q_place"] = joints()
        row["j5_place"] = row["q_place"][4]
        row["settle"] = {k2: round(v, 2) for k2, v in (sim.last_settle or {}).items()}
        row["oracle"] = knot_stats(sim.last_oracle)
        c6 = sim.move_to_pose_mm(zx * 1000, zy * 1000, s.hover_mm, yaw_deg=place_yaw, speed=s.fast[0], mvacc=s.fast[1])
        row["retreat_code"] = c6
        if HOLD:
            row["still_held"] = sim.gripped_object() == held
        fault = c5 != 0 or row["setdown_short_mm"] > 10.0
        row["fault"] = bool(fault)
        o = row["oracle"]
        print(f"RESULT {name:15s} k{k} pile_yaw {pile_yaw:7.1f} want {want_yaw:7.1f} place {place_yaw:7.1f}: "
              f"codes transit {c4} setdown {c5} retreat {c6}; short {row['setdown_short_mm']:.1f} mm in {row['setdown_s']:.2f} s; "
              f"J5 {row['j5_place']:.1f} (min |J5| on the chain {o.get('j5_min_abs', float('nan'))}); "
              f"chain steps J4 {o.get('step_j4_max', float('nan'))} J6 {o.get('step_j6_max', float('nan'))} max {o.get('step_max', float('nan'))}, "
              f"fallback {o.get('fallback')}; settle {row['settle']}; q_hover {row['q_hover']} q_place {row['q_place']}"
              + (f"; held {row['still_held']}" if HOLD else "") + ("  <<< FAULT" if fault else ""), flush=True)
        rows.append(row)
        if c5 > 0 and c5 not in (100, 41):
            sim.recover()

faults = [r for r in rows if r["fault"]]
by_pad = {}
for r in faults:
    by_pad.setdefault(r["pad"], []).append(r["k"])
print(f"RESULT summary: {len(faults)} faults in {len(rows)} set-downs over {len(pads)} pads x {YAWS} yaws (FIX={'1' if FIX else '0'}, place z {PLACE_Z:.0f} mm); "
      f"by pad {by_pad}; set-down time mean {np.mean([r['setdown_s'] for r in rows]):.2f} s (max {max(r['setdown_s'] for r in rows):.2f}); "
      f"{(time.time() - t_wall) / 60:.1f} min wall", flush=True)
with open(os.path.join(OUT, f"setdown-v1{'' if FIX else '-nofix'}{'-hold' if HOLD else ''}.json"), "w") as f:
    json.dump(rows, f, indent=1)
print("RESULT done.", flush=True)
app.close()
