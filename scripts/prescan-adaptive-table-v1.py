#!/usr/bin/env python3
"""The 18-run table of results/area-3-prescan-adaptive.md from results/scenarios/<scene>@<tag>-<seed>.json.

Usage: scripts/prescan-adaptive-table-v1.py [results dir]     (default results/scenarios in this checkout)
Tags: a3off (PRESCAN=0), a3every (PRESCAN=1), a3trig (PRESCAN=triggered). Prints the per-run table, the per-scene
mean and range of each mode, and the trigger counts of the triggered runs.
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RES = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "results", "scenarios")
SCENES, SEEDS = ("heap_covered", "high40"), (100, 101, 102)
MODES = (("a3off", "off"), ("a3every", "every_round"), ("a3trig", "triggered"))


def metrics(d):
    s, cov, v = d["summary"], d["cover"], d["view"]
    pile = [r for r in d["rows"] if r.get("status") in ("ok", "failed", "skipped", "stopped")]
    ok = s["picks_ok"]
    hovers = cov["hovers"]
    plan = v.get("prescan_plan") or {}
    scans = plan.get("scans", v.get("prescan_rounds", 0)) or 0
    arm = v.get("extra_sim_s", 0.0) or 0.0
    return {"ok": ok, "placed": s["placed"], "hovers": hovers, "wasted": hovers - ok, "covered": cov["covered_skips"],
            "hpg": hovers / ok if ok else float("nan"), "scans": scans, "local": plan.get("local_scans", 0) or 0,
            "pps": (len(pile) / scans) if scans else float("nan"), "arm": arm, "arm_pg": arm / ok if ok else float("nan"),
            "stale": plan.get("stale_events"), "under": cov.get("under_another", 0), "wall": d["wall_min"], "sim": d["sim_s"],
            "cut": bool(d.get("cut_short")), "exc": d.get("exception"), "triggers": plan.get("triggers", {}),
            "local_by": plan.get("local_by_reason", {}), "fresh_fail": plan.get("fresh_failures"), "plan_fail": plan.get("plan_failures"),
            "n": d["n_phones"]}


def f(x, nd=1):
    if x is None:
        return "-"
    if isinstance(x, float):
        return "-" if x != x else f"{x:.{nd}f}"
    return str(x)


rows, missing = {}, []
print("| scene | seed | mode | good picks | placed (truth) | wasted hovers | covered skips | hovers per good pick | scans (local) | picks per scan | "
      "pre-scan arm s | arm s per good pick | stale-plan events | picks under another | sim s | wall min | note |")
print("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
for scene in SCENES:
    for seed in SEEDS:
        for tag, mode in MODES:
            p = os.path.join(RES, f"{scene}@{tag}-{seed}.json")
            if not os.path.exists(p):
                missing.append(p)
                print(f"| {scene} | {seed} | {mode} | NO RESULT | | | | | | | | | | | | | |")
                continue
            m = metrics(json.load(open(p)))
            rows[(scene, seed, mode)] = m
            note = ("cut short at the wall budget" if m["cut"] else "") + (f" EXCEPTION {m['exc']}" if m["exc"] else "")
            print(f"| {scene} | {seed} | {mode} | {m['ok']} | {m['placed']}/{m['n']} | {m['wasted']} | {m['covered']} | {f(m['hpg'], 2)} | "
                  f"{m['scans']} ({m['local']}) | {f(m['pps'], 2)} | {f(m['arm'], 0)} | {f(m['arm_pg'])} | {f(m['stale'])} | {m['under']} | "
                  f"{f(m['sim'], 0)} | {f(m['wall'])} | {note} |")

print()
print("| scene | mode | runs | good picks | placed | wasted hovers | hovers per good pick | scans | picks per scan | arm s per good pick | "
      "placed per sim min | sim s | wall min |")
print("|---|---|---|---|---|---|---|---|---|---|---|---|---|")
for scene in SCENES:
    for _, mode in MODES:
        ms = [rows[(scene, s, mode)] for s in SEEDS if (scene, s, mode) in rows]
        if not ms:
            continue

        def mr(key, nd=1, fn=None):
            vals = [fn(m) if fn else m[key] for m in ms]
            vals = [v for v in vals if v is not None and v == v]
            if not vals:
                return "-"
            mean = sum(vals) / len(vals)
            return f"{mean:.{nd}f} ({min(vals):.{nd}f} to {max(vals):.{nd}f})"
        print(f"| {scene} | {mode} | {len(ms)} | {mr('ok')} | {mr('placed')} | {mr('wasted')} | {mr('hpg', 2)} | {mr('scans')} | "
              f"{mr('pps', 2)} | {mr('arm_pg')} | {mr(None, 2, lambda m: m['placed'] / (m['sim'] / 60) if m['sim'] else None)} | "
              f"{mr('sim', 0)} | {mr('wall')} |")

print()
tot, loc = {}, {}
for (scene, seed, mode), m in rows.items():
    if mode != "triggered":
        continue
    for k, v in m["triggers"].items():
        tot[k] = tot.get(k, 0) + v
    for k, v in m["local_by"].items():
        loc[k] = loc.get(k, 0) + v
    print(f"triggers {scene} {seed}: {m['triggers']}; local {m['local_by']}; stale {m['stale']}; failed picks fresh plan {m['fresh_fail']}, older plan {m['plan_fail']}")
print(f"triggers, all triggered runs: {tot}; of them local: {loc}")
if missing:
    print(f"missing: {len(missing)} runs")
