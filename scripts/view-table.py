#!/usr/bin/env python3
"""Markdown table of the view_* runs (results/scenarios/<scenario>@view_<v>[_fixed]-<seed>.json): picks, hovers per pick,
covered skips, picks under another phone (truth), the cameras' extra time per round, GPU memory, top-face coverage."""
import glob
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
rows = []
for p in sorted(glob.glob(os.path.join(HERE, "results", "scenarios", "*@view_*-*.json"))):
    d = json.load(open(p))
    m = re.match(r"(.+)@view_([a-z_]+?)(_fixed)?-(\d+)\.json", os.path.basename(p))
    if not m:
        continue
    sc, view, fixed, seed = m.group(1), m.group(2), bool(m.group(3)), m.group(4)
    s, cov, v = d.get("summary", {}), d.get("cover", {}), d.get("view", {}) or {}
    ok, att = s.get("picks_ok"), s.get("picks_attempted")
    hov = cov.get("hovers")
    per = f"{hov / ok:.2f}" if ok and hov else "-"
    rounds = v.get("rounds") or 0
    extra = (v.get("extra_sim_s", 0.0), v.get("extra_wall_s", 0.0))
    t = f"{extra[0] / rounds:.1f} sim, {extra[1] / rounds:.1f} wall" if rounds else "0 (no extra capture)"
    vis = v.get("visibility") or {}
    cov_txt = ""
    for st in ("parked", "over_pile"):
        if st in vis:
            cov_txt += f"{st}: {vis[st]['oblique_union_cumulative']} (+down {vis[st]['oblique_plus_down']}, down alone {vis[st]['per_camera'].get('cam1')}); "
    rows.append(f"| {sc} | {view}{' (rerun)' if fixed else ''} | {ok}/{att} | {hov} | {per} | {cov.get('covered_skips')} | {cov.get('under_another')} of {cov.get('choices_scored')} | "
                f"{t} | {v.get('gpu_mb_max')} (start {v.get('gpu_mb_start')}) | {s.get('operator_items')} | {d.get('wall_min', 0):.1f} | {cov_txt} |")
print("| scenario | view | picks ok/attempted | hovers | hovers per ok pick | covered skips | picks under another phone (truth) | extra time per round (s) | GPU MB max | operator | wall min | top faces seen, cumulative cameras |")
print("|---|---|---|---|---|---|---|---|---|---|---|---|")
print("\n".join(rows))
