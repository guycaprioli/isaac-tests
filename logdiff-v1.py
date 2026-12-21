#!/usr/bin/env python3
"""logdiff-v1.py: per-pick diff of two scenario-runner logs of the same scenario and seed (issue #158).

CPU only, reads logs, runs nothing. It parses the `RESULT pick N: ...` lines of `scenario-v1.py` (and the sub-lines
printed before each pick: tilted pick, set-down, clean-up try) into a table, one row per pick:

  n, phase (loop / clean-up), target path, model, zone, outcome class, failure reason, hover skip, operator item,
  cycle time

then prints (a) where the two runs first diverge (first pick whose outcome class differs, and the first pick
whose target differs), (b) a histogram of outcome classes and of failure reasons per tree, (c) the operator items
and which stop or code path each came from, and (d) the hover skips by kind.

  python3 logdiff-v1.py A.log B.log [--names a39abbe,62a1eda] [--table]
  python3 logdiff-v1.py --batch LOGDIR --scenarios high40,heap_covered --seeds 101,102,103 \
      --tag-a @hs-canada-1 --tag-b @off@t62a1eda-3300@hs-canada-1 --names a39abbe,62a1eda

The second form runs the pair diff's counts over every scenario and seed, prints one outcome string per run (. ok,
R reject, c covered, m moved at the second look, n not seen, d deferred tilt, s set back, D dropped, G gate closed,
g no grip, r reach, f other), the end state of each run from results/scenarios/<tag>.json (placed, left, strays,
unknown, lone phone in reject, operator items), the drops by destination and station detour, and the summed histograms.

Outcome classes: ok, ok-reject (a phone sent to the reject area), skip-covered, skip-moved (the second look at the
re-hover), skip-not-seen, skip-deferred, set-back (not one phone, set back in the pile), dropped-lift,
dropped-transit, failed-gate (guarded arrival closed the descent), failed-nogrip, failed-reach, failed-other.
"""
import argparse
import re
import sys
from collections import Counter

PICK = re.compile(r"^RESULT pick (\d+): (\S+) \(([^)]*)\)(?: \(aimed at ([^)]*)\))? -> ([^:]+): (.*)$")
TRY = re.compile(r"^RESULT clean-up try (\d+): (\S+) .* at \((-?[\d.]+), (-?[\d.]+)\) top")
XY_ITEM = re.compile(r"\((-?\d+), (-?\d+)\) mm ([^;]*)")


def classify(zone, rest):
    """(outcome class, reason, cycle_s) from the text after 'zone: '."""
    m = re.match(r"([A-Z][A-Za-z ]+?), ([\d.]+) s(?:, (.*))?$", rest)
    if not m:
        return "failed-other", rest[:80], 0.0
    word, cyc, tail = m.group(1), float(m.group(2)), (m.group(3) or "")
    word = word.strip()
    if word == "OK":
        return ("ok-reject" if zone.startswith("reject") else "ok"), "", cyc
    if word == "SKIPPED at the hover":
        if tail.startswith("covered"):
            return "skip-covered", "covered (wrist view at the hover)", cyc
        if tail.startswith("the second look"):
            return "skip-moved", "second look at the re-hover: moved or another phone", cyc
        if tail.startswith("no detection"):
            return "skip-not-seen", "no detection at the hover", cyc
        if "deferred" in tail:
            return "skip-deferred", "tilt over the reach, deferred until the pile changes", cyc
        return "skip-other", re.sub(r"\d+(\.\d+)?", "N", tail)[:90], cyc
    if word == "NOT ONE PHONE":
        why = re.sub(r"\d+(\.\d+)?", "N", tail)[:70]
        return "set-back", why, cyc
    if word.startswith("DROPPED"):
        return ("dropped-lift" if "after lift" in word else "dropped-transit"), word, cyc
    if word == "FAILED":
        t = re.sub(r"\d+(\.\d+)?", "N", tail)
        if t.startswith("descent gate closed"):
            return "failed-gate", "descent gate closed: arm does not read at the verified hover", cyc
        if t.startswith("no grip"):
            return "failed-nogrip", "no grip", cyc
        if t.startswith("could not reach"):
            return "failed-reach", "could not reach the pick pose", cyc
        return "failed-other", t[:90], cyc
    return "failed-other", (word + " " + tail)[:90], cyc


def parse(path):
    picks, pending, phase, last_try, ops, summary, layout = [], [], "loop", None, [], "", ""
    with open(path, errors="replace") as fh:
        for line in fh:
            line = line.rstrip("\n")
            if not line.startswith("RESULT"):
                continue
            if line.startswith("RESULT clean-up: ") and ("re-picking" in line or "pose" in line):
                phase = "clean-up"
            m = TRY.match(line)
            if m:
                last_try = (round(float(m.group(3)) * 1000), round(float(m.group(4)) * 1000))
            if line.startswith("RESULT operator:"):
                ops = [(int(a), int(b), c.strip()) for a, b, c in XY_ITEM.findall(line)]
            if line.startswith("RESULT scenario: "):
                summary = line
            if line.startswith("RESULT layout:"):
                layout = line
            m = PICK.match(line)
            if not m:
                if line.startswith("RESULT   "):
                    pending.append(line[9:].strip())
                continue
            n, target, model, aimed, zone, rest = m.groups()
            cls, reason, cyc = classify(zone, rest)
            picks.append({"n": int(n), "phase": phase, "path": target, "aimed": aimed or "", "model": model, "zone": zone,
                          "cls": cls, "reason": reason, "cycle_s": cyc, "xy": last_try if phase == "clean-up" else None,
                          "sub": pending, "operator": False, "raw": line})
            pending = []
    for p in picks:        # operator item: a clean-up try whose position matches an item of the final operator list
        if p["xy"] and p["cls"] not in ("ok", "ok-reject"):
            p["operator"] = any(abs(p["xy"][0] - x) <= 2 and abs(p["xy"][1] - y) <= 2 for x, y, _ in ops)
    return {"path": path, "picks": picks, "operator_items": ops, "summary": summary, "layout": layout}


def op_kind(text):
    t = text
    if t.startswith("not picked up: covered"):
        return "clean-up try ended: covered at the hover"
    if t.startswith("not picked up: the second look"):
        return "clean-up try ended: second look, moved or another phone"
    if t.startswith("not picked up: no detection"):
        return "clean-up try ended: no detection at the hover"
    if t.startswith("not picked up"):
        return "clean-up try ended: " + re.sub(r"\d+(\.\d+)?", "N", t[15:])[:60]
    if "out of reach" in t:
        return "out of reach"
    if "no pad for" in t:
        return "no pad for brand"
    if "pads full" in t or "pad(s)" in t:
        return "pads full / capacity"
    if "release not confirmed" in t:
        return "release not confirmed (three-state grip)"
    if "not one phone" in t:
        return "refused unit (not one phone)"
    if "unit of more than one" in t:
        return "unit routed to unknown pad"
    if "controller error" in t:
        return "controller error"
    if "not a phone" in t:
        return "non-phone object"
    return re.sub(r"\d+(\.\d+)?", "N", t)[:60]


def end_state(log_path):
    """The run's end-state counts from results/scenarios/<tag>.json next to the logs dir, or None."""
    import json
    import os
    base = os.path.basename(log_path)
    tag = base[len("scenario-"):-len(".log")] if base.startswith("scenario-") and base.endswith(".log") else base
    j = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(log_path))), "results", "scenarios", tag + ".json")
    if not os.path.exists(j):
        return None
    d = json.load(open(j))
    s = d["summary"]
    return {"picks_ok": s["picks_ok"], "attempted": s["picks_attempted"], "skipped": s["skipped"], "placed": s["placed"],
            "left": s["left"], "strays": s["strays"], "drops": s["drops"], "unknown": s["unknown"],
            "lone_in_reject": s.get("phone_in_reject") or 0, "operator": s["operator_items"], "wall_min": round(d["wall_min"], 1),
            "git": d.get("git"), "cut_short": d.get("cut_short")}


CODE = {"ok": ".", "ok-reject": "R", "skip-covered": "c", "skip-moved": "m", "skip-not-seen": "n", "skip-deferred": "d",
        "skip-other": "k", "set-back": "s", "dropped-transit": "D", "dropped-lift": "D", "failed-gate": "G",
        "failed-nogrip": "g", "failed-reach": "r", "failed-other": "f"}


def outcome_string(run):
    loop = "".join(CODE.get(p["cls"], "?") for p in run["picks"] if p["phase"] == "loop")
    cu = "".join(CODE.get(p["cls"], "?") for p in run["picks"] if p["phase"] != "loop")
    return f"loop[{loop}] clean-up[{cu}]"


def drops_by_destination(runs):
    """Per tree: destination brand -> (direct ok, direct dropped, station ok, station dropped)."""
    out = {}
    for r in runs:
        for p in r["picks"]:
            if p["cls"] not in ("ok", "ok-reject", "dropped-transit", "dropped-lift"):
                continue
            row = out.setdefault(p["zone"].split("-")[0], [0, 0, 0, 0])
            row[(2 if "station detour" in p["raw"] else 0) + (1 if p["cls"].startswith("dropped") else 0)] += 1
    return out


def batch(a, names):
    import os
    runs = {0: [], 1: []}
    for sc in a.scenarios.split(","):
        for seed in a.seeds.split(","):
            paths = [os.path.join(a.batch, f"scenario-{sc}{t}-{seed}.log") for t in (a.tag_a, a.tag_b)]
            print(f"\n== {sc} seed {seed}")
            for i, (nm, pth) in enumerate(zip(names, paths)):
                r = parse(pth)
                runs[i].append(r)
                es = end_state(pth)
                print(f"  {nm:8s} {outcome_string(r)}")
                if es:
                    print(f"  {'':8s} {es}")
    show_hist("== summed outcome classes over the batch", hist([{"picks": [p for r in runs[i] for p in r["picks"]]} for i in (0, 1)], names, lambda p: p["cls"]), names)
    show_hist("== summed failure reasons over the batch", hist([{"picks": [p for r in runs[i] for p in r["picks"] if p["reason"]]} for i in (0, 1)], names, lambda p: p["reason"]), names)
    print("\n== picks that reached a pad, by destination brand: direct ok / direct dropped | station-detour ok / dropped")
    for nm, rs in zip(names, (runs[0], runs[1])):
        print(f"  {nm}")
        for b, v in sorted(drops_by_destination(rs).items()):
            print(f"    {b:9s} direct {v[0]:3d} / {v[1]:2d}   | station {v[2]:3d} / {v[3]:2d}")
    tot = [{}, {}]
    for i in (0, 1):
        for r in runs[i]:
            es = end_state(r["path"])
            for k, v in (es or {}).items():
                if isinstance(v, (int, float)):
                    tot[i][k] = tot[i].get(k, 0) + v
    print("\n== summed end state (results/scenarios JSON)")
    for k in ("picks_ok", "attempted", "skipped", "placed", "left", "strays", "drops", "unknown", "lone_in_reject", "operator", "wall_min"):
        print(f"  {k:16s}" + "".join(f"{tot[i].get(k, 0):>10.1f}" if k == "wall_min" else f"{tot[i].get(k, 0):>10d}" for i in (0, 1)))


def hist(runs, names, keyf):
    keys = sorted({keyf(p) for r in runs for p in r["picks"]})
    out = []
    for k in keys:
        out.append((k, [sum(1 for p in r["picks"] if keyf(p) == k) for r in runs]))
    return sorted(out, key=lambda kv: -max(kv[1]))


def show_hist(title, rows, names):
    print(f"\n{title}\n  {'':58s}" + "".join(f"{n:>10s}" for n in names))
    for k, vals in rows:
        print(f"  {k[:58]:58s}" + "".join(f"{v:>10d}" for v in vals))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("a", nargs="?")
    ap.add_argument("b", nargs="?")
    ap.add_argument("--batch", help="logs directory: run every scenario and seed")
    ap.add_argument("--scenarios", default="high40,heap_covered")
    ap.add_argument("--seeds", default="101,102,103")
    ap.add_argument("--tag-a", default="@hs-canada-1")
    ap.add_argument("--tag-b", default="@off@t62a1eda-3300@hs-canada-1")
    ap.add_argument("--names", default="A,B")
    ap.add_argument("--table", action="store_true", help="print the per-pick table of both runs")
    ap.add_argument("--max-rows", type=int, default=400)
    a = ap.parse_args()
    names = a.names.split(",")
    if a.batch:
        return batch(a, names)
    if not (a.a and a.b):
        ap.error("two logs, or --batch LOGDIR")
    runs = [parse(a.a), parse(a.b)]
    print(f"== {a.a}\n== {a.b}")
    for nm, r in zip(names, runs):
        print(f"\n[{nm}] {r['summary'][len('RESULT scenario: '):][:330]}")
        zones = re.search(r"zones brand (\[.*?\])", r["layout"])
        print(f"[{nm}] zones: {zones.group(1)[:150] if zones else '?'}")
        print(f"[{nm}] {outcome_string(r)}")
        print(f"[{nm}] end state: {end_state(r['path'])}")
    if a.table:
        for nm, r in zip(names, runs):
            print(f"\n-- per-pick table, {nm}\n  n phase   target       model      zone         class            op  cyc   reason")
            for p in r["picks"][:a.max_rows]:
                print(f"  {p['n']:<3d}{p['phase']:8s} {p['path']:12s} {p['model'][:10]:10s} {p['zone'][:12]:12s} {p['cls']:16s} "
                      f"{'Y' if p['operator'] else '-':2s} {p['cycle_s']:5.1f} {p['reason'][:60]}")
    A, B = runs[0]["picks"], runs[1]["picks"]
    print("\n-- first divergence")
    for i, (x, y) in enumerate(zip(A, B)):
        if x["cls"] != y["cls"]:
            print(f"  outcome class differs at pick {i + 1}: {names[0]} {x['cls']} ({x['path']} -> {x['zone']}, {x['reason'][:60]}) | "
                  f"{names[1]} {y['cls']} ({y['path']} -> {y['zone']}, {y['reason'][:60]})")
            break
    else:
        print("  no class differs over the common length")
    for i, (x, y) in enumerate(zip(A, B)):
        if x["path"] != y["path"] or x["zone"].split("-")[0] != y["zone"].split("-")[0]:
            print(f"  target or brand zone differs at pick {i + 1}: {names[0]} {x['path']} -> {x['zone']} | {names[1]} {y['path']} -> {y['zone']}")
            break
    print(f"  picks: " + ", ".join(f"{n} {len(r['picks'])} ({sum(1 for p in r['picks'] if p['phase'] == 'loop')} loop, "
                                  f"{sum(1 for p in r['picks'] if p['phase'] == 'clean-up')} clean-up)" for n, r in zip(names, runs)))
    show_hist("-- outcome classes (all picks)", hist(runs, names, lambda p: p["cls"]), names)
    show_hist("-- outcome classes, main loop only", hist([{"picks": [p for p in r["picks"] if p["phase"] == "loop"]} for r in runs], names, lambda p: p["cls"]), names)
    show_hist("-- outcome classes, clean-up only", hist([{"picks": [p for p in r["picks"] if p["phase"] == "clean-up"]} for r in runs], names, lambda p: p["cls"]), names)
    show_hist("-- failure reasons (non-ok picks)", hist([{"picks": [p for p in r["picks"] if p["reason"]]} for r in runs], names, lambda p: p["reason"]), names)
    print("\n-- operator items by path")
    ks = sorted({op_kind(t) for r in runs for _, _, t in r["operator_items"]})
    for k in ks:
        print(f"  {k[:70]:70s}" + "".join(f"{sum(1 for _, _, t in r['operator_items'] if op_kind(t) == k):>8d}" for r in runs))
    print(f"  {'total':70s}" + "".join(f"{len(r['operator_items']):>8d}" for r in runs))
    print("\n-- hover skips by kind (loop / clean-up)")
    for nm, r in zip(names, runs):
        c = Counter((p["cls"], p["phase"]) for p in r["picks"] if p["cls"].startswith("skip"))
        print(f"  {nm}: " + (", ".join(f"{k[0]} {k[1]} {v}" for k, v in sorted(c.items())) or "none"))


if __name__ == "__main__":
    sys.exit(main())
