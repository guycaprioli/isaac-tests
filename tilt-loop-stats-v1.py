"""Before/after numbers for the surface-aligned pick (issue #21, results/area-4-tilt-pick-loop.md; no GPU).

Reads scenario-v1 logs written with VERBOSE=1 (every loop line) and their JSON rows
(results/scenarios/<scenario>@<tag>-<seed>.json, for the sim's tilt-unsealed grips and the truth summary) and
prints one table row per run. Per try (a "RESULT try N" or "RESULT clean-up try N" line up to its "RESULT pick N"
line): the face tilt is the wrist refine's (else the overhead's from the try line); gripped = an "after grip"
line (the cup sealed on something); the outcome from the pick line; tilted / deferred / nudged from the
"tilted pick" and "tilt" lines; code 100 from "could not reach the pick pose" and a 100 in the pick line's codes.

    python tilt-loop-stats-v1.py logs/scenario-high40@n30-tilt-off-100.log logs/scenario-high40@n30-tilt-on-100.log ...
"""
import json
import os
import re
import statistics
import sys

TRY = re.compile(r"^RESULT (?:clean-up )?try (\d+): .*?tilt ([\d.]+) deg")
REFINE = re.compile(r"^RESULT\s+wrist refine: .*?tilt ([\d.]+) deg")
TILTED = re.compile(r"^RESULT\s+tilted pick: tilt ([\d.]+) deg toward (-?[\d.]+), tool ([\d.]+) deg, residual ([\d.]+) deg")
PICK = re.compile(r"^RESULT pick (\d+): .*?: (OK|FAILED|SKIPPED at the hover|DROPPED in transit|NOT ONE PHONE|STOPPED)[ ,]*([\d.]+)? ?s?")
CYCLE = re.compile(r": OK, ([\d.]+) s")


def parse(log):
    tries, cur = [], None
    setdown_faults = 0
    for line in open(log, errors="replace"):
        line = line.rstrip("\n")
        if line.startswith("RESULT   set-down fault"):
            setdown_faults += 1
        m = TRY.match(line)
        if m:
            cur = {"tilt": float(m.group(2)), "wrist": False, "gripped": False, "tilted": False, "tool": 0.0, "residual": None,
                   "deferred": False, "nudged": False, "outcome": None, "c100": False, "cycle": None, "cleanup": "clean-up try" in line}
            continue
        if cur is None:
            continue
        m = REFINE.match(line)
        if m:
            cur["tilt"], cur["wrist"] = float(m.group(1)), True
        m = TILTED.match(line)
        if m:
            cur.update(tilted=True, tool=float(m.group(3)), residual=float(m.group(4)))
        if line.startswith("RESULT   after grip: holding") and "holding None" not in line:
            cur["gripped"] = True
        if line.startswith("RESULT   tilt ") and "deferred" in line or ("left for the operator" in line and line.startswith("RESULT   tilt ")):
            cur["deferred"] = True
        if line.startswith("RESULT   tilt: last phone") and "nudging" in line:
            cur["nudged"] = True
        m = PICK.match(line)
        if m:
            cur["outcome"] = m.group(2).split()[0]
            cur["c100"] = "could not reach the pick pose" in line or bool(re.search(r"codes \[[^\]]*\b100\b", line))
            c = CYCLE.search(line)
            cur["cycle"] = float(c.group(1)) if c else None
            tries.append(cur)
            cur = None
    return tries, setdown_faults


def stats(log):
    tries, faults = parse(log)
    base = os.path.basename(log)[len("scenario-"):-len(".log")]
    jpath = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(log))), "results", "scenarios", base + ".json")
    j = json.load(open(jpath)) if os.path.exists(jpath) else {}
    went = [t for t in tries if t["outcome"] != "SKIPPED"]
    ok = [t for t in tries if t["outcome"] == "OK"]
    hi = [t for t in went if t["tilt"] >= 10.0]
    hi_carried = [t for t in hi if t["gripped"]]
    hi_failed = [t for t in hi_carried if t["outcome"] != "OK"]
    cyc = [t["cycle"] for t in ok if t["cycle"] is not None]
    summ = j.get("summary") or {}
    return {"run": base, "placed": summ.get("placed"), "ok": len(ok), "went": len(went), "skips": len(tries) - len(went),
            "tilted": sum(t["tilted"] for t in tries), "tilted_ok": sum(t["tilted"] and t["outcome"] == "OK" for t in tries),
            "deferred": sum(t["deferred"] for t in tries), "nudged": sum(t["nudged"] for t in tries),
            "hi": len(hi), "hi_carried": len(hi_carried), "hi_failed": len(hi_failed), "hi_nogrip": sum(not t["gripped"] for t in hi),
            "c100": sum(t["c100"] for t in tries), "cycle_mean": statistics.mean(cyc) if cyc else None,
            "cycle_median": statistics.median(cyc) if cyc else None, "faults": faults, "tilt_unsealed": j.get("tilt_unsealed"),
            "wall": j.get("wall_min"), "sim_s": j.get("sim_s"), "cut": "cut" if j.get("cut_short") else "",
            "tilts_ok": sorted(round(t["tilt"]) for t in ok if t["tilt"] >= 10.0)}


def f(v, p=1):
    return "-" if v is None else (f"{v:.{p}f}" if isinstance(v, float) else str(v))


if __name__ == "__main__":
    print("| run | placed (truth) | picks OK / tries | skips | tilted (OK) | deferred | nudged | tries >= 10 deg | of those sealed | "
          "sealed >= 10 deg that failed or dropped | no seal >= 10 deg | code-100 picks | cycle OK mean / median s | set-down faults | "
          "sim tilt-unsealed | sim s | wall min |")
    print("|" + "---|" * 17)
    for p in sys.argv[1:]:
        s = stats(p)
        rate = "-" if not s["hi_carried"] else f"{s['hi_failed']} ({100 * s['hi_failed'] / s['hi_carried']:.0f} %)"
        print(f"| {s['run']}{' (cut short)' if s['cut'] else ''} | {s['placed']} | {s['ok']} / {s['went']} | {s['skips']} | {s['tilted']} ({s['tilted_ok']}) | "
              f"{s['deferred']} | {s['nudged']} | {s['hi']} | {s['hi_carried']} | {rate} | {s['hi_nogrip']} | {s['c100']} | "
              f"{f(s['cycle_mean'])} / {f(s['cycle_median'])} | {s['faults']} | {s['tilt_unsealed']} | {f(s['sim_s'], 0)} | {f(s['wall'])} |")
        if s["tilts_ok"]:
            print(f"|   OK picks at >= 10 deg (face tilt): {s['tilts_ok']} |")
