#!/usr/bin/env python3
"""Correct-pad placements per phones in, from results/scenarios/*.json (issue #158; cell/correct_rate.py).

Usage: python3 scripts/correct-rate-v1.py results/scenarios/high40@c158-before@*.json ... [--md]
One line per run (correct, wrong, unknown, lone in reject, left, stray, held, whether the classes add up to the phones in)
and one total per arm (the file name less its seed) with the exact binomial 95 % interval. --md prints markdown rows.
A run whose classes do not add up to its phones in is flagged; it still counts.
"""
import json
import os
import re
import sys
from collections import OrderedDict

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from cell.correct_rate import binomial_ci, fmt, tally_run  # noqa: E402

COLS = ("correct", "wrong", "unknown", "reject_lone", "left", "stray", "held", "fell")


def arm_of(path):
    """'high40@c158-before@te277e97-3300-101.json' -> ('high40@c158-before@te277e97-3300', 101)."""
    stem = os.path.basename(path)[:-5]
    m = re.match(r"(.*)-(\d+)$", stem)
    return (m.group(1), int(m.group(2))) if m else (stem, None)


def main(argv):
    md = "--md" in argv
    paths = [a for a in argv if not a.startswith("--")]
    arms = OrderedDict()
    for p in sorted(paths):
        try:
            row = json.load(open(p))
        except (OSError, ValueError) as e:
            print(f"skip {p}: {e}")
            continue
        arm, seed = arm_of(p)
        t = tally_run(row)
        t["seed"], t["git"], t["picks_ok"] = seed, row.get("git", "?"), (row.get("summary") or {}).get("picks_ok")
        t["cut_short"] = bool(row.get("cut_short"))
        arms.setdefault(arm, []).append(t)
    for arm, runs in arms.items():
        k, n = sum(r["correct"] for r in runs), sum(r["n"] for r in runs)
        if md:
            per = ", ".join(f"{r['correct']}/{r['n']}" for r in runs)
            other = ", ".join(f"{c} {sum(r[c] for r in runs)}" for c in COLS[1:])
            lo, hi = binomial_ci(k, n)
            print(f"| {arm} | {per} | **{k}/{n}** | {100 * k / n:.1f} % | {100 * lo:.1f} to {100 * hi:.1f} % | {other} |")
            continue
        print(f"== {arm}")
        for r in runs:
            flag = "" if r["reconciles"] else f"  DOES NOT RECONCILE ({r['counted']} counted)"
            print(f"   seed {r['seed']} ({r['git']}): " + ", ".join(f"{c} {r[c]}" for c in COLS)
                  + f", n {r['n']}, picks_ok {r['picks_ok']}{', CUT SHORT' if r['cut_short'] else ''}{flag}")
        print(f"   total correct {fmt(k, n)}; per run: {', '.join(str(r['correct']) for r in runs)}")
        print(f"RESULT correct-rate {arm}: {fmt(k, n)}")


if __name__ == "__main__":
    main(sys.argv[1:])
