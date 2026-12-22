#!/usr/bin/env python3
"""Issue #158: per arm, the loop events behind the correct-pad count, from the runner logs (RESULT pick lines).

Usage: python3 scripts/c158-mechanisms-v1.py logs/scenario-high40@c158-before@*.log ... [--md]
Columns per arm (the log name less its seed): runs, pick rows, ok, skips (covered / second look / not seen), carries dropped
in transit, descent-gate closures, unit-check refusals sent to the reject area by reason (face, thickness, co-lift),
unit-check set-backs, runs whose loop ended on the row budget.
"""
import os
import re
import sys
from collections import Counter, OrderedDict


def arm_of(path):
    stem = os.path.basename(path)[:-4]
    m = re.match(r"scenario-(.*)-(\d+)$", stem)
    return m.group(1) if m else stem


def scan(path):
    c = Counter()
    rows_loop = 0
    in_cleanup = False
    for line in open(path, errors="replace"):
        if line.startswith("RESULT clean-up: starting"):
            in_cleanup = True
        if not line.startswith("RESULT pick "):
            continue
        c["rows"] += 1
        if not in_cleanup:
            rows_loop += 1
        if ": OK," in line:
            c["ok"] += 1
        if "SKIPPED at the hover" in line:
            c["skip"] += 1
            if "covered (wrist" in line:
                c["skip_covered"] += 1
            elif "second look" in line:
                c["skip_second_look"] += 1
            elif "no detection" in line:
                c["skip_not_seen"] += 1
        if "DROPPED in transit" in line:
            c["dropped"] += 1
        if "descent gate closed" in line:
            c["gate"] += 1
        m = re.search(r"not one phone \((.*?)\)(, to the reject area|: set back)", line)
        if m:
            reason = m.group(1)
            k = "co-lift" if "coplanar" in reason else "face" if ("wider" in reason or "longer" in reason) else "thick" if "thick" in reason else "other"
            c[("reject_" if "reject" in m.group(2) else "setback_") + k] += 1
    c["loop_rows"] = rows_loop
    return c


def main(argv):
    md = "--md" in argv
    arms = OrderedDict()
    for p in sorted(a for a in argv if not a.startswith("--")):
        arms.setdefault(arm_of(p), []).append(scan(p))
    keys = ["rows", "ok", "skip", "skip_covered", "skip_second_look", "skip_not_seen", "dropped", "gate",
            "reject_face", "reject_thick", "reject_co-lift", "setback_face", "setback_thick", "setback_co-lift"]
    if md:
        print("| arm | runs | " + " | ".join(keys) + " |")
        print("|---" * (len(keys) + 2) + "|")
    for arm, runs in arms.items():
        tot = Counter()
        for r in runs:
            tot.update(r)
        if md:
            print(f"| {arm} | {len(runs)} | " + " | ".join(str(tot[k]) for k in keys) + " |")
        else:
            print(f"RESULT mechanisms {arm}: runs {len(runs)}, " + ", ".join(f"{k} {tot[k]}" for k in keys))


if __name__ == "__main__":
    main(sys.argv[1:])
