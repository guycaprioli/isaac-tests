"""Tilt statistics from existing sorting logs (area-4-tilt-pick step 1, no GPU).

Reads every demo-record-*.log and scenario-*.log in the repo root, under
results/ and under .claude/worktrees/*/ (read-only), drops byte-identical
copies, pairs each "RESULT try N" line with the wrist refine and after-lift
lines that follow it and with the closing "RESULT pick N" line, and prints
pick tilt bins against outcome and landing distance.

Pick tilt = the wrist refine tilt when the try reached the hover and refined,
else the overhead tilt from the try line. Held tilt = the tilt in the
"after lift" line (the simulator's truth for the phone in the cup).

    python tilt-stats-v1.py [--root /home/guy/code/isaac-tests]
"""
import argparse
import hashlib
import re
import statistics
import subprocess
from collections import defaultdict
from pathlib import Path

BINS = [(0, 5), (5, 10), (10, 15), (15, 20), (20, 30), (30, 999)]
OUTCOMES = ["OK", "FAILED", "DROPPED", "SKIPPED", "OTHER"]

TRY = re.compile(r"RESULT try (\d+): .*?tilt ([\d.]+) deg")
REFINE = re.compile(r"RESULT\s+wrist refine: .*?tilt ([\d.]+) deg")
LIFT = re.compile(r"RESULT\s+after lift: .*?hang ([\d.]+) mm, tilt ([\d.]+) deg")
PICK = re.compile(r"RESULT pick (\d+): .*?: ([A-Z]{2,}(?: [A-Z]{2,})*)\b")
LANDED = re.compile(r"(?:landed )?(\d+) mm off (?:the zone )?centre")


def bin_name(t):
    for lo, hi in BINS:
        if lo <= t < hi:
            return f"{lo}-{hi}" if hi < 999 else f"{lo}+"
    return "?"


def default_root():
    common = subprocess.run(["git", "rev-parse", "--git-common-dir"],
                            capture_output=True, text=True,
                            cwd=Path(__file__).resolve().parent).stdout.strip()
    return Path(common).resolve().parent if common else Path.cwd()


def log_files(root):
    pats = ["demo-record-*.log", "scenario-*.log"]
    out = []
    for p in pats:
        out += sorted(root.glob(p))
        out += sorted((root / "results").rglob(p))
        out += sorted((root / ".claude" / "worktrees").glob("*/" + p))
        out += sorted((root / ".claude" / "worktrees").glob("*/results/**/" + p))
    return out


def classify(word):
    w = word.strip()
    if w.startswith("OK"):
        return "OK"
    if w.startswith("FAILED"):
        return "FAILED"
    if w.startswith("DROPPED"):
        return "DROPPED"
    if w.startswith("SKIPPED"):
        return "SKIPPED"
    return "OTHER"


def parse(path):
    recs = []
    cur = None
    for line in path.read_text(errors="replace").splitlines():
        m = TRY.search(line)
        if m:
            cur = {"n": int(m.group(1)), "over": float(m.group(2)),
                   "refine": None, "held": None, "hang": None}
            continue
        if cur is None:
            continue
        m = REFINE.search(line)
        if m:
            cur["refine"] = float(m.group(1))
            continue
        m = LIFT.search(line)
        if m:
            cur["hang"], cur["held"] = float(m.group(1)), float(m.group(2))
            continue
        m = PICK.search(line)
        if m and int(m.group(1)) == cur["n"]:
            cur["outcome"] = classify(m.group(2))
            d = LANDED.search(line)
            cur["off_mm"] = float(d.group(1)) if d else None
            cur["line"] = line
            recs.append(cur)
            cur = None
    return recs


def table(recs, key, title):
    print(f"\n{title}")
    print(f"{'bin':>7} {'n':>5} " + " ".join(f"{o:>8}" for o in OUTCOMES)
          + "   pad-fail% of carried   off-centre mm (median / max, n)")
    by = defaultdict(list)
    for r in recs:
        t = key(r)
        if t is not None:
            by[bin_name(t)].append(r)
    for lo, hi in BINS:
        b = f"{lo}-{hi}" if hi < 999 else f"{lo}+"
        rs = by.get(b, [])
        c = {o: sum(1 for r in rs if r["outcome"] == o) for o in OUTCOMES}
        carried = c["OK"] + c["FAILED"] + c["DROPPED"]
        bad = c["FAILED"] + c["DROPPED"]
        pct = f"{100 * bad / carried:5.1f}% ({bad}/{carried})" if carried else "   -"
        offs = [r["off_mm"] for r in rs if r["off_mm"] is not None]
        o = (f"{statistics.median(offs):.0f} / {max(offs):.0f} (n {len(offs)})"
             if offs else "-")
        print(f"{b:>7} {len(rs):5d} " + " ".join(f"{c[x]:8d}" for x in OUTCOMES)
              + f"   {pct:>20}   {o}")
        print(f"RESULT tilt-stats {title.split(':')[0]} bin {b}: n {len(rs)}, "
              + ", ".join(f"{x} {c[x]}" for x in OUTCOMES)
              + f", pad-fail+drop of carried {pct.strip()}, off-centre {o}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", type=Path, default=None)
    args = ap.parse_args()
    root = (args.root or default_root()).resolve()
    seen, files, dups = set(), [], 0
    for f in log_files(root):
        if "area-4-tilt-pick" in str(f):
            continue
        h = hashlib.sha1(f.read_bytes()).hexdigest()
        if h in seen:
            dups += 1
            continue
        seen.add(h)
        files.append(f)
    recs = []
    per_file = {}
    for f in files:
        r = parse(f)
        for x in r:
            x["file"] = str(f.relative_to(root))
        per_file[f] = len(r)
        recs += r
    print(f"RESULT tilt-stats files: {len(files)} unique ({dups} byte-identical copies dropped), "
          f"{sum(1 for v in per_file.values() if v)} with try/pick pairs, {len(recs)} tries")

    pick_tilt = lambda r: r["refine"] if r["refine"] is not None else r["over"]
    table(recs, pick_tilt, "pick: pick tilt (wrist refine, else overhead), all tries")
    table([r for r in recs if r["refine"] is not None], lambda r: r["refine"],
          "refined: wrist-refine tilt, tries that refined at the hover")
    table([r for r in recs if r["held"] is not None], lambda r: r["held"],
          "held: simulator tilt of the phone in the cup after lift")

    # hang vs held tilt, and the failures above 15 deg listed
    held = [r for r in recs if r["held"] is not None]
    if held:
        print("\nhang by held tilt bin (mm, median):")
        by = defaultdict(list)
        for r in held:
            by[bin_name(r["held"])].append(r["hang"])
        for lo, hi in BINS:
            b = f"{lo}-{hi}" if hi < 999 else f"{lo}+"
            if by.get(b):
                print(f"  {b:>6}: {statistics.median(by[b]):5.1f} (n {len(by[b])})")
    print("\npad failures and drops with pick tilt >= 15 deg:")
    for r in recs:
        if r["outcome"] in ("FAILED", "DROPPED") and pick_tilt(r) >= 15:
            print(f"  {r['file']} try {r['n']}: tilt {pick_tilt(r):.1f}"
                  f" held {r['held']} -> {r['outcome']} {r['off_mm']}")
    carried = [r for r in recs if r["outcome"] in ("OK", "FAILED", "DROPPED")]
    print("\nper log: tries, carried, carried at >= 15 deg (failed+dropped of those)")
    files_seen = sorted({r["file"] for r in recs})
    for f in files_seen:
        rs = [r for r in recs if r["file"] == f]
        c = [r for r in rs if r in carried]
        h = [r for r in c if pick_tilt(r) >= 15]
        print(f"  {f:45s} {len(rs):4d} {len(c):4d} {len(h):3d} ({sum(r['outcome'] != 'OK' for r in h)})")
    for lim in (10, 15, 20):
        lo = [r for r in carried if pick_tilt(r) < lim]
        hi = [r for r in carried if pick_tilt(r) >= lim]
        f = lambda rs: sum(r["outcome"] != "OK" for r in rs)
        print(f"RESULT tilt-stats split at {lim} deg: below {f(lo)}/{len(lo)} failed+dropped"
              f" ({100*f(lo)/max(1,len(lo)):.1f}%), at or above {f(hi)}/{len(hi)}"
              f" ({100*f(hi)/max(1,len(hi)):.1f}%); share of carried picks at or above"
              f" {100*len(hi)/max(1,len(carried)):.1f}%")


if __name__ == "__main__":
    main()
