"""Area 4, force set-down: tables from the `RESULT   guard {...}` lines of scenario-v1.py runs (FT=1).

python force-setdown-report-v1.py LABEL=log [LABEL=log ...]  -> markdown tables on stdout and RESULT lines.
Per run: set-downs per pad (n, backstop trips, interference depth = true top - held phone's lowest point at the
stop (positive: pressed into the stack), peak tool-axis force over the set-down, stack-height error = estimate -
true top, the dropped phone's offset and tilt after the release), and the picks (depth = true face - cup tip at the
stop, peak force, trips, contact - estimate)."""
import json
import statistics as st
import sys


def load(path):
    recs = []
    for line in open(path, errors="replace"):
        i = line.find("RESULT   guard {")
        if i >= 0:
            try:
                recs.append(json.loads(line[i + len("RESULT   guard "):]))
            except json.JSONDecodeError:
                pass
    return recs


def med(v):
    v = [x for x in v if x is not None]
    return f"{st.median(v):.1f}" if v else "-"


def mx(v):
    v = [x for x in v if x is not None]
    return f"{max(v):.1f}" if v else "-"


def frac(v, cond):
    v = [x for x in v if x is not None]
    return f"{sum(1 for x in v if cond(x))}/{len(v)}" if v else "-"


def report(label, recs):
    sd = [r for r in recs if r["kind"] == "setdown"]
    rel = [r for r in recs if r["kind"] == "released"]
    pk = [r for r in recs if r["kind"] == "pick"]
    print(f"\n### {label}\n")
    print("| pad | set-downs | trips | depth median mm | depth max mm | pressed >1 mm | peak median N | peak max N | est - true median mm | est - true max mm | offset median mm | tilt median deg |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|")
    pads = sorted({r["pad"] for r in sd})
    for pad in pads + ["all"]:
        rs = [r for r in sd if pad == "all" or r["pad"] == pad]
        rr = [r for r in rel if pad == "all" or r["pad"] == pad]
        print(f"| {pad} | {len(rs)} | {sum(1 for r in rs if r.get('tripped'))} | {med([r.get('depth_mm') for r in rs])} | {mx([r.get('depth_mm') for r in rs])} | "
              f"{frac([r.get('depth_mm') for r in rs], lambda d: d > 1.0)} | {med([r.get('peak_n') for r in rs])} | {mx([r.get('peak_n') for r in rs])} | "
              f"{med([r.get('est_err_mm') for r in rs])} | {mx([abs(r['est_err_mm']) for r in rs if r.get('est_err_mm') is not None])} | "
              f"{med([r.get('offset_mm') for r in rr])} | {med([r.get('tilt_deg') for r in rr])} |")
    trips = [r for r in sd if r.get("tripped") and r.get("z_contact_mm") is not None]
    early = [r["z_contact_mm"] - r["z_target_mm"] for r in trips]
    print(f"\nset-down backstop: {len(trips)} trips of {len(sd)}; early by median {med(early)} mm, max {mx(early)} mm")
    print("\n| picks | trips | depth median mm | depth max mm | pressed >1 mm | peak median N | peak max N | contact - est top median mm |")
    print("|---|---|---|---|---|---|---|---|")
    ptr = [r for r in pk if r.get("tripped") and r.get("z_contact_mm") is not None]
    print(f"| {len(pk)} | {len(ptr)} | {med([r.get('depth_mm') for r in pk])} | {mx([r.get('depth_mm') for r in pk])} | "
          f"{frac([r.get('depth_mm') for r in pk], lambda d: d > 1.0)} | {med([r.get('peak_n') for r in pk])} | {mx([r.get('peak_n') for r in pk])} | "
          f"{med([r['z_contact_mm'] - r['est_top_mm'] for r in ptr])} |")
    allsd = [r.get("depth_mm") for r in sd]
    print(f"\nRESULT {label}: set-downs {len(sd)}, trips {len(trips)}, depth median {med(allsd)} max {mx(allsd)} mm, "
          f"peak median {med([r.get('peak_n') for r in sd])} max {mx([r.get('peak_n') for r in sd])} N, "
          f"est-true median {med([r.get('est_err_mm') for r in sd])} mm; picks {len(pk)}, trips {len(ptr)}, depth median {med([r.get('depth_mm') for r in pk])} "
          f"max {mx([r.get('depth_mm') for r in pk])} mm, peak median {med([r.get('peak_n') for r in pk])} max {mx([r.get('peak_n') for r in pk])} N; "
          f"after release offset median {med([r.get('offset_mm') for r in rel])} mm, tilt median {med([r.get('tilt_deg') for r in rel])} deg")


for arg in sys.argv[1:]:
    label, _, path = arg.partition("=")
    report(label, load(path or label))
