#!/usr/bin/env python3
"""Calibration table for review-vlm-v1.py sidecars (issue #56): one row per configuration tag, pooled over
the recordings it ran on, plus one row per recording. Reads logs/<name>.<tag>.vlm.json (already scored).

  review/vlm-table-v1.py 32b-amd 7b-amd 7b-cpu [--names scn-drop_30,high40,...] [--ram 32b-amd=38.1,...]
"""
import argparse
import glob
import json
import os

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CLEAN_RECORDINGS = ("heap20", "scatter20")


def load(tag, names):
    out = {}
    for p in sorted(glob.glob(os.path.join(REPO, "logs", f"*.{tag}.vlm.json"))):
        name = os.path.basename(p)[:-len(f".{tag}.vlm.json")]
        if names and name not in names:
            continue
        out[name] = json.load(open(p))
    return out


def pool(sides, clean_only_names=None):
    tp = fp = fn = tn = 0
    rr_hit = rr_n = 0
    fp_clean_rec = n_clean_rec = 0
    frames = secs = 0.0
    mins = []
    for name, s in sides.items():
        sc = s.get("score") or {}
        tp += sc.get("tp", 0); fp += sc.get("fp", 0); fn += sc.get("fn", 0); tn += sc.get("tn", 0)
        a, b = (sc.get("right_reason_recall") or "0/0").split("/")
        rr_hit += int(a); rr_n += int(b)
        if name in CLEAN_RECORDINGS:
            fp_clean_rec += sc.get("fp", 0); n_clean_rec += sc.get("fp", 0) + sc.get("tn", 0)
        frames += s.get("frames", 0)
        secs += (s.get("seconds_per_frame") or 0) * s.get("frames", 0)
        mins.append(s.get("minutes_total") or 0)
    f = lambda x, y: f"{x / y:.2f}" if y else "-"
    return {"recordings": len(sides), "tp": tp, "fp": fp, "fn": fn, "tn": tn, "precision": f(tp, tp + fp),
            "recall": f(tp, tp + fn), "right_reason": f"{rr_hit}/{rr_n}", "fp_rate_clean": f(fp, fp + tn),
            "fp_rate_clean_recordings": f(fp_clean_rec, n_clean_rec), "s_per_frame": f(secs, frames),
            "min_per_recording": f(sum(mins), len(mins)), "frames": int(frames)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tags", nargs="+")
    ap.add_argument("--names", default="")
    ap.add_argument("--ram", default="", help="tag=GB,... resident memory of the server, for the table")
    a = ap.parse_args()
    names = [x for x in a.names.split(",") if x]
    ram = dict(kv.split("=") for kv in a.ram.split(",") if "=" in kv)
    print("| config | recordings | frames | TP | FP | FN | TN | precision | recall | right-reason recall | FP rate, clean picks | FP rate, heap20+scatter20 | s/frame | min/recording | RAM GB |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for tag in a.tags:
        sides = load(tag, names)
        if not sides:
            print(f"| {tag} | pending | | | | | | | | | | | | | |")
            continue
        r = pool(sides)
        print(f"| {tag} | {r['recordings']} | {r['frames']} | {r['tp']} | {r['fp']} | {r['fn']} | {r['tn']} | {r['precision']} | {r['recall']} | "
              f"{r['right_reason']} | {r['fp_rate_clean']} | {r['fp_rate_clean_recordings']} | {r['s_per_frame']} | {r['min_per_recording']} | {ram.get(tag, '?')} |")
    print()
    print("| config | recording | TP/FN | FP/TN | recall by kind | right-reason | clean-pick flags by question |")
    print("|---|---|---|---|---|---|---|")
    for tag in a.tags:
        for name, s in load(tag, names).items():
            sc = s.get("score") or {}
            q = ", ".join(f"{k} {v}" for k, v in (sc.get("clean_flags_by_question") or {}).items() if v)
            rk = ", ".join(f"{k} {v}" for k, v in (sc.get("recall_by_kind") or {}).items())
            print(f"| {tag} | {name} | {sc.get('tp')}/{sc.get('fn')} | {sc.get('fp')}/{sc.get('tn')} | {rk} | {sc.get('right_reason_recall')} | {q or '-'} |")


if __name__ == "__main__":
    main()
