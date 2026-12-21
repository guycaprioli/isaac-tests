"""Issue #167: the tool x scene tables from results/scenarios/<scene>@tool-<tool>[@cam<m>]@v3-<seed>.json (scenario-v1.py
with TOOL=). No simulator. Usage: python grippers-v3-table.py [scene ...]; prints markdown.

Columns: placed (by truth, on a pad), good picks (attempted picks that ended ok), rejected (to the reject area), operator
items (the loop's list), drops (in the carry), mean cycle of the good picks; then per condition ok / attempted; then the
jaw figures: pre-check refusals (by kind) over tries, unseen pad slots, width source, the wrist and overhead width error
against the truth (mean +- sd), the close reads (ok / extra / narrow / nothing), blocked descends, picks whose descent
moved a neighbour more than 5 mm (and how many phones), picks that moved one after the descent (the close, the lift, up
to the next try), the target pushed over 5 mm by the descent."""
import glob
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PAT = re.compile(r"^(?P<scene>[a-z0-9_]+)@tool-(?P<tool>[a-z0-9_]+)(?:@cam(?P<cam>[a-z]+))?(?P<hid>@bodyhidden)?@v3-(?P<seed>\d+)\.json$")
TOOL_ORDER = ["cup30", "fingers", "bio", "bio_l", "vacuum5"]
COND = ["flat", "tilted", "stacked", "edge_touch"]


def load(scenes=None):
    rows = []
    for f in sorted(glob.glob(os.path.join(HERE, "results", "scenarios", "*@v3-*.json"))):
        m = PAT.match(os.path.basename(f))
        if not m or (scenes and m["scene"] not in scenes):
            continue
        d = json.load(open(f))
        d["_file"], d["_scene"], d["_tool"], d["_cam"], d["_seed"] = os.path.basename(f), m["scene"], m["tool"], (m["cam"] or "x") + (", body hidden" if m["hid"] else ""), int(m["seed"])
        rows.append(d)
    rows.sort(key=lambda d: (d["_scene"], d["_seed"], TOOL_ORDER.index(d["_tool"]) if d["_tool"] in TOOL_ORDER else 9, d["_cam"]))
    return rows


def fmt_err(e):
    return "-" if not e else f"{e['mean']:+.1f} +- {e['sd']:.1f} (n {e['n']})"


def main(scenes):
    rows = load(scenes)
    if not rows:
        print("no @v3 result files")
        return
    print("| scene, seed | tool (camera) | placed / phones | good picks / attempted | rejected | operator items | drops | cycle s | "
          + " | ".join(COND) + " | wall min | file |")
    print("|---" * (10 + len(COND)) + "|")
    for d in rows:
        s, v, lr = d.get("summary") or {}, d.get("tool_v3") or {}, d.get("loop_report") or {}
        bc = v.get("by_condition") or {}
        conds = [f"{bc[c]['ok']}/{bc[c]['attempted']}" if c in bc else "-" for c in COND]
        rej = sum(1 for r in d.get("records", []) if r.get("verdict") == "rejected")
        print(f"| {d['_scene']} {d['_seed']} | {d['_tool']} ({d['_cam']}) | {s.get('placed', '?')} / {d.get('n_phones')} | "
              f"{v.get('ok', '?')} / {v.get('attempted', '?')} | {rej} | {len(lr.get('operator_items') or [])} | {v.get('drops', '?')} | "
              f"{v.get('cycle_s_ok', '?')} | " + " | ".join(conds) + f" | {d.get('wall_min', 0):.1f} | {d['_file']} |"
              + (f" CUT SHORT {d['cut_short']}" if d.get("cut_short") else "") + (f" EXCEPTION {d['exception']}" if d.get("exception") else ""))
    print()
    print("| scene, seed | tool (camera) | tries | refusals (kind) | refusal rate | unseen slots / pre-checks | width source | wrist width err mm | "
          "overhead width err mm | close reads | blocked descends | descent moved a neighbour (phones) | moved after (phones) | target pushed > 5 mm |")
    print("|---" * 14 + "|")
    for d in rows:
        v = d.get("tool_v3") or {}
        if not v:
            print(f"| {d['_scene']} {d['_seed']} | {d['_tool']} ({d['_cam']}) | no tool_v3 block |")
            continue
        refs = v.get("refusals") or {}
        nref = sum(refs.values())
        rate = f"{100.0 * nref / v['tries']:.0f} %" if v.get("tries") else "-"
        we = v.get("width_err_mm") or {}
        # closes on nothing from every read (the summary's code count misses a first close that the lower retry made good)
        reads = [x for r in d.get("records", []) for x in ((r.get("jaw") or {}).get("reads_mm") or [])]
        nothing = sum(1 for x in reads if x <= 20.0)
        print(f"| {d['_scene']} {d['_seed']} | {d['_tool']} ({d['_cam']}) | {v.get('tries')} | {nref} {refs or ''} | {rate} | "
              f"{v.get('unseen_sides')} / {v.get('prechecks')} | {v.get('width_source') or '-'} | {fmt_err(we.get('wrist'))} | {fmt_err(we.get('overhead'))} | "
              f"{v.get('read_checks') or '-'}; closes {len(reads)}, on nothing {nothing} | {v.get('blocked_descends')} | {v.get('descent_fouls')} ({v.get('descent_moved_phones')}) | "
              f"{v.get('after_fouls')} ({v.get('after_moved_phones')}) | {v.get('target_pushed_over_5mm')} |")


if __name__ == "__main__":
    main(sys.argv[1:])
