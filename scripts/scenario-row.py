#!/usr/bin/env python3
"""Append one row to results/area-11-edge-cases.md for a finished scenario run.

Usage: scripts/scenario-row.py <scenario> <seed> <log file> [exit status]
Reads results/scenarios/<scenario>-<seed>.json (written by scenario-v1.py). A run with AUDIT=1 gets an audit column. If the run left no JSON (killed by
`timeout`, crashed before scoring), the row says so and carries the log's last RESULT or Traceback line.
"""
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
from cell.scenarios import row_text  # noqa: E402

name, seed, log = sys.argv[1], int(sys.argv[2]), sys.argv[3]
status = sys.argv[4] if len(sys.argv) > 4 else "?"
doc = os.path.join(HERE, "results", "area-11-edge-cases.md")
jpath = os.path.join(HERE, "results", "scenarios", f"{name}-{seed}.json")
log_name = os.path.basename(log)
if os.path.exists(jpath):          # scenarios.sh removes the old json before each run, so this one is fresh
    d = json.load(open(jpath))
    row = row_text(d, log_name)
else:
    last = ""
    if os.path.exists(log):
        lines = [l.strip() for l in open(log, errors="replace") if re.search(r"Traceback|Error|RESULT", l)]
        last = lines[-1][:140] if lines else "empty log"
    cause = {"124": "killed by timeout 1500 s", "137": "killed (timeout -k)"}.get(status, f"exit {status}")
    row = f"| {name} | {seed} | - | - | - | - | - | - | - | - | - | - | - | NO RESULT ({cause}): {last.replace('|', '/')} | {log_name} |"
AUDIT_HEADER = ("| scenario | seed | N | picks ok | skipped | unknown | rejected | wrong pad | drops | strays | operator | cycle s | wall min | "
                "failure causes | audit | log |")
audit = d.get("audit") if os.path.exists(jpath) else None
pre = ""
if audit is not None:                # AUDIT=1 runs (issue #52): an audit column before the log; a table with that column starts when needed
    cells = row.rstrip().rstrip("|").rsplit("|", 1)
    row = f"{cells[0]}| {str(audit).replace('|', '/')} |{cells[1]}|"
    headers = [l.strip() for l in open(doc, errors="replace") if l.startswith("| scenario | seed |")]
    if not headers or headers[-1] != AUDIT_HEADER:
        pre = ("\nRows of runs with the post-run auditor on (AUDIT=1, cell/run_audit.py): the audit column is `ok` or the checks that "
               "tripped with their counts; the per-pick flags are in logs/scenario-<name>-<seed>.audit.json.\n\n"
               + AUDIT_HEADER + "\n|" + "---|" * 16 + "\n")
with open(doc, "a") as fh:
    fh.write(pre + row + "\n")
print(row)
