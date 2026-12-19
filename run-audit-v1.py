"""Issue #52: the post-run auditor on a finished run's log (no GPU, no sim): the checks a log carries.

python run-audit-v1.py logs/scenario-tight_stack@ft_old-100.log|logs/<run>.audit-records.json [more] [--marks demo/phone-sort-high40.json]
    [--sidecar] [--issues] [--dry-run]
Prints the `RESULT audit:` block per log. --sidecar writes logs/<run>.audit.json, --issues files one deduplicated
GitHub issue per flagged run (labelled run-audit), --dry-run shows the issue instead. The geometry checks
(penetration, neighbour shift, topples) and the owner force checks (pick press, grip load, release impact) need the
sim recorder (AUDIT=1 on scenario-v1.py or demo-record-v1.py); from a log they say "no data".
"""
import os
import sys

from cell import run_audit as RA

args = sys.argv[1:]
marks_path = None
if "--marks" in args:
    i = args.index("--marks")
    marks_path = args[i + 1]
    del args[i:i + 2]
flags = {a for a in args if a.startswith("--")}
logs = [a for a in args if not a.startswith("--")]
for path in logs:
    if path.endswith(".audit-records.json"):          # a sim run's saved records: the full audit again, e.g. with new thresholds
        state, recs = RA.load_records(path)
    else:
        state, recs = RA.state_from_log(path), RA.records_from_log(path)
    if marks_path:
        state.marks, state.video_fps = RA.load_marks(marks_path)
    rep = RA.audit_run(state, recs)
    for line in rep.result_lines():
        print(line, flush=True)
    if "--sidecar" in flags:
        out = os.path.join(os.path.dirname(os.path.abspath(path)), f"{state.run}.audit.json")
        print(f"RESULT audit sidecar: {rep.write_sidecar(out)}", flush=True)
    if "--issues" in flags or "--dry-run" in flags:
        RA.open_issues(rep, dry_run="--dry-run" in flags)
