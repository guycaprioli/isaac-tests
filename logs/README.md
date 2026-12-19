# logs/

Run logs (`name.log`), run output JSON (`name.json`) and nohup output (`.out`) of the
experiment scripts, moved here from the repository root on 2026-12-19 with their names
unchanged and their git history kept (`git log --follow logs/<name>`).

- `results/*.md` and RESULTS.md cite them by bare name in tables and prose, or as
  `logs/<name>` in code spans; both mean the file in this folder.
- New runs: `python name.py 2>&1 | tee logs/name.log | grep -E "RESULT|Error|Traceback"`.
  `scripts/scenarios.sh` and `scripts/demo-batch.sh` write here themselves.
- A script that still writes to the root: run `scripts/tidy-root.sh` before the commit.
- Screenshots and figures are in `../figures/`. Per-run JSON of the scenario table is in
  `results/scenarios/`, the demo clips' JSON in `demo/`.
