#!/bin/bash
# First run on a new droplet: scripts/check.sh, scripts/check.sh --smoke, then one known scenario
# (heap_covered, seed 100, pre-scan on), in tmux; then prints the RESULT lines next to the local rows
# of results/area-11-edge-cases.md. Ctrl-C stops the watching only; the run goes on in tmux.
# Usage: cloud/<lane>/smoke.sh <host>
set -euo pipefail
LANE_DIR="${LANE_DIR:?run this through a lane wrapper (cloud/<lane>/$(basename "$0"))}"
. "$LANE_DIR/common.sh"
host="${1:-}"; need_host "$host"
stamp="$(date +%Y%m%d-%H%M%S)"; log="logs/cloud-smoke-$stamp.log"
tag="@prescan$HOST_TAG"
inner="cd $(quote "$REMOTE_REPO") && mkdir -p logs && export ISAAC_TESTS_MAIN=$(quote "$REMOTE_REPO") HEADLESS=1; { echo '== check.sh'; scripts/check.sh; echo '== check.sh --smoke'; scripts/check.sh --smoke; echo '== scenario heap_covered seed 100 PRESCAN=1'; SEEDS=100 PRESCAN=1 TAG=$tag scripts/scenarios.sh heap_covered; grep -h RESULT logs/scenario-heap_covered$tag-100.log; } 2>&1 | tee $log; echo SMOKE-DONE >> $log"
remote "$host" "tmux new-session -d -s lane-smoke-$stamp $(quote "bash -lc $(quote "$inner")")"
echo "started on $host (tmux lane-smoke-$stamp), log $REMOTE_REPO/$log; following it:"
remote "$host" "for _ in \$(seq 60); do [ -f $REMOTE_REPO/$log ] && break; sleep 1; done; tail -n +1 -f $REMOTE_REPO/$log | sed '/^SMOKE-DONE/q'" || true
echo "== local rows for heap_covered@prescan seed 100 (results/area-11-edge-cases.md), compare A/B on one host only"
grep -HE "heap_(covered|prescan)[^|]*\| *100 " "$REPO_DIR"/results/area-11-edge-cases.md "$REPO_DIR"/results/area-3-view-fusion*.md || echo "(no local heap_covered row at seed 100 in the auto table)"
