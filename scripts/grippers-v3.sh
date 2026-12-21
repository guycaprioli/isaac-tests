#!/bin/bash
# Issue #167 (tool-v3): scenario-v1.py runs per tool, each under the GPU lock and under an hour.
# Usage: scripts/grippers-v3.sh scene:seed:tool[:mount[:body]] ...  e.g. high40:100:cup30 high40:100:fingers:y high40:100:bio:y:hidden
# mount: x (the D405 as built), y (across the tool x), pad (over an off-axis TCP), standback (the real stand behind the BIO body); body: shown (default) or hidden (a jaw tool's palm hidden from the cameras)
# RUN_FROM: the checkout the runs execute in (default: this one). A detached worktree at a commit keeps later edits here
# out of queued runs; logs (logs/scenario-<base>.log) and results (results/scenarios/<base>*) land in this checkout.
set -u
HERE="$(cd "$(dirname "$0")/.." && pwd)"
RUN_FROM="${RUN_FROM:-$HERE}"
PY=~/env_isaacsim/bin/python
TIMEOUT="${TIMEOUT:-3500}"
mkdir -p "$HERE/logs" "$HERE/results/scenarios"
for spec in "$@"; do
  IFS=: read -r scene seed tool mount body <<<"$spec"
  mount="${mount:-x}"; body="${body:-shown}"
  tag="@tool-$tool"; [ "$mount" != x ] && tag="$tag@cam$mount"; [ "$body" = hidden ] && tag="$tag@bodyhidden"; tag="$tag@v3"
  base="$scene$tag-$seed"
  log="$HERE/logs/scenario-$base.log"
  echo "== $(date -Is) $base (from $(git -C "$RUN_FROM" rev-parse --short HEAD)) -> $log"
  rm -f "$RUN_FROM/results/scenarios/$base.json"
  (cd "$RUN_FROM" && SCENARIO="$scene" SEED="$seed" TOOL="$tool" WRIST_MOUNT="$mount" TOOL_BODY="$body" HEADLESS=1 WALL_BUDGET_S=3300 \
     "$HERE/scripts/with-gpu-lock.sh" --wait-max 21600 "issue-167-$base" timeout -k 60 "$TIMEOUT" $PY scenario-v1.py) 2>&1 \
     | tee "$log" | grep -E "RESULT (scenario|tool-v3|summary)|Traceback|Error"
  echo "== $(date -Is) $base exit ${PIPESTATUS[0]}"
  if [ "$RUN_FROM" != "$HERE" ]; then
    cp -f "$RUN_FROM/results/scenarios/$base"* "$HERE/results/scenarios/" 2>/dev/null || echo "no result files for $base"
  fi
  sleep 5                                  # the lock is free for a moment: other holders get a turn
done
echo "== done $(date -Is)"
