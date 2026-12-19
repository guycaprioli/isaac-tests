#!/bin/bash
# Issue #52 calibration: scenario-v1.py with the post-run auditor on (AUDIT=1), the old 4 mm set-down and the guarded
# one, F/T model and cup contact on as in scripts/force-setdown-runs-v1.sh. Each run under the GPU lock, under an hour.
# Usage: scripts/audit-runs-v1.sh [scenario ...]   (default: tight_stack high40); env SEED (100), TIMEOUT (3300), VARIANTS ("old guard")
set -u
cd "$(dirname "$0")/.."
PY=~/env_isaacsim/bin/python
TIMEOUT="${TIMEOUT:-3300}"
SEED="${SEED:-100}"
[ "$#" -gt 0 ] && LIST="$*" || LIST="tight_stack high40"
for name in $LIST; do
  for v in ${VARIANTS:-old guard}; do
    g=0; [ "$v" = guard ] && g=1
    log="logs/scenario-$name@audit_$v-$SEED.log"
    echo "== $(date -Is) $name $v -> $log"
    SCENARIO="$name" SEED="$SEED" HEADLESS=1 WALL_BUDGET_S=$((TIMEOUT - 240)) FT=1 GUARDED=$g CUP_CONTACT=1 AUDIT=1 TAG="@audit_$v" \
      scripts/with-gpu-lock.sh --wait-max 7200 "issue-52-audit-$name-$v" timeout -k 60 "$TIMEOUT" $PY scenario-v1.py > "$log" 2>&1
    echo "   exit $?; $(grep 'RESULT audit: scenario' "$log" | head -1)"
    sleep 5
  done
done
echo "== done $(date -Is)"
