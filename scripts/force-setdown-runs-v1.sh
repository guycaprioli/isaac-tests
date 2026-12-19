#!/bin/bash
# Area 4, force set-down: scenario-v1.py old path vs the guarded backstop, each run under the GPU lock.
# Usage: scripts/force-setdown-runs-v1.sh [scenario ...]   (default: tight_stack high40), SEED (100), TIMEOUT (3300 s)
# Both variants run with the F/T model on (FT=1, read in both) and the cup's compliant collider (CUP_CONTACT=1).
set -u
cd "$(dirname "$0")/.."
PY=~/env_isaacsim/bin/python
TIMEOUT="${TIMEOUT:-3300}"
SEED="${SEED:-100}"
if [ -z "${NO_CHECK:-}" ]; then
  echo "== $(date -Is) force-sensor-v1.py"
  HEADLESS=1 scripts/with-gpu-lock.sh --wait-max 7200 force-setdown-check timeout 1200 $PY force-sensor-v1.py > logs/force-sensor-v1.log 2>&1
  grep -E "^RESULT (block|static|held|free)" logs/force-sensor-v1.log
fi
[ "$#" -gt 0 ] && LIST="$*" || LIST="tight_stack high40"
for name in $LIST; do
  for v in guard old; do
    g=0; [ "$v" = guard ] && g=1
    log="logs/scenario-$name@ft_$v-$SEED.log"
    echo "== $(date -Is) $name $v -> $log"
    SCENARIO="$name" SEED="$SEED" HEADLESS=1 WALL_BUDGET_S=$((TIMEOUT - 240)) FT=1 GUARDED=$g CUP_CONTACT=1 TAG="@ft_$v" \
      scripts/with-gpu-lock.sh --wait-max 7200 "force-setdown-$name-$v" timeout -k 60 "$TIMEOUT" $PY scenario-v1.py > "$log" 2>&1
    echo "   exit $? $(grep -c 'RESULT   guard' "$log") guard lines; $(grep 'RESULT scenario' "$log" | head -1)"
    sleep 5
  done
done
echo "== done $(date -Is)"
