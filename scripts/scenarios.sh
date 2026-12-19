#!/bin/bash
# Run edge-case scenarios one after another, each under the GPU lock, and append a row per run to
# results/area-11-edge-cases.md. A failed or timed-out run is logged and the next one starts.
#
# Usage: scripts/scenarios.sh [scenario ...]        default: every scenario in cell/scenarios.py ORDER
# Env:   SEEDS="100 101"   seeds per scenario (default 100)
#        TIMEOUT=1500      seconds per run (default 1500); the script stops its loop at TIMEOUT-120 and still writes the row
#        N_PHONES, DROP_RATE, CLASSIFIER, ...  passed through to scenario-v1.py
# Needs: ~/env_isaacsim, the GPU (nothing else on it), scripts/with-gpu-lock.sh. Run it from the checkout it belongs to.
# Does not source scripts/isaac-env.sh: its ICU 74 on LD_LIBRARY_PATH breaks the physx and pxr plugins (exit 127 on every run, 2026-12-19).
set -u
cd "$(dirname "$0")/.."
PY=~/env_isaacsim/bin/python         # the interpreter itself, as demo-batch.sh does: no activate script
TIMEOUT="${TIMEOUT:-1500}"
SEEDS="${SEEDS:-100}"
ORDER=$($PY - <<'PY'
import sys; sys.path.insert(0, ".")
from cell.scenarios import ORDER
print(" ".join(ORDER))
PY
)
[ "$#" -gt 0 ] && LIST="$*" || LIST="$ORDER"
DOC=results/area-11-edge-cases.md
[ -f "$DOC" ] || { echo "missing $DOC (it holds the table the rows go into)" >&2; exit 1; }
mkdir -p results/scenarios logs
for name in $LIST; do
  for seed in $SEEDS; do
    TAG="${TAG:-}"; log="logs/scenario-$name$TAG-$seed.log"
    echo "== $(date -Is) $name seed $seed -> $log"
    rm -f "results/scenarios/$name$TAG-$seed.json"
    SCENARIO="$name" SEED="$seed" HEADLESS=1 WALL_BUDGET_S=$((TIMEOUT - 120)) \
      TAG="$TAG" scripts/with-gpu-lock.sh "scenario-$name$TAG-$seed" timeout -k 60 "$TIMEOUT" $PY scenario-v1.py 2>&1 | tee "$log" | grep -E "RESULT scenario|Traceback|Error"
    status=${PIPESTATUS[0]}
    $PY scripts/scenario-row.py "$name$TAG" "$seed" "$log" "$status" || echo "could not write the row for $name $seed"
    sleep 5                              # the lock is free for a moment: other holders get a turn
  done
done
echo "== done $(date -Is)"
