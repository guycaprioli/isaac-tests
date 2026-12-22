#!/bin/bash
# Issue #158: the before/after block for the correct-pad rate. high40 and heap_covered, seeds 101 to 103, pre-scan off,
# TIMEOUT 3300 (budget 3180 s), one scenario-seed per GPU-lock hold (each under an hour), run from CHECKOUT (a detached
# worktree of the tree under test, so editing this branch cannot leak into a running block).
# Writes logs/scenario-<name><TAG>-<seed>.log and results/scenarios/<name><TAG>-<seed>.json inside CHECKOUT, then copies
# both into this checkout. It does not append rows to results/area-11-edge-cases.md (scripts/scenarios.sh does).
#
# Usage: CHECKOUT=/path/to/detached/tree TAG=@c158-before@te277e97-3300 scripts/correct-rate-158-v1.sh [scenario ...]
# Env:   SEEDS (default "101 102 103"), TIMEOUT (3300), anything scenario-v1.py reads (TOPNESS=0, ...).
set -u
HERE="$(cd "$(dirname "$0")/.." && pwd)"
CHECKOUT="${CHECKOUT:-$HERE}"
TAG="${TAG:?set TAG, e.g. @c158-before@t<sha>-3300}"
SEEDS="${SEEDS:-101 102 103}"
TIMEOUT="${TIMEOUT:-3300}"
PY=~/env_isaacsim/bin/python
[ "$#" -gt 0 ] && LIST="$*" || LIST="high40 heap_covered"
cd "$CHECKOUT"
mkdir -p results/scenarios logs "$HERE/logs" "$HERE/results/scenarios"
echo "== block $TAG on $(git rev-parse --short HEAD) in $CHECKOUT, $(date -Is)"
for name in $LIST; do
  for seed in $SEEDS; do
    log="logs/scenario-$name$TAG-$seed.log"
    echo "== $(date -Is) $name seed $seed -> $log"
    rm -f "results/scenarios/$name$TAG-$seed.json"
    SCENARIO="$name" SEED="$seed" HEADLESS=1 PRESCAN=0 WALL_BUDGET_S=$((TIMEOUT - 120)) TAG="$TAG" \
      "$HERE/scripts/with-gpu-lock.sh" "c158-$name$TAG-$seed" timeout -k 60 "$TIMEOUT" $PY scenario-v1.py 2>&1 \
      | tee "$log" | grep -E "RESULT scenario:|Traceback|Error"
    echo "   exit ${PIPESTATUS[0]}"
    if [ "$CHECKOUT" != "$HERE" ]; then
      cp -f "$log" "$HERE/logs/"
      cp -f "results/scenarios/$name$TAG-$seed.json" "$HERE/results/scenarios/" 2>/dev/null || echo "   no JSON for $name $seed"
    fi
    sleep 5                              # the lock is free for a moment: other holders get a turn
  done
done
echo "== block $TAG done $(date -Is)"
