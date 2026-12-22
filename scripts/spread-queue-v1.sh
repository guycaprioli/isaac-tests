#!/bin/bash
# Run-to-run spread study (owner question 2026-12-21 evening, standing overnight rule): the same scene, seed and tree
# repeated, so every comparison table gets a measured spread. Waits until START (UTC) so the #167/#168 runs finish first,
# then heap_covered seeds 101 102 103, three repeats each, TIMEOUT=3300, on the detached tree 20c46bd.
# Tags @spread-r<n>@t20c46bd-3300; rows into this worktree's results/area-11-edge-cases.md (ported to the branch by hand).
set -u
cd "$(dirname "$0")/.."
START="${START:-23:00}"
target=$(date -u -d "today $START" +%s)
[ "$(date -u +%s)" -lt "$target" ] || target=$(( target + 86400 ))
echo "== spread queue waits until $(date -u -d @$target -Is) (tree $(git rev-parse --short HEAD))"
while [ "$(date -u +%s)" -lt "$target" ]; do sleep 30; done
echo "== spread queue starts $(date -Is)"
for r in 1 2 3; do
  TAG="@spread-r$r@t20c46bd-3300" TIMEOUT=3300 SEEDS="101 102 103" scripts/scenarios.sh heap_covered
done
echo "== spread queue done $(date -Is)"
