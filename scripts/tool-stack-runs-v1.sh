#!/bin/bash
# Issue #168 step 4: the GPU runs, legacy stack against the camera stand, each block under its own GPU lock
# (scripts/with-gpu-lock.sh, under an hour each). Logs in logs/, figures in figures/, scenario rows in
# results/scenarios/ (the stand rows tagged @stand). Usage: scripts/tool-stack-runs-v1.sh [short|clutter|high40|all|diag]
set -u
cd "$(dirname "$0")/.."
source ~/env_isaacsim/bin/activate
export HEADLESS=1
what=${1:-all}
lock() { scripts/with-gpu-lock.sh --wait-max 21600 "issue-168-$1" bash -c "$2"; }

if [ "$what" = short ] || [ "$what" = all ]; then
  lock short '
    for st in legacy stand; do
      for tool in cup30 vacuum5; do
        STACK=$st TOOL=$tool timeout 900 python wrist-view-v1.py 2>&1 | tee logs/wrist-view-v1-$st-$tool.log | grep -E "RESULT|Error|Traceback"
      done
      STACK=$st timeout 900 python clearance-v2.py 2>&1 | tee logs/clearance-v2-$st.log | grep -E "RESULT|Error|Traceback"
    done'
  grep -q "RESULT done" logs/wrist-view-v1-stand-cup30.log || { echo "wrist-view stand failed: not starting the scenarios"; exit 1; }
fi
for scn in clutter high40; do
  if [ "$what" = "$scn" ] || [ "$what" = all ]; then
    lock "$scn" "
      SCENARIO=$scn SEED=100 STACK=legacy timeout 1700 python scenario-v1.py 2>&1 | tee logs/scenario-v1-$scn-100-legacy.log | grep -E 'RESULT scenario|RESULT tool stack|Error|Traceback'
      SCENARIO=$scn SEED=100 STACK=stand TAG=@stand timeout 1700 python scenario-v1.py 2>&1 | tee logs/scenario-v1-$scn-100-stand.log | grep -E 'RESULT scenario|RESULT tool stack|Error|Traceback'"
  fi
done
# The -913 analysis (results/area-3-tool-stack.md section 4): clutter seed 100 again on both stacks (is the fault
# reproducible?), then the stand with massless colliders (contact without load) and with no colliders (neither).
if [ "$what" = diag ]; then
  lock diag "
    SCENARIO=clutter SEED=100 STACK=legacy TAG=@legacy-r2 timeout 1700 python scenario-v1.py 2>&1 | tee logs/scenario-v1-clutter-100-legacy-r2.log | grep -E 'RESULT scenario|RESULT tool stack|Error|Traceback'
    for ph in collide massless visual; do
      SCENARIO=clutter SEED=100 STACK=stand STAND_PHYSICS=\$ph TAG=@stand-\$ph timeout 1700 python scenario-v1.py 2>&1 | tee logs/scenario-v1-clutter-100-stand-\$ph.log | grep -E 'RESULT scenario|RESULT tool stack|Error|Traceback'
    done"
fi
