#!/bin/bash
# Pre-merge check: the test suites in their venvs, then a dry listing of the headless smoke
# scripts a session can run once it holds the GPU lock (see CLAUDE.md, "Working in parallel").
# Usage: scripts/check.sh            tests only
#        scripts/check.sh --smoke    also run the smoke scripts (claims ~/.cell-locks/gpu)
set -u
cd "$(dirname "$0")/.."
fail=0
echo "== tests (Isaac venv)"
~/env_isaacsim/bin/python -m pytest tests -q 2>&1 | tail -3 || fail=1
[ "${PIPESTATUS[0]}" -eq 0 ] || fail=1
if [ -x ~/env_viam/bin/python ]; then
  echo "== tests (Viam venv)"
  ~/env_viam/bin/python -m pytest tests/test_arm_viam.py -q 2>&1 | tail -2
  [ "${PIPESTATUS[0]}" -eq 0 ] || fail=1
fi
SMOKE=("HEADLESS=1 N_PHONES=4 python vision-v1.py" "HEADLESS=1 N_PHONES=4 MAX_PICKS=6 python sort-v4.py" "HEADLESS=1 LAYOUTS=2 DATASET_DIR=dataset-smoke python dataset-v1.py")
echo "== smoke scripts (need the GPU lock; run with --smoke)"
for s in "${SMOKE[@]}"; do echo "   $s"; done
if [ "${1:-}" = "--smoke" ]; then
  until mkdir ~/.cell-locks/gpu 2>/dev/null; do echo "waiting for the GPU lock ($(cat ~/.cell-locks/gpu/owner 2>/dev/null))"; sleep 30; done
  echo "check.sh $(date -Is)" > ~/.cell-locks/gpu/owner
  trap 'rm -rf ~/.cell-locks/gpu' EXIT
  source ~/env_isaacsim/bin/activate
  for s in "${SMOKE[@]}"; do
    echo "== $s"
    if ! eval "$s" 2>&1 | grep -E "RESULT (summary|overhead summary|dataset)|Traceback"; then fail=1; fi
  done
fi
[ $fail -eq 0 ] && echo "CHECK OK" || { echo "CHECK FAILED"; exit 1; }
