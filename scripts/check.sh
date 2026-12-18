#!/bin/bash
# Pre-merge check: the test suites in their venvs, then a dry listing of the headless smoke
# scripts a session can run once it holds the GPU lock (see CLAUDE.md, "Working in parallel").
# Usage: scripts/check.sh            tests only
#        scripts/check.sh --smoke    also run the smoke scripts (claims ~/.cell-locks/gpu)
#        scripts/check.sh --env      quick health check: versions, lock state, GPU memory free;
#                                    no tests, no lock, exits 0
set -u
cd "$(dirname "$0")/.."
if [ "${1:-}" = "--env" ]; then
  echo "== versions"
  echo "   isaacsim      $(cat ~/env_isaacsim/lib/python3.12/site-packages/isaacsim/VERSION 2>/dev/null || echo missing)"
  for v in env_isaacsim env_gputest env_viam env_mujoco; do
    if [ -x ~/$v/bin/python ]; then
      echo "   $v: $(~/$v/bin/python -c "
import sys; parts=['python '+sys.version.split()[0]]
for m in ('torch','numpy','ultralytics','mujoco','viam'):
    try:
        v=getattr(__import__(m),'__version__',None)
        if v: parts.append(m+' '+v)
    except Exception: pass
print(', '.join(parts))" 2>/dev/null)"
    fi
  done
  echo "   nvidia driver $(nvidia-smi --query-gpu=driver_version --format=csv,noheader 2>/dev/null || echo 'nvidia-smi failed')"
  echo "   kernel        $(uname -r); governor $(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor 2>/dev/null) / epp $(cat /sys/devices/system/cpu/cpu0/cpufreq/energy_performance_preference 2>/dev/null)"
  echo "   libxml2 compat $( [ -f ~/opt/libxml2-compat/lib/libxml2.so.2 ] && echo "present (source scripts/isaac-env.sh to use)" || echo "absent (scripts/libxml2-compat-setup.sh)")"
  echo "== locks (~/.cell-locks)"
  for l in gpu controller camera; do
    if [ -d ~/.cell-locks/$l ]; then echo "   $l: HELD by $(cat ~/.cell-locks/$l/owner 2>/dev/null || echo '(no owner file)')"; else echo "   $l: free"; fi
  done
  echo "== GPU"
  nvidia-smi --query-gpu=name,memory.used,memory.total,utilization.gpu,pcie.link.gen.current,pcie.link.width.current,pstate --format=csv,noheader 2>/dev/null \
    | awk -F', ' '{printf "   %s: %s used of %s, util %s, PCIe gen %s x%s, %s\n", $1,$2,$3,$4,$5,$6,$7}'
  echo "   processes on GPU: $(nvidia-smi --query-compute-apps=pid,process_name,used_memory --format=csv,noheader 2>/dev/null | wc -l)"
  echo "== git"
  echo "   $(git rev-parse --abbrev-ref HEAD) $(git rev-parse --short HEAD) $(git status --porcelain | wc -l) changed files"
  exit 0
fi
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
