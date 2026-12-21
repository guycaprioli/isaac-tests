#!/bin/bash
# Start a scenario list on the droplet in a detached tmux session (survives SSH disconnects).
# scripts/scenarios.sh takes the droplet's own GPU lock (scripts/with-gpu-lock.sh, ~/.cell-locks
# on that host) for every run, sets HEADLESS=1 itself, and writes one row per run.
# Every row and file name carries the host: TAG gets HOST_TAG (default @do-tor1) appended.
# Usage: cloud/<lane>/run-queue.sh <host> <scenario ...>                 scripts/scenarios.sh on the droplet
#        cloud/<lane>/run-queue.sh <host> --cmd <command ...>            any command, under with-gpu-lock.sh
# Env passed through when set: SEEDS TIMEOUT TAG PRESCAN N_PHONES DROP_RATE SEAL_FAIL_RATE CLASSIFIER
#        DETECTOR DETECTOR_DEVICE CONF THRESHOLD VIEW TOPNESS STATION WALL_BUDGET_S FT GUARDED CUP_CONTACT CLEANUP_DROP_RATE OVERHEAD_CAMERA_MODEL
set -euo pipefail
LANE_DIR="${LANE_DIR:?run this through a lane wrapper (cloud/<lane>/$(basename "$0"))}"
. "$LANE_DIR/common.sh"
host="${1:-}"; need_host "$host"; shift
[ $# -gt 0 ] || { echo "give scenario names, or --cmd <command>" >&2; exit 2; }
stamp="$(date +%Y%m%d-%H%M%S)"; sess="lane-$stamp"; log="logs/cloud-queue-$stamp.log"
# scenario-v1.py sets TAG=@prescan by itself when PRESCAN=1 and TAG is empty; an explicit TAG replaces
# that default, so keep @prescan in front of the host suffix.
tag="${TAG:-}"; [ -z "$tag" ] && [ "${PRESCAN:-}" = "1" ] && tag="@prescan"
envs="HEADLESS=1 ISAAC_TESTS_MAIN=$(quote "$REMOTE_REPO") TAG=$(quote "$tag$HOST_TAG")"
envs+=" PATH=/home/$LANE_USER/env_isaacsim/bin:\$PATH"   # a bare `python` in --cmd is the Isaac venv one, as after activate
for v in SEEDS TIMEOUT PRESCAN N_PHONES DROP_RATE SEAL_FAIL_RATE CLASSIFIER DETECTOR DETECTOR_DEVICE CONF THRESHOLD VIEW TOPNESS STATION WALL_BUDGET_S FT GUARDED CUP_CONTACT CLEANUP_DROP_RATE OVERHEAD_CAMERA_MODEL; do
  [ -n "${!v:-}" ] && envs+=" $v=$(quote "${!v}")"
done
if [ "$1" = "--cmd" ]; then
  shift; job="scripts/with-gpu-lock.sh lane-$stamp $(quote "$@")"
else
  job="scripts/scenarios.sh $(quote "$@")"
fi
inner="cd $(quote "$REMOTE_REPO") && mkdir -p logs && env $envs $job 2>&1 | tee $log; echo \"== queue exit \${PIPESTATUS[0]} \$(date -Is)\" | tee -a $log"
echo "on $host: $inner"
remote "$host" "command -v tmux >/dev/null || { echo 'tmux missing on the droplet'; exit 1; }; tmux new-session -d -s $sess $(quote "bash -lc $(quote "$inner")")"
echo "started tmux session $sess on $host; log $REMOTE_REPO/$log"
echo "  watch:  ssh -t $LANE_USER@$host tmux attach -t $sess     (detach with Ctrl-b d)"
echo "  tail:   ssh $LANE_USER@$host tail -f $REMOTE_REPO/$log"
echo "  fetch:  cloud/<lane>/fetch.sh $host"
