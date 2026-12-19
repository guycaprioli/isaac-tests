#!/bin/bash
# Set a lane VM up for headless scenario runs: (optionally) the NVIDIA driver, Isaac venv (isaacsim 6.2.0.0,
# pinned to the local freeze), detector venv (ultralytics), EULA, a warm-up start, and the UFACTORY
# controller container. Run sync.sh first, so the repo (lock scripts, cell/) is on the VM. No Viam parts.
# Usage: cloud/<lane>/bootstrap.sh <host> [--accept-eula] [--install-docker] [--skip-warmup] [--driver N | --no-driver]
#   --accept-eula     the OWNER accepts the NVIDIA Omniverse License Agreement for this VM
#   --install-docker  apt-get install docker.io on the VM if the image has no Docker
#   --driver N        ensure NVIDIA driver >= N (installs from NVIDIA's CUDA apt repo, reboots once, this script
#                     waits for SSH and carries on); a lane can make it the default (hs-lane: --driver 580)
# Takes roughly 20-40 min (the local venvs are 26 GB + 7 GB installed, then the first kit start); see the lane README.
set -euo pipefail
LANE_DIR="${LANE_DIR:?run this through a lane wrapper (cloud/<lane>/$(basename "$0"))}"
. "$LANE_DIR/common.sh"
host="${1:-}"; need_host "$host"; shift
mkdir -p "$LANE_DIR/logs"
args=("$@")
# Lane defaults (BOOTSTRAP_DEFAULT_ARGS from common.sh) apply unless the caller already chose.
case " ${BOOTSTRAP_DEFAULT_ARGS:-} " in *" --driver "*)
  case " $* " in *" --driver "*|*" --no-driver "*) ;; *) args+=(--driver "$(echo "$BOOTSTRAP_DEFAULT_ARGS" | sed -E 's/.*--driver +([0-9]+).*/\1/')") ;; esac ;; esac
case " ${BOOTSTRAP_DEFAULT_ARGS:-} " in *" --install-docker "*)
  case " $* " in *" --install-docker "*) ;; *) args+=(--install-docker) ;; esac ;; esac
log="$LANE_DIR/logs/bootstrap-$host.log"; : > "$log"
remote "$host" 'mkdir -p ~/lane; test -f ~/.lane-cloud-init-done || echo "warning: cloud-init marker missing"' 2>&1 | tee -a "$log"
scp "${SSH_OPTS[@]}" -q "$COMMON_DIR/bootstrap-remote-v1.sh" "$COMMON_DIR/requirements-isaacsim-v1.txt" \
  "$COMMON_DIR/requirements-gputest-v1.txt" "$LANE_USER@$host:lane/"
# Exit status 75 from the remote script = it installed a driver and scheduled ONE reboot: wait, rerun (it is idempotent).
for attempt in 1 2 3; do
  set +e
  remote "$host" "UF_IMAGE=$(quote "$UF_IMAGE") REMOTE_REPO=$(quote "$REMOTE_REPO") bash ~/lane/bootstrap-remote-v1.sh $(quote "${args[@]}")" \
    2>&1 | tee -a "$log"
  rc="${PIPESTATUS[0]}"; set -e
  [ "$rc" -eq 75 ] || exit "$rc"
  echo "== driver installed, VM is rebooting (attempt $attempt); waiting for SSH" | tee -a "$log"
  sleep 20
  for _ in $(seq 1 60); do remote "$host" true 2>/dev/null && break; sleep 10; done
  remote "$host" true 2>/dev/null || { echo "VM did not come back within 10 min" | tee -a "$log" >&2; exit 1; }
done
echo "still asking for a reboot after 3 rounds; see $log" >&2; exit 1
