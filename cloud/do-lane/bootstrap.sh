#!/bin/bash
# Set the droplet up for headless scenario runs: Isaac venv (isaacsim 6.2.0.0, pinned to the local
# freeze), detector venv (ultralytics), EULA, a warm-up start, and the UFACTORY controller container.
# Run sync.sh first, so the repo (lock scripts, cell/) is on the droplet. No Viam parts.
# Usage: cloud/do-lane/bootstrap.sh <host> [--accept-eula] [--install-docker] [--skip-warmup]
#   --accept-eula     the OWNER accepts the NVIDIA Omniverse License Agreement for this droplet
#   --install-docker  apt-get install docker.io on the droplet if the image has no Docker
# Takes roughly 20-40 min (the local venvs are 26 GB + 7 GB installed, then the first kit start); see README.
set -euo pipefail
. "$(dirname "$(readlink -f "$0")")/common.sh"
host="${1:-}"; need_host "$host"; shift
mkdir -p "$LANE_DIR/logs"
remote "$host" 'mkdir -p ~/lane; test -f ~/.lane-cloud-init-done || echo "warning: cloud-init marker missing"'
scp "${SSH_OPTS[@]}" -q "$LANE_DIR/bootstrap-remote-v1.sh" "$LANE_DIR/requirements-isaacsim-v1.txt" \
  "$LANE_DIR/requirements-gputest-v1.txt" "$LANE_USER@$host:lane/"
remote "$host" "UF_IMAGE=$(quote "$UF_IMAGE") REMOTE_REPO=$(quote "$REMOTE_REPO") bash ~/lane/bootstrap-remote-v1.sh $(quote "$@")" \
  2>&1 | tee "$LANE_DIR/logs/bootstrap-$host.log"
