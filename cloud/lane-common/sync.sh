#!/bin/bash
# Copy the repo from this machine to the droplet over SSH (the repo has no remote; none is created).
# Leaves out worktrees, datasets, videos, logs, top-level PNGs and view-fusion .npz (rsync-excludes-v1.txt);
# keeps .git (scenario rows record the commit), assets/ and data/ (the phone textures and catalogue
# models the scene loads from disk), and runs/ with the detector and classifier weights.
# Usage: cloud/<lane>/sync.sh <host> [-n]     -n: rsync dry run (lists, copies nothing)
set -euo pipefail
LANE_DIR="${LANE_DIR:?run this through a lane wrapper (cloud/<lane>/$(basename "$0"))}"
. "$LANE_DIR/common.sh"
host="${1:-}"; need_host "$host"; shift
extra=(); [ "${1:-}" = "-n" ] && extra=(--dry-run)
for w in runs/phone-detector-v2/weights/best.pt runs/classify-v2; do
  [ -e "$REPO_DIR/$w" ] || { echo "missing $REPO_DIR/$w (the scenarios need it)" >&2; exit 1; }
done
runs_mb=$(du -sm --exclude='*.npz' "$REPO_DIR/runs" | cut -f1)
echo "runs/ is $runs_mb MB without .npz"
if [ "$runs_mb" -gt 500 ]; then
  echo "runs/ is over 500 MB: syncing only runs/phone-detector-v2 and runs/classify-v2"
  extra+=(--include=/runs/ --include=/runs/phone-detector-v2/*** --include=/runs/classify-v2/*** --exclude='/runs/*')
fi
rsync -az --human-readable --info=stats1 --exclude-from="$COMMON_DIR/rsync-excludes-v1.txt" "${extra[@]}" \
  -e "ssh $(quote "${SSH_OPTS[@]}")" --rsync-path="mkdir -p $(quote "$REMOTE_REPO") && rsync" \
  "$REPO_DIR/" "$LANE_USER@$host:$REMOTE_REPO/"
echo "synced $(git -C "$REPO_DIR" rev-parse --abbrev-ref HEAD) $(git -C "$REPO_DIR" rev-parse --short HEAD) (plus uncommitted files) to $host:$REMOTE_REPO"
