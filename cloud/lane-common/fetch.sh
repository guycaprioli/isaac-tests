#!/bin/bash
# Bring the droplet's results back without overwriting local files that are newer (rsync --update).
# Per-run files come straight into the repo (their names carry the host tag): results/scenarios/*.json,
# logs/ (run logs and run json; the root *.log files too, for runs that started before the tidy), demo/*.json, demo/*.mp4, runs/*.json. The results/*.md tables are NOT merged:
# both hosts append rows to the same files, so the droplet's copies land in
# cloud/<lane>/fetched/<host>/results/ and the rows that are new there are printed for pasting.
# Usage: cloud/<lane>/fetch.sh <host> [-n]
set -euo pipefail
LANE_DIR="${LANE_DIR:?run this through a lane wrapper (cloud/<lane>/$(basename "$0"))}"
. "$LANE_DIR/common.sh"
host="${1:-}"; need_host "$host"; shift
dry=(); [ "${1:-}" = "-n" ] && dry=(--dry-run)
R="$LANE_USER@$host:$REMOTE_REPO"
rs=(rsync -az --update --human-readable --info=name1 "${dry[@]}" -e "ssh $(quote "${SSH_OPTS[@]}")")
"${rs[@]}" --include='*.json' --exclude='*' "$R/results/scenarios/" "$REPO_DIR/results/scenarios/"
mkdir -p "$REPO_DIR/logs"
"${rs[@]}" --include='*.log' --include='*.json' --exclude='*' "$R/logs/" "$REPO_DIR/logs/" || echo "(no logs/ on the remote yet)"
"${rs[@]}" --include='*.log' --exclude='*' "$R/" "$REPO_DIR/logs/"   # logs a droplet wrote at its root before the tidy land in logs/
"${rs[@]}" --include='*.json' --include='*.mp4' --exclude='*' "$R/demo/" "$REPO_DIR/demo/"
"${rs[@]}" --include='*.json' --exclude='*' "$R/runs/" "$REPO_DIR/runs/"
F="$LANE_DIR/fetched/$host/results"; mkdir -p "$F"
"${rs[@]}" --include='*.md' --exclude='*' "$R/results/" "$F/"
echo "== rows in the droplet's tables that are not in the local ones (paste them, they name the host)"
for f in "$F"/*.md; do
  [ -f "$f" ] || continue
  new="$(grep -Fxv -f "$REPO_DIR/results/$(basename "$f")" "$f" 2>/dev/null | grep '^|' || true)"
  [ -z "$new" ] || { echo "-- results/$(basename "$f")"; echo "$new"; }
done
