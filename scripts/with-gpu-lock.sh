#!/bin/bash
# Run one command holding the GPU lock of CLAUDE.md "Working in parallel": claims
# ~/.cell-locks/gpu (mkdir is atomic), waits up to 2 h polling every 30 s if someone holds
# it, writes the owner file, releases on exit however the command ends.
# Usage: scripts/with-gpu-lock.sh <owner-name> <command...>
set -u
owner="${1:?owner name}"; shift
lock=~/.cell-locks/gpu
mkdir -p ~/.cell-locks
waited=0
until mkdir "$lock" 2>/dev/null; do
  if [ "$waited" -ge 7200 ]; then echo "with-gpu-lock: gave up after 2 h; held by $(cat $lock/owner 2>/dev/null)" >&2; exit 75; fi
  [ $((waited % 300)) -eq 0 ] && echo "with-gpu-lock: waiting for $lock (held by $(cat $lock/owner 2>/dev/null || echo '?'))" >&2
  sleep 30; waited=$((waited + 30))
done
echo "$owner $(date -Is)" > "$lock/owner"
trap 'rm -rf "$lock"' EXIT INT TERM
"$@"
