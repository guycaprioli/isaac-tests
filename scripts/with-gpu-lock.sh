#!/bin/bash
# Run one command holding the GPU lock of CLAUDE.md "Working in parallel": claims
# ~/.cell-locks/gpu (mkdir is atomic), waits up to 2 h polling every 2 to 5 s (random jitter, so a loop that re-takes the lock cannot starve a waiter) if someone holds
# it, writes the owner file, releases on exit however the command ends.
# Usage: scripts/with-gpu-lock.sh <owner-name> <command...>
set -u
owner="${1:?owner name}"; shift
lock=~/.cell-locks/gpu
mkdir -p ~/.cell-locks
waited=0
until mkdir "$lock" 2>/dev/null; do
  if [ "$waited" -ge 7200 ]; then echo "with-gpu-lock: gave up after 2 h; held by $(cat $lock/owner 2>/dev/null)" >&2; exit 75; fi
  [ $((waited % 300)) -lt 5 ] && echo "with-gpu-lock: waiting for $lock (held by $(cat $lock/owner 2>/dev/null || echo '?'))" >&2
  nap=$((2 + RANDOM % 4)); sleep "$nap"; waited=$((waited + nap))
done
echo "$owner $(date -Is)" > "$lock/owner"
trap 'rm -rf "$lock"' EXIT INT TERM
"$@"
