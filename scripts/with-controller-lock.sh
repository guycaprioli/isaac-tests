#!/bin/bash
# Run one command holding the controller lock (the UFACTORY Docker controller plus viam-server:
# anything that moves the arm, restarts viam-server or changes its config): claims
# ~/.cell-locks/controller (mkdir is atomic), waits up to 2 h polling every 30 s if someone holds
# it, writes the owner file, releases on exit however the command ends. The same shape as
# with-gpu-lock.sh. A run that also needs Isaac nests with-gpu-lock.sh inside it.
# Usage: scripts/with-controller-lock.sh <owner-name> <command...>
set -u
owner="${1:?owner name}"; shift
lock=~/.cell-locks/controller
mkdir -p ~/.cell-locks
waited=0
until mkdir "$lock" 2>/dev/null; do
  if [ "$waited" -ge 7200 ]; then echo "with-controller-lock: gave up after 2 h; held by $(cat $lock/owner 2>/dev/null)" >&2; exit 75; fi
  [ $((waited % 300)) -eq 0 ] && echo "with-controller-lock: waiting for $lock (held by $(cat $lock/owner 2>/dev/null || echo '?'))" >&2
  sleep 30; waited=$((waited + 30))
done
echo "$owner $(date -Is)" > "$lock/owner"
trap 'rm -rf "$lock"' EXIT INT TERM
"$@"
