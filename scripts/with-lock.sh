#!/bin/bash
# Run one command holding a shared lock of CLAUDE.md "Working in parallel", in FIFO order: takes a
# ticket in ~/.cell-locks/<name>.queue, waits (poll LOCK_POLL_S, default 2 s, jittered) until it is
# the oldest live ticket, claims the directory ~/.cell-locks/<name> (owner file
# `<owner> <time> pid <pid>`), releases on exit however the command ends. Stale locks (dead owner
# pid, or no owner file for 60 s) are removed by the head waiter. CELL_LOCKS_DIR overrides the root.
# Usage: scripts/with-lock.sh <name> [--wait-max SECONDS] <owner-name> <command...>   (wait-max default 7200; exit 75 on timeout)
set -u
. "$(dirname "$(readlink -f "$0")")/lock-lib.sh"
name="${1:?lock name}"; shift
wait_max=7200
if [ "${1:-}" = "--wait-max" ]; then wait_max="${2:?seconds}"; shift 2; fi
owner="${1:?owner name}"; shift
lock_acquire "$name" "$owner" "$wait_max" || exit $?
"$@"
