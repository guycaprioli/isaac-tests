#!/bin/bash
# Run one command holding the GPU lock (any Isaac Sim run, any training), fair FIFO queue; see with-lock.sh and lock-lib.sh.
# Usage: scripts/with-gpu-lock.sh [--wait-max SECONDS] <owner-name> <command...>
exec "$(dirname "$(readlink -f "$0")")/with-lock.sh" gpu "$@"
