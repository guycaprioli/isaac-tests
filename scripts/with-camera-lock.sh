#!/bin/bash
# Run one command holding the camera lock (the RealSense; capture-v1.py takes it itself through cell/locks.py), fair FIFO queue; see with-lock.sh and lock-lib.sh.
# Usage: scripts/with-camera-lock.sh [--wait-max SECONDS] <owner-name> <command...>
exec "$(dirname "$(readlink -f "$0")")/with-lock.sh" camera "$@"
