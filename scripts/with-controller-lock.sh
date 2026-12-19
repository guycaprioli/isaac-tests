#!/bin/bash
# Run one command holding the controller lock (the UFACTORY Docker controller plus viam-server: anything that moves the arm, restarts viam-server or changes its config; a run that also needs Isaac nests with-gpu-lock.sh inside it), fair FIFO queue; see with-lock.sh and lock-lib.sh.
# Usage: scripts/with-controller-lock.sh [--wait-max SECONDS] <owner-name> <command...>
exec "$(dirname "$(readlink -f "$0")")/with-lock.sh" controller "$@"
