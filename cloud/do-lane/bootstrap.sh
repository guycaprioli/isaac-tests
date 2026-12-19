#!/bin/bash
# Wrapper: the script is shared by all lanes and lives in ../lane-common/bootstrap.sh; this lane's settings come from common.sh.
LANE_DIR="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)" exec "$(dirname "$(readlink -f "$0")")/../lane-common/bootstrap.sh" "$@"
