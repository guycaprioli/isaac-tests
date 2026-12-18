#!/bin/bash
# viam-server starts the module with the socket path as the first argument.
exec "$HOME/env_viam/bin/python" "$(dirname "$0")/sim_camera.py" "$@"
