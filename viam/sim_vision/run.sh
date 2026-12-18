#!/bin/bash
# the detector needs torch and ultralytics: the PyTorch venv
exec "$HOME/env_gputest/bin/python" "$(dirname "$0")/vision_yolo.py" "$@"
