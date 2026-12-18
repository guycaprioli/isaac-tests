#!/bin/bash
# Starts the phone sorting cell development console (demo-play-v1.py) from any shell or
# from the desktop launcher, where no venv is on the PATH. Picks the first interpreter that
# has tkinter and PIL.ImageTk: ~/env_viam/bin/python (tk 9.0, Pillow 13), then python3.
# Extra arguments go to demo-play-v1.py (clips, --screen N, --fullscreen, --check ...).
# Output goes to ~/.cache/phone-sorting-console.log when there is no terminal.
repo="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
export PATH="$PATH:/usr/local/bin:/usr/bin:/bin"
py=""
for cand in "$HOME/env_viam/bin/python" python3 python; do
  if command -v "$cand" >/dev/null 2>&1 && "$cand" -c "import tkinter, PIL.ImageTk" >/dev/null 2>&1; then py="$cand"; break; fi
done
if [ -z "$py" ]; then
  msg="No Python with tkinter and PIL.ImageTk found (tried ~/env_viam/bin/python, python3)."
  command -v notify-send >/dev/null && notify-send "Phone Sorting Console" "$msg"
  echo "$msg" >&2; exit 2
fi
if [ -t 1 ]; then
  exec "$py" "$repo/demo-play-v1.py" "$@"
else
  mkdir -p "$HOME/.cache"
  exec "$py" "$repo/demo-play-v1.py" "$@" >>"$HOME/.cache/phone-sorting-console.log" 2>&1
fi
