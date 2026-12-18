#!/bin/bash
# Stop the viam-server that viam/run.sh started (pid file ~/viam/run/viam-server.pid, whole
# process group so the modules go too). Never touches a viam-server it did not start; if one
# is listening on 8080 anyway it says so and leaves it. Hold ~/.cell-locks/controller.
#
#   viam/stop.sh [--timeout S]      (default 20 s before SIGKILL)
set -u
VIAM_HOME_DIR="${VIAM_DIR:-$HOME/viam}"
RUN_DIR="$VIAM_HOME_DIR/run"
PID_FILE="$RUN_DIR/viam-server.pid"
TIMEOUT=20
[ "${1:-}" = "--timeout" ] && TIMEOUT="$2"
log() { echo "[stop.sh $(date +%H:%M:%S)] $*"; }

if [ ! -f "$PID_FILE" ]; then
  log "no pid file at $PID_FILE: run.sh has not started a server (or stop.sh already ran)"
else
  PID="$(cat "$PID_FILE")"
  if [ -z "$PID" ] || ! kill -0 "$PID" 2>/dev/null; then
    log "pid $PID from the pid file is not running; removing the stale pid file"
  elif ! tr '\0' ' ' < "/proc/$PID/cmdline" | grep -q viam-server; then
    log "pid $PID is not a viam-server any more ($(tr '\0' ' ' < /proc/$PID/cmdline | cut -c1-60)); leaving it, removing the pid file"
  else
    T0=$(date +%s.%N)
    log "SIGTERM to process group $PID ($(tr '\0' ' ' < /proc/$PID/cmdline | cut -c1-80))"
    kill -TERM -- "-$PID" 2>/dev/null || kill -TERM "$PID"
    n=$((TIMEOUT * 2))
    for i in $(seq 1 $n); do kill -0 "$PID" 2>/dev/null || break; sleep 0.5; done
    if kill -0 "$PID" 2>/dev/null; then
      log "still alive after $TIMEOUT s; SIGKILL to the group"
      kill -KILL -- "-$PID" 2>/dev/null; sleep 1
    fi
    log "RESULT stop.sh: viam-server pid $PID stopped in $(python3 -c "import time; print(f'{time.time() - $T0:.1f}')") s"
  fi
  rm -f "$PID_FILE" "$RUN_DIR/viam-server.config"
fi

left="$(pgrep -af 'viam-server' | grep -v -E 'stop.sh|grep' || true)"
if [ -n "$left" ]; then
  log "a viam-server not started by run.sh is still running (left alone):"
  echo "$left" | sed 's/^/    /'
fi
exit 0
