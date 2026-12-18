#!/bin/bash
# One-command cold start of the local Viam stack.
#
#   viam/run.sh <config-name|path> [--no-wait] [--timeout S]
#
# 1. If the config has a viam:ufactory arm: checks the uf_software container is running
#    (docker start if not) and that the 850 controller answers on its ports (502 and 30002);
#    if not, starts it inside the container and waits for the ports.
# 2. If the config has isaac:camera:sim cameras: checks the exchange folders exist and
#    reports the age of the newest frame (a warning only; the publisher is a separate GPU job).
# 3. Stops the viam-server this script started earlier (pid file, process group), never any
#    other; refuses to start if a stranger already listens on the config's bind port.
# 4. Starts viam-server on the config with its log under ~/viam/logs.
# 5. Waits until every component and service in the config reports ready (viam/status.py over
#    the Python SDK in ~/env_viam), prints the table, exits non-zero naming what is not ready.
#
# The caller holds ~/.cell-locks/controller (this restarts viam-server and may start the arm
# controller). The script does not take the lock itself so that one lock can span a whole run.
set -u

VIAM_HOME_DIR="${VIAM_DIR:-$HOME/viam}"
CONFIG_DIR="${VIAM_CONFIG_DIR:-$VIAM_HOME_DIR/config}"
LOG_DIR="$VIAM_HOME_DIR/logs"
RUN_DIR="$VIAM_HOME_DIR/run"
PID_FILE="$RUN_DIR/viam-server.pid"
SERVER="${VIAM_SERVER:-$VIAM_HOME_DIR/bin/viam-server.AppImage}"
PY="${VIAM_PY:-$HOME/env_viam/bin/python}"
HERE="$(cd "$(dirname "$0")" && pwd)"
CONTAINER="${UF_CONTAINER:-uf_software}"
XARM_START="/xarm_scripts/xarm_start.sh 6 12"   # the 850 is an xArm6-type-12 to the simulator
TIMEOUT=90
WAIT=1

usage() { sed -n '2,20p' "$0"; exit 64; }
die() { echo "RESULT run.sh: $*" >&2; exit 1; }
log() { echo "[run.sh $(date +%H:%M:%S)] $*"; }

[ $# -ge 1 ] || usage
NAME="$1"; shift
while [ $# -gt 0 ]; do
  case "$1" in
    --no-wait) WAIT=0 ;;
    --timeout) TIMEOUT="$2"; shift ;;
    -h|--help) usage ;;
    *) die "unknown argument $1" ;;
  esac
  shift
done

# --- resolve the config -----------------------------------------------------------------
if [ -f "$NAME" ]; then CONFIG="$(readlink -f "$NAME")"
elif [ -f "$CONFIG_DIR/$NAME.json" ]; then CONFIG="$CONFIG_DIR/$NAME.json"
elif [ -f "$HERE/$NAME.json" ]; then
  mkdir -p "$CONFIG_DIR"; cp "$HERE/$NAME.json" "$CONFIG_DIR/$NAME.json"
  CONFIG="$CONFIG_DIR/$NAME.json"; log "copied $HERE/$NAME.json to $CONFIG"
else die "no config named $NAME in $CONFIG_DIR or $HERE"; fi
SHORT="$(basename "$CONFIG" .json)"
if [ -f "$HERE/$SHORT.json" ] && ! cmp -s "$HERE/$SHORT.json" "$CONFIG"; then
  log "note: $CONFIG differs from the repo copy $HERE/$SHORT.json"
fi
python3 -c "import json,sys; json.load(open(sys.argv[1]))" "$CONFIG" || die "$CONFIG is not valid JSON"
BIND="$(python3 -c "import json,sys; print(json.load(open(sys.argv[1])).get('network',{}).get('bind_address','127.0.0.1:8080'))" "$CONFIG")"
PORT="${BIND##*:}"
[ -x "$SERVER" ] || die "viam-server not found at $SERVER"
[ -x "$PY" ] || die "Viam venv python not found at $PY (needed to poll the machine status)"
mkdir -p "$LOG_DIR" "$RUN_DIR"
T_START=$(date +%s.%N)

port_open() { timeout 1 bash -c "exec 3<>/dev/tcp/127.0.0.1/$1" 2>/dev/null; }

# --- the controller container (only when the config drives a ufactory arm) --------------
if grep -q '"viam:ufactory:' "$CONFIG"; then
  if ! command -v docker >/dev/null; then die "docker not on PATH but the config has a ufactory arm"; fi
  state="$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" || die "container $CONTAINER does not exist"
  if [ "$state" != "true" ]; then
    log "container $CONTAINER is not running; docker start"
    docker start "$CONTAINER" >/dev/null || die "docker start $CONTAINER failed"
    sleep 2
  fi
  if port_open 502 && port_open 30002; then
    log "controller answers on 502 and 30002"
  else
    log "controller ports closed; starting the 850 in $CONTAINER: $XARM_START"
    docker exec -d "$CONTAINER" $XARM_START || die "docker exec failed"
    for i in $(seq 1 40); do
      port_open 502 && port_open 30002 && break
      sleep 1
    done
    port_open 502 && port_open 30002 || die "controller ports 502/30002 still closed 40 s after starting it"
    log "controller up after about $i s"
  fi
fi

# --- the exchange folders (sim cameras) -------------------------------------------------
if grep -q '"isaac:camera:sim"' "$CONFIG"; then
  python3 - "$CONFIG" <<'EOF'
import json, os, sys, time
cfg = json.load(open(sys.argv[1]))
pub = any("viam-cam-pub" in open(f"/proc/{p}/cmdline", "rb").read().decode(errors="ignore")
          for p in os.listdir("/proc") if p.isdigit() and os.path.exists(f"/proc/{p}/cmdline"))
for c in cfg.get("components", []):
    if c.get("model") != "isaac:camera:sim":
        continue
    d = c["attributes"]["dir"]; age = c["attributes"].get("max_age_s", 5)
    meta = os.path.join(d, "meta.json")
    if not os.path.isdir(d):
        os.makedirs(d, exist_ok=True); print(f"[run.sh] exchange {d}: created (empty; {c['name']} will answer stale-frame errors until the publisher runs)")
    elif not os.path.exists(meta):
        print(f"[run.sh] exchange {d}: no frame yet")
    else:
        a = time.time() - os.path.getmtime(meta)
        note = "fresh" if a <= age else f"older than max_age_s {age}: {c['name']} will answer stale-frame errors" + ("" if pub else " until the Isaac publisher (viam-cam-pub-v1.py, GPU lock) runs")
        print(f"[run.sh] exchange {d}: newest frame {a:.0f} s old, {note}")
EOF
fi

# --- stop the server we started earlier, never a stranger's -----------------------------
if [ -f "$PID_FILE" ]; then
  OLD="$(cat "$PID_FILE")"
  if [ -n "$OLD" ] && kill -0 "$OLD" 2>/dev/null && tr '\0' ' ' < "/proc/$OLD/cmdline" | grep -q viam-server; then
    log "stopping the viam-server this script started earlier (pid $OLD, process group)"
    kill -TERM -- "-$OLD" 2>/dev/null || kill -TERM "$OLD"
    for i in $(seq 1 30); do kill -0 "$OLD" 2>/dev/null || break; sleep 0.5; done
    if kill -0 "$OLD" 2>/dev/null; then log "still alive after 15 s; SIGKILL"; kill -KILL -- "-$OLD" 2>/dev/null; sleep 1; fi
  fi
  rm -f "$PID_FILE"
fi
if port_open "$PORT"; then
  who="$(ss -ltnp 2>/dev/null | grep ":$PORT " | grep -oE 'pid=[0-9]+' | head -1)"
  die "something else already listens on $BIND ($who); not started by this script, so not killed. Stop it yourself (under the controller lock) and rerun."
fi

# --- start -------------------------------------------------------------------------------
LOG="$LOG_DIR/viam-server-$SHORT.log"
log "starting viam-server on $CONFIG (bind $BIND); log $LOG"
echo "=== run.sh start $(date -Is) config $CONFIG ===" >> "$LOG"
cd "$VIAM_HOME_DIR" || die "cannot cd $VIAM_HOME_DIR"
setsid "$SERVER" -config "$CONFIG" -no-tls >> "$LOG" 2>&1 < /dev/null &
PID=$!
echo "$PID" > "$PID_FILE"
echo "$CONFIG" > "$RUN_DIR/viam-server.config"
ln -sfn "$LOG" "$LOG_DIR/viam-server-latest.log"
sleep 0.5
kill -0 "$PID" 2>/dev/null || { tail -5 "$LOG"; die "viam-server exited at once; see $LOG"; }

if [ "$WAIT" = 0 ]; then
  log "started pid $PID (--no-wait); poll with: $PY $HERE/status.py $CONFIG"
  exit 0
fi

# --- wait for every resource -------------------------------------------------------------
"$PY" "$HERE/status.py" "$CONFIG" --addr "$BIND" --timeout "$TIMEOUT"
RC=$?
T_END=$(date +%s.%N)
ELAPSED=$(python3 -c "print(f'{$T_END - $T_START:.1f}')")
if [ $RC -eq 0 ]; then
  log "RESULT run.sh: $SHORT up, all resources ready in $ELAPSED s (pid $PID, log $LOG)"
else
  log "RESULT run.sh: $SHORT NOT ready after $ELAPSED s (exit $RC); server left running as pid $PID for inspection, log $LOG"
  grep -E 'ERROR|resource build error|not registered' "$LOG" | tail -5
fi
exit $RC
