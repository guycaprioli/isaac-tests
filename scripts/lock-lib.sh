#!/bin/bash
# Fair queued lock for the shared resources of CLAUDE.md "Working in parallel"; source this, then
#   lock_acquire <name> <owner> [wait_max_s]     (returns 0 holding the lock, 75 on timeout)
#   lock_release                                 (also run by the EXIT trap lock_acquire sets)
# Protocol: the lock is still the directory $CELL_LOCKS_DIR/<name> (default ~/.cell-locks) with an
# `owner` file `<owner> <iso time> pid <pid>`. A waiter first drops a ticket
# <name>.queue/<epoch-ns>-<pid>-<owner>, polls LOCK_POLL_S (default 2 s, +-25 % jitter) and only tries
# the mkdir when its ticket is the oldest live one (tickets of dead pids are removed by whoever sees
# them). A lock dir with no owner file for over 60 s, or whose owner pid is dead, is removed by the
# head waiter with a logged line. Same logic as cell/locks.py.
LOCK_ROOT="${CELL_LOCKS_DIR:-$HOME/.cell-locks}"
_LK_NAME=""; _LK_TICKET=""; _LK_HELD=0

_lk_log() { echo "lock-$_LK_NAME: $*" >&2; }
_lk_alive() { [ -n "$1" ] && [ -d "/proc/$1" ]; }
_lk_sleep() {
  awk -v p="${LOCK_POLL_S:-2}" -v r="$RANDOM" 'BEGIN{printf "%.3f", p*(0.75+0.5*r/32767)}' | xargs sleep
}
_lk_owner() { cat "$LOCK_ROOT/$_LK_NAME/owner" 2>/dev/null || echo '?'; }

lock_release() {
  [ -n "$_LK_TICKET" ] && rm -f "$LOCK_ROOT/$_LK_NAME.queue/$_LK_TICKET"
  [ "$_LK_HELD" = 1 ] && rm -rf "$LOCK_ROOT/$_LK_NAME"
  _LK_HELD=0; _LK_TICKET=""
}

# prints the oldest live ticket, removing tickets of dead pids on the way
_lk_head() {
  local q="$LOCK_ROOT/$_LK_NAME.queue" t rest pid
  for t in $(LC_ALL=C ls "$q" 2>/dev/null); do
    rest="${t#*-}"; pid="${rest%%-*}"
    if _lk_alive "$pid"; then echo "$t"; return; fi
    rm -f "$q/$t"; _lk_log "removed ticket of dead pid $pid ($t)"
  done
}

# the head waiter clears a stale lock: owner pid dead, or no owner file for over 60 s
_lk_stale() {
  local d="$LOCK_ROOT/$_LK_NAME" f pid age
  [ -d "$d" ] || return 0
  f="$d/owner"
  if [ -f "$f" ]; then
    pid=$(sed -n 's/.* pid \([0-9][0-9]*\)[[:space:]]*$/\1/p' "$f" | tail -1)
    if [ -n "$pid" ] && ! _lk_alive "$pid"; then
      _lk_log "removing stale lock (owner pid $pid is dead): $(cat "$f")"; rm -rf "$d"
    fi
  else
    age=$(( $(date +%s) - $(stat -c %Y "$d" 2>/dev/null || date +%s) ))
    if [ "$age" -gt 60 ]; then _lk_log "removing stale lock (no owner file for ${age} s)"; rm -rf "$d"; fi
  fi
}

lock_acquire() {
  _LK_NAME="${1:?lock name}"; local owner="${2:?owner}" wait_max="${3:-7200}"
  local q="$LOCK_ROOT/$_LK_NAME.queue" d="$LOCK_ROOT/$_LK_NAME" start now last=-1 head san
  san=$(printf '%s' "$owner" | tr -c 'A-Za-z0-9._@-' '_')
  mkdir -p "$q"
  _LK_TICKET="$(date +%s%N)-$$-$san"
  : > "$q/$_LK_TICKET"
  trap lock_release EXIT
  trap 'exit 130' INT; trap 'exit 143' TERM
  start=$(date +%s)
  while :; do
    head=$(_lk_head)
    if [ "$head" = "$_LK_TICKET" ]; then
      _lk_stale
      if mkdir "$d" 2>/dev/null; then
        _LK_HELD=1
        echo "$owner $(date -Is) pid $$" > "$d/owner"
        rm -f "$q/$_LK_TICKET"; _LK_TICKET=""
        return 0
      fi
    fi
    now=$(date +%s)
    if [ $((now - start)) -ge "$wait_max" ]; then
      _lk_log "gave up after $((now - start)) s; held by $(_lk_owner)"; lock_release; return 75
    fi
    if [ $(( (now - start) / 300 )) -ne "$last" ]; then
      last=$(( (now - start) / 300 ))
      _lk_log "waiting for $d (held by $(_lk_owner); $(ls "$q" 2>/dev/null | wc -l) in queue)"
    fi
    _lk_sleep
  done
}
