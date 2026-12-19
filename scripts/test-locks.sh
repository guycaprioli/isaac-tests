#!/bin/bash
# Test of with-lock.sh / lock-lib.sh in a temporary root (CELL_LOCKS_DIR; never touches ~/.cell-locks).
#  1. three waiters with poll 4 s, 0.1 s and 0.5 s queue behind a holder: they must run in ticket order.
#  2. a lock dir with no owner file older than 60 s is removed; so is one whose owner pid is dead.
#  3. a dead ticket at the head of the queue does not block.   4. --wait-max gives up with 75.
# Usage: scripts/test-locks.sh      (about 15 s)
here="$(dirname "$(readlink -f "$0")")"
export CELL_LOCKS_DIR="$(mktemp -d)"
trap 'rm -rf "$CELL_LOCKS_DIR"' EXIT
fail=0; ck() { if [ "$2" = "$3" ]; then echo "ok   $1"; else echo "FAIL $1: got '$2' want '$3'"; fail=1; fi; }
out="$CELL_LOCKS_DIR/order.txt"
mark() { echo "$1" >> "$out"; sleep 0.3; }

echo "-- 1. ticket order despite different poll settings"
"$here/with-lock.sh" gpu holder sleep 3 &
sleep 0.5
LOCK_POLL_S=4   "$here/with-lock.sh" gpu slow  bash -c "$(declare -f mark); out=$out; mark A-slow-poll" & sleep 0.3
LOCK_POLL_S=0.1 "$here/with-lock.sh" gpu fast  bash -c "$(declare -f mark); out=$out; mark B-fast-poll" & sleep 0.3
LOCK_POLL_S=0.5 "$here/with-lock.sh" gpu mid   bash -c "$(declare -f mark); out=$out; mark C-mid-poll" &
wait
ck "order" "$(tr '\n' ' ' < "$out")" "A-slow-poll B-fast-poll C-mid-poll "
ck "lock released" "$([ -d "$CELL_LOCKS_DIR/gpu" ] && echo held || echo free)" free
ck "queue empty" "$(ls "$CELL_LOCKS_DIR/gpu.queue" | wc -l)" 0

echo "-- 2. stale locks"
mkdir "$CELL_LOCKS_DIR/gpu"; touch -d '2 minutes ago' "$CELL_LOCKS_DIR/gpu"
ck "empty old lock removed" "$("$here/with-lock.sh" gpu t echo got 2>/dev/null)" got
mkdir "$CELL_LOCKS_DIR/gpu"
ck "empty young lock kept (wait-max 2)" "$("$here/with-lock.sh" gpu --wait-max 2 t echo got 2>/dev/null; echo "rc=$?")" "rc=75"
rm -rf "$CELL_LOCKS_DIR/gpu"
mkdir "$CELL_LOCKS_DIR/gpu"; echo "ghost 2026-01-01T00:00:00+00:00 pid 4000000" > "$CELL_LOCKS_DIR/gpu/owner"
ck "dead-pid lock removed" "$("$here/with-lock.sh" gpu t echo got 2>/dev/null)" got
mkdir "$CELL_LOCKS_DIR/gpu"; echo "alive $(date -Is) pid $$" > "$CELL_LOCKS_DIR/gpu/owner"
"$here/with-lock.sh" gpu --wait-max 2 t echo got >/dev/null 2>&1; ck "live-pid lock kept, --wait-max exit" "$?" 75
ck "live holder untouched" "$(cut -d' ' -f1 "$CELL_LOCKS_DIR/gpu/owner")" alive
rm -rf "$CELL_LOCKS_DIR/gpu"

echo "-- 3. dead ticket at the head"
mkdir -p "$CELL_LOCKS_DIR/gpu.queue"; : > "$CELL_LOCKS_DIR/gpu.queue/1000-4000000-ghost"
ck "dead ticket skipped" "$("$here/with-lock.sh" gpu t echo got 2>/dev/null)" got
ck "dead ticket removed" "$(ls "$CELL_LOCKS_DIR/gpu.queue" | wc -l)" 0

echo "-- 4. owner file format and cleanup on command failure"
"$here/with-lock.sh" gpu fmt bash -c 'cat "$CELL_LOCKS_DIR/gpu/owner"' | grep -Eq '^fmt [0-9T:+-]+ pid [0-9]+$'; ck "owner format" "$?" 0
"$here/with-lock.sh" gpu t false; ck "exit status passed through" "$?" 1
ck "released after failure" "$([ -d "$CELL_LOCKS_DIR/gpu" ] && echo held || echo free)" free
[ $fail -eq 0 ] && echo "LOCK TESTS OK" || { echo "LOCK TESTS FAILED"; exit 1; }
