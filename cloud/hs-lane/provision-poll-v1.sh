#!/bin/bash
# Create the lane VM ON DEMAND as soon as Hyperstack has stock: retries every --poll-s (default 180 s, jittered)
# for up to --max-hours (default 12), each time checking GET /core/stocks and trying the create only when the
# model is in stock (or not listed). Same shape as do-lane/provision-poll-v1.sh. Unattended, so no prompt: the
# --max-price cap on the command line is the owner's approval (a flavor is created only if its pricebook rate
# is at or under the cap). Nothing but a capacity refusal is retried; credit or schema errors stop it.
# DEFAULT IS A DRY RUN. --go creates.
# Usage: cloud/hs-lane/provision-poll-v1.sh --max-price <usd/h> [--go] [--flavors "n3-RTX-A6000x1 n3-L40x1"]
#          [--poll-s 180] [--max-hours 12] [--then-bootstrap]
# --then-bootstrap runs sync.sh, bootstrap.sh --accept-eula (default args: --driver 580 --install-docker) and
# smoke.sh on the new VM. Writes state/vm-id, state/vm-ip and logs/provision-poll-<stamp>.log. Never prints the key.
set -euo pipefail
. "$(dirname "$(readlink -f "$0")")/common.sh"
. "$LANE_DIR/hs-api.sh"
go=0; max_price=""; poll_s=180; max_hours=12; then_bootstrap=0; flavors="$HS_FLAVOR"
while [ $# -gt 0 ]; do
  case "$1" in
    --max-price) max_price="${2:?usd per hour}"; shift 2 ;;
    --flavors|--flavor) flavors="${2:?flavor names}"; shift 2 ;;
    --poll-s) poll_s="${2:?seconds}"; shift 2 ;;
    --max-hours) max_hours="${2:?hours}"; shift 2 ;;
    --then-bootstrap) then_bootstrap=1; shift ;;
    --go) go=1; shift ;;
    *) echo "unknown argument $1" >&2; exit 2 ;;
  esac
done
[ -n "$max_price" ] || { echo "usage: $0 --max-price <usd/h> [--go] [--flavors \"a b\"] [--poll-s N] [--max-hours N] [--then-bootstrap]" >&2; exit 2; }
mkdir -p "$LANE_DIR/logs" "$LANE_DIR/state"
log="$LANE_DIR/logs/provision-poll-$(date +%Y%m%d-%H%M%S).log"
export HS_NAME HS_ENV HS_IMAGE HS_KEY HS_SSH_RULE="${HS_SSH_RULE:-1}"
ud="$(mktemp --suffix=-user-data.yaml)"; trap 'rm -f "$ud"' EXIT; hs_userdata "$ud"
say "plan: VM '$HS_NAME' in $HS_REGION ($HS_ENV), image '$HS_IMAGE', key '$HS_KEY'; flavors in order [$flavors], cap \$$max_price/h; every ${poll_s}s (+0-29 s) for up to ${max_hours}h; then-bootstrap=$then_bootstrap"
if ! have_key; then
  say "NOTE: no API key (HYPERSTACK_API_KEY unset and $HS_KEY_FILE missing): stock, price and existing-VM checks skipped. Dry run only."
  [ "$go" -eq 0 ] || { say "refusing --go without an API key"; exit 1; }
  say "dry run: nothing created"; exit 0
fi
accepted=()
for f in $flavors; do
  HS_FLAVOR="$f"; export HS_FLAVOR
  if hs_resolve; then
    if awk -v p="$PRICE" -v m="$max_price" 'BEGIN{exit !(p<=m)}'; then accepted+=("$f"); say "flavor $f: $SPEC, \$$PRICE/h (+\$$IPPRICE/h IP), within the cap"
    else say "flavor $f: \$$PRICE/h OVER the cap \$$max_price/h, skipped"; fi
  else say "flavor $f: skipped (see above)"; fi
done
[ ${#accepted[@]} -gt 0 ] || { say "no flavor within \$$max_price/h; nothing to try"; exit 1; }
found="$(hs_find_vm)" || { say "cannot list VMs: $(hs_err)"; exit 1; }
[ -z "$found" ] || { say "a VM named $HS_NAME already exists (id status ip): $found; not creating another"; exit 1; }
if [ "$go" -ne 1 ]; then say "dry run: nothing created (add --go to create on demand at the first flavor with stock)"; exit 0; fi

deadline=$(( $(date +%s) + max_hours * 3600 )); attempt=0; made=0
while [ "$(date +%s)" -lt "$deadline" ]; do
  attempt=$((attempt + 1))
  for f in "${accepted[@]}"; do
    HS_FLAVOR="$f"; export HS_FLAVOR; hs_resolve || continue
    say "attempt $attempt: $f"
    rc=0; hs_create_once "$ud" || rc=$?
    if [ "$rc" -eq 0 ]; then made=1; break 2
    elif [ "$rc" -ne 3 ]; then say "unexpected error, stopping"; exit 1; fi
  done
  sleep "$(( poll_s + RANDOM % 30 ))"
done
[ "$made" -eq 1 ] || { say "no capacity within ${max_hours}h; nothing created"; exit 1; }
hs_finish
ip="$(cat "$LANE_DIR/state/vm-ip")"
if [ "$then_bootstrap" -eq 1 ]; then
  say "waiting for SSH"; for _ in $(seq 1 90); do remote "$ip" true 2>/dev/null && break; sleep 10; done
  say "waiting for cloud-init"; for _ in $(seq 1 90); do remote "$ip" test -f ~/.lane-cloud-init-done 2>/dev/null && break; sleep 10; done
  say "sync"; "$LANE_DIR/sync.sh" "$ip" 2>&1 | tee -a "$log"
  say "bootstrap"; "$LANE_DIR/bootstrap.sh" "$ip" --accept-eula 2>&1 | tee -a "$log"
  say "smoke"; "$LANE_DIR/smoke.sh" "$ip" 2>&1 | tee -a "$log"
  say "RESULT lane ready: $ip"
fi
