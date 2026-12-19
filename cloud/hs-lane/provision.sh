#!/bin/bash
# Create ONE lane VM on Hyperstack (on demand). DEFAULT IS A DRY RUN: it prints the plan and, when an API key is
# present, does read-only lookups (flavor, your price, stock, existing VM). --go creates, and only if the price
# read from your pricebook is at or under --max-price. No prompt: the cap on the command line is the approval.
# Usage: cloud/hs-lane/provision.sh --max-price <usd/h> [--flavor n3-L40x1] [--go]
# Env:   HS_REGION HS_ENV HS_FLAVOR HS_IMAGE HS_KEY HS_NAME HS_SSH_RULE LANE_USER (common.sh), HYPERSTACK_API_KEY
# Needs: the API key (owner: ~/.config/hyperstack/api_key, mode 600) and prepaid credit. Never prints the key.
# Writes state/vm-id and state/vm-ip (git-ignored). The price compared with the cap is the GPU rate x count;
# the public IP (about $0.0067/h) is billed on top and shown separately.
set -euo pipefail
. "$(dirname "$(readlink -f "$0")")/common.sh"
. "$LANE_DIR/hs-api.sh"
go=0; max_price=""
while [ $# -gt 0 ]; do
  case "$1" in
    --max-price) max_price="${2:?usd per hour}"; shift 2 ;;
    --flavor) HS_FLAVOR="${2:?flavor name}"; shift 2 ;;
    --go) go=1; shift ;;
    -h|--help) sed -n 2,10p "$0"; exit 0 ;;
    *) echo "unknown argument $1" >&2; exit 2 ;;
  esac
done
export HS_NAME HS_ENV HS_IMAGE HS_FLAVOR HS_KEY HS_SSH_RULE="${HS_SSH_RULE:-1}"
[ "$go" -ne 1 ] || [ -n "$max_price" ] || { echo "--go needs --max-price <usd/h> (the owner's cap)" >&2; exit 2; }
ud="$(mktemp --suffix=-user-data.yaml)"; trap 'rm -f "$ud"' EXIT; hs_userdata "$ud"
echo "== plan: 1 VM '$HS_NAME', flavor $HS_FLAVOR, region $HS_REGION, environment $HS_ENV, image '$HS_IMAGE', key '$HS_KEY', public IP, SSH on port 22 (no port randomization)"
echo "== user-data: $COMMON_DIR/cloud-init-v1.yaml with LANE_USER=$LANE_USER ($(wc -c < "$ud") bytes, sent base64)"
echo "== call: POST $HS_API/core/virtual-machines (header api_key: <hidden>)"
if ! have_key; then
  echo "NOTE: no API key (HYPERSTACK_API_KEY unset and $HS_KEY_FILE missing), so flavor, price, stock and existing-VM lookups are skipped."
  echo "      The owner buys prepaid credit and creates the key in the console; see cloud/hs-lane/README.md. Dry run only."
  [ "$go" -eq 0 ] || { echo "refusing --go without an API key" >&2; exit 1; }
  echo "dry run: nothing created"; exit 0
fi
hs_resolve || exit 1
echo "== flavor $HS_FLAVOR: $SPEC"
echo "== your price: \$$PRICE/h for the GPU(s) + \$$IPPRICE/h public IP (pricebook, GPU '$GPU')"
found="$(hs_find_vm)" || { echo "cannot list VMs: $(hs_err)" >&2; exit 1; }
[ -z "$found" ] || { echo "a VM named $HS_NAME already exists (id status ip): $found. It is billing unless HIBERNATED; not creating another." >&2; exit 1; }
echo "== stock: $(hs_stock "$GPU" || echo '?') x $GPU (1x) in $HS_REGION (? = model not listed in /core/stocks)"
if [ "$go" -ne 1 ]; then
  [ -z "$max_price" ] || { awk -v p="$PRICE" -v m="$max_price" 'BEGIN{exit !(p<=m)}' && echo "price is within the cap \$$max_price/h" || echo "price is OVER the cap \$$max_price/h: --go would refuse"; }
  echo "dry run: nothing created (add --max-price <usd/h> --go)"; exit 0
fi
awk -v p="$PRICE" -v m="$max_price" 'BEGIN{exit !(p<=m)}' || { echo "price \$$PRICE/h is over the cap \$$max_price/h; nothing created" >&2; exit 1; }
rc=0; hs_create_once "$ud" || rc=$?
case "$rc" in 0) ;; 3) echo "no capacity right now (provision-poll-v1.sh retries); nothing created" >&2; exit 3 ;; *) exit 1 ;; esac
hs_finish
echo "next: cloud/hs-lane/sync.sh \$(cat cloud/hs-lane/state/vm-ip), then bootstrap.sh <ip> --accept-eula, then smoke.sh <ip>"
