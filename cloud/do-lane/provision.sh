#!/bin/bash
# Create the lane droplet. DEFAULT IS A DRY RUN: it prints the doctl command and the user-data.
# Only --go creates anything, and it asks once more with the hourly price on screen.
# Usage: cloud/do-lane/provision.sh --ssh-key <key name in your DO account> [--go]
# Env:   DO_SIZE DO_REGION DO_IMAGE DO_NAME DO_TAG LANE_USER (common.sh)
# Needs: doctl authenticated by the owner (`doctl auth init`); an SSH key uploaded to the account.
set -euo pipefail
. "$(dirname "$(readlink -f "$0")")/common.sh"
key_name=""; go=0
while [ $# -gt 0 ]; do
  case "$1" in
    --ssh-key) key_name="${2:?key name}"; shift 2 ;;
    --go) go=1; shift ;;
    *) echo "unknown argument $1" >&2; exit 2 ;;
  esac
done
[ -n "$key_name" ] || { echo "usage: $0 --ssh-key <name> [--go]  (doctl compute ssh-key list shows the names)" >&2; exit 2; }
ud="$(mktemp --suffix=-user-data.yaml)"; trap 'rm -f "$ud"' EXIT
sed -e "s/__LANE_USER__/$LANE_USER/g" -e "s/__UV_VERSION__/$UV_VERSION/g" "$COMMON_DIR/cloud-init-v1.yaml" > "$ud"
key_id="<ID of SSH key '$key_name'>"
if have_auth; then
  echo "== SSH keys in the account"
  "$DOCTL" compute ssh-key list --format ID,Name,FingerPrint
  key_id="$("$DOCTL" compute ssh-key list --format ID,Name --no-header | awk -v n="$key_name" '{id=$1; $1=""; sub(/^ /,""); if ($0==n) print id}')"
  [ -n "$key_id" ] || { echo "no SSH key named '$key_name' in the account" >&2; exit 1; }
  existing="$("$DOCTL" compute droplet list --tag-name "$DO_TAG" --format Name,PublicIPv4,Status --no-header)"
  [ -z "$existing" ] || { echo "droplets with tag $DO_TAG already exist (still billing):"; echo "$existing"; }
else
  echo "NOTE: doctl is not installed or not authenticated, so the SSH key ID and live price are not looked up."
  echo "      The owner runs 'doctl auth init' (or exports DIGITALOCEAN_ACCESS_TOKEN) first. Stopping at the dry run."
  go=0
fi
# shellcheck disable=SC2054  # the commas belong to the --format value
cmd=("$DOCTL" compute droplet create "$DO_NAME" --region "$DO_REGION" --size "$DO_SIZE" --image "$DO_IMAGE"
     --ssh-keys "$key_id" --tag-name "$DO_TAG" --user-data-file "$ud" --wait
     --format ID,Name,PublicIPv4,Region,SizeSlug,Status)
echo "== user-data ($COMMON_DIR/cloud-init-v1.yaml with LANE_USER=$LANE_USER)"; cat "$ud"
echo "== create command"; quote "${cmd[@]}"; echo
if [ "$go" -ne 1 ]; then echo "dry run: nothing created (add --go to create)"; exit 0; fi
price="$("$DOCTL" compute size list --output json | python3 -c "import json,sys; s={x['slug']:x for x in json.load(sys.stdin)}.get('$DO_SIZE'); print(f\"{s['price_hourly']:.2f}\" if s else '?')")"
echo "This creates 1 x $DO_SIZE in $DO_REGION at \$$price per hour, billed until it is DESTROYED (teardown.sh --go)."
read -r -p "Type the size slug to create it: " answer
[ "$answer" = "$DO_SIZE" ] || { echo "not confirmed; nothing created"; exit 1; }
"${cmd[@]}"
echo "next: wait 2-3 min for cloud-init, then cloud/do-lane/sync.sh <ip> and cloud/do-lane/bootstrap.sh <ip>"
