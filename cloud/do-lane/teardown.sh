#!/bin/bash
# Destroy every droplet tagged isaac-lane. DEFAULT IS A DRY RUN (lists them). --go deletes.
# A powered-off droplet STILL BILLS at the full hourly rate: only deleting it stops the charge.
# Usage: cloud/do-lane/teardown.sh [--go]     (fetch.sh first: the droplet's disk goes with it)
set -euo pipefail
. "$(dirname "$(readlink -f "$0")")/common.sh"
echo "Reminder: a stopped (powered-off) droplet is still billed; delete it to stop paying."
cmd=("$DOCTL" compute droplet delete --tag-name "$DO_TAG" --force)
if ! have_auth; then
  echo "doctl is not installed or not authenticated: cannot list. The command would be:"; quote "${cmd[@]}"; echo
  echo "Check the control panel (Droplets, filter by tag $DO_TAG) for anything still running."; exit 0
fi
"$DOCTL" compute droplet list --tag-name "$DO_TAG" --format ID,Name,PublicIPv4,SizeSlug,Status,Created
echo "command: $(quote "${cmd[@]}")"
[ "${1:-}" = "--go" ] || { echo "dry run: nothing deleted (add --go)"; exit 0; }
"${cmd[@]}"
sleep 5
left="$("$DOCTL" compute droplet list --tag-name "$DO_TAG" --format Name --no-header)"
if [ -z "$left" ]; then echo "no droplets with tag $DO_TAG remain"; else echo "still listed (deleting can take a minute): $left"; fi
echo "Volumes and snapshots are billed separately; this lane creates none: $("$DOCTL" compute volume list --format Name --no-header | wc -l) volume(s) in the account."
