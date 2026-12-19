#!/bin/bash
# Delete the lane VM (DELETE /core/virtual-machines/{id}; https://docs.hyperstack.cloud/docs/api-reference/delete-vm.md).
# DEFAULT IS A DRY RUN. A STOPPED VM still bills in full; only DELETED (everything) or HIBERNATED (root disk, and
# the public IP if retained: hibernate.sh) stops the GPU charge. Deleting returns the public IP to the pool, so
# there is no separate floating IP to remove. Fetch first (fetch.sh): the root disk goes with the VM.
# Usage: cloud/hs-lane/teardown.sh [--go]
set -euo pipefail
. "$(dirname "$(readlink -f "$0")")/common.sh"
. "$LANE_DIR/hs-api.sh"
echo "Reminder: a stopped (SHUTOFF) VM is still billed in full; delete it (or hibernate it) to stop the GPU charge."
if ! have_key; then
  echo "NOTE: no API key (HYPERSTACK_API_KEY unset and $HS_KEY_FILE missing): cannot list. The call would be:"
  echo "  DELETE $HS_API/core/virtual-machines/<id of '$HS_NAME'>"
  echo "Check the console (https://console.hyperstack.cloud, Virtual Machines) for anything still running."; exit 0
fi
found="$(hs_find_vm)" || { echo "cannot list VMs: $(hs_err)" >&2; exit 1; }
[ -n "$found" ] || { echo "no VM named $HS_NAME exists; nothing billing for it"; rm -f "$LANE_DIR/state/vm-id" "$LANE_DIR/state/vm-ip"; exit 0; }
read -r id status ip <<<"$found"
echo "VM $HS_NAME id $id status $status ip $ip: DELETE $HS_API/core/virtual-machines/$id"
[ "${1:-}" = "--go" ] || { echo "dry run: nothing deleted (add --go)"; exit 0; }
hs_call DELETE "/core/virtual-machines/$id" || { echo "delete refused: $(hs_err)" >&2; exit 1; }
for _ in $(seq 1 18); do
  sleep 10; left="$(hs_find_vm || true)"; [ -n "$left" ] || break
done
if [ -z "${left:-}" ]; then echo "VM $HS_NAME is gone"; else echo "still listed (deleting can take a minute; DELETING is not billed): $left"; fi
rm -f "$LANE_DIR/state/vm-id" "$LANE_DIR/state/vm-ip"
echo "What still bills: nothing for this VM or its IP once DELETED. This lane creates no volumes, snapshots or buckets;"
echo "Check https://console.hyperstack.cloud (Virtual Machines, Volumes, Snapshots) for anything else on the account."
