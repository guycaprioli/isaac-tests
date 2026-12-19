#!/bin/bash
# Hibernate (or --restore) the lane VM. DEFAULT IS A DRY RUN. A hibernated VM stops billing the GPU, CPU and RAM and
# keeps billing only its root disk saved to persistent storage (about $0.000097/GB/h, ~$0.07/GB/month: 100 GB is
# about $0.23/day) plus the public IP IF retained ($0.00672/h). Without --retain-ip the IP is released and a NEW
# one is assigned on restore (state/vm-ip is rewritten). Data on an ephemeral disk is lost (this flavor has none).
# A STOPPED (SHUTOFF) VM still bills in full: use this or teardown.sh, never a plain power-off.
# Usage: cloud/hs-lane/hibernate.sh [--retain-ip] [--go]      cloud/hs-lane/hibernate.sh --restore [--go]
# Calls (GET, per the docs): /core/virtual-machines/{id}/hibernate?retain_ip=true|false and .../hibernate-restore
#   https://docs.hyperstack.cloud/docs/api-reference/hibernate-vm.md , .../restore-vm-from-hibernation.md
# Needs the flavor to support hibernation (the docs list it per flavor: /docs/hardware/flavor-labels).
set -euo pipefail
. "$(dirname "$(readlink -f "$0")")/common.sh"
. "$LANE_DIR/hs-api.sh"
go=0; retain=false; restore=0
while [ $# -gt 0 ]; do
  case "$1" in --go) go=1; shift ;; --retain-ip) retain=true; shift ;; --restore) restore=1; shift ;; *) echo "unknown argument $1" >&2; exit 2 ;; esac
done
if [ "$restore" -eq 1 ]; then path_suffix="/hibernate-restore"; verb="restore from hibernation"; else path_suffix="/hibernate?retain_ip=$retain"; verb="hibernate (retain_ip=$retain)"; fi
if ! have_key; then
  echo "NOTE: no API key (HYPERSTACK_API_KEY unset and $HS_KEY_FILE missing): cannot look up the VM."
  echo "would call: GET $HS_API/core/virtual-machines/<id>$path_suffix"; echo "dry run: nothing changed"; exit 0
fi
found="$(hs_find_vm)" || { echo "cannot list VMs: $(hs_err)" >&2; exit 1; }
[ -n "$found" ] || { echo "no VM named $HS_NAME (nothing billing for it)"; exit 0; }
read -r id status ip <<<"$found"
echo "VM $HS_NAME id $id status $status ip $ip: would $verb via GET $HS_API/core/virtual-machines/$id$path_suffix"
[ "$go" -eq 1 ] || { echo "dry run: nothing changed (add --go)"; exit 0; }
hs_call GET "/core/virtual-machines/$id$path_suffix" || { echo "refused: $(hs_err)" >&2; exit 1; }
echo "accepted: $(printf '%s' "$HS_BODY" | tr '\n' ' ' | cut -c1-200)"
if [ "$restore" -eq 1 ]; then
  VM_ID="$id"; PRICE="?"; IPPRICE="?"
  newip="$(hs_wait_active "$id")" && { printf '%s\n' "$newip" > "$LANE_DIR/state/vm-ip"; echo "restored: ip $newip (state/vm-ip updated); GPU billing is running again"; }
else
  echo "hibernating (can take minutes; HIBERNATING is not billed). Billing after HIBERNATED: root disk only$([ "$retain" = true ] && echo ', plus the retained public IP'). Check: GET /core/virtual-machines/$id"
  [ "$retain" = true ] || rm -f "$LANE_DIR/state/vm-ip"
fi
