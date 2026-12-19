#!/bin/bash
# List the GPU Droplet sizes, their regions and hourly prices, and name the one this lane uses.
# Live from the API when doctl is installed and authenticated; otherwise the table from the
# DigitalOcean docs as read on 2026-12-19 (sources below), clearly marked as not live.
# Usage: cloud/do-lane/sizes.sh
set -uo pipefail
. "$(dirname "$(readlink -f "$0")")/common.sh"
if have_auth; then
  echo "== live: doctl compute size list (GPU sizes only)"
  "$DOCTL" compute size list --output json | python3 -c '
import json, sys
rows = [s for s in json.load(sys.stdin) if s["slug"].startswith("gpu-")]
print(f"{\"slug\":30} {\"$/h\":>7} {\"$/mo\":>9} {\"vcpu\":>4} {\"GiB\":>5}  regions")
for s in sorted(rows, key=lambda s: s["price_hourly"]):
    print(f"{s[\"slug\"]:30} {s[\"price_hourly\"]:7.2f} {s[\"price_monthly\"]:9.2f} {s[\"vcpus\"]:4d} {s[\"memory\"]//1024:5d}  {\",\".join(s.get(\"regions\", []))}")
'
  echo "== live: is $DO_SIZE offered in $DO_REGION?"
  "$DOCTL" compute size list --output json | python3 -c "
import json, sys
s = {x['slug']: x for x in json.load(sys.stdin)}.get('$DO_SIZE')
print('not in the size list' if s is None else ('yes' if '$DO_REGION' in s.get('regions', []) else 'NO: regions ' + ','.join(s.get('regions', []))) + (f', \${s[\"price_hourly\"]:.2f}/h' if s else ''))
"
  echo "== live: the image $DO_IMAGE"
  "$DOCTL" compute image get "$DO_IMAGE" --format Slug,Name,Distribution,Regions 2>&1 | head -3
else
  if have_doctl; then why="doctl is installed but not authenticated (run 'doctl auth init' yourself)"; else why="doctl is not installed (cloud/do-lane/install-doctl.sh --go)"; fi
  echo "NOT LIVE: $why. Docs table as read 2026-12-19:"
  cat <<'TABLE'
GPU            slug                   GPU mem  RAM     vCPU  disk     $/h    RTX cores  region
RTX 4000 Ada   gpu-4000adax1-20gb     20 GB    32 GiB  8     500 GiB  0.76   yes        tor1
RTX 6000 Ada   gpu-6000adax1-48gb     48 GB    64 GiB  8     500 GiB  1.57   yes        tor1
L40S           gpu-l40sx1-48gb        48 GB    64 GiB  8     500 GiB  1.57   yes        tor1
H100           gpu-h100x1-80gb        80 GB    240 GiB 20    720 GiB  4.41   no  (no RT cores: not for Isaac Sim rendering)
H200           gpu-h200x1-141gb       141 GB   240 GiB 24    720 GiB  4.47   no  (same)
AMD MI300X     gpu-mi300x1-192gb      192 GB   240 GiB 20    720 GiB  2.59   AMD: Isaac Sim does not run
Sources: prices  https://docs.digitalocean.com/products/droplets/details/pricing/
         sizes   https://docs.digitalocean.com/products/droplets/details/features/
         regions https://docs.digitalocean.com/products/droplets/details/gpu-availability/ (verified 2026-12-17: L40S, RTX 4000 Ada, RTX 6000 Ada in TOR1 only)
         image   https://docs.digitalocean.com/products/droplets/getting-started/recommended-gpu-setup/ (gpu-h100x1-base for every single-GPU size)
(H100/H200/MI300X RAM, vCPU and disk are from the same features page; the RTX rows are the ones that matter.)
TABLE
fi
echo
echo "RECOMMENDED: $DO_SIZE in $DO_REGION, image $DO_IMAGE (docs price \$0.76/h, about \$18 per 24 h)."
echo "  Why: cheapest RTX-class card; 20 GB is more than the local 16 GB (high40 ran out of GPU memory here)."
echo "  Watch: 8 vCPU and 32 GiB RAM against 32 threads and 124 GB here; the detector runs on the CPU by default."
echo "  Step up: gpu-l40sx1-48gb or gpu-6000adax1-48gb at \$1.57/h for 64 GiB RAM and 48 GB GPU memory."
