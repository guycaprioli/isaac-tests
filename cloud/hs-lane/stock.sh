#!/bin/bash
# Live GPU stock (GET /core/stocks) and YOUR account's hourly price (GET /pricebook) for the RTX A6000 and L40.
# Read-only, free. Usage: cloud/hs-lane/stock.sh [--all] [--match <regex>]   (default regex: A6000|L40)
# Field names: https://docs.hyperstack.cloud/docs/api-reference/get-gpu-stock.md , .../get-pricebook.md
set -euo pipefail
. "$(dirname "$(readlink -f "$0")")/common.sh"
. "$LANE_DIR/hs-api.sh"
re="A6000|L40"
while [ $# -gt 0 ]; do
  case "$1" in --all) re="."; shift ;; --match) re="${2:?regex}"; shift 2 ;; *) echo "unknown argument $1" >&2; exit 2 ;; esac
done
echo "Hyperstack lane target: $HS_FLAVOR in $HS_REGION (stock lines for other regions are shown too)"
if ! have_key; then
  echo "NOTE: no API key (HYPERSTACK_API_KEY unset and $HS_KEY_FILE missing). The owner creates one in the console after buying credit."
  echo "      Without it this script would call: GET $HS_API/core/stocks and GET $HS_API/pricebook"; exit 0
fi
hs_call GET /core/stocks || { echo "stocks: $(hs_err)" >&2; exit 1; }
echo "== stock (available now; planned_7/30/100 days; 1x/2x/4x/8x = how many VMs of that size fit)"
pj '
import json, re, sys
rx = re.compile(sys.argv[1], re.I)
for st in json.load(sys.stdin).get("stocks", []):
    for m in st.get("models", []):
        if rx.search(m["model"]):
            c = m.get("configurations") or {}
            print("%-10s %-24s available %-4s planned 7d %-5s 30d %-5s 100d %-5s  1x=%s 2x=%s 4x=%s 8x=%s" % (st.get("region"), m["model"], m.get("available"),
                  m.get("planned_7_days"), m.get("planned_30_days"), m.get("planned_100_days"), c.get("1x"), c.get("2x"), c.get("4x"), c.get("8x")))' "$re"
hs_call GET /pricebook || { echo "pricebook: $(hs_err)" >&2; exit 1; }
echo "== your price per hour (value; original_value shown when a discount applies)"
pj '
import json, re, sys
rx = re.compile(sys.argv[1], re.I)
for r in json.load(sys.stdin):
    n = r["name"]
    if "(input)" in n or "(output)" in n: continue
    if rx.search(n) or n == "PublicIP":
        extra = "  (list %s, discount applied)" % r.get("original_value") if r.get("discount_applied") else ""
        print("%-28s $%s/h%s" % (n, r["value"], extra))' "$re"
if hs_resolve 2>/dev/null; then echo "== $HS_FLAVOR: $SPEC; \$$PRICE/h GPU + \$$IPPRICE/h public IP; stock now: $(hs_stock "$GPU") (1x)"; fi
