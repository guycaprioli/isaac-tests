# Hyperstack REST helpers (sourced after common.sh). Field names come from the OpenAPI blocks at
# https://docs.hyperstack.cloud/docs/api-reference/<page>.md (read 2026-12-19); each use cites its page.
# shellcheck shell=bash disable=SC2034
have_key() { [ -n "${HYPERSTACK_API_KEY:-}" ] || [ -s "$HS_KEY_FILE" ]; }
hs_key() { if [ -n "${HYPERSTACK_API_KEY:-}" ]; then printf '%s' "$HYPERSTACK_API_KEY"; else tr -d '[:space:]' < "$HS_KEY_FILE"; fi; }
# hs_call METHOD PATH [JSON-FILE]: sets HS_CODE and HS_BODY, returns 0 on HTTP 2xx. Header `api_key: <key>` per
# .../api-reference/authentication; the key goes to curl on stdin (-K -), never on argv.
hs_call() {
  local m="$1" p="$2" f="${3:-}" out
  local args=(-sS -m 90 -X "$m" -H 'accept: application/json' -w '\n%{http_code}')
  [ -z "$f" ] || args+=(-H 'content-type: application/json' --data-binary "@$f")
  out="$(printf 'header = "api_key: %s"\n' "$(hs_key)" | curl -K - "${args[@]}" "$HS_API$p")" || { HS_CODE=000; HS_BODY=""; mkdir -p "$LANE_DIR/state"; echo "curl failed (network?)" > "$LANE_DIR/state/.last-error"; return 1; }
  HS_CODE="${out##*$'\n'}"; HS_BODY="${out%$'\n'*}"
  if [[ "$HS_CODE" == 2* ]]; then return 0; fi
  mkdir -p "$LANE_DIR/state"; printf 'HTTP %s: %s' "$HS_CODE" "$(printf '%s' "$HS_BODY" | tr '\n' ' ' | cut -c1-300)" > "$LANE_DIR/state/.last-error"
  return 1
}
# The last failed call's status and message (read from a file, so it survives $(...) subshells).
hs_err() { cat "$LANE_DIR/state/.last-error" 2>/dev/null || printf 'no error recorded'; }
# jq-less JSON helper: python3 -c with the body on stdin; args after the program are passed to it.
pj() { python3 -c "$1" "${@:2}" <<<"$HS_BODY"; }

# GPU model, GPU count of $HS_FLAVOR in $HS_REGION: "<gpu>\t<count>" or empty. Response shape of GET /core/flavors
# (.../list-flavors.md): groups with region_name holding flavor objects {name, gpu, gpu_count, cpu, ram, disk, ...};
# walked generically so a changed nesting does not break it. (Query parameter is documented as both `region`
# and `region_name`, so no filter is sent; the region is matched here.)
hs_flavor_info() {
  hs_call GET /core/flavors || return 1
  pj '
import json, sys
want, region = sys.argv[1], sys.argv[2]
def walk(o, reg=None):
    if isinstance(o, dict):
        reg = o.get("region_name", reg)
        if o.get("name") == want and "gpu" in o and (reg in (None, region)):
            print("\t".join(str(o.get(k, "?")) for k in ("gpu", "gpu_count", "cpu", "ram", "disk"))); sys.exit(0)
        for v in o.values(): walk(v, reg)
    elif isinstance(o, list):
        for v in o: walk(v, reg)
walk(json.load(sys.stdin))' "$HS_FLAVOR" "$HS_REGION"
}
# Hourly price (your account's rate) of GPU model $1 x count $2, from GET /pricebook (.../get-pricebook.md:
# bare array of {name, value, original_value, discount_applied}). Prints "<gpu-total> <publicip>".
hs_price() {
  hs_call GET /pricebook || return 1
  pj '
import json, sys
gpu, n = sys.argv[1], int(sys.argv[2])
norm = lambda s: "".join(c for c in s.lower() if c.isalnum())
rows = json.load(sys.stdin)
g = [r for r in rows if norm(r["name"]) == norm(gpu)]
ip = [r for r in rows if r["name"] == "PublicIP"]
if not g: sys.exit(3)
print("%.5f %.5f" % (g[0]["value"] * n, ip[0]["value"] if ip else 0))' "$1" "$2"
}
# Units available now for GPU model $1 in $HS_REGION, from GET /core/stocks (.../get-gpu-stock.md:
# {stocks:[{region, models:[{model, available, configurations:{1x,2x,..}}]}]}). Prints the 1x count, or "?" when
# the model is not listed (unknown), exit 0 either way.
hs_stock() {
  hs_call GET /core/stocks || return 1
  pj '
import json, sys
gpu, region = sys.argv[1], sys.argv[2]
norm = lambda s: "".join(c for c in s.lower() if c.isalnum())
for st in json.load(sys.stdin).get("stocks", []):
    if st.get("region") != region: continue
    for m in st.get("models", []):
        if norm(m["model"]) == norm(gpu) or norm(gpu) in norm(m["model"]):
            c = m.get("configurations") or {}
            print(c.get("1x", m.get("available", "0"))); sys.exit(0)
print("?")' "$1" "$HS_REGION"
}
# Existing VM called $HS_NAME that is not deleted: "<id> <status> <floating_ip>" or empty. GET /core/virtual-machines
# (.../list-vms.md, query page/pageSize); instances carry id, name, status, floating_ip.
hs_find_vm() {
  hs_call GET "/core/virtual-machines?page=1&pageSize=200" || return 1
  pj '
import json, sys
name = sys.argv[1]
def walk(o):
    if isinstance(o, dict):
        if o.get("name") == name and "id" in o and "status" in o and str(o["status"]).upper() not in ("DELETED",):
            print(o["id"], o["status"], o.get("floating_ip") or "-"); sys.exit(0)
        for v in o.values(): walk(v)
    elif isinstance(o, list):
        for v in o: walk(v)
walk(json.load(sys.stdin))' "$HS_NAME"
}
# JSON body of the create call (.../create-vms.md): name (<=50), environment_name, image_name, flavor_name,
# key_name, count, assign_floating_ip, enable_port_randomization (false keeps SSH on port 22), user_data
# (base64 of the cloud-init file, <= 65,535 bytes encoded), security_rules (direction/ethertype/protocol/
# remote_ip_prefix are the documented required fields; port_range_min/max are NOT in the request schema but
# are in the response, so HS_SSH_RULE=0 drops the rule block if the API rejects them).
hs_body() { # $1 user-data file, $2 output file
  python3 - "$1" "$2" <<'PY'
import base64, json, os, sys
ud = open(sys.argv[1], "rb").read()
b = base64.b64encode(ud).decode()
assert len(b) <= 65535, "user_data over 65,535 bytes"
body = {"name": os.environ["HS_NAME"], "environment_name": os.environ["HS_ENV"], "image_name": os.environ["HS_IMAGE"],
        "flavor_name": os.environ["HS_FLAVOR"], "key_name": os.environ["HS_KEY"], "count": 1,
        "assign_floating_ip": True, "enable_port_randomization": False, "user_data": b}
if os.environ.get("HS_SSH_RULE", "1") == "1":
    body["security_rules"] = [{"direction": "ingress", "ethertype": "IPv4", "protocol": "tcp", "remote_ip_prefix": "0.0.0.0/0",
                               "port_range_min": 22, "port_range_max": 22}]
json.dump(body, open(sys.argv[2], "w"))
PY
}
# Poll GET /core/virtual-machines/{id} (.../get-vm.md: instance.status, instance.floating_ip) until ACTIVE with an IP.
hs_wait_active() { # $1 id, prints the IP
  local id="$1" i st ip
  for i in $(seq 1 120); do
    if hs_call GET "/core/virtual-machines/$id"; then
      st="$(pj 'import json,sys; print(json.load(sys.stdin)["instance"]["status"])' 2>/dev/null || true)"
      ip="$(pj 'import json,sys; print(json.load(sys.stdin)["instance"].get("floating_ip") or "")' 2>/dev/null || true)"
      say "vm $id status ${st:-?} ip ${ip:--} (check $i)"
      [ "$st" != ERROR ] || { say "VM went to ERROR (no charge in ERROR); inspect it in the console"; return 1; }
      if [ "$st" = ACTIVE ] && [ -n "$ip" ]; then printf '%s' "$ip"; return 0; fi
    else say "poll: $(hs_err)"; fi
    sleep 10
  done
  return 1
}

say() { local l; l="$(printf '%s %s' "$(date +%H:%M:%S)" "$*")"; echo "$l" >&2; [ -z "${log:-}" ] || echo "$l" >> "$log"; }
# Resolve $HS_FLAVOR in $HS_REGION: sets GPU, GPUN, SPEC and PRICE (GPU rate x count, USD/h) and IPPRICE (PublicIP, billed on top).
hs_resolve() {
  local info p
  info="$(hs_flavor_info)" || { say "GET /core/flavors failed: $(hs_err)"; return 1; }
  [ -n "$info" ] || { say "flavor $HS_FLAVOR not found in $HS_REGION (GET /core/flavors)"; return 1; }
  IFS=$'\t' read -r GPU GPUN cpu ram disk <<<"$info"; SPEC="$GPUN x $GPU, $cpu vCPU, $ram GB RAM, $disk GB root disk"
  p="$(hs_price "$GPU" "$GPUN")" || { say "no pricebook entry for GPU '$GPU' (GET /pricebook): $(hs_err)"; return 1; }
  PRICE="${p%% *}"; IPPRICE="${p##* }"
}
# One create attempt. Returns 0 created (VM_ID set), 3 no capacity (try later), 1 anything else (stop).
# $1 = user-data file. Needs hs_resolve first.
hs_create_once() {
  local st bodyf
  st="$(hs_stock "$GPU")" || { say "GET /core/stocks failed: $(hs_err)"; st="?"; }
  if [ "$st" = 0 ]; then say "stock: 0 x $GPU 1x in $HS_REGION"; return 3; fi
  say "stock: ${st} x $GPU (1x) in $HS_REGION; creating"
  bodyf="$(mktemp)"; chmod 600 "$bodyf"; hs_body "$1" "$bodyf"
  if hs_call POST /core/virtual-machines "$bodyf"; then
    rm -f "$bodyf"
    VM_ID="$(pj 'import json,sys; print(json.load(sys.stdin)["instances"][0]["id"])')" || { say "created but no instance id in the reply: $(hs_err)"; return 1; }
    return 0
  fi
  rm -f "$bodyf"
  say "create refused: $(hs_err)"
  if printf '%s' "$HS_BODY" | grep -qiE 'balance|credit|payment'; then say "the account has no usable credit: owner adds prepaid credit in the console (Billing)"; return 1; fi
  if printf '%s' "$HS_BODY" | grep -qiE 'capacity|out of stock|not available|no available|unavailable|not enough|no host' || [[ "$HS_CODE" =~ ^(429|502|503|504)$ ]]; then return 3; fi
  return 1
}
# After a create: wait for ACTIVE + floating IP, write state/vm-id and state/vm-ip.
hs_finish() {
  local ip
  mkdir -p "$LANE_DIR/state"; printf '%s\n' "$VM_ID" > "$LANE_DIR/state/vm-id"
  ip="$(hs_wait_active "$VM_ID")" || { say "VM $VM_ID did not become ACTIVE with an IP in 20 min; it may still be billing: run teardown.sh"; return 1; }
  printf '%s\n' "$ip" > "$LANE_DIR/state/vm-ip"
  say "RESULT provision: vm $VM_ID $HS_NAME $HS_FLAVOR $HS_REGION ip $ip; billing about \$$PRICE/h (+\$$IPPRICE/h public IP) until teardown.sh --go (or hibernate.sh --go)"
  say "ssh as $LANE_USER once cloud-init is done (2-3 min): ssh -i $SSH_KEY $LANE_USER@$ip"
}
# The user-data file: shared cloud-init-v1.yaml with the lane user and uv version filled in.
hs_userdata() { sed -e "s/__LANE_USER__/$LANE_USER/g" -e "s/__UV_VERSION__/$UV_VERSION/g" "$COMMON_DIR/cloud-init-v1.yaml" > "$1"; }
