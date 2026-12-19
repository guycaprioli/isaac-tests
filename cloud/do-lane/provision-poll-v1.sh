#!/bin/bash
# Create the lane droplet ON DEMAND as soon as a region has capacity: DigitalOcean's RTX-class
# GPU sizes were out of capacity in every region on 2026-12-19 (the L40S flipped in and out of
# stock within 20 min), so this retries `doctl compute droplet create` until one of the accepted
# sizes is created or the time limit runs out. Spot is not an option: on DigitalOcean spot GPU
# droplets are AMD only (MI300X family), and Isaac Sim needs an NVIDIA card with RT cores.
#
# DEFAULT IS A DRY RUN. --go creates. There is no interactive prompt because the loop runs
# unattended; the owner's approval is the --max-price cap on the command line (the size is
# created only if its live hourly price is at or under the cap).
#
# Usage: cloud/do-lane/provision-poll-v1.sh --ssh-key <key name> --max-price <usd/h> [--go]
#          [--sizes "slug slug ..."] [--regions "tor1 ..."] [--poll-s 180] [--max-hours 12]
#          [--then-bootstrap]
# Sizes are tried in the order given (default: cheapest RTX-class first). --then-bootstrap runs
# sync.sh, bootstrap.sh --accept-eula --install-docker and smoke.sh on the new droplet.
# Writes the droplet's IP to cloud/do-lane/state/droplet-ip (git-ignored) and logs to
# cloud/do-lane/logs/provision-poll-<stamp>.log. Never prints the token.
set -euo pipefail
. "$(dirname "$(readlink -f "$0")")/common.sh"
key_name=""; go=0; max_price=""; poll_s=180; max_hours=12; then_bootstrap=0
sizes="gpu-4000adax1-20gb gpu-l40sx1-48gb gpu-6000adax1-48gb"
regions="$DO_REGION"
while [ $# -gt 0 ]; do
  case "$1" in
    --ssh-key) key_name="${2:?key name}"; shift 2 ;;
    --max-price) max_price="${2:?usd per hour}"; shift 2 ;;
    --sizes) sizes="${2:?size slugs}"; shift 2 ;;
    --regions) regions="${2:?region slugs}"; shift 2 ;;
    --poll-s) poll_s="${2:?seconds}"; shift 2 ;;
    --max-hours) max_hours="${2:?hours}"; shift 2 ;;
    --then-bootstrap) then_bootstrap=1; shift ;;
    --go) go=1; shift ;;
    *) echo "unknown argument $1" >&2; exit 2 ;;
  esac
done
[ -n "$key_name" ] && [ -n "$max_price" ] || { echo "usage: $0 --ssh-key <name> --max-price <usd/h> [--go] ..." >&2; exit 2; }
have_auth || { echo "doctl is not authenticated: the owner runs '$DOCTL auth init' first. Nothing done." >&2; exit 1; }
mkdir -p "$LANE_DIR/logs" "$LANE_DIR/state"
log="$LANE_DIR/logs/provision-poll-$(date +%Y%m%d-%H%M%S).log"
say() { printf '%s %s\n' "$(date +%H:%M:%S)" "$*" | tee -a "$log"; }

key_id="$("$DOCTL" compute ssh-key list --format ID,Name --no-header | awk -v n="$key_name" '{id=$1; $1=""; sub(/^ /,""); if ($0==n) print id}')"
[ -n "$key_id" ] || { echo "no SSH key named '$key_name' in the account" >&2; exit 1; }
ud="$(mktemp --suffix=-user-data.yaml)"; trap 'rm -f "$ud"' EXIT
sed -e "s/__LANE_USER__/$LANE_USER/g" -e "s/__UV_VERSION__/$UV_VERSION/g" "$COMMON_DIR/cloud-init-v1.yaml" > "$ud"

# Live prices once; a size over the cap is dropped from the list before any attempt.
prices="$("$DOCTL" compute size list --output json | python3 -c '
import json, sys
for s in json.load(sys.stdin):
    print(s["slug"], f"{s["price_hourly"]:.2f}", ",".join(s.get("regions") or []))')"
accepted=()
for s in $sizes; do
  line="$(printf '%s\n' "$prices" | awk -v s="$s" '$1==s')"
  [ -n "$line" ] || { say "size $s: unknown to the API, skipped"; continue; }
  p="$(printf '%s' "$line" | awk '{print $2}')"
  if awk -v p="$p" -v m="$max_price" 'BEGIN{exit !(p<=m)}'; then accepted+=("$s:$p"); say "size $s: \$$p/h, within the cap"
  else say "size $s: \$$p/h, OVER the cap \$$max_price/h, skipped"; fi
done
[ ${#accepted[@]} -gt 0 ] || { say "no size within \$$max_price/h; nothing to try"; exit 1; }

existing="$("$DOCTL" compute droplet list --tag-name "$DO_TAG" --format Name,PublicIPv4,Status --no-header)"
[ -z "$existing" ] || { say "droplets tagged $DO_TAG already exist (billing), not creating another:"; say "$existing"; exit 1; }

say "plan: regions [$regions], sizes [${accepted[*]}], every ${poll_s}s for up to ${max_hours}h; image $DO_IMAGE, name $DO_NAME, tag $DO_TAG, key $key_name ($key_id)"
if [ "$go" -ne 1 ]; then say "dry run: nothing created (add --go to create on demand at the first size with capacity)"; exit 0; fi

deadline=$(( $(date +%s) + max_hours * 3600 )); attempt=0; created=""
while [ "$(date +%s)" -lt "$deadline" ]; do
  attempt=$((attempt + 1))
  for r in $regions; do
    for sp in "${accepted[@]}"; do
      s="${sp%%:*}"; p="${sp##*:}"
      # shellcheck disable=SC2054
      cmd=("$DOCTL" compute droplet create "$DO_NAME" --region "$r" --size "$s" --image "$DO_IMAGE"
           --ssh-keys "$key_id" --tag-name "$DO_TAG" --user-data-file "$ud" --wait
           --format ID,Name,PublicIPv4,Region,SizeSlug,Status --no-header)
      if out="$("${cmd[@]}" 2>&1)"; then
        say "CREATED (attempt $attempt): $out"; say "billing: 1 x $s in $r at \$$p/h until teardown.sh --go"
        created="$out"; break 3
      else
        short="$(printf '%s' "$out" | tr '\n' ' ' | cut -c1-160)"
        say "attempt $attempt $r $s: $short"
        # Anything but a capacity/availability refusal is a real error: stop rather than hammer the API.
        if ! printf '%s' "$out" | grep -qiE "capacity|not available|unavailable|try again|sold out|422"; then
          say "unexpected error, stopping"; exit 1
        fi
      fi
    done
  done
  sleep "$(( poll_s + RANDOM % 30 ))"
done
[ -n "$created" ] || { say "no capacity within ${max_hours}h; nothing created"; exit 1; }
ip="$(printf '%s' "$created" | awk '{print $3}')"
printf '%s\n' "$ip" > "$LANE_DIR/state/droplet-ip"
say "ip $ip written to state/droplet-ip; cloud-init needs 2-3 min"
say "RESULT provision: $created"
if [ "$then_bootstrap" -eq 1 ]; then
  say "waiting for SSH"; for _ in $(seq 1 60); do remote "$ip" true 2>/dev/null && break; sleep 10; done
  say "waiting for cloud-init"; for _ in $(seq 1 60); do remote "$ip" test -f ~/.lane-cloud-init-done 2>/dev/null && break; sleep 10; done
  say "sync"; "$LANE_DIR/sync.sh" "$ip" 2>&1 | tee -a "$log"
  say "bootstrap"; "$LANE_DIR/bootstrap.sh" "$ip" --accept-eula --install-docker 2>&1 | tee -a "$log"
  say "smoke"; "$LANE_DIR/smoke.sh" "$ip" 2>&1 | tee -a "$log"
  say "RESULT lane ready: $ip"
fi
