# Vendor-neutral helpers shared by every lane (sourced by <lane>/common.sh, not run): SSH options,
# the remote() runner, quote(), need_host(). Vendor settings (size, region, API) live in the lane.
# shellcheck shell=bash disable=SC2034,SC2029  # remote() expands client-side on purpose
COMMON_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SSH_OPTS=(-o BatchMode=yes -o ServerAliveInterval=30 -o ServerAliveCountMax=6 -o StrictHostKeyChecking=accept-new)
# Optional identity file for the lane's key (set SSH_KEY in the lane's common.sh).
[ -z "${SSH_KEY:-}" ] || SSH_OPTS+=(-i "$SSH_KEY" -o IdentitiesOnly=yes)
need_host() { [ -n "${1:-}" ] || { echo "usage: $(basename "$0") <vm-ip-or-ssh-alias> ..." >&2; exit 2; }; }
remote() { local host="$1"; shift; ssh "${SSH_OPTS[@]}" "$LANE_USER@$host" "$@"; }
# A shell-quoted copy of the arguments, safe to splice into a remote command line.
quote() { local out="" a; for a in "$@"; do out+=" $(printf '%q' "$a")"; done; printf '%s' "${out# }"; }
