# Shared settings for the DigitalOcean lane scripts (sourced, not run). Every value can be
# overridden from the environment. No token lives here or anywhere in the repo: doctl reads it
# from `doctl auth init` (~/.config/doctl) or DIGITALOCEAN_ACCESS_TOKEN.
# shellcheck shell=bash disable=SC2034,SC2029  # values used by the scripts that source this; remote() expands client-side on purpose
LANE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$LANE_DIR/../.." && pwd)"
DO_SIZE="${DO_SIZE:-gpu-4000adax1-20gb}"     # RTX 4000 Ada, 20 GB, 8 vCPU, 32 GiB, $0.76/h (README, sources)
DO_REGION="${DO_REGION:-tor1}"               # the only region listing the RTX-class GPUs (docs, verified 2026-12-17)
DO_IMAGE="${DO_IMAGE:-gpu-h100x1-base}"      # NVIDIA AI/ML-ready image, used for every single-GPU size
DO_TAG="${DO_TAG:-isaac-lane}"
DO_NAME="${DO_NAME:-isaac-lane-1}"
LANE_USER="${LANE_USER:-$(id -un)}"          # same user name as here, so /home/<user>/... paths in the repo hold
REMOTE_REPO="${REMOTE_REPO:-/home/$LANE_USER/code/isaac-tests}"
HOST_TAG="${HOST_TAG:-@do-$DO_REGION}"       # suffix on every scenario row run on the droplet
UF_IMAGE="${UF_IMAGE:-danielwang123321/uf-ubuntu-docker@sha256:ad56ecec2ba7818b7221650b7f9d26d5cac3f75af7aeb545854a860bd35c125a}"  # digest of the local pull (docker-controller.log)
UV_VERSION="${UV_VERSION:-0.13.17}"          # the uv that made the local venvs (pyvenv.cfg)
DOCTL="${DOCTL:-$(command -v doctl 2>/dev/null || echo "$HOME/.local/bin/doctl")}"
SSH_OPTS=(-o BatchMode=yes -o ServerAliveInterval=30 -o ServerAliveCountMax=6 -o StrictHostKeyChecking=accept-new)

have_doctl() { [ -x "$DOCTL" ]; }
# True when doctl can reach the API with the owner's credentials. Never prints the token.
have_auth() { have_doctl && "$DOCTL" account get --format Status --no-header >/dev/null 2>&1; }
need_host() { [ -n "${1:-}" ] || { echo "usage: $(basename "$0") <droplet-ip-or-ssh-alias> ..." >&2; exit 2; }; }
remote() { local host="$1"; shift; ssh "${SSH_OPTS[@]}" "$LANE_USER@$host" "$@"; }
# A shell-quoted copy of the arguments, safe to splice into a remote command line.
quote() { local out="" a; for a in "$@"; do out+=" $(printf '%q' "$a")"; done; printf '%s' "${out# }"; }
