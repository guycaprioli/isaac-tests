# Shared settings for the Hyperstack lane scripts (sourced, not run). Every value can be overridden from
# the environment. The API key lives OUTSIDE the repo: HYPERSTACK_API_KEY, or the file
# ~/.config/hyperstack/api_key (mode 600). It is never printed and never put on a command line (curl reads
# it from a config on stdin, so it does not show in `ps`).
# shellcheck shell=bash disable=SC2034,SC2029  # values used by the scripts that source this
LANE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$LANE_DIR/../.." && pwd)"
HS_API="${HS_API:-https://infrahub-api.nexgencloud.com/v1}"   # https://docs.hyperstack.cloud/docs/api-reference/authentication
HS_REGION="${HS_REGION:-CANADA-1}"
HS_ENV="${HS_ENV:-default-CANADA-1}"                          # environment_name of the create call
HS_FLAVOR="${HS_FLAVOR:-n3-RTX-A6000x1}"                      # 1 x RTX A6000 48 GB, 28 vCPU, 58 GB RAM, 100 GB root; $0.50/h. Step up: n3-L40x1 ($1.00/h)
HS_IMAGE="${HS_IMAGE:-Ubuntu Server 24.04 LTS (Noble Numbat)}"  # plain image: no driver to purge; bootstrap installs 580. Alternative: "Ubuntu Server 24.04 LTS R570 CUDA 12.8 with Docker"
HS_KEY="${HS_KEY:-agent1}"                                    # keypair name already imported in the Hyperstack account
HS_NAME="${HS_NAME:-isaac-lane-1}"
HS_KEY_FILE="${HS_KEY_FILE:-$HOME/.config/hyperstack/api_key}"
SSH_KEY="${SSH_KEY:-$HOME/.ssh/id_ed25519_do}"                # private half of the key named HS_KEY (public: ~/.ssh/id_ed25519_do.pub)
LANE_USER="${LANE_USER:-$(id -un)}"                           # cloud-init creates this user, so /home/<user>/... paths in the repo hold
REMOTE_REPO="${REMOTE_REPO:-/home/$LANE_USER/code/isaac-tests}"
HOST_TAG="${HOST_TAG:-@hs-canada-1}"                          # suffix on every scenario row run on the VM
UF_IMAGE="${UF_IMAGE:-danielwang123321/uf-ubuntu-docker@sha256:ad56ecec2ba7818b7221650b7f9d26d5cac3f75af7aeb545854a860bd35c125a}"
UV_VERSION="${UV_VERSION:-0.13.17}"
# Default bootstrap arguments for this lane: the NVIDIA driver >= 580 (the image's driver is older or absent)
# and docker.io (the plain image has no Docker). `bootstrap.sh <ip> --no-driver` turns the driver step off.
BOOTSTRAP_DEFAULT_ARGS="${BOOTSTRAP_DEFAULT_ARGS:---driver 580 --install-docker}"
. "$LANE_DIR/../lane-common/lib.sh"
