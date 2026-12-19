#!/bin/bash
# Install the doctl CLI into ~/.local/bin from the GitHub release tarball, checksum-verified, no sudo.
# Usage: cloud/do-lane/install-doctl.sh          dry run: prints what it would download
#        cloud/do-lane/install-doctl.sh --go     downloads, verifies sha256, installs
# Env:   DOCTL_VERSION (default 2.19.0, the latest release on 2026-12-19)
# Authentication is the owner's and is NOT done here: run `doctl auth init` yourself, or export
# DIGITALOCEAN_ACCESS_TOKEN in your own shell. This script never reads, asks for or prints a token.
set -euo pipefail
VER="${DOCTL_VERSION:-2.19.0}"
BASE="https://github.com/digitalocean/doctl/releases/download/v$VER"
TAR="doctl-$VER-linux-amd64.tar.gz"
SUM="doctl-$VER-checksums.sha256"
DEST="$HOME/.local/bin"
echo "doctl $VER -> $DEST/doctl"
echo "  $BASE/$TAR  (about 13 MB)"
echo "  $BASE/$SUM"
if [ "${1:-}" != "--go" ]; then echo "dry run: add --go to download and install"; exit 0; fi
work="$(mktemp -d)"; trap 'rm -rf "$work"' EXIT
curl -fsSL -o "$work/$TAR" "$BASE/$TAR"
curl -fsSL -o "$work/$SUM" "$BASE/$SUM"
(cd "$work" && grep " $TAR\$" "$SUM" | sha256sum -c -)
mkdir -p "$work/x" "$DEST"
tar -xzf "$work/$TAR" -C "$work/x" doctl
install -m 0755 "$work/x/doctl" "$DEST/doctl"
"$DEST/doctl" version
echo "next: run 'doctl auth init' yourself (it prompts for the token), then cloud/do-lane/sizes.sh"
