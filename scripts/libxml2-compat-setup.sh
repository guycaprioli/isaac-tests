#!/bin/bash
# Build ~/opt/libxml2-compat/lib, a private folder holding libxml2.so.2 (2.9.x ABI) and
# its ICU 74 dependencies, for Isaac Sim's asset converter on Ubuntu 26.04. No sudo, no
# system packages. See results/area-9-machine.md, step 1, for why this exact library.
#
# Why: omni.kit.asset_converter preloads libfbxsdk.so, which is linked against
# libxml2.so.2 with versioned symbols (LIBXML2_2.4.30, LIBXML2_2.6.0). Ubuntu 26.04 ships
# libxml2.so.16 (2.14+), which has a different soname and NO version nodes, so a renamed
# symlink to it is an ABI mismatch even though dlopen accepts it. A real 2.9.14 build with
# the right soname and version nodes is needed.
#
# Source A (default): the mesa-2404 snap, present on this machine, carries Ubuntu 24.04's
#   libxml2 2.9.14 and ICU 74 (copied, not symlinked, so a snap refresh cannot break it).
# Source B (fallback, SOURCE=deb): the noble .deb files from archive.ubuntu.com, extracted
#   with dpkg-deb -x into their own folder, never installed.
#
# Usage: scripts/libxml2-compat-setup.sh            (snap source)
#        SOURCE=deb scripts/libxml2-compat-setup.sh (download the .debs instead)
set -eu
DEST=${DEST:-$HOME/opt/libxml2-compat}
SOURCE=${SOURCE:-snap}
mkdir -p "$DEST/lib"
if [ "$SOURCE" = snap ]; then
  SNAPDIR=/snap/mesa-2404/current/usr/lib/x86_64-linux-gnu
  for f in libxml2.so.2.9.14 libicuuc.so.74.2 libicudata.so.74.2; do
    [ -f "$SNAPDIR/$f" ] || { echo "missing $SNAPDIR/$f; run with SOURCE=deb"; exit 1; }
    cp -L "$SNAPDIR/$f" "$DEST/lib/$f"
  done
else
  # Fixed noble file names; the pool path is derived from the package name.
  POOL=http://archive.ubuntu.com/ubuntu/pool/main
  DL="$DEST/deb"; mkdir -p "$DL"
  for u in "$POOL/libx/libxml2/libxml2_2.9.14+dfsg-1.3ubuntu3.10_amd64.deb" \
           "$POOL/i/icu/libicu74_74.2-1ubuntu3_amd64.deb"; do
    ( cd "$DL" && curl -fsSLO "$u" )
  done
  for d in "$DL"/*.deb; do dpkg-deb -x "$d" "$DL/x"; done
  for f in libxml2.so.2.9.14 libicuuc.so.74.2 libicudata.so.74.2; do
    cp -L "$(find "$DL/x" -name "$f" | head -1)" "$DEST/lib/$f"
  done
fi
cd "$DEST/lib"
ln -sfn libxml2.so.2.9.14 libxml2.so.2
ln -sfn libicuuc.so.74.2 libicuuc.so.74
ln -sfn libicudata.so.74.2 libicudata.so.74
echo "built $DEST/lib:"; ls -l "$DEST/lib"
echo "source it for Isaac runs with:  source scripts/isaac-env.sh"
