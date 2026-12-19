#!/bin/bash
# Keep the repository root clear of run output. Moves stray root *.log, *.out, *.log.probe and run *.json
# into logs/, and root *.png, *.jpg, *.jpeg into figures/, keeping the file names (git mv for tracked files,
# mv otherwise). Idempotent: with nothing stray it prints "root is tidy" and changes nothing.
# Run it before a commit and after a merge or a rebase, because the experiment scripts still write their
# logs and figures into the current directory or the script folder (see docs/root-tidy-2026-12-19.md).
# Never moves: inputs that scripts read back from the root (KEEP below), requirements and config files,
# anything in a subfolder. A name that already exists in the target folder is left in place and reported.
# Usage: scripts/tidy-root.sh [-n]      -n lists what would move
set -u
cd "$(dirname "$0")/.."
dry=0; [ "${1:-}" = "-n" ] && dry=1
# calib-v3/v4/calib-table-v1 read the board and the poses from the script folder; tool-v2.py's table reads tool-v2-*.json from it.
KEEP=(calib-v1-board.png calib-v1-poses.json 'tool-v2-*.json' 'requirements*.json' package.json tsconfig.json)
keep() { local f=$1 k; for k in "${KEEP[@]}"; do case $f in $k) return 0;; esac; done; return 1; }
moved=0; skipped=0
shopt -s nullglob
for f in *.log *.out *.log.probe *.json *.png *.jpg *.jpeg; do
  [ -f "$f" ] || continue
  keep "$f" && continue
  case $f in *.png|*.jpg|*.jpeg) dest=figures;; *) dest=logs;; esac
  if [ -e "$dest/$f" ]; then echo "left $f: $dest/$f already exists"; skipped=$((skipped+1)); continue; fi
  if [ $dry = 1 ]; then echo "would move $f -> $dest/"; moved=$((moved+1)); continue; fi
  mkdir -p "$dest"
  if git ls-files --error-unmatch -- "$f" >/dev/null 2>&1; then git mv -- "$f" "$dest/"; else mv -- "$f" "$dest/"; fi
  moved=$((moved+1))
done
[ $((moved+skipped)) -eq 0 ] && echo "root is tidy"
[ $dry = 1 ] && echo "$moved to move" || { [ $moved -gt 0 ] && echo "moved $moved to logs/ and figures/ (git add logs figures to commit them)"; }
[ $skipped -eq 0 ]
