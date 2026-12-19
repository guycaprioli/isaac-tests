#!/bin/bash
# Overnight demo recordings, one after another under the GPU lock, from the main checkout.
# Each line of RUNS: TAG N_PHONES PILE SEED [extra env]. Output: demo/phone-sort-<TAG>.mp4,
# phone-sort-<TAG>.json, poster-<TAG>.jpg, logs/demo-record-<TAG>.log; a table row per run in
# results/demo-batch-<date>.md; continues past failures; writes demo/batch-done when finished.
set -u
repo="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
cd "$repo"
mkdir -p logs
day=$(date +%F)
out="results/demo-batch-$day.md"
RUNS="${RUNS:-heap20 20 each 7
high40 40 high 11
high30 30 high 12
scatter20 20 scattered 13
dump40 40 dumped 14
drops20 20 each 15 DROP_RATE=0.1 PERCEPTION=detector}"
[ -f "$out" ] || printf '# Overnight demo batch %s\n\n| tag | phones | pile | seed | extra | placed | unknown | wrong pad | drops | strays sorted | operator | cycle s | video s | size MB | wall min | note |\n|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n' "$day" > "$out"
echo "$RUNS" | while read -r tag n pile seed extra; do
  [ -z "$tag" ] && continue
  echo "$(date +%H:%M) start $tag" >> demo/batch.log
  # shellcheck disable=SC2086
  env HEADLESS=1 TAG="$tag" N_PHONES="$n" PILE="$pile" SEED="$seed" $extra \
    scripts/with-gpu-lock.sh "demo-batch-$tag" timeout -k 60 4800 ~/env_isaacsim/bin/python demo-record-v1.py > "logs/demo-record-$tag.log" 2>&1 < /dev/null
  rc=$?
  echo "$(date +%H:%M) end $tag rc=$rc" >> demo/batch.log
  python3 - "$tag" "$n" "$pile" "$seed" "$extra" "$rc" "$out" <<'PY'
import json, re, sys, os
tag, n, pile, seed, extra, rc, out = sys.argv[1:8]
j = {}
p = f"demo/phone-sort-{tag}.json"
if os.path.exists(p):
    j = json.load(open(p))
log = open(f"logs/demo-record-{tag}.log", errors="replace").read()
m = re.search(r"RESULT pads: (\d+) placed, (\d+) unknown, (\d+) on the wrong pad", log)
placed, unknown, wrong = (m.group(1), m.group(2), m.group(3)) if m else ("?", "?", "?")
drops = re.findall(r"dropped in transit", log)
strays = re.search(r"strays_sorted[=: ]+(\d+)", log)
oper = re.search(r"RESULT operator: (\d+)", log)
note = "" if rc == "0" else f"exit {rc}"
tb = re.findall(r"^(?!.*asset_convert)(?!.*asset_import).*Traceback.*$", log, re.M)
if tb and rc != "0":
    note += "; traceback in log"
row = f"| {tag} | {n} | {pile} | {seed} | {extra} | {placed} | {unknown} | {wrong} | {len(drops)} | {strays.group(1) if strays else '-'} | {oper.group(1) if oper else '0'} | {j.get('cycle_s', 0):.1f} | {j.get('duration_s', 0):.0f} | {j.get('size_mb', 0):.1f} | {j.get('wall_s', 0)/60:.0f} | {note} |\n"
open(out, "a").write(row)
PY
done
date > demo/batch-done
