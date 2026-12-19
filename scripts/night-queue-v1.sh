#!/bin/bash
# The second-night GPU queue, started by hand or by `nohup scripts/night-queue-v1.sh &`. Waits until START (UTC, HH:MM, default 08:15)
# so the owner's own jobs get the GPU first, then runs one scenario at a time under the lock (scenarios.sh sleeps 5 s between runs).
#  A  pick order: heap_covered at seeds 100 101 102 and high40 at 100 101, TOPNESS=0 (tag @old) against the new ranking
#  B  view_* comparison: heap_covered for each VIEW, then high40 for down, wrist_prescan, four
#  C  the rest of seed 101, then the extra scenarios
set -u
cd "$(dirname "$0")/.."
START="${START:-08:15}"
target=$(date -u -d "today $START" +%s)
while [ "$(date -u +%s)" -lt "$target" ]; do sleep 30; done
echo "== night queue starts $(date -Is)"
for seed in 100 101 102; do
  TOPNESS=0 TAG=@old SEEDS=$seed scripts/scenarios.sh heap_covered
  SEEDS=$seed scripts/scenarios.sh heap_covered
done
for seed in 100 101; do
  [ "$seed" = 100 ] || TOPNESS=0 TAG=@old SEEDS=$seed scripts/scenarios.sh high40
  [ "$seed" = 100 ] || SEEDS=$seed scripts/scenarios.sh high40
done
for v in down oblique wrist_prescan corners three four; do VIEW=$v TAG=@view_$v scripts/scenarios.sh heap_covered; done
for v in down wrist_prescan four; do VIEW=$v TAG=@view_$v scripts/scenarios.sh high40; done
SEEDS=101 scripts/scenarios.sh on_edge tight_stack reach_edge off_camera clutter dark_backs glare dim noise_x2 noise_x4 calib_off drop_30 suction_leak controller_error heap_covered dumped_spill pads_full sixty
scripts/scenarios.sh on_end two_piles under_station pads_preloaded wrong_on_pad extreme_yaw thin stuck_stack glare_hard
echo "== night queue done $(date -Is)"
