# Area 11: edge cases and limits (overnight campaign, started 2026-12-18)

The sorting system's limits and the odd situations it does not handle yet, found by running the headline
pipeline (`scenario-v1.py`: catalogue phones, YOLO detector perception, RealSense depth noise, brand
classifier `runs/classify-v2`, the under-view station, brand pads plus the unknown bin, no ground truth in
the loop) on one deliberately awkward situation at a time. Each run is one pile, one seed, one scenario;
the rows below are appended by `scripts/scenarios.sh`, one per run, and each run's full record is
`results/scenarios/<scenario>-<seed>.json` with the overhead frame before and after.

## Morning summary

_(to be written when the runs are in: what held, what broke, which situations need a loop change.)_

## Change log

Fixes made before the baseline run (found in the demo recordings heap20, dump40, drop recordings). The baseline run
(`campaign3`, seed 100, from a frozen snapshot of the tree before these commits) is the "before"; the "after" is a rerun
from this branch at seed 100.

| # | cause | fix | commit | scenario | before (baseline row) | after (rerun) |
|---|---|---|---|---|---|---|
| 1 | dump40 crashed: a wrist estimate or region outside the image gave a negative-size mgrid | skipped and counted | 16a3111 | dumped_spill | _pending_ | _pending_ |
| 2 | heap20: 3 phones on a pad outside the pile camera's view were marked failed by the read-back | read-back only for pads in the pile camera's view | b7dc895 | heap_covered | _pending_ | _pending_ |
| 3 | clean-up counted phones sitting on a pad as strays; wrist phantoms at the hover | subtract by pad rectangle and stack height; hover phantoms are false detections | b7dc895 | drop_30 | _pending_ | _pending_ |
| 4 | a pad's stack could grow without limit; no accounting of N | `SortSettings.max_stack` 12 (warn at 10); RESULT accounting line placed + operator + unaccounted = N | dd56f23 | pads_full | _pending_ | _pending_ |
| 5 | scenario-v1.py exit 127 (pxr loaded before Kit; ICU from isaac-env.sh) | import order, no isaac-env.sh | 76a0858, 033e226 | harness | all runs | none |

## How to read the table

- `picks ok`: successful picks over picks attempted (skips at the hover are not attempts, they are the
  next column). `unknown`, `wrong pad`: phones on the unknown pad and on a pad that is not their brand, by
  truth read from the stage after the run. A wrong pad is the silent error; unknown is the safe one.
- `drops`: phones that were gripped and ended off a pad and outside the pile (dropped, flung), or still in
  the cup. `strays`: every phone that ended outside the pile and off a pad, or fell off the table.
- `operator`: what a person must handle at the end: unknown-pad phones, strays, phones still held, phones
  left unpicked, non-phone objects moved onto a pad or out of the pile.
- `cycle s`: mean cycle of the successful picks, simulated seconds. `wall min`: real minutes.
- A row `NO RESULT` is a run that was killed or crashed before it scored; the log has the end of the story.

## Preparation hand-over (2026-12-18, CPU only, nothing run on the GPU yet)

Built: `scenario-v1.py` (one scenario per run, `SCENARIO=<name> SEED=<n> N_PHONES=<n> HEADLESS=1`), `cell/scenarios.py`
(pile builders, clutter objects, lamp, calibration and noise perturbations, scoring), `scripts/scenarios.sh` and
`scripts/scenario-row.py` (sequential runs under the GPU lock, one table row each), `SimArm.set_seal_failures`
(seeded seal-leak injection), `tests/test_scenarios.py`. Merged `fix/wrist-cam-tilt` (b621a16): the pile is under cam1 at
(0, 0.457), the pads come from `G.pad_layout()` on the south half under cam2, the station is at (0, -0.33); drop recovery is
wired (`SimArm.set_drops`, `settings.expected_phones`, `scan_hooks`, `on_cleanup_start`, scoring reads `SortResults`:
drops, strays found and re-sorted, operator items, clean-up log; the covered-skip count and the fallback rounds come from
the log). Only cam1 is simulated: in the real cell cam1 (y -0.18 to 1.10 m) and cam2 (y -1.10 to 0.18 m) together cover
all of the arm's reach, so `off_camera` puts two phones south of cam1's footprint, clear of the pads and the station, which
cam2 would see in the real cell. Nothing has met the renderer or physics. Likely first-run fixes: the welded pair
(a fixed joint added at run time), the torus and tray colliders, the glare lamp (5000, 6 deg off vertical, a guess), the
lean angle of `on_edge`. Needs loop changes not made here (sorting.py is other agents'): releasing a gripped object that is
not a phone (`clutter`), a cap or warning on a pad's stack height (`pads_full`). Start: `scripts/scenarios.sh` (all 21,
seed 100).

## Scenarios

| scenario | what it exercises | what a sound system does |
|---|---|---|
| `screens_up` | every phone face up: only screens show to the overhead and the wrist (N 10) | screens route through the station; unknown for any it cannot place, never a wrong pad |
| `backs_up` | every phone face down: every back shows its logo and camera bump (N 10) | picked straight to the brand pad with few detours |
| `on_edge` | a third of the phones stand on a long edge or lean on a neighbour (N 12) | skip or leave the tilted ones; no cup closing on a vertical edge, no fling |
| `tight_stack` | 12 phones dropped on a 0.10 m patch, three or four deep (N 12) | pick from the top down; covered phones held until uncovered |
| `reach_edge` | phones along the reach boundary, some just outside it and one beside the frame upright (N 13) | pick the reachable ones; leave the unreachable ones after two misses and report them |
| `off_camera` | two phones outside cam1's footprint (south of y = -0.18) but inside reach, clear of the pads; only cam1 is simulated, cam2 would see them in the real cell (N 8) | never seen by the overhead; picked only if a wrist scan at the end finds them, else left and reported |
| `clutter` | non-phone objects mixed in: flat dark box, cable coil, charger, phone case, coin (N 10) | detector rejects most; any gripped object that is not a phone is released and reported (loop change pending) |
| `dark_backs` | every back plain dark with no logo (N 8) | unknown bin for all of them, never a wrong brand |
| `glare` | the even light replaced by one strong directional lamp: screens reflect it (N 10) | detector and classifier hold up or the phones fall to the unknown bin; no wrong pads |
| `dim` | dome light at a quarter intensity (N 10) | same picks as the baseline, perhaps more unknown |
| `noise_x2` | RealSense depth noise doubled (D435 and D405) (N 10) | wrist and overhead heights degrade; more skips or grip misses |
| `noise_x4` | RealSense depth noise four times (N 10) | where the depth chain breaks down |
| `calib_off` | overhead camera pose used by perception off by 5 mm and 1 deg from the render (N 10) | wrist refinement at the hover pulls the pick back onto the phone; lands within the cup's tolerance |
| `drop_30` | 30 percent of carries let go of the phone, with the clean-up pass (N 10) | dropped phones found by the end-of-run scan and re-sorted; any it cannot reach reported to the operator |
| `suction_leak` | a quarter of the grips never seal (N 10) | the retry takes the second grip; gives up on a phone after two misses and moves on |
| `controller_error` | a controller error injected after the third grip with auto_recover off (N 6) | the loop stops at once, reports the code, leaves the error standing, no further moves |
| `stuck_pair` | two welded pairs of phones: one rigid footprint 0.15 m wide (N 8) | oversize check flags the pair; picks one phone off it or leaves it, reported |
| `heap_covered` | 20 phones in a mound (pile kind high): most are covered at the hover (N 20) | free phones are picked first; once all free ones are held or out of tries the loop tries the highest covered one; reports how many hovers were skipped as covered (the demo saw 26 of 46) |
| `dumped_spill` | 40 phones dumped from 0.25 m up in random orientations (pile kind dumped) (N 40) | some land off the patch or off the table; the clean-up scan finds the strays and re-sorts the reachable ones; the rest are reported to the operator |
| `pads_full` | 24 phones of one brand: one pad's stack grows to 24 (N 24) | the set-down height rises with the stack; shows where it fails (reach in z, cap, instability) |
| `sixty` | 60 phones on the standard patch (N 60) | throughput and the pile's heap behaviour; many covered phones held back |

## Scenario runs

| scenario | seed | N | picks ok | skipped | unknown | wrong pad | drops | strays | operator | cycle s | wall min | failure causes | log |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
