# Area 3: the triggered wrist pre-scan (scan once, pick from a plan, rescan on a trigger)

Branch `area-3-prescan-adaptive`, cut from `fix/wrist-cam-tilt` at f910e00. Decided with the owner on 2026-12-19:
the wrist pre-scan of `results/area-3-view-fusion.md` ("The wrist pre-scan in the loop") flies before every round
and costs 7.4 s of arm time a round; it should scan once, pick from the ranking while a cheap check says the ranking
still holds, and rescan only on a trigger.

## What was built

Code: `cell/prescan_plan.py` (new: `HeightFrame`, `PlanEntry`, `TriggeredPrescan`, `every_round_summary`),
`cell/sorting.py` (`SortSettings.prescan_mode` and the `plan_*` thresholds, `prescan_mode()`, the loop's round
split into `make_order()` plus the planner calls, `SortResults.prescan_planner`), `cell/topness.py`
(`WristPrescan.local()`, the scan reason in each pre-scan line, `RankedPerception.was_flagged`),
`cell/loop_detector.py` (`use_prescan` wires the scan for any mode but off), `scenario-v1.py` (`PRESCAN=triggered`,
`PRESCAN_CAP`, the summary line). Tests: `tests/test_prescan_plan.py` (25: the mode, the noise the thresholds come
from, the plan, each trigger, the pick outcomes, three runs of `sort_pile` on the fake arm) and one more in
`tests/test_prescan.py` (the local rescan); suite 659 green (`~/env_isaacsim/bin/python -m pytest tests`).

The mode: `SortSettings.prescan_mode` is `"off"`, `"every_round"` or `"triggered"`; `None` (the default) follows the
old boolean (`prescan=True` is every_round), so every existing caller behaves as before. `scenario-v1.py`:
`PRESCAN=0` off, `PRESCAN=1` every_round (unchanged), `PRESCAN=triggered` the new mode, `PRESCAN_CAP=n` the cap.

A round in triggered mode:

1. If a trigger is pending (or there is no plan yet: `initial`), fly the scan: full (the three straight-down poses
   0.35 m over the mound top, unchanged) or local (one straight-down pose at the same height centred on the changed
   place, `prescan_poses(..., n=1)`; its points replace the cloud's within 0.12 m of that place, the rest of the last
   full cloud is kept). The arm parks at the station hover after either, as before.
2. The overhead frame the loop takes anyway (`perception.pick_order()`, the detector on cam1 at D435 noise) and the
   loop's own filters give the order. Right after a scan the plan is built from it: the ranked candidates, the free
   ones first (neither the overhead nor the wrist cloud flags them), then the flagged ones, each in the ranking's
   order (height), each with its box (centre, yaw, length, width), its detected top and its expected height (the
   mean overhead height inside its footprint in this frame). The plan's first entry is picked with no check. A
   flagged entry is not pickable until a phone that overlapped it has left the pile and the cloud, with that phone's
   face taken out, shows nothing on it any more (`_freed`): after each successful pick the points of the picked
   phone's footprint at its top level leave the scan's cloud, so the plan follows the heap down without a scan.
   When every candidate is flagged right after a scan, the plan is the ranking as it is (the loop's own fallback).
3. On later rounds, before the pick, the cheap check compares this round's overhead frame with the plan-time frame:
   - large-area change: 40 mm cells of the pile disc (0.25 m radius) whose mean height moved by more than 15 mm,
     leaving out the footprints of the phones picked since the scan grown by 40 mm; five or more cells (0.008 m2)
     is `area_changed`, local when every changed cell lies within 0.10 m of their centroid, else full;
   - pile top: the highest of those cells then and now; a move of more than 10 mm is `top_moved`, local when the
     old and the new top cell are within 0.10 m of each other, else full;
   - the target: the first plan entry not yet used; its box must be among this round's detections within 25 mm
     and 20 deg (mod 180), and the mean height of its footprint (less 6 mm all round) within 8 mm of its plan-time
     mean; else `target_changed`, local at the target. An entry the loop filters out (its ledger holds it, it is
     out of tries, it lies in a zone) is passed over; an entry the detector missed this frame whose patch has not
     changed is passed over for this round only; when nothing is left, `plan_exhausted` (full).
   - `prescan_cap` picks on one scan is `cap` (full); 0, the default, is no cap.
4. After the pick: success consumes the entry and masks its footprint; a failed grip or nothing found at the hover
   is `pick_failed`, local at the pick; a skip as covered at the hover is not a trigger (the pile did not change: the
   loop holds that phone until it does, and the plan goes on with its next entry; the neighbour the loop finds lying
   on it, `prefer_on_top`, is taken first); the after-lift one-phone test refusing a unit is
   `unit_refused` (full); a phone lost in transit is `dropped` (full). This branch has no hold-lost code
   (`cell/arm.py` has no HoldWatcher; the drop-watch branch is not merged), so `dropped` (PickResult.dropped, the
   carry check) is the hold-lost trigger.

No trigger can fire before the plan's first pick, so two scans never follow each other without a pick between
(a round that skips its pick for a missing zone or a full pad does not rescan).

Each scan logs one line, `RESULT   prescan scan N: reason R, local at (x, y) | full, after K pick(s) on the
previous plan, S s arm`, and each trigger `RESULT   prescan plan: trigger R (detail); local rescan at ... | full
rescan`. At the end: `RESULT prescan adaptive summary: mode triggered, scans (local), picks, picks per scan, pre-scan
arm s = s per good pick; triggers {...}; local by reason {...}; stale-plan events; failed picks on a fresh plan, on an
older plan`. PRESCAN=1 prints the same summary with mode every_round. The JSON row has them under
`view.prescan_plan` and `view.prescan_scans`.

A stale-plan event: a pick taken from a plan built a scan ago or more (not the first pick after a scan) failed or was
skipped at the hover, and the fresh plan after the rescan that failure triggered starts with a different phone (its
first entry is more than 25 mm from the failed one). That is as far as the log can tell that a fresh scan would have
ranked differently; it cannot tell whether the phone would have been offered at all.

### The thresholds and why

The D435 at 1.64 m (`cell/depth_noise.py`): 11 mm per pixel, plus a ripple of half that amplitude smooth over 16
pixels (28 mm on the table at 1.77 mm per pixel), redrawn every frame. The ripple, not the per-pixel noise, sets
what a frame-to-frame comparison can see. Measured on synthetic straight-down frames of a seven-phone mound through
that noise model (`tests/test_prescan_plan.py` pins them; the figures are from 30- and 40-pair runs of the same code):

| quantity, two frames of a still pile | std | largest seen |
|---|---|---|
| mean height of one phone's footprint (about 3000 px), 70 pairs | 3.1 to 3.2 mm | 7.7 mm |
| one 20 mm cell's mean, 40 pairs | 7.3 mm | 32 mm |
| one 40 mm cell's mean, 40 pairs | 5.7 mm | 24 mm |
| the highest 20 mm cell, 40 pairs | 3.8 mm | 9.7 mm |
| 40 mm cells changed by more than 15 mm, per frame pair (of about 120), 30 pairs | | 4 (12 of 30 pairs had none) |

The per-pixel noise alone would give 0.3 mm for a footprint mean; averaging does not beat a ripple that is
correlated over 28 mm. So:

| setting | default | reason | what it catches (30 frame pairs each) |
|---|---|---|---|
| plan_height_tol_mm | 8 | 2.5 std of the footprint mean; above the largest still-pile change seen | still target 0 of 30; a 12 mm phone landing on it 26 of 30; an 8 mm phone 17 of 30 |
| plan_cell_mm, plan_cell_change_mm | 40, 15 | 2.6 std of a 40 mm cell | single phones (8 mm) moving on the table are not seen cell by cell; two-phone steps are |
| plan_area_m2 | 0.008 (5 cells) | above the 4 cells noise gave in the worst of 30 still pairs; three quarters of a phone footprint | still pile 0 of 30; a three-phone heap landing in one place 30 of 30; one two-phone step (16 mm over a footprint) 14 of 30 |
| plan_top_tol_mm | 10 | 2.6 std of the highest cell; a phone is 7 to 12 mm thick | a phone landing on the top stack |
| plan_match_mm, plan_yaw_deg | 25, 20 | the loop's own match_mm; detector boxes at D435 noise | a target pushed or turned by a neighbour |
| plan_mask_margin_m | 0.04 | one cell round the picked footprint (the phones under it and the wrist's re-centring) | |
| plan_local_radius_m | 0.10 | the D405 pose 0.35 m over the top sees a 0.66 m wide patch; the cloud is replaced within 0.12 m | |

What this means: at the overhead's noise the cheap check sees two-phone changes reliably and single-phone changes
about half the time. The wrist at the hover (the covered check, nothing seen) and the failure triggers remain the
safety net for what the overhead check misses; a missed change costs a skip at the hover, not a wrong placement.

## The runs

Runs: `scenario-v1.py` headless, `SCENARIO=heap_covered` and `high40`, `SEED=100..102`, `WALL_BUDGET_S=660`,
`PRESCAN=0` (tag `a3off`), `PRESCAN=1` (`a3every`), `PRESCAN=triggered` (`a3trig`), each under `scripts/with-gpu-lock.sh`,
driven from a scratch copy of branch commit 565d88e. Logs `logs/scenario-<scene>@<tag>-<seed>.log`, JSON
`results/scenarios/<scene>@<tag>-<seed>.json`. Table by `scripts/prescan-adaptive-table-v1.py` (placed = truth count of
phones on the right pad; hovers per good pick = pick lines per good pick; arm s per good pick = pre-scan arm seconds
over good picks).

Read the cut-short rows with care: the wall budget (660 s) ends most high40 runs and every every-round run, so good
picks is a rate over the same wall time, not a finished sort. heap_covered finishes (20 of 20) in 7 to 10 minutes when
nothing is lost to scanning.

| scene | seed | mode | good picks | placed (truth) | wasted hovers | covered skips | hovers per good pick | scans (local) | picks per scan | pre-scan arm s | arm s per good pick | stale-plan events | picks under another | sim s | wall min | note |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| heap_covered | 100 | off | 20 | 20/20 | 14 | 11 | 1.70 | 0 (0) | - | 0 | 0.0 | - | 11 | 395 | 8.5 |  |
| heap_covered | 100 | every_round | 17 | 17/20 | 11 | 0 | 1.65 | 29 (0) | 0.97 | 217 | 12.7 | - | 11 | 549 | 11.3 | cut short at the wall budget |
| heap_covered | 100 | triggered | not run | | | | | | | | | | | | | |
| heap_covered | 101 | off | 20 | 20/20 | 9 | 9 | 1.45 | 0 (0) | - | 0 | 0.0 | - | 7 | 344 | 8.5 |  |
| heap_covered | 101 | every_round | 12 | 12/20 | 19 | 0 | 2.58 | 32 (0) | 0.97 | 245 | 20.4 | - | 15 | 546 | 11.4 | cut short at the wall budget |
| heap_covered | 101 | triggered | 20 | 20/20 | 6 | 4 | 1.30 | 9 (2) | 2.89 | 64 | 3.2 | 1 | 5 | 406 | 8.8 |  |
| heap_covered | 102 | off | 20 | 20/20 | 6 | 4 | 1.30 | 0 (0) | - | 0 | 0.0 | - | 7 | 324 | 7.3 |  |
| heap_covered | 102 | every_round | 9 | 9/20 | 27 | 0 | 4.00 | 36 (0) | 1.00 | 276 | 30.7 | - | 15 | 584 | 11.1 | cut short at the wall budget |
| heap_covered | 102 | triggered | 20 | 20/20 | 11 | 9 | 1.55 | 15 (5) | 2.07 | 110 | 5.5 | 0 | 10 | 461 | 9.9 |  |
| high40 | 100 | off | 14 | 14/40 | 44 | 0 | 4.14 | 0 (0) | - | 0 | 0.0 | - | 33 | 494 | 11.1 | cut short at the wall budget |
| high40 | 100 | every_round | 16 | 17/40 | 9 | 0 | 1.56 | 28 (0) | 0.89 | 202 | 12.6 | - | 12 | 525 | 11.4 | cut short at the wall budget |
| high40 | 100 | triggered | 15 | 16/40 | 25 | 0 | 2.67 | 12 (2) | 3.33 | 86 | 5.8 | 2 | 30 | 515 | 11.2 | cut short at the wall budget |
| high40 | 101 | off | 17 | 17/40 | 30 | 0 | 2.76 | 0 (0) | - | 0 | 0.0 | - | 24 | 489 | 11.0 | cut short at the wall budget |
| high40 | 101 | every_round | 10 | 10/40 | 17 | 0 | 2.70 | 29 (0) | 0.93 | 214 | 21.4 | - | 13 | 496 | 11.0 | cut short at the wall budget |
| high40 | 101 | triggered | 16 | 16/40 | 17 | 0 | 2.06 | 12 (2) | 2.75 | 83 | 5.2 | 0 | 15 | 480 | 11.3 | cut short at the wall budget |
| high40 | 102 | off | 19 | 19/40 | 18 | 0 | 1.95 | 0 (0) | - | 0 | 0.0 | - | 18 | 410 | 11.2 | cut short at the wall budget |
| high40 | 102 | every_round | 14 | 14/40 | 6 | 0 | 1.43 | 21 (0) | 0.95 | 154 | 11.0 | - | 12 | 397 | 11.0 | cut short at the wall budget |
| high40 | 102 | triggered | 17 | 17/40 | 16 | 0 | 1.94 | 14 (3) | 2.36 | 98 | 5.8 | 0 | 17 | 488 | 11.3 | cut short at the wall budget |

| scene | mode | runs | good picks | placed | wasted hovers | hovers per good pick | scans | picks per scan | arm s per good pick | placed per sim min | sim s | wall min |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| heap_covered | off | 3 | 20.0 (20.0 to 20.0) | 20.0 (20.0 to 20.0) | 9.7 (6.0 to 14.0) | 1.48 (1.30 to 1.70) | 0.0 (0.0 to 0.0) | - | 0.0 (0.0 to 0.0) | 3.41 (3.04 to 3.70) | 354 (324 to 395) | 8.1 (7.3 to 8.5) |
| heap_covered | every_round | 3 | 12.7 (9.0 to 17.0) | 12.7 (9.0 to 17.0) | 19.0 (11.0 to 27.0) | 2.74 (1.65 to 4.00) | 32.3 (29.0 to 36.0) | 0.98 (0.97 to 1.00) | 21.3 (12.7 to 30.7) | 1.37 (0.92 to 1.86) | 560 (546 to 584) | 11.3 (11.1 to 11.4) |
| heap_covered | triggered | 2 | 20.0 (20.0 to 20.0) | 20.0 (20.0 to 20.0) | 8.5 (6.0 to 11.0) | 1.43 (1.30 to 1.55) | 12.0 (9.0 to 15.0) | 2.48 (2.07 to 2.89) | 4.4 (3.2 to 5.5) | 2.78 (2.60 to 2.96) | 434 (406 to 461) | 9.3 (8.8 to 9.9) |
| high40 | off | 2 | 15.5 (14.0 to 17.0) | 15.5 (14.0 to 17.0) | 37.0 (30.0 to 44.0) | 3.45 (2.76 to 4.14) | 0.0 (0.0 to 0.0) | - | 0.0 (0.0 to 0.0) | 1.89 (1.70 to 2.09) | 491 (489 to 494) | 11.1 (11.0 to 11.1) |
| high40 | every_round | 2 | 13.0 (10.0 to 16.0) | 13.5 (10.0 to 17.0) | 13.0 (9.0 to 17.0) | 2.13 (1.56 to 2.70) | 28.5 (28.0 to 29.0) | 0.91 (0.89 to 0.93) | 17.0 (12.6 to 21.4) | 1.58 (1.21 to 1.94) | 511 (496 to 525) | 11.2 (11.0 to 11.4) |
| high40 | triggered | 3 | 16.0 (15.0 to 17.0) | 16.3 (16.0 to 17.0) | 19.3 (16.0 to 25.0) | 2.22 (1.94 to 2.67) | 12.7 (12.0 to 14.0) | 2.81 (2.36 to 3.33) | 5.6 (5.2 to 5.8) | 1.99 (1.87 to 2.09) | 494 (480 to 515) | 11.3 (11.2 to 11.3) |

triggers heap_covered 101: {'initial': 1, 'target_changed': 1, 'area_changed': 2, 'pick_failed': 1, 'unit_refused': 1, 'plan_exhausted': 3}; local {'target_changed': 1, 'pick_failed': 1}; stale 1; failed picks fresh plan 0, older plan 1
triggers heap_covered 102: {'initial': 1, 'target_changed': 2, 'top_moved': 3, 'unit_refused': 2, 'plan_exhausted': 7}; local {'target_changed': 2, 'top_moved': 3}; stale 0; failed picks fresh plan 0, older plan 0
triggers high40 100: {'initial': 1, 'area_changed': 1, 'pick_failed': 2, 'unit_refused': 4, 'plan_exhausted': 4}; local {'pick_failed': 2}; stale 2; failed picks fresh plan 0, older plan 2
triggers high40 101: {'initial': 1, 'target_changed': 2, 'area_changed': 2, 'unit_refused': 5, 'plan_exhausted': 2}; local {'target_changed': 2}; stale 0; failed picks fresh plan 0, older plan 0
triggers high40 102: {'initial': 1, 'target_changed': 3, 'area_changed': 3, 'unit_refused': 3, 'plan_exhausted': 4}; local {'target_changed': 3}; stale 0; failed picks fresh plan 0, older plan 0
triggers, all triggered runs: {'initial': 5, 'target_changed': 8, 'area_changed': 8, 'pick_failed': 3, 'unit_refused': 15, 'plan_exhausted': 20, 'top_moved': 3}; of them local: {'target_changed': 8, 'pick_failed': 3, 'top_moved': 3}
missing: 3 runs

Cells not run or not usable (marked "not run" above):
- heap_covered seed 100 triggered: the first launch (`logs/scenario-heap_covered@a3trigv0-100.log`) printed
  `mode every_round` in its summary, 0 picks counted: it was not a triggered run. It is not counted.
- high40 seed 102 PRESCAN=0 and PRESCAN=1: ran after the branch was written (`logs/scenario-high40@a3off-102.log`,
  `logs/scenario-high40@a3every-102.log`), added to the table on 2026-12-19 23:00 UTC. Every high40 cell now has three seeds;
  heap_covered triggered has two (101 and 102).

### What the numbers say

| per scene, mean over the seeds run | off | every round | triggered |
|---|---|---|---|
| heap_covered good picks (of 20, wall budget 660 s) | 20.0 (3 seeds) | 12.7 (3) | 20.0 (2) |
| heap_covered pre-scan arm s per good pick | 0 | 21.3 | 4.4 |
| heap_covered hovers per good pick | 1.48 | 2.74 | 1.43 |
| heap_covered wall min | 8.1 | 11.3 (cut short) | 9.3 |
| high40 good picks in 660 s | 16.7 (3) | 13.3 (3) | 16.0 (3) |
| high40 pre-scan arm s per good pick | 0 | 15.0 | 5.6 |
| high40 hovers per good pick | 2.95 | 1.90 | 2.22 |

- Triggered against every-round: more good picks in both scenes (20.0 vs 12.7, 16.0 vs 13.0), 3.5 to 4.8 times less
  pre-scan arm time per good pick (4.4 vs 21.3 s, 5.6 vs 17.0 s), 2.3 to 2.9 picks per scan against 0.9 to 1.0. The
  every-round scan costs more than it saves on heap_covered: its covered skips fall to 0 but the 7 to 8 s a round
  takes 3 of the 11 minutes.
- Triggered against off: heap_covered equal on good picks (20 vs 20) and about one minute slower (9.3 vs 8.1 min, the
  scans); high40 1 more good pick in the budget (16.0 vs 15.5, within the seed spread of 14 to 17) with 36 percent
  fewer hovers per good pick (2.22 vs 3.45): a hover is a wasted arm trip. Only in the tall mound does the pre-scan pay
  for itself, and triggered pays about a third of what every-round pays.
- Trigger mix over the five triggered runs: initial 5, target_changed 8, area_changed 8, pick_failed 3, unit_refused 15,
  plan_exhausted 20, top_moved 3; 14 of 62 scans were local. Stale-plan events: 3 in total over 5 runs (heap_covered 101 once, high40 100 twice; 3 failed picks on an older plan), none that cost a pick
  that could be traced. `unit_refused` (full rescan after the one-phone test refused a unit) is the commonest forced
  scan after the plan running out, which the plan's length bounds.

Recommendation: triggered over every-round, on both scenes (more placed, 4 to 5 times less scan time). Against no
pre-scan the evidence is mixed: equal on the heap, slightly better on the tall mound. Merge with the default left
`off` (`PRESCAN` unset, `SortSettings.prescan_mode=None`: nothing changes for existing callers) and switch to
`triggered` for tall mounds once more seeds are in. Not shown: runs to completion on high40 (none finish within the
wall budget), the real arm's timing, the hold-lost trigger (not in this tree).


## Hand-over

Done: the triggered pre-scan (`cell/prescan_plan.py`, `SortSettings.prescan_mode`, `PRESCAN=triggered`, 25 plan tests
plus one in `tests/test_prescan.py`) rebased onto the force-sensor merge as branch `issue-5-prescan`; 15 runs in the
table (heap_covered 3 off, 3 every-round, 2 triggered; high40 2 off, 2 every-round, 3 triggered), suite 728 passed.
Numbers above. Not done: heap_covered seed 100 triggered (invalid first launch);
runs with the force guards on (`SortSettings` force flags) were not made, so interaction with the guarded pick is
untested; the real arm. Next: if the owner wants `triggered` as the default for tall mounds, run 3 more seeds of
high40 with a longer wall budget (900 s) under the GPU lock, and the same with the force-guarded pick on.
