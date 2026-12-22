# Issue #158: the correct-pad rate on high40 and heap_covered, causes and fixes (2026-12-22)

Branch `issue-158-correct-rate` from `fix/wrist-cam-tilt` at e277e97; PR #196; issues #158, #191 (direct-carry drops), #192
(half-turn gate). Owner rules of 2026-12-22: the FMEA row before the code (docs/fmea-review-2026-12-20.md, section S, rows
S1 to S4); the yardstick is correct-pad placements per phones in with a binomial 95 % interval, not `picks_ok`; the interim
finish line is 224 of 240 a day and no 40-phone batch under 34.

## Result (correct pad per phones in, exact binomial 95 % interval)

Same scenes, seeds 101 to 103, `PRESCAN=0`, `TIMEOUT=3300`, legacy tool stack, local GPU; one run per scene and seed.

| arm (tree, switches) | high40 | heap_covered | both scenes |
|---|---|---|---|
| a39abbe, 19 Dec (one pad per brand, no reject area; review's recount, A6000) | 112/120 = 93.3 % [87.3, 97.1] | 57/60 = 95.0 % [86.1, 99.0] | 169/180 = 93.9 % [89.3, 96.9] |
| 69778c2 (review's recount, A6000) | 89/120 = 74.2 % [65.4, 81.7] | 48/60 = 80.0 % [67.7, 89.2] | 137/180 = 76.1 % [69.2, 82.1] |
| **before**: e277e97 | 91/120 = 75.8 % [67.2, 83.2] | 40/60 = 66.7 % [53.3, 78.3] | 131/180 = 72.8 % [65.7, 79.1] |
| **after** (S1, S2, S3): 39f4774, defaults | 94/120 = 78.3 % [69.9, 85.3] | 51/60 = 85.0 % [73.4, 92.9] | 145/180 = 80.6 % [74.0, 86.1] |
| after, `TOPNESS=0` (owner Q26) | 92/120 = 76.7 % [68.1, 83.9] | 55/60 = 91.7 % [81.6, 97.2] | 147/180 = 81.7 % [75.2, 87.0] |
| after, `UNIT_SET_BACK_FIRST=1` (S4) | 98/120 = 81.7 % [73.6, 88.1] | 56/60 = 93.3 % [83.8, 98.2] | 154/180 = 85.6 % [79.6, 90.3] |
<!-- SETBACK-BUDGET-ROW -->

Per run (correct of 40 or 20) and where the others went:

| arm | high40 per seed | heap_covered per seed | wrong | unknown | lone in reject | left | stray |
|---|---|---|---|---|---|---|---|
| before | 30, 32, 29 | 7, 14, 19 | 3 | 9 | 16 | 14 | 7 |
| after | 27, 33, 34 | 18, 16, 17 | 1 | 13 | 11 | 7 | 3 |
| after, TOPNESS=0 | 25, 31, 36 | 18, 19, 18 | 1 | 13 | 11 | 8 | 0 |
| after, S4 set-back first | 31, 36, 31 | 19, 19, 18 | 3 | 11 | 0 | 9 | 3 |
<!-- SETBACK-BUDGET-RUNS -->

Every run reconciles (the classes add up to the phones in); no run was cut short by the wall budget; no Traceback.
Commands: `python3 scripts/correct-rate-v1.py results/scenarios/<scene>@c158-<arm>@*.json` and
`python3 scripts/c158-mechanisms-v1.py logs/scenario-*@c158-<arm>@*.log`.

The loop events behind the counts (both scenes, three seeds each):

| arm | carries dropped in transit | descent-gate closures | refused to the reject area: face / thickness / co-lift | set back once (S4) | covered skips | pick rows |
|---|---|---|---|---|---|---|
| before | 17 | 10 | 12 / 4 / 1 | 3 (marginal thickness) | 156 | 405 |
| after | 1 | 0 | 1 / 7 / 4 | 0 | 146 | 382 |
| after, TOPNESS=0 | 0 | 0 | 0 / 8 / 3 | 3 | 177 | 416 |
| after, S4 set-back first | 1 | 0 | 0 / 0 / 0 | 6 | 183 | 425 |
<!-- SETBACK-BUDGET-EVENTS -->

Reading:
- The three mechanisms the fixes target are gone: transit drops 17 to 1, gate closures 10 to 0, oversize-face refusals 12 to
  1 (and 0 in the next two arms). The correct-pad gain on the defaults is 131 to 145 of 180 (72.8 to 80.6 %); the
  intervals overlap (a two-proportion z of about 1.8), so the count alone does not prove it on 180 phones, the event
  counts do.
- What still costs phones on the defaults: unknown pad 13 (a39abbe had 10 in the same six runs: not a regression),
  thickness and co-lift refusals 11 (loose phones on phones in a mound; decision 29 sends them to the reject area), left in
  the pile 7 (the 86-row budget spent on covered skips, high40 seed 101; S5), stray 3.
- S4 (set back once before the reject area, decision 29's other half) takes the lone phones in the reject area from 11 to 0
  and none of the 6 set-back units was refused a second time. It adds rows (set-backs and re-picks), and the
  left count stays (9). heap_covered with S4 reaches 56/60 (93.3 %); high40 reaches 98/120 (81.7 %).
- TOPNESS=0 against the topness default on the same tree: 147 against 145 of 180; no difference this sample can show.
- No arm meets the finish line yet (93 % on high40). The gap on high40 with S4 is 22 phones: unknown 8, left 8, wrong 3,
  stray 3.


## Method

- **Counter.** `cell/correct_rate.py` (tested in `tests/test_correct_rate.py`) classifies every phone's final state from the
  run JSON's `finals`: correct (a pad of its own brand), wrong pad, unknown pad, reject area (lone, or a phone of a welded
  unit), left, stray, held, fell; the classes must add up to the phones in (every run below reconciles). The interval is
  the exact Clopper-Pearson 95 % interval. `scripts/correct-rate-v1.py results/scenarios/<arm>-*.json` prints the table.
  It reproduces the review's numbers: 69778c2 high40 89/120, heap_covered 48/60; a39abbe 112/120 and 57/60.
- **Runs.** `scripts/correct-rate-158-v1.sh`: high40 and heap_covered, seeds 101 to 103, `PRESCAN=0`, `TIMEOUT=3300`
  (wall budget 3180 s), default tool (legacy stack), the local RTX 5060 Ti, one scenario-seed per hold of
  `scripts/with-gpu-lock.sh`, each from a detached worktree of the tree under test so editing the branch cannot leak into a
  running block. Before: e277e97 (tag `@c158-before@te277e97-3300`). After: 2b48384 (`@c158-after@t2b48384-3300`), the
  same with `TOPNESS=0` (`@c158-after-topness0@...`, owner Phase 2 Q26) and with `UNIT_SET_BACK_FIRST=1`
  (`@c158-after-setback@...`, FMEA S4, the owner's decision). The branch tip differs from 2b48384 only by code that is off
  by default (`connected_face(open_cells=...)`). Logs `logs/scenario-<scene><tag>-<seed>.log`, JSON
  `results/scenarios/<scene><tag>-<seed>.json`.
- **Diagnosis run.** `scripts/c158-diag-v1.py` (measurement only: every loop line, the after-lift wrist frames saved, a
  snapshot at the physics step a carry loses its hold) on e277e97, high40 seed 102:
  `logs/scenario-high40@c158-diag@te277e97-3300-102.log`; its frames replayed on the CPU with
  `scripts/c158-held-replay-v1.py` (the frames are in the session scratchpad, not in git).

## What the losses were (69778c2, high40 and heap_covered, 180 phones, 137 correct)

| class | phones |
|---|---|
| lone phone in the reject area (unit check refused it) | 21 |
| stray (dropped in a carry, not re-sorted) | 9 |
| unknown pad | 8 |
| wrong pad | 3 |
| left in the pile | 2 |

a39abbe had 10 unknown in the same six runs, so the unknown pad is not the regression; the reject area and the strays are.

## Cause 1: unit-check refusals of single phones (FMEA S1, S4)

Refusals routed to the reject area over the 36 runs on 69778c2 (pre-scan off) (`RESULT pick ... not one phone`): face too big 48, thickness
10, co-lift 7 in scenes with no welded unit; co-lift 2 and thickness 1 in the welded scenes (the 3 real units). The face
measurement (`WristDepthRefiner.held_unit`) took every point within 2 mm of the held face's plane and 0.25 m of the TCP.

Replay of the diagnosis run's 46 after-lift frames (the ones the unit check reads; TCP at the hover, over 100 mm):

| measurement | refusals |
|---|---|
| old (every on-plane point, yaw within 15 deg of the hover's) | 9 |
| connected face (the 4 mm grid region joined to the points next to the cup) over every yaw (the branch) | 3 |

The three left: held-038, two phones that really came up side by side at the face height (a correct refusal; set down they
would separate, which is S4); held-084 and held-086, clean-up picks near the pads where the arm's own forearm crosses the
plane beside the phone. Opening the grid before labelling cut those but was not adopted: two cells cut ordinary faces apart
along the cup's shadow (113 to 61 mm, held-044) and one cell hid held-038. Thickness refusals are not in the replay (the
thickness comes from the hover); a thickness read on a loose stack is S4's case too.

## Cause 2: direct carries into the station box (FMEA S3, #191)

On 69778c2 (the 34 runs without injected drops or seal faults, `records` in the JSON): direct carries to the inner `-1` pads dropped 66 of 244, via the station 0 of 276, to the
outer pads 0 of 23, to the reject area 7 of 74. The diagnosis run's snapshots (`V DIAG hold lost`): both direct-carry
losses at (-175, -436) and (-160, -456) mm, TCP 149 mm, phone tilt 0.2 deg, the nearest other phone 134 to 160 mm away,
joint 1 moving from -276 (the pile) to -54 (motorola-1) and from -260 to -31 (other-1): the long way round, through the
south, past the corner of the station box (x +-0.125 m, y -0.43 to -0.23 m, 0.20 m tall). The arm had wound joint 1 to
-276 at the pile (back from a west pad by the west), so the short way east would pass -360. The third loss (a station-detour
carry, station hover to google-1) clipped the box's top edge on the way down at z 205 mm; it is not covered (G4).

Fix: `nearest_branch(j1_cut=...)` takes the joint-1 branch that does not cross the station's azimuth when one is inside the
limits, and a low transit that still crosses goes over the box at 350 mm (`SortSettings.j1_cut_deg`, `station_clear_mm`).
The same branch rule runs on the real adapter, where the same transit would sweep the real station.

## Cause 3: the descent gate after an unverified half turn (FMEA S2, #192)

The diagnosis run closed the gate 7 times (picks 7, 9, 25, 41, 78, 79, 86), each after a wrist split asked for the
unit-check half turn and no "tool turned" line followed. Fix: back to the hover the turn left, verified again
(`SortSettings.turn_back_on_unverified`).

<!-- AFTER -->
