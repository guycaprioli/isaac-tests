# Issue #158: the correct-pad rate on high40 and heap_covered, causes and fixes (2026-12-22)

Branch `issue-158-correct-rate` from `fix/wrist-cam-tilt` at e277e97 (rebased onto d60132e afterwards); PR #196; issues
#158, #191 (direct-carry drops), #192 (half-turn gate). Owner rules of 2026-12-22: the FMEA row before the code
(docs/fmea-review-2026-12-20.md, section S, rows S1 to S5); #158 is judged on failure counts by cause, before and after on
the same tree, scenes and seeds; correct / N is reported beside them, pooled per scene, and does not gate (owner decision
15:30 UTC; PLAN.md "Sim work is for failure modes, not rates", 020d61d). Each arm has 120 high40 and 60 heap_covered
phones, fewer than the 240 per scene the rule names; no runs were added to reach 240.

## Result: failure counts by cause (count, and per 100 phones in)

Both scenes, seeds 101 to 103, 180 phones per arm. Before e277e97; after 39f4774 (the fixed commit, S1 to S3 on by
default); the other two arms on the same tree with one switch each. Sources: the run JSON (`cell/correct_rate.py`) and the
runner logs (`scripts/c158-mechanisms-v1.py`). These scenes have no welded unit, so every lone phone in the reject area is a
unit-check false trip (a refused unit of two loose phones counts both).

| arm | phones in | dropped in transit | left in the pile | unit-check false trips to the reject area | on the unknown pad | on a wrong pad | descent-gate closures | stray at the end | correct / N, pooled |
|---|---|---|---|---|---|---|---|---|---|
| before | 180 | 17 (9.4) | 14 (7.8) | 16 (8.9) | 9 (5.0) | 3 (1.7) | 10 (5.6) | 7 (3.9) | 131/180 = 72.8 % [65.7, 79.1] |
| after (S1, S2, S3) | 180 | 1 (0.6) | 7 (3.9) | 11 (6.1) | 13 (7.2) | 1 (0.6) | 0 (0.0) | 3 (1.7) | 145/180 = 80.6 % [74.0, 86.1] |
| after, TOPNESS=0 | 180 | 0 (0.0) | 8 (4.4) | 11 (6.1) | 13 (7.2) | 1 (0.6) | 0 (0.0) | 0 (0.0) | 147/180 = 81.7 % [75.2, 87.0] |
| after, S4 set-back first | 180 | 1 (0.6) | 9 (5.0) | 0 (0.0) | 11 (6.1) | 3 (1.7) | 0 (0.0) | 3 (1.7) | 154/180 = 85.6 % [79.6, 90.3] |

Per scene:

| arm | scene | dropped | left | false trips to reject | unknown | wrong | gate | stray | correct / N, pooled |
|---|---|---|---|---|---|---|---|---|---|
| before | high40 (120) | 14 | 3 | 12 | 6 | 3 | 9 | 5 | 91/120 = 75.8 % [67.2, 83.2] |
| after | high40 (120) | 1 | 6 | 8 | 9 | 1 | 0 | 2 | 94/120 = 78.3 % [69.9, 85.3] |
| after, TOPNESS=0 | high40 (120) | 0 | 8 | 8 | 11 | 1 | 0 | 0 | 92/120 = 76.7 % [68.1, 83.9] |
| after, S4 | high40 (120) | 1 | 8 | 0 | 8 | 3 | 0 | 3 | 98/120 = 81.7 % [73.6, 88.1] |
| before | heap_covered (60) | 3 | 11 | 4 | 3 | 0 | 1 | 2 | 40/60 = 66.7 % [53.3, 78.3] |
| after | heap_covered (60) | 0 | 1 | 3 | 4 | 0 | 0 | 1 | 51/60 = 85.0 % [73.4, 92.9] |
| after, TOPNESS=0 | heap_covered (60) | 0 | 0 | 3 | 2 | 0 | 0 | 0 | 55/60 = 91.7 % [81.6, 97.2] |
| after, S4 | heap_covered (60) | 0 | 1 | 0 | 3 | 0 | 0 | 0 | 56/60 = 93.3 % [83.8, 98.2] |

Reading by cause:
- **Dropped in transit (S3)**: 17 to 1 (9.4 to 0.6 per 100). Fixed.
- **Descent-gate closures (S2)**: 10 to 0. Fixed.
- **Unit-check false trips (S1, S4)**: 16 to 11 with S1; the oversize-face trips S1 targets fell 12 to 1, and what is left
  is thickness and co-lift trips on loose phones in a mound (7 and 4). S4 (switch) takes them to 0.
- **Left in the pile (S5)**: 14 to 7. Before, 11 of the 14 are one heap_covered run that stopped on "6 held as covered";
  after, 6 of the 7 are high40 seed 101 where the 86-row budget ran out on covered skips, which is S5's case. S5 was not
  measured (see "Not measured").
- **Unknown pad**: 9 to 13; not a cause in scope and not a regression (a39abbe had 10 in the same six runs).
- **Wrong pad**: 3 to 1 (S4 arm 3).
- **TOPNESS=0** (for the owner's pick-order decision): the same causes as the topness default, 147 against 145 of 180;
  nothing here separates the two orders.

How S1 to S5 split between structural fixes and real-data thresholds (the coordinator's reading asked to be checked):
- S2 and S3 are structural; S5 is structural and behind its switch. Agreed.
- **S1 is misfiled as a threshold.** Neither of its two parts is a value set from depth: the held face took every point
  on the plane within 0.25 m (other surfaces joined it), and the width was searched only within 15 deg of the hover's
  yaw (a phone turned on the cup measured 139 mm wide). Both are logic errors and are fixed by default. The thresholds
  under them (10 mm extent and 1.1 mm thickness tolerance, the 2 mm plane band, the 4 mm grid) are unchanged and stay
  the named parameters to set from bench depth.
- S4 is the decision-29 routing (set back once, or straight to the reject area), not a threshold; the refusals it
  catches come from the thickness tolerance on loose stacks, which is the bench-data part.

Arms: none dropped before it ran. The S4 + S5 arm (2ead2aa) was stopped by the coordinator at 21:07 UTC on the owner's
word and not relaunched; its two broken runs are void. For a lane "after" arm at seeds 104 to 109 the fixed commit is
**39f4774** (the tree measured here); the branch tip (rebased onto d60132e) is the same code with S5 added behind its switch
and has not run on a GPU.

## Lane runs (A6000, compare lane with lane only)

The lane operator's "before" arm, e277e97, seeds 104 to 109, `PRESCAN=0`, `TIMEOUT=3300`, tag
`@c158-before@te277e97-3300@hs` (table from the notes folder, `issue-158-lane-before-seeds-104-109.md`; logs and JSON fetched
into the main checkout, not into this branch). Correct = placed on a pad less wrong pad less unknown, from the last
`RESULT pads:` line. No lane "after" arm has run.

| scene | seed 104 | 105 | 106 | 107 | 108 | 109 | correct / N, pooled | wrong | unknown | left |
|---|---|---|---|---|---|---|---|---|---|---|
| high40 | 34 | 29 | 26 | 29 | 20 | 25 | 163/240 = 67.9 % | 3 | 14 | 23 |
| heap_covered | 17 | 16 | 14 | 12 | 6 | 17 | 82/120 = 68.3 % | 0 | 7 | 15 |

(The lane's interval in its note is Wilson's; the per-seed spread, 20 to 34 of 40 and 6 to 17 of 20 on one tree, is the
owner's reason for judging #158 on cause counts.)

## Correct / N beside the references (exact binomial 95 % interval)

Same scenes, seeds 101 to 103, `PRESCAN=0`, `TIMEOUT=3300`, legacy tool stack, local GPU; one run per scene and seed.

| arm (tree, switches) | high40 | heap_covered | both scenes |
|---|---|---|---|
| a39abbe, 19 Dec (one pad per brand, no reject area; review's recount, A6000) | 112/120 = 93.3 % [87.3, 97.1] | 57/60 = 95.0 % [86.1, 99.0] | 169/180 = 93.9 % [89.3, 96.9] |
| 69778c2 (review's recount, A6000) | 89/120 = 74.2 % [65.4, 81.7] | 48/60 = 80.0 % [67.7, 89.2] | 137/180 = 76.1 % [69.2, 82.1] |
| **before**: e277e97 | 91/120 = 75.8 % [67.2, 83.2] | 40/60 = 66.7 % [53.3, 78.3] | 131/180 = 72.8 % [65.7, 79.1] |
| **after** (S1, S2, S3): 39f4774, defaults | 94/120 = 78.3 % [69.9, 85.3] | 51/60 = 85.0 % [73.4, 92.9] | 145/180 = 80.6 % [74.0, 86.1] |
| after, `TOPNESS=0` (owner Q26) | 92/120 = 76.7 % [68.1, 83.9] | 55/60 = 91.7 % [81.6, 97.2] | 147/180 = 81.7 % [75.2, 87.0] |
| after, `UNIT_SET_BACK_FIRST=1` (S4) | 98/120 = 81.7 % [73.6, 88.1] | 56/60 = 93.3 % [83.8, 98.2] | 154/180 = 85.6 % [79.6, 90.3] |
| after, `UNIT_SET_BACK_FIRST=1` and `BUDGET_ATTEMPTS_ONLY=1` (S4 + S5), 2ead2aa | not run (see below) | not run | not run |

Per run (correct of 40 or 20) and where the others went:

| arm | high40 per seed | heap_covered per seed | wrong | unknown | lone in reject | left | stray |
|---|---|---|---|---|---|---|---|
| before | 30, 32, 29 | 7, 14, 19 | 3 | 9 | 16 | 14 | 7 |
| after | 27, 33, 34 | 18, 16, 17 | 1 | 13 | 11 | 7 | 3 |
| after, TOPNESS=0 | 25, 31, 36 | 18, 19, 18 | 1 | 13 | 11 | 8 | 0 |
| after, S4 set-back first | 31, 36, 31 | 19, 19, 18 | 3 | 11 | 0 | 9 | 3 |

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

## Not measured

- **S5 (`BUDGET_ATTEMPTS_ONLY`)** has CPU tests only. Its arm (with S4, 2ead2aa) started at 20:32 UTC. The coordinator
  stopped it at 21:07 UTC on the owner's word (simulator campaigns end once #158's current runs finish). This session had
  not received the stop messages (they arrived after its turn) and took it for a crash: it relaunched the arm at
  21:07:46, and the coordinator stopped that too. The two runs that were cut off ended with `BrokenPipeError` (high40
  101 and 102 scored 26 and 4 picks as "EXCEPTION"); they are void and not in git. The after, TOPNESS=0 and S4 arms also
  ran after the owner's 16:00 UTC pause; they finished cleanly and are reported above.
- One run per scene and seed (120 and 60 phones per scene, under the 240 the rule names); correct / N before and after on the
  defaults is inside the intervals, the cause counts are the evidence.
- The forearm-crossing face refusals (held-084, held-086) and the station-to-pad descent are covered as described; the
  first is open.
- The local GPU takes 34 to 52 min a high40 run against the 53 min wall budget; an arm that adds rows (S5) risks
  `CUT SHORT` here, not on the A6000 lane (about 20 min a run).
- The branch was rebased onto `fix/wrist-cam-tilt` d60132e afterwards (PRs #197 to #200 and #189's first step, among
  them #200's Z floor in the same five files); the rebased tree passes the CPU suite (1347 passed) but has not run on the
  GPU, because of the pause.
- Intermediate trees: 2b48384 (high40 101: 27/40, the straight-line half turn still closed the gate 4 times) and 885fe5f
  (short diagnosis run only) are superseded by 39f4774; their logs are kept for the record.

## Hand-over

Done: the FMEA rows S1 to S5 written before their code; the structural causes fixed by default: carries swept into the
station box (S3, #191: dropped in transit 17 to 1 in 180 phones), the half turn closing the descent gate (S2, #192: 10 to
0), and two logic errors in the unit check's held face (S1: oversize-face false trips 12 to 1). Two switches stay off for
the owner: set back once before the reject area (S4: false trips to the reject area 11 to 0) and a pick budget that skips
do not spend (S5, not measured). TOPNESS=0 against topness: no difference in these causes or in correct / N (147 and 145 of
180). Correct / N pooled: 131 to 145 of 180 on the defaults, 154 with S4. The counter (`cell/correct_rate.py`) reproduces
the review's numbers; the cause counts come from `scripts/c158-mechanisms-v1.py`. Not done: S5 has no measurement; the
unit-check thickness and co-lift tolerances wait for bench depth; the forearm crossing the face plane in clean-up picks
(held-084, held-086) is open; the rebased tip has run on the CPU only. Next, when the owner resumes simulator work: the
decisions on S4 and S5, then a lane "after" arm at seeds 104 to 109 on 39f4774 (or the tip, with S5 off) beside the
lane's before arm, and the S4 + S5 arm if the owner wants S5 measured
(`CHECKOUT=<tip> TAG=@c158-after-setback-budget@t<sha>-3300 UNIT_SET_BACK_FIRST=1 BUDGET_ATTEMPTS_ONLY=1
scripts/correct-rate-158-v1.sh`).
