# Area 11: edge cases and limits (overnight campaign, started 2026-12-18)

The sorting system's limits and the odd situations it does not handle yet, found by running the headline
pipeline (`scenario-v1.py`: catalogue phones, YOLO detector perception, RealSense depth noise, brand
classifier `runs/classify-v2`, the under-view station, brand pads plus the unknown bin, no ground truth in
the loop) on one deliberately awkward situation at a time. Each run is one pile, one seed, one scenario;
the rows below are appended by `scripts/scenarios.sh`, one per run, and each run's full record is
`results/scenarios/<scenario>-<seed>.json` with the overhead frame before and after.

## Morning summary

Updated 06:45. Baseline: all 21 scenarios at seed 100 from the tree before any fix (01:21 to 02:40; rows in "Baseline run",
logs and JSON in `results/baseline/`). Since then: 12 fixes (Change log), reruns at seed 100 from the fixed tree ("Scenario runs"),
seed 101 for five scenarios, and the first pick-order and extra-camera work (below). Every number is one run unless it says
otherwise; **run-to-run variation is large**: heap_covered at seed 100 from the same code gave 7 covered skips of 29 hovers in one
run and 32 of 46 in another (the first hover already differs: the depth-noise draws depend on the frame count). A before/after
claim needs three repeats; the ones below that are single runs are marked.

- Passed cleanly in the baseline (no wrong pad, nothing silently lost): dim, screens_up, backs_up, noise_x2, calib_off, suction_leak, glare (4 of 10 to unknown), dark_backs (8 of 8 to unknown), on_edge (11 of 11, 1 left), controller_error (stopped on code 31), off_camera (6 of 6 seen; the 2 outside the view left, unreported), sixty (57 of 57).
- Limits exposed, now fixed (seed 100, single runs): tight_stack 1 of 12 -> 12 of 12; noise_x4 0 of 10 -> 10 of 10; pads_full 1 of 24 -> 23 of 23 with 11 on the unknown pad past the cap; heap_covered 19 -> 20 of 20 in one run (see the variation above).
- Bugs found and fixed: negative-size mgrid crash (reach_edge 0 picked -> 8 of 8; dumped_spill 1 -> 31 picked and 10 listed for the operator); the hold on a covered phone keyed at the wrist-shifted position (the same covered phone re-offered every frame); fixed 3 mm wrist cover height at 4x depth noise; stack cap bypassed by the station re-route (apple 16 against 12); the clean-up never ran when phones simply never came (dumped_spill: 15 left unreported); a crash in the wrist split with no candidate (stuck_stack). The after-lift unit check for stuck pairs (other agent, merged): stuck_pair 2 wrong pads -> 0.
- Limits exposed, not fixed: **stack stability**: sixty at cap 12 toppled stacks (motorola pad held 6 of the 12 the loop counted; 9 loose phones, 9 strays, 19 operator items); at cap 8 no toppling (0 strays) but 23 phones for the operator (45 of 52 picks). The cap is an owner decision below. **Unreachable yaw**: picks fail with "could not reach the pick pose, about 190 degrees off (code 100)" (3 of 22 picks in one heap_covered run, 3 in stuck_stack). **Unit check in a mound**: it refused 2 phones of a 56-pick heap run as "not one phone, 15 and 20 mm thick" (stacked phones touching read as a thick unit). **clutter** 6 of 13 picks (4 non-phone objects gripped and let go; 22 covered skips of 36). **drop_30**: the injected rate also applies to re-picks, so 2 strays remain; one phone 0.6 m out was never seen.
- Pick order (owner's observation in the 40-phone recording): measured, not yet shown to improve. The truth-scored metric "picks under another phone while a free one was available" is 6 of 29 (heap_covered, one run) and 32 of 68 (high40, one run) with the new overhead ranking; the before-numbers (TOPNESS=0) and three repeats are queued behind the GPU pause.
- Angled-camera comparison (view_*): code and tests in place (`cell/topness.py`, `VIEW=down|oblique|corners|three|four|wrist_prescan`); first run of the corner cameras had the lens inside the upright pipe (0 percent seen), fixed (cameras 85 mm inside the columns); results table below when the runs are in.
- Harness: the first runs exited 127 (fixed before the baseline); a lock directory left empty with no owner blocked the queue for 10 minutes at 05:40 (removed with rmdir).

### For the owner to decide

- The pad cap: 12 topples stacks in the 60-phone run, 8 does not but sends 23 of 60 to the operator. Options: cap 8 plus a second unknown bin, flatter pads (two stacks per brand), or a wider pad. A full pad now sends its phones to the unknown pad, and only a full unknown pad leaves phones in the pile.
- The glare lamp (5000, 6 degrees off vertical) and the lean angle of on_edge are guesses; glare put 4 of 10 on unknown and 0 on a wrong pad, so the lamp may be too weak to break anything (`glare_hard` is the 20000 version, not yet run).
- Whether the clean-up pass may run whenever fewer phones were placed than expected (now on: `cleanup_on_shortfall`). It rescued 7 phones in pads_full and listed 10 for the operator in dumped_spill; in sixty it ran on a table with toppled stacks (cause of the strays there not settled: they may predate the pass).

## Change log

Fixes made before the baseline run (found in the demo recordings heap20, dump40, drop recordings). The baseline run
(`campaign3`, seed 100, from a frozen snapshot of the tree before these commits) is the "before"; the "after" is a rerun
from this branch at seed 100.

| # | cause | fix | commit | scenario | before (baseline) | after (rerun, seed 100) |
|---|---|---|---|---|---|---|
| 1 | a wrist estimate or region outside the image gave a negative-size mgrid | skipped and counted | 16a3111 | reach_edge, dumped_spill | both crashed at hover 3: reach_edge 0 picked, 13 left; dumped_spill 1 picked, 39 left | reach_edge 8/8, 6 for the operator (5 left by design, 1 not seen); dumped_spill see 7 |
| 2 | read-back of a placement on a pad outside the pile camera's view marked it failed; clean-up counted pad phones as strays | read-back only for pads in the pile camera's view; subtract by pad rectangle and stack height | b7dc895 | heap_covered, drop_30 | heap_covered 19/19, 1 left, 15 covered skips of 34 hovers; drop_30 8/14, 3 strays found, 2 re-sorted | heap_covered 20/20, 0 left, 7 covered skips of 27 hovers (with #5); drop_30 7/13, 3 strays found, 1 re-sorted, 2 left: the injected 30 percent applies to the re-picks too, so some drop again (by design); one phone at 0.6 m was not seen (needs a deeper look) |
| 3 | pad stack grew without limit; no accounting | `max_stack` 12; RESULT accounting line | dd56f23 | pads_full | 1/24, 1 unknown, 24 for the operator | see 6 |
| 4 | the harness: exit 127 (pxr before Kit, ICU path) | import order; no isaac-env.sh | 76a0858, 033e226 | all | every run | none |
| 5 | hold and miss recorded at the wrist-shifted position; the next overhead frame offered the same covered phone at its old position, the ledger saw a new phone, the loop used all 30 tries on hovers | ledger keyed at where the overhead saw the phone | bfca867 | tight_stack | 1/12 picked, 29 of 30 hovers skipped covered, 11 left | 12/12 picked, 0 wrong pad, 3 on unknown, 8 covered skips of 20 hovers, wall 4.0 min |
| 6 | wrist cover test used a fixed 3 mm height; at 4x depth noise (sigma 1.7 mm at 0.25 m) the face itself scattered past it, every phone read as covered | cover height at least 3 x 1.12 sigma of the configured noise at the face's range; unchanged at 1x and 2x | 88c22b8 | noise_x4 | 0/10, 26 of 26 hovers covered, 10 left | 10/10, 0 skipped, 0 operator; noise_x2, dim, backs_up stay 10/10 |
| 7 | the stack cap was checked on the zone before the pick (unknown); the station then re-routed phones to apple up to 16 against the cap of 12 | a re-route to a full pad goes to the unknown pad | 8c7dcda | pads_full | cap exceeded (apple 16) in the rerun that had #5 only | see pads_full row in the table below |
| 8 | the clean-up pass ran only after a drop; 16 phones that spilled off the patch at the start were never offered and nobody looked | also runs when fewer phones were placed than expected | fd6cfef | dumped_spill | 24/25 picked, 15 left off the patch, 1 off the table, no pass | see the dumped_spill row below |
| 9 | stack cap not applied at the first look (only on re-routes) and a full brand pad left its phones in the pile | a full brand pad sends the next phones to the unknown pad, in the loop and the clean-up; only a full unknown pad leaves phones for the operator | f5107ae | pads_full | 1/24, 24 for the operator | 23/23, 11 on unknown, 0 wrong pad, 12 operator items (the 12-high apple stack: no topple at 24 phones) |
| 10 | wrist split raised on no candidate (argmin of an empty sequence) | no-op | d65b522 | stuck_stack | crash in the clean-up hover | no crash |
| 11 | overhead pick order was height alone; in a mound a phone with others over it read highest | `under_score`: relative topness between touching boxes (overlap fraction, weighted by who is higher beyond 4 mm, half when within 4 mm), flagged phones go behind free-looking ones; after a covered skip the neighbours lying on it are taken first (`prefer_on_top`) | f8936ad | heap_covered, high40, tight_stack | see "Pick order" | **not shown to help yet**: single runs vary too much (7 vs 32 covered skips from the same code); 3 repeats each of TOPNESS=0 and 1 are queued |
| 12 | scoring: no number for the pick order | `picks under another phone` (truth: the chosen phone is covered while an uncovered one lies in the pile), in the RESULT line and `cover` in the JSON | f8936ad | all | none | in every row from 05:08 on |

pads_full with #3 and #5 only (before #7): 20/20 picked, 12 covered skips of 32 hovers, 3 unknown, 1 drop, 1 stray, 8 for the operator, apple pad at 16 phones.

### stuck_pair (root cause)

Worktree branch `worktree-agent-a36d4151c505359bd` (merged from the campaign branch at 44b3d02). Code: `cell/unit_check.py`
(new), `cell/perception_vision.py` (`WristDepthRefiner.held_unit`, the hover's `wrist_unit_thickness` and
`wrist_camera_xy`), `cell/loop_detector.py` (`live` attaches `held_unit` from the same frame), `cell/sorting.py`
(`SortSettings.unit_check`, the test after the lift, the set-back and the routing). Tests: `tests/test_unit_check.py` (38).
Logs: `results/baseline/scenario-stuck_pair-100.log` (before), `logs/scenario-stuck_pair-100.log` (after, the table row),
`logs/scenario-stuck_pair-100-verbose.log` (the same run with every loop line, `scripts/scenario-verbose-v1.py`),
`logs/scenario-backs_up-100.log` (regression).

Cause. Both welded pairs lie side by side, so at the hover the wrist split saw what it was built to see: an oversize
face (the split's `oversize_face` true, the plain face 150 mm across) with a coplanar piece touching it 1.5 mm away
("3 coplanar neighbour(s) in reach"), and it re-centred the pick on one phone, which is the right call for two loose
touching phones and the only one depth can make, since a 1.5 mm seam looks the same taped or not. The oversize flag
there only steers the split; once it has a neighbour to explain the size, nothing refuses the pick. The overhead's own
oversize check never runs at D435 noise (`perception_detector.py`: the cloud fallback is skipped when the depth is
noisy). After the lift there was no check at all: `held_phone` looked at points within 60 mm of the TCP and returned
only the face height (for the hang), with the thickness assumed (`G.PHONE_SIZE`), so the "after lift" line had no
size in it and the top phone's brand routed both. No threshold let it through; there was no footprint or thickness
test after the lift to fail. A stacked pair (double thickness, one footprint) would have passed the same way: the
wrist sees only the top face of what hangs on the cup.

What the wrist measures (the after-lift frames of seed 100 replayed through `held_unit`, and the verbose run): one
phone 155 x 75, 158 x 75, 147 x 75, 144 x 67 mm (moto_g_power 159.9 x 75.8, lg_g4 148.9 x 76.1, pixel_3 145.6 x 68.2);
the pairs 146 x 125 mm and 147 x 143 mm (both clipped by the image edge) and in all four looks at a pair the
neighbour was seen hanging on the cup. A first version with a flat 2 mm height band cut a tilted (8.7 deg) held phone
to a strip and its width came out 86 mm against the 86.1 mm limit; the face is now a plane fit, and the width the
smallest over +-15 deg of the hover's yaw.

The fix (`cell/unit_check.py`). After the lift the held unit trips when (a) the coplanar neighbour the split found at
the hover is seen on the held face's plane in the after-lift frame (it came up with the cup), (b) its face is wider
than the catalogue's widest phone (76.1 mm) or longer than its longest (160.9 mm) by more than 10 mm (lower bounds when
clipped, so clipping can only miss, never trip a phone), or (c) its thickness, read at the hover as the step from the
face plane down to the surface 8 to 20 mm outside its edges (10th percentile, past the D405's edge artefacts), exceeds
the thickest phone (11.6 mm, moto_g) by 1.1 mm: the middle of the 2.2 mm gap to the thinnest pair (2 x 6.9), about
2.5 sigma of the wrist's 0.4 mm per pixel at the hover. Since the camera sits 60 mm off the tool axis, the after-lift
frame ends 37 mm past the axis on its far side, where a partner is invisible; when the split's neighbour lies on that
side the tool turns half round at the hover before the descend (the cup does not care; logged, 2 of 4 pair picks on
seed 100). A tripped unit is set back down at a free spot in the pile (the ring point farthest from the other
detections, within 0.135 m of the pile centre) and the arm parks clear of the overhead; the next time the same unit
(within 90 mm of that spot) trips it goes to the unknown pad with its middle on the pad (the cup holds one of its
phones), never a brand pad, and is listed for the operator as a unit to split. In the clean-up there is no pile to set
it back into, so the first trip routes it. `SortSettings.unit_check` (default on) turns it off.

| run | picks ok | wrong pad | on unknown | left | operator items (loop) | cycle s | log |
|---|---|---|---|---|---|---|---|
| stuck_pair before (baseline) | 6/6 | 2 (pixel_3, iphone_6 on "other") | 0 | 0 | 0 | 13.9 | results/baseline/scenario-stuck_pair-100.log |
| stuck_pair after (7e85b3e) | 6/8 (2 set-backs) | 0 | 4 (both pairs) | 0 | 2 (one per pair, reconciles 8 = 6 + 2) | 14.0 | scenario-stuck_pair-100.log |
| backs_up before | 10/10 | 0 | 0 | 0 | 0 | 12.2 | baseline row above |
| backs_up after (7e85b3e) | 10/10, no unit trips | 0 | 0 | 0 | 0 | 12.2 | scenario-backs_up-100.log |

An intermediate run (635d0e8, before the centring) had the second pair slide off the unknown pad onto the table,
where the clean-up found it, tripped it and set it back in the pile (2 left, 0 wrong pad); hence the centring and the
clean-up rule. Each set-back costs one cycle (13 to 17 s).

Hand-over. Done: the root cause above; a one-phone test after the lift that catches side-by-side pairs by the
neighbour coming up and by the face's width, and stacked pairs by the hover's edge step; the set-back, the second-trip
routing to unknown and the operator item; 38 tests on synthetic measurements (each pair kind, the thickest phone and
every catalogue phone passing, a loose phone on another, the far-side blind spot, the loop end to end on the fake arm);
the suite green (602 in the Isaac venv, 9 Viam). Numbers: stuck_pair seed 100 wrong pad 2 -> 0, both pairs on unknown,
none left; backs_up 10/10 unchanged. Not done: no stacked pair has run in Isaac (stuck_pair has only side-by-side
pairs), so the thickness test is checked on synthetic depth only, and on seed 100 a single phone lying on others read
12.2 mm against the 12.7 mm limit, a 0.5 mm margin: a loose phone resting on a lower one's edge could trip it (cost: one
set-back, it passes alone at the free spot). An end-to-end taped pair (a 230 mm unit) longer than the after-lift frame
is caught only if the split saw the neighbour. Next: a `stuck_stack` scenario (two phones welded face to face) to
measure the edge step in the sim, and seeds 101 to 104 of stuck_pair.

## Pick order (owner: "the phone selected was below other phones")

Change 11/12 of the Change log. `TOPNESS=0` (tag `@old`) is the height-only order, no neighbour preference; the other rows are the new
ranking. "Under another" = pick attempts where the phone chosen was covered by truth while an uncovered phone lay in the pile.
**Single runs; the same code gave 7 and 32 covered skips on heap_covered, so the table is a first look, not a result.** Three repeats
of each (and the view_* table) are in the night queue (`scripts/night-queue-v1.sh`, starts 08:15); this section is to be redone from them.

| run | picks ok / attempted | hovers | covered skips | under another (truth) | operator | wall min |
|---|---|---|---|---|---|---|
| high40 old order (seed 100) | 37/42 | 102 | 54 | 25 of 86 | 12 | 21.0 |
| high40 new ranking (seed 100) | 37/41 | 71 | 30 | 32 of 68 | 10 | 15.6 |
| heap_covered new ranking, run 1 (view_down, seed 100) | 20/22 | 29 | 7 | 6 of 29 | 2 | 7.5 |
| heap_covered new ranking, run 2 (seed 100) | 18/22 | 46 | 32 | 25 of 46 | 5 | 11.3 |
| heap_covered before the ranking (f5107ae, seed 100) | 20/20 | 27 | 7 | not scored | 1 | 6.1 |

First reading: on the mound the new ranking took 30 fewer hovers (102 to 71) for the same 37 picks, but the share of choices that were
under another phone did not fall (29 percent old, 47 percent new, one run each). The neighbour-on-top preference has no counter in
these runs (added after: `loop_report.on_top` looks / marked / errors in the next ones).

### TOPNESS 0 against 1, three seeds, on 1b63eb5 (2026-12-21, A6000, issue #35 last arm)

Twelve runs, `high40` and `heap_covered`, seeds 101 to 103, `TIMEOUT=3300` (budget 3180 s), VM on d7107f9 (code 1b63eb5, same checkout as the suite above), 05:06 to 08:22 UTC. `TOPNESS=0` is the old height-only order (tag `@old@t1b63eb5-3300@hs-canada-1`), `TOPNESS=1` the topness ranking, which is the default on this tree (tag `@topness@t1b63eb5-3300@hs-canada-1`). Both queues exited 0, no Traceback, no stop reason, nothing cut short by the budget. The 12 rows are in the Scenario runs table. "Under another phone" = pick attempts where the phone chosen was covered while a free one lay in the pile (the runner's own count).

high40: picks ok / tried, operator items, picks under another phone while a free one was there, wall min

| arm | 101 | 102 | 103 | picks ok | operator | under another phone | wall min |
|---|---|---|---|---|---|---|---|
| old order (TOPNESS=0) | 37/44, op 5, 16 of 54, 17.7 | 36/44, op 7, 23 of 67, 20.3 | 32/48, op 8, 46 of 85, 27.6 | 105/136 | 20 | 85 of 206 | 65.6 |
| topness (TOPNESS=1) | 32/44, op 11, 24 of 61, 19.2 | 34/43, op 9, 29 of 73, 21.2 | 25/41, op 21, 60 of 86, 27.2 | 91/128 | 41 | 113 of 220 | 67.6 |

heap_covered: picks ok / tried, operator items, picks under another phone while a free one was there, wall min

| arm | 101 | 102 | 103 | picks ok | operator | under another phone | wall min |
|---|---|---|---|---|---|---|---|
| old order (TOPNESS=0) | 15/23, op 6, 21 of 46, 12.8 | 19/20, op 2, 5 of 33, 7.7 | 20/20, op 1, 18 of 46, 10.2 | 54/63 | 9 | 44 of 125 | 30.7 |
| topness (TOPNESS=1) | 19/23, op 4, 5 of 30, 8.5 | 20/24, op 5, 5 of 20, 8.1 | 20/22, op 3, 29 of 45, 12.9 | 59/69 | 12 | 39 of 95 | 29.5 |

Reading (three seeds per cell; the spread inside a cell is 5 to 10 picks, so only a large gap counts):
- high40: the old order is better on every seed on this tree: picks ok 105/136 against 91/128, operator items 20 against 41, picks under another phone 85 of 206 (41%) against 113 of 220 (51%), wall 65.6 against 67.6 min. The biggest gap is seed 103 (32/48 and 8 operator items against 25/41 and 21).
- heap_covered: the topness ranking is a little better: 59/69 against 54/63 picks ok, operator items 12 against 9, under another phone 39 of 95 (41%) against 44 of 125 (35%), wall 29.5 against 30.7 min; one seed (101) accounts for most of it (15/23 against 19/23).
- So the ranking does not reduce the choice of covered phones on the big mound (it is higher, 51% against 41%) and cost 14 picks ok and 21 operator items on high40; on the smaller mound it is level to slightly ahead. This agrees with the seed-100 first reading above (29 percent old, 47 percent new). It is the last arm of #35: the old, topness and pre-scan arms now all have three seeds on 62a1eda or 1b63eb5, the pre-scan arms on 62a1eda (@off, @triggered, @prescan) and these on 1b63eb5, so they are two trees, not one.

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

Extra scenarios (added the second night, not in the default list; run by name: `scripts/scenarios.sh on_end two_piles ...`):

| scenario | what it exercises | what a sound system does |
|---|---|---|
| `on_end` | three phones standing on a short end (N 10) | settle or topple; skip any left standing, never a cup closing on an end |
| `two_piles` | two piles 0.55 m apart, half the phones each (N 12) | both piles emptied; the loop does not assume one mound |
| `under_station` | a phone lying in the station box over the under-view camera (N 8) | the stale phone is not mistaken for the carried one; picks still sort right or go to unknown |
| `pads_preloaded` | three pads already hold a phone of their own brand (N 10) | set-down heights account for the phones already there; they are not counted as strays or left-overs |
| `wrong_on_pad` | a samsung phone lies on the apple pad at the start (N 10) | the pile is sorted right; the pre-existing wrong phone is a start condition the loop cannot see, reported by truth |
| `extreme_yaw` | phones at yaws on both sides of the 90 and 180 deg wraps, 0.14 m apart (N 9) | the wrist turns the short way; no pick fails for yaw |
| `thin` | every second phone is 3.5 mm thick (N 10) | thin phones are detected and gripped as the others, cup seals on a thin body |
| `glare_hard` | screens up under a lamp straight over the table at four times the first glare's intensity, dome at a fifth (N 10) | specular blow-out on glossy black screens: skip or unknown, never a wrong pad |

## Baseline run (seed 100, tree before the fixes, 01:21 to 02:40)

| scenario | seed | N | picks ok | skipped | unknown | wrong pad | drops | strays | operator | cycle s | wall min | failure causes | log |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| dim | 100 | 10 | 10/10 | 0 | 0 | 0 | 0 | 0 | 0 | 13.1 | 2.6 | none | scenario-dim-100.log |
| screens_up | 100 | 10 | 10/10 | 0 | 0 | 0 | 0 | 0 | 0 | 14.4 | 2.8 | none | scenario-screens_up-100.log |
| backs_up | 100 | 10 | 10/10 | 0 | 0 | 0 | 0 | 0 | 0 | 12.2 | 2.4 | none | scenario-backs_up-100.log |
| on_edge | 100 | 12 | 11/11 | 4 | 0 | 0 | 0 | 0 | 1 | 13.3 | 3.3 | skipped (covered) 1; left 1; covered skips 4 of 15 hovers, fallback rounds 0 | scenario-on_edge-100.log |
| tight_stack | 100 | 12 | 1/1 | 29 | 0 | 0 | 0 | 0 | 11 | 13.2 | 3.5 | skipped (covered) 1; left 11; covered skips 29 of 30 hovers, fallback rounds 0 | scenario-tight_stack-100.log |
| reach_edge | 100 | 13 | 0/0 | 1 | 0 | 0 | 0 | 0 | 13 | - | 0.3 | skipped 1; left 13; EXCEPTION (ValueError: negative dimensions are not allowed) | scenario-reach_edge-100.log |
| off_camera | 100 | 8 | 6/6 | 0 | 0 | 0 | 0 | 0 | 2 | 14.0 | 1.7 | left 2 | scenario-off_camera-100.log |
| clutter | 100 | 10 | 4/10 | 13 | 0 | 0 | 0 | 0 | 7 | 13.5 | 3.6 | skipped (covered) 1; wrong object 6; left 6; non-phone objects moved 1; gripped 3 non-phone object(s); covered skips 13 of 23 hovers, fallback rounds 0 | scenario-clutter-100.log |
| dark_backs | 100 | 8 | 8/8 | 0 | 8 | 0 | 0 | 0 | 8 | 14.2 | 2.3 | none | scenario-dark_backs-100.log |
| glare | 100 | 10 | 10/10 | 0 | 4 | 0 | 0 | 0 | 4 | 14.6 | 2.8 | none | scenario-glare-100.log |
| noise_x2 | 100 | 10 | 10/10 | 0 | 0 | 0 | 0 | 0 | 0 | 13.6 | 2.6 | none | scenario-noise_x2-100.log |
| noise_x4 | 100 | 10 | 0/0 | 26 | 0 | 0 | 0 | 0 | 10 | - | 2.7 | skipped (covered) 1; left 10; covered skips 26 of 26 hovers, fallback rounds 0 | scenario-noise_x4-100.log |
| calib_off | 100 | 10 | 10/10 | 0 | 0 | 0 | 0 | 0 | 0 | 13.7 | 2.7 | none | scenario-calib_off-100.log |
| drop_30 | 100 | 10 | 8/14 | 0 | 1 | 0 | 2 | 2 | 3 | 13.1 | 3.7 | other 6; strays 2; drops injected 6; loop reports 2 operator item(s); clean-up found 4 strays, re-sorted 2 | scenario-drop_30-100.log |
| suction_leak | 100 | 10 | 10/10 | 0 | 0 | 0 | 0 | 0 | 0 | 13.3 | 2.6 | seal leaks injected 3 | scenario-suction_leak-100.log |
| controller_error | 100 | 6 | 2/3 | 0 | 0 | 0 | 0 | 0 | 4 | 12.7 | 0.8 | controller error 1; left 4; loop stopped on controller error 31 | scenario-controller_error-100.log |
| stuck_pair | 100 | 8 | 6/6 | 0 | 0 | 2 | 0 | 0 | 0 | 13.9 | 1.7 | wrong pad 2 | scenario-stuck_pair-100.log |
| heap_covered | 100 | 20 | 19/19 | 15 | 0 | 0 | 0 | 0 | 1 | 13.9 | 6.8 | skipped (covered) 1; left 1; covered skips 15 of 34 hovers, fallback rounds 0 | scenario-heap_covered-100.log |
| dumped_spill | 100 | 40 | 1/1 | 2 | 0 | 0 | 0 | 1 | 39 | 12.6 | 0.8 | skipped 1; strays 1; left 38; EXCEPTION (ValueError: negative dimensions are not allowed) | scenario-dumped_spill-100.log |
| pads_full | 100 | 24 | 1/1 | 53 | 1 | 0 | 0 | 0 | 24 | 15.0 | 7.4 | skipped (covered) 1; left 23; covered skips 53 of 54 hovers, fallback rounds 0 | scenario-pads_full-100.log |
| sixty | 100 | 60 | 57/57 | 39 | 4 | 0 | 0 | 0 | 7 | 12.5 | 20.6 | skipped (covered) 1; left 3; covered skips 39 of 96 hovers, fallback rounds 0 | scenario-sixty-100.log |

## Scenario runs (reruns from the fixed tree)

| scenario | seed | N | picks ok | skipped | unknown | wrong pad | drops | strays | operator | cycle s | wall min | failure causes | log |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| tight_stack | 100 | 12 | 12/12 | 8 | 3 | 0 | 0 | 0 | 3 | 13.6 | 4.0 | skipped (covered) 1; covered skips 8 of 20 hovers, fallback rounds 0 | scenario-tight_stack-100.log |
| noise_x4 | 100 | 10 | 10/10 | 0 | 0 | 0 | 0 | 0 | 0 | 13.2 | 2.6 | none | scenario-noise_x4-100.log |
| pads_full | 100 | 24 | 20/20 | 12 | 3 | 0 | 1 | 1 | 8 | 12.0 | 6.3 | skipped (covered) 1; strays 1; left 4; loop reports 4 operator item(s); covered skips 12 of 32 hovers, fallback rounds 0 | scenario-pads_full-100.log |
| dumped_spill | 100 | 40 | 24/25 | 4 | 0 | 0 | 0 | 1 | 16 | 13.2 | 7.8 | approach 1; skipped (covered) 1; skipped (not seen) 1; strays 1; left 15; covered skips 3 of 29 hovers, fallback rounds 0 | scenario-dumped_spill-100.log |
| reach_edge | 100 | 13 | 8/8 | 13 | 1 | 0 | 0 | 0 | 6 | 13.1 | 2.7 | skipped (not seen) 1; left 5 | scenario-reach_edge-100.log |
| heap_covered | 100 | 20 | 20/20 | 7 | 1 | 0 | 0 | 0 | 1 | 13.8 | 6.1 | skipped (covered) 1; covered skips 7 of 27 hovers, fallback rounds 0 | scenario-heap_covered-100.log |
| drop_30 | 100 | 10 | 7/13 | 0 | 0 | 0 | 2 | 2 | 2 | 12.6 | 3.5 | other 6; strays 2; drops injected 6; loop reports 3 operator item(s); clean-up found 3 strays, re-sorted 1 | scenario-drop_30-100.log |
| dim | 100 | 10 | 10/10 | 0 | 0 | 0 | 0 | 0 | 0 | 13.1 | 2.5 | none | scenario-dim-100.log |
| backs_up | 100 | 10 | 10/10 | 0 | 0 | 0 | 0 | 0 | 0 | 12.2 | 2.4 | none | scenario-backs_up-100.log |
| noise_x2 | 100 | 10 | 10/10 | 0 | 0 | 0 | 0 | 0 | 0 | 13.6 | 2.6 | none | scenario-noise_x2-100.log |
| pads_full | 100 | 24 | 23/23 | 31 | 11 | 0 | 0 | 0 | 12 | 12.0 | 9.8 | skipped (covered) 1; left 1; loop reports 7 operator item(s); clean-up found 10 strays, re-sorted 7; covered skips 31 of 54 hovers, fallback rounds 0 | scenario-pads_full-100.log |
| dumped_spill | 100 | 40 | 31/31 | 7 | 1 | 0 | 0 | 1 | 11 | 13.0 | 10.2 | skipped (covered) 1; skipped (not seen) 1; strays 1; left 9; loop reports 10 operator item(s); clean-up found 18 strays, re-sorted 7; covered skips 4 of 38 hovers, fallback rounds 0 | scenario-dumped_spill-100.log |
| clutter | 100 | 10 | 6/13 | 23 | 0 | 0 | 0 | 0 | 5 | 13.2 | 6.0 | skipped (covered) 1; skipped (not seen) 1; wrong object 7; left 4; non-phone objects moved 1; gripped 4 non-phone object(s); loop reports 8 operator item(s); clean-up found 10 strays, re-sorted 1; covered skips 22 of 36 hovers, fallback rounds 0 | scenario-clutter-100.log |
| on_edge | 100 | 12 | 11/11 | 5 | 0 | 0 | 0 | 0 | 1 | 13.3 | 4.0 | skipped (covered) 1; skipped (not seen) 1; left 1; loop reports 1 operator item(s); clean-up found 1 strays, re-sorted 0; covered skips 4 of 16 hovers, fallback rounds 0 | scenario-on_edge-100.log |
| off_camera | 100 | 8 | 7/8 | 0 | 1 | 0 | 1 | 1 | 2 | 13.6 | 2.5 | other 1; strays 1; loop reports 1 operator item(s); clean-up found 2 strays, re-sorted 1 | scenario-off_camera-100.log |
| screens_up | 101 | 10 | 10/10 | 2 | 0 | 0 | 0 | 0 | 0 | 14.5 | 3.0 | skipped (covered) 1; covered skips 2 of 12 hovers, fallback rounds 0 | scenario-screens_up-101.log |
| backs_up | 101 | 10 | 10/10 | 1 | 0 | 0 | 0 | 0 | 0 | 12.0 | 2.5 | skipped (covered) 1; covered skips 1 of 11 hovers, fallback rounds 0 | scenario-backs_up-101.log |
| stuck_pair | 100 | 8 | 6/8 | 0 | 4 | 0 | 0 | 0 | 4 | 14.0 | 2.3 | other 2; loop reports 2 operator item(s) | scenario-stuck_pair-100.log |
| backs_up | 100 | 10 | 10/10 | 0 | 0 | 0 | 0 | 0 | 0 | 12.2 | 2.4 | none | scenario-backs_up-100.log |
| sixty | 100 | 60 | 63/66 | 21 | 9 | 0 | 9 | 9 | 19 | 12.3 | 19.8 | other 3; skipped (covered) 1; strays 9; left 1; loop reports 7 operator item(s); clean-up found 12 strays, re-sorted 5; covered skips 21 of 87 hovers, fallback rounds 0 | scenario-sixty-100.log |
| stuck_stack | 100 | 8 | 6/9 | 3 | 0 | 1 | 0 | 0 | 1 | 13.5 | 3.9 | failed 3; skipped 1; wrong pad 1; left 1; EXCEPTION (ValueError: attempt to get argmin of an empty sequence) | scenario-stuck_stack-100.log |
| stuck_pair | 101 | 8 | 6/10 | 1 | 4 | 0 | 0 | 0 | 4 | 14.0 | 3.1 | other 4; skipped (covered) 1; loop reports 2 operator item(s); covered skips 1 of 11 hovers, fallback rounds 0 | scenario-stuck_pair-101.log |
| sixty_cap8 | 100 | 60 | 45/52 | 38 | 9 | 0 | 0 | 0 | 23 | 13.3 | 21.5 | other 6; set-down 1; skipped (covered) 1; left 14; loop reports 16 operator item(s); covered skips 38 of 90 hovers, fallback rounds 0 | scenario-sixty_cap8-100.log |
| heap_covered@view_down | 100 | 20 | 20/22 | 7 | 2 | 0 | 0 | 0 | 2 | 14.5 | 7.5 | other 2; skipped (covered) 1; picks under another phone 6 of 29 while a free one was there; covered skips 7 of 29 hovers, fallback rounds 0 | scenario-heap_covered@view_down-100.log |
| high40 | 100 | 40 | 37/41 | 30 | 6 | 0 | 0 | 0 | 10 | 13.2 | 15.6 | other 3; set-down 1; skipped (covered) 1; left 4; loop reports 7 operator item(s); clean-up found 7 strays, re-sorted 3; picks under another phone 32 of 68 while a free one was there; covered skips 30 of 71 hovers, fallback rounds 0 | scenario-high40-100.log |
| pads_full | 100 | - | - | - | - | - | - | - | - | - | - | NO RESULT (exit 2): empty log | scenario-pads_full-100.log |
| heap_covered@view_four | 100 | 20 | 20/22 | 16 | 2 | 0 | 0 | 0 | 2 | 14.8 | 9.4 | other 2; skipped (covered) 1; picks under another phone 12 of 38 while a free one was there; covered skips 16 of 38 hovers, fallback rounds 0 | scenario-heap_covered@view_four-100.log |
| heap_covered | 100 | 20 | 18/22 | 34 | 3 | 0 | 0 | 0 | 5 | 14.2 | 11.3 | approach 3; other 1; skipped (covered) 1; skipped (not seen) 1; left 2; loop reports 4 operator item(s); clean-up found 10 strays, re-sorted 4; picks under another phone 25 of 46 while a free one was there; covered skips 32 of 56 hovers, fallback rounds 0 | scenario-heap_covered-100.log |
| on_edge | 101 | - | - | - | - | - | - | - | - | - | - | NO RESULT (exit 75): empty log | scenario-on_edge-101.log |
| stuck_pair | 102 | 8 | 6/9 | 0 | 4 | 0 | 0 | 0 | 4 | 12.6 | 2.4 | other 3; loop reports 2 operator item(s); picks under another phone 1 of 9 while a free one was there | scenario-stuck_pair-102.log |
| stuck_pair | 103 | 8 | 6/8 | 0 | 4 | 0 | 0 | 0 | 4 | 14.3 | 2.3 | other 2; loop reports 2 operator item(s) | scenario-stuck_pair-103.log |
| high40@old | 100 | 40 | 37/42 | 60 | 6 | 0 | 1 | 1 | 12 | 13.5 | 21.0 | other 5; skipped (covered) 1; skipped (not seen) 1; strays 1; left 5; loop reports 5 operator item(s); clean-up found 21 strays, re-sorted 10; picks under another phone 25 of 86 while a free one was there; covered skips 54 of 102 hovers, fallback rounds 0 | scenario-high40@old-100.log |
| high40@prescan@hs-canada-1 | 101 | 40 | 33/35 | 8 | 0 | 0 | 0 | 0 | 7 | 12.8 | 23.1 | failed 2; skipped 1; left 7; CUT SHORT (wall budget 1380 s used); picks under another phone 13 of 49 while a free one was there | scenario-high40@prescan@hs-canada-1-101.log |
| high40@hs-canada-1 | 101 | 40 | 41/41 | 50 | 2 | 0 | 0 | 0 | 2 | 12.7 | 23.2 | skipped 1; CUT SHORT (wall budget 1380 s used); picks under another phone 40 of 86 while a free one was there | scenario-high40@hs-canada-1-101.log |
| high40@prescan@hs-canada-1 | 102 | 40 | 34/37 | 8 | 1 | 0 | 0 | 1 | 7 | 13.6 | 23.0 | failed 3; skipped 1; strays 1; left 5; CUT SHORT (wall budget 1380 s used); picks under another phone 7 of 50 while a free one was there | scenario-high40@prescan@hs-canada-1-102.log |
| high40@hs-canada-1 | 102 | 40 | 42/45 | 21 | 1 | 0 | 0 | 0 | 1 | 12.8 | 18.4 | other 3; skipped (covered) 1; loop reports 1 operator item(s); clean-up found 4 strays, re-sorted 4; picks under another phone 19 of 62 while a free one was there; covered skips 21 of 66 hovers, fallback rounds 0 | scenario-high40@hs-canada-1-102.log |
| high40@prescan@hs-canada-1 | 103 | 40 | 22/22 | 29 | 4 | 0 | 0 | 1 | 22 | 13.8 | 23.4 | skipped 1; strays 1; left 17; CUT SHORT (wall budget 1380 s used); picks under another phone 33 of 55 while a free one was there | scenario-high40@prescan@hs-canada-1-103.log |
| high40@hs-canada-1 | 103 | 40 | 38/44 | 16 | 4 | 1 | 0 | 0 | 4 | 12.7 | 17.2 | approach 1; other 4; set-down 1; skipped (covered) 1; wrong pad 1; loop reports 2 operator item(s); picks under another phone 16 of 60 while a free one was there; covered skips 16 of 60 hovers, fallback rounds 0 | scenario-high40@hs-canada-1-103.log |
| heap_covered@prescan@hs-canada-1 | 101 | 20 | 20/22 | 3 | 1 | 0 | 0 | 0 | 1 | 13.8 | 11.1 | approach 1; other 1; skipped (covered) 1; picks under another phone 3 of 25 while a free one was there; covered skips 3 of 25 hovers, fallback rounds 0 | scenario-heap_covered@prescan@hs-canada-1-101.log |
| heap_covered@hs-canada-1 | 101 | 20 | 20/21 | 6 | 1 | 0 | 0 | 0 | 1 | 14.4 | 7.9 | other 1; skipped (covered) 1; picks under another phone 4 of 27 while a free one was there; covered skips 6 of 27 hovers, fallback rounds 0 | scenario-heap_covered@hs-canada-1-101.log |
| heap_covered@prescan@hs-canada-1 | 102 | 20 | 20/22 | 5 | 1 | 0 | 0 | 0 | 1 | 13.1 | 11.1 | other 2; skipped (covered) 1; picks under another phone 11 of 27 while a free one was there; covered skips 5 of 27 hovers, fallback rounds 0 | scenario-heap_covered@prescan@hs-canada-1-102.log |
| heap_covered@hs-canada-1 | 102 | 20 | 20/22 | 6 | 1 | 0 | 0 | 0 | 1 | 13.4 | 7.4 | other 2; skipped (covered) 1; picks under another phone 7 of 28 while a free one was there; covered skips 6 of 28 hovers, fallback rounds 0 | scenario-heap_covered@hs-canada-1-102.log |
| heap_covered@prescan@hs-canada-1 | 103 | 20 | 19/19 | 14 | 2 | 0 | 0 | 0 | 3 | 13.7 | 12.6 | skipped (covered) 1; left 1; loop reports 1 operator item(s); clean-up found 1 strays, re-sorted 1; picks under another phone 14 of 32 while a free one was there; covered skips 14 of 33 hovers, fallback rounds 0 | scenario-heap_covered@prescan@hs-canada-1-103.log |
| heap_covered@hs-canada-1 | 103 | 20 | 20/21 | 13 | 2 | 0 | 0 | 0 | 2 | 13.2 | 7.9 | other 1; skipped (covered) 1; loop reports 1 operator item(s); picks under another phone 13 of 34 while a free one was there; covered skips 13 of 34 hovers, fallback rounds 0 | scenario-heap_covered@hs-canada-1-103.log |
| screens_up@hs-canada-1 | 101 | 10 | 10/11 | 2 | 0 | 0 | 0 | 0 | 0 | 14.3 | 3.7 | other 1; skipped (covered) 1; picks under another phone 2 of 13 while a free one was there; covered skips 2 of 13 hovers, fallback rounds 0 | scenario-screens_up@hs-canada-1-101.log |
| controller_error@hs-canada-1 | 101 | 6 | 2/3 | 2 | 0 | 0 | 0 | 0 | 4 | 11.7 | 1.1 | controller error 1; skipped (covered) 1; left 4; loop stopped on controller error 31; covered skips 2 of 5 hovers, fallback rounds 0 | scenario-controller_error@hs-canada-1-101.log |
| backs_up@hs-canada-1 | 101 | 10 | 10/11 | 0 | 0 | 0 | 0 | 0 | 0 | 12.4 | 3.0 | other 1 | scenario-backs_up@hs-canada-1-101.log |
| stuck_pair@hs-canada-1 | 101 | 8 | 6/10 | 2 | 4 | 0 | 0 | 0 | 4 | 15.2 | 3.8 | approach 1; other 3; skipped (covered) 1; loop reports 2 operator item(s); picks under another phone 2 of 12 while a free one was there; covered skips 2 of 12 hovers, fallback rounds 0 | scenario-stuck_pair@hs-canada-1-101.log |
| on_edge@hs-canada-1 | 101 | 12 | 12/12 | 8 | 1 | 0 | 0 | 0 | 1 | 13.5 | 5.0 | skipped (covered) 1; picks under another phone 9 of 20 while a free one was there; covered skips 8 of 20 hovers, fallback rounds 0 | scenario-on_edge@hs-canada-1-101.log |
| heap_covered@hs-canada-1 | 101 | 20 | 20/22 | 9 | 0 | 0 | 0 | 0 | 0 | 14.1 | 8.2 | other 2; skipped (covered) 1; picks under another phone 4 of 31 while a free one was there; covered skips 9 of 31 hovers, fallback rounds 0 | scenario-heap_covered@hs-canada-1-101.log |
| tight_stack@hs-canada-1 | 101 | 12 | 12/13 | 8 | 0 | 0 | 0 | 0 | 0 | 13.6 | 5.0 | other 1; skipped (covered) 1; picks under another phone 8 of 21 while a free one was there; covered skips 8 of 21 hovers, fallback rounds 0 | scenario-tight_stack@hs-canada-1-101.log |
| dumped_spill@hs-canada-1 | 101 | 40 | 36/41 | 4 | 0 | 0 | 0 | 0 | 5 | 13.3 | 15.1 | approach 1; other 4; skipped (covered) 1; skipped (not seen) 1; left 5; loop reports 4 operator item(s); clean-up found 8 strays, re-sorted 2; picks under another phone 4 of 41 while a free one was there; covered skips 2 of 45 hovers, fallback rounds 0 | scenario-dumped_spill@hs-canada-1-101.log |
| reach_edge@hs-canada-1 | 101 | 13 | 7/8 | 17 | 0 | 0 | 0 | 0 | 6 | 13.1 | 4.0 | other 1; skipped (not seen) 1; left 6; loop reports 9 operator item(s); clean-up found 9 strays, re-sorted 0 | scenario-reach_edge@hs-canada-1-101.log |
| pads_full@hs-canada-1 | 101 | 24 | 22/23 | 45 | 10 | 0 | 0 | 0 | 12 | 13.6 | 15.5 | other 1; skipped (covered) 1; skipped (not seen) 1; left 2; loop reports 4 operator item(s); clean-up found 14 strays, re-sorted 10; picks under another phone 37 of 54 while a free one was there; covered skips 44 of 68 hovers, fallback rounds 0 | scenario-pads_full@hs-canada-1-101.log |
| off_camera@hs-canada-1 | 101 | 8 | 7/9 | 2 | 1 | 0 | 1 | 1 | 2 | 12.6 | 3.6 | other 2; skipped (covered) 1; strays 1; loop reports 2 operator item(s); clean-up found 2 strays, re-sorted 1; covered skips 2 of 11 hovers, fallback rounds 0 | scenario-off_camera@hs-canada-1-101.log |
| sixty@hs-canada-1 | 101 | 60 | 29/29 | 30 | 2 | 0 | 1 | 2 | 34 | 13.4 | 23.1 | skipped 1; strays 2; left 30; CUT SHORT (wall budget 1380 s used); picks under another phone 11 of 67 while a free one was there | scenario-sixty@hs-canada-1-101.log |
| clutter@hs-canada-1 | 101 | 10 | 7/12 | 17 | 0 | 0 | 0 | 0 | 5 | 12.7 | 6.0 | skipped (covered) 1; skipped (not seen) 1; wrong object 5; left 4; non-phone objects moved 1; gripped 3 non-phone object(s); loop reports 6 operator item(s); clean-up found 10 strays, re-sorted 1; picks under another phone 4 of 15 while a free one was there; covered skips 13 of 29 hovers, fallback rounds 0 | scenario-clutter@hs-canada-1-101.log |
| on_end@hs-canada-1 | 101 | 10 | 10/11 | 4 | 0 | 0 | 0 | 0 | 1 | 13.4 | 4.6 | other 1; skipped (covered) 1; skipped (not seen) 1; left 1; clean-up found 2 strays, re-sorted 1; picks under another phone 5 of 13 while a free one was there; covered skips 3 of 15 hovers, fallback rounds 0 | scenario-on_end@hs-canada-1-101.log |
| dark_backs@hs-canada-1 | 101 | 8 | 8/10 | 1 | 8 | 0 | 0 | 0 | 8 | 14.6 | 3.4 | other 2; skipped (covered) 1; covered skips 1 of 11 hovers, fallback rounds 0 | scenario-dark_backs@hs-canada-1-101.log |
| two_piles@hs-canada-1 | 101 | 12 | 12/13 | 5 | 0 | 0 | 0 | 0 | 0 | 13.8 | 4.5 | other 1; skipped (covered) 1; skipped (not seen) 1; picks under another phone 3 of 17 while a free one was there; covered skips 4 of 18 hovers, fallback rounds 0 | scenario-two_piles@hs-canada-1-101.log |
| glare@hs-canada-1 | 101 | 10 | 10/11 | 5 | 3 | 0 | 0 | 0 | 3 | 14.8 | 5.1 | other 1; skipped (covered) 1; skipped (not seen) 1; clean-up found 5 strays, re-sorted 2; picks under another phone 1 of 11 while a free one was there; covered skips 2 of 16 hovers, fallback rounds 0 | scenario-glare@hs-canada-1-101.log |
| under_station@hs-canada-1 | 101 | 8 | 7/7 | 2 | 0 | 0 | 0 | 0 | 1 | 13.0 | 3.1 | skipped (covered) 1; left 1; loop reports 1 operator item(s); clean-up found 0 strays, re-sorted 0; covered skips 2 of 9 hovers, fallback rounds 0 | scenario-under_station@hs-canada-1-101.log |
| dim@hs-canada-1 | 101 | 10 | 10/11 | 2 | 1 | 0 | 0 | 0 | 1 | 14.1 | 3.7 | other 1; skipped (covered) 1; picks under another phone 1 of 13 while a free one was there; covered skips 2 of 13 hovers, fallback rounds 0 | scenario-dim@hs-canada-1-101.log |
| pads_preloaded@hs-canada-1 | 101 | 10 | 10/10 | 3 | 1 | 1 | 0 | 0 | 1 | 12.4 | 3.8 | skipped (covered) 1; skipped (not seen) 1; wrong pad 1; loop reports 1 operator item(s); clean-up found 4 strays, re-sorted 3; covered skips 2 of 13 hovers, fallback rounds 0 | scenario-pads_preloaded@hs-canada-1-101.log |
| noise_x2@hs-canada-1 | 101 | 10 | 10/11 | 2 | 0 | 0 | 0 | 0 | 0 | 14.0 | 3.8 | other 1; skipped (covered) 1; picks under another phone 2 of 13 while a free one was there; covered skips 2 of 13 hovers, fallback rounds 0 | scenario-noise_x2@hs-canada-1-101.log |
| wrong_on_pad@hs-canada-1 | 101 | 10 | 11/12 | 1 | 1 | 0 | 0 | 0 | 1 | 13.0 | 4.2 | other 1; skipped (covered) 1; clean-up found 2 strays, re-sorted 2; covered skips 1 of 13 hovers, fallback rounds 0 | scenario-wrong_on_pad@hs-canada-1-101.log |
| noise_x4@hs-canada-1 | 101 | 10 | 10/14 | 6 | 1 | 0 | 0 | 0 | 1 | 14.0 | 5.3 | other 4; skipped (covered) 1; skipped (not seen) 1; loop reports 1 operator item(s); picks under another phone 3 of 20 while a free one was there; covered skips 5 of 20 hovers, fallback rounds 0 | scenario-noise_x4@hs-canada-1-101.log |
| extreme_yaw@hs-canada-1 | 101 | 9 | 9/10 | 0 | 0 | 0 | 0 | 0 | 0 | 13.6 | 3.1 | other 1 | scenario-extreme_yaw@hs-canada-1-101.log |
| calib_off@hs-canada-1 | 101 | 10 | 10/11 | 2 | 0 | 0 | 0 | 0 | 0 | 13.7 | 3.7 | other 1; skipped (covered) 1; picks under another phone 3 of 13 while a free one was there; covered skips 2 of 13 hovers, fallback rounds 0 | scenario-calib_off@hs-canada-1-101.log |
| thin@hs-canada-1 | 101 | 10 | 8/8 | 6 | 0 | 0 | 0 | 0 | 2 | 12.7 | 4.1 | skipped (not seen) 1; left 2; loop reports 2 operator item(s); clean-up found 3 strays, re-sorted 0 | scenario-thin@hs-canada-1-101.log |
| drop_30@hs-canada-1 | 101 | 10 | 6/15 | 2 | 2 | 0 | 3 | 2 | 5 | 12.0 | 5.0 | other 9; skipped (covered) 1; strays 2; still held 1; drops injected 8; loop reports 4 operator item(s); clean-up found 4 strays, re-sorted 2; picks under another phone 1 of 14 while a free one was there; covered skips 2 of 17 hovers, fallback rounds 0 | scenario-drop_30@hs-canada-1-101.log |
| stuck_stack@hs-canada-1 | 101 | 8 | 7/9 | 0 | 2 | 0 | 0 | 0 | 2 | 13.8 | 2.7 | other 2; loop reports 1 operator item(s) | scenario-stuck_stack@hs-canada-1-101.log |
| suction_leak@hs-canada-1 | 101 | 10 | 10/13 | 2 | 0 | 0 | 0 | 0 | 0 | 14.0 | 3.9 | grip 2; other 1; skipped (covered) 1; seal leaks injected 7; picks under another phone 1 of 15 while a free one was there; covered skips 2 of 15 hovers, fallback rounds 0 | scenario-suction_leak@hs-canada-1-101.log |
| glare_hard@hs-canada-1 | 101 | 10 | 10/11 | 2 | 1 | 0 | 0 | 0 | 1 | 14.7 | 4.6 | other 1; skipped (not seen) 1; clean-up found 6 strays, re-sorted 4; picks under another phone 1 of 7 while a free one was there | scenario-glare_hard@hs-canada-1-101.log |
| tight_stack@ft_guard@hs-canada-1 | 100 | 12 | 11/13 | 6 | 0 | 0 | 0 | 1 | 1 | 2 | 12.4 | 5.2 | other 2; skipped (covered) 1; strays 1; lone phone in reject 1; loop reports 1 operator item(s); clean-up found 2 strays, re-sorted 1; picks under another phone 11 of 17 while a free one was there; covered skips 6 of 19 hovers, fallback rounds 0 | scenario-tight_stack@ft_guard@hs-canada-1-100.log |
| tight_stack@ft_old@hs-canada-1 | 100 | 12 | 12/12 | 10 | 2 | 0 | 0 | 0 | 0 | 3 | 13.4 | 5.6 | skipped (covered) 1; skipped (not seen) 1; lone phone in reject 1; clean-up found 3 strays, re-sorted 2; picks under another phone 10 of 19 while a free one was there; covered skips 9 of 22 hovers, fallback rounds 0 | scenario-tight_stack@ft_old@hs-canada-1-100.log |
| drop_30@drop10_n20@hs-canada-1 | 100 | 20 | 21/31 | 10 | 3 | 0 | 0 | 1 | 1 | 9 | 13.6 | 11.5 | approach 1; other 8; set-down 1; skipped (covered) 1; skipped (not seen) 1; strays 1; lone phone in reject 5; drops injected 3; loop reports 2 operator item(s); clean-up found 13 strays, re-sorted 3; picks under another phone 6 of 28 while a free one was there; covered skips 7 of 41 hovers, fallback rounds 0 | scenario-drop_30@drop10_n20@hs-canada-1-100.log |
| drop_30@drop10_n40@hs-canada-1 | 100 | 40 | 37/52 | 14 | 3 | 0 | 0 | 5 | 5 | 10 | 12.8 | 19.3 | approach 3; other 12; skipped (covered) 1; skipped (not seen) 1; strays 5; lone phone in reject 2; drops injected 3; loop reports 3 operator item(s); clean-up found 9 strays, re-sorted 3; picks under another phone 15 of 56 while a free one was there; covered skips 13 of 66 hovers, fallback rounds 0 | scenario-drop_30@drop10_n40@hs-canada-1-100.log |
| tight_stack@ft_guard@hs-canada-1 | 101 | 12 | 12/12 | 6 | 1 | 0 | 0 | 0 | 0 | 3 | 13.2 | 4.4 | skipped (covered) 1; lone phone in reject 2; picks under another phone 7 of 18 while a free one was there; covered skips 6 of 18 hovers, fallback rounds 0 | scenario-tight_stack@ft_guard@hs-canada-1-101.log |
| tight_stack@ft_old@hs-canada-1 | 101 | 12 | 11/13 | 6 | 0 | 0 | 0 | 0 | 0 | 3 | 13.2 | 5.4 | other 2; skipped (covered) 1; skipped (not seen) 1; lone phone in reject 3; clean-up found 2 strays, re-sorted 0; picks under another phone 9 of 17 while a free one was there; covered skips 5 of 19 hovers, fallback rounds 0 | scenario-tight_stack@ft_old@hs-canada-1-101.log |
| drop_30@drop10_n20@hs-canada-1 | 101 | 20 | 17/27 | 3 | 1 | 0 | 2 | 2 | 2 | 6 | 12.6 | 8.7 | other 10; skipped (covered) 1; skipped (not seen) 1; wrong pad 2; strays 2; lone phone in reject 3; drops injected 4; loop reports 4 operator item(s); clean-up found 8 strays, re-sorted 0; picks under another phone 2 of 22 while a free one was there; covered skips 2 of 30 hovers, fallback rounds 0 | scenario-drop_30@drop10_n20@hs-canada-1-101.log |
| drop_30@drop10_n40@hs-canada-1 | 101 | 40 | 34/52 | 19 | 4 | 0 | 2 | 4 | 4 | 11 | 12.9 | 19.2 | other 18; skipped (covered) 1; skipped (not seen) 1; wrong pad 2; strays 4; lone phone in reject 3; drops injected 12; loop reports 8 operator item(s); clean-up found 16 strays, re-sorted 4; picks under another phone 15 of 55 while a free one was there; covered skips 16 of 71 hovers, fallback rounds 0 | scenario-drop_30@drop10_n40@hs-canada-1-101.log |
| tight_stack@ft_guard@hs-canada-1 | 102 | 12 | 12/13 | 0 | 0 | 0 | 0 | 0 | 0 | 2 | 12.9 | 3.8 | other 1; lone phone in reject 2; clean-up found 1 strays, re-sorted 0; picks under another phone 3 of 12 while a free one was there | scenario-tight_stack@ft_guard@hs-canada-1-102.log |
| tight_stack@ft_old@hs-canada-1 | 102 | 12 | 12/13 | 0 | 0 | 0 | 0 | 0 | 0 | 2 | 12.8 | 3.9 | other 1; lone phone in reject 2; clean-up found 1 strays, re-sorted 0; picks under another phone 3 of 12 while a free one was there | scenario-tight_stack@ft_old@hs-canada-1-102.log |
| drop_30@drop10_n20@hs-canada-1 | 102 | 20 | 18/28 | 7 | 1 | 0 | 0 | 3 | 3 | 9 | 12.9 | 9.9 | other 9; set-down 1; skipped (covered) 1; skipped (not seen) 1; strays 3; lone phone in reject 5; drops injected 2; loop reports 2 operator item(s); clean-up found 11 strays, re-sorted 2; picks under another phone 6 of 24 while a free one was there; covered skips 4 of 35 hovers, fallback rounds 0 | scenario-drop_30@drop10_n20@hs-canada-1-102.log |
| drop_30@drop10_n40@hs-canada-1 | 102 | 40 | 41/46 | 18 | 2 | 0 | 0 | 3 | 3 | 12 | 12.7 | 17.0 | approach 1; other 4; skipped (covered) 1; skipped (not seen) 1; strays 3; lone phone in reject 7; drops injected 3; loop reports 3 operator item(s); clean-up found 9 strays, re-sorted 0; picks under another phone 9 of 55 while a free one was there; covered skips 15 of 64 hovers, fallback rounds 0 | scenario-drop_30@drop10_n40@hs-canada-1-102.log |
| high40@ft_guard@hs-canada-1 | 100 | 40 | 34/41 | 17 | 4 | 0 | 1 | 0 | 0 | 12 | 12.6 | 16.5 | grip 1; other 6; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; left 4; lone phone in reject 4; loop reports 8 operator item(s); clean-up found 13 strays, re-sorted 1; picks under another phone 14 of 49 while a free one was there; covered skips 16 of 58 hovers, fallback rounds 0 | scenario-high40@ft_guard@hs-canada-1-100.log |
| high40@ft_old@hs-canada-1 | 100 | 40 | 33/40 | 12 | 5 | 0 | 1 | 1 | 1 | 11 | 12.8 | 15.2 | approach 1; other 5; set-down 1; skipped (covered) 1; wrong pad 1; strays 1; left 4; lone phone in reject 1; loop reports 8 operator item(s); clean-up found 11 strays, re-sorted 3; picks under another phone 13 of 45 while a free one was there; covered skips 12 of 52 hovers, fallback rounds 0 | scenario-high40@ft_old@hs-canada-1-100.log |
| high40@ft_guard@hs-canada-1 | 101 | 40 | 40/41 | 8 | 4 | 0 | 1 | 0 | 0 | 8 | 12.3 | 13.8 | other 1; skipped (covered) 1; wrong pad 1; lone phone in reject 4; clean-up found 1 strays, re-sorted 0; picks under another phone 11 of 48 while a free one was there; covered skips 8 of 49 hovers, fallback rounds 0 | scenario-high40@ft_guard@hs-canada-1-101.log |
| high40@ft_old@hs-canada-1 | 101 | 40 | 38/43 | 40 | 0 | 0 | 2 | 0 | 0 | 6 | 12.4 | 20.0 | approach 1; other 4; skipped (covered) 1; wrong pad 2; lone phone in reject 6; loop reports 2 operator item(s); clean-up found 4 strays, re-sorted 0; picks under another phone 29 of 79 while a free one was there; covered skips 40 of 83 hovers, fallback rounds 0 | scenario-high40@ft_old@hs-canada-1-101.log |
| high40@ft_guard@hs-canada-1 | 102 | 40 | 42/50 | 11 | 1 | 0 | 0 | 0 | 0 | 13 | 12.4 | 18.4 | other 6; set-down 2; skipped (covered) 1; skipped (not seen) 1; lone phone in reject 12; loop reports 1 operator item(s); clean-up found 13 strays, re-sorted 5; picks under another phone 11 of 48 while a free one was there; covered skips 9 of 61 hovers, fallback rounds 0 | scenario-high40@ft_guard@hs-canada-1-102.log |
| high40@ft_old@hs-canada-1 | 102 | 40 | 40/46 | 12 | 1 | 0 | 1 | 3 | 3 | 10 | 12.6 | 15.8 | other 6; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; strays 3; left 1; lone phone in reject 5; loop reports 3 operator item(s); clean-up found 14 strays, re-sorted 4; picks under another phone 17 of 44 while a free one was there; covered skips 9 of 58 hovers, fallback rounds 0 | scenario-high40@ft_old@hs-canada-1-102.log |
| screens_up@post21-101@hs-canada-1 | 101 | 10 | 10/11 | 3 | 0 | 0 | 0 | 0 | 0 | 2 | 13.6 | 3.7 | other 1; skipped (covered) 1; lone phone in reject 2; clean-up found 1 strays, re-sorted 0; picks under another phone 4 of 13 while a free one was there; covered skips 3 of 14 hovers, fallback rounds 0 | scenario-screens_up@post21-101@hs-canada-1-101.log |
| controller_error@post21-101@hs-canada-1 | 101 | 6 | 1/3 | 1 | 0 | 0 | 0 | 1 | 1 | 5 | 10.6 | 0.9 | controller error 1; other 1; skipped (covered) 1; strays 1; left 4; loop stopped on controller error 31; covered skips 1 of 4 hovers, fallback rounds 0 | scenario-controller_error@post21-101@hs-canada-1-101.log |
| backs_up@post21-101@hs-canada-1 | 101 | 10 | 12/15 | 2 | 0 | 0 | 0 | 0 | 0 | 1 | 11.1 | 4.8 | other 3; skipped (covered) 1; lone phone in reject 1; loop reports 1 operator item(s); clean-up found 4 strays, re-sorted 2; picks under another phone 1 of 13 while a free one was there; covered skips 2 of 17 hovers, fallback rounds 0 | scenario-backs_up@post21-101@hs-canada-1-101.log |
| stuck_pair@post21-101@hs-canada-1 | 101 | 8 | 5/7 | 0 | 0 | 4 | 0 | 1 | 1 | 1 | 14.1 | 2.2 | other 2; strays 1; loop reports 1 operator item(s); clean-up found 1 strays, re-sorted 0 | scenario-stuck_pair@post21-101@hs-canada-1-101.log |
| on_edge@post21-101@hs-canada-1 | 101 | 12 | 12/13 | 9 | 0 | 0 | 0 | 0 | 0 | 2 | 13.7 | 5.1 | other 1; skipped (covered) 1; lone phone in reject 2; clean-up found 1 strays, re-sorted 0; picks under another phone 11 of 21 while a free one was there; covered skips 9 of 22 hovers, fallback rounds 0 | scenario-on_edge@post21-101@hs-canada-1-101.log |
| heap_covered@post21-101@hs-canada-1 | 101 | 20 | 17/21 | 1 | 0 | 0 | 1 | 0 | 0 | 2 | 13.8 | 7.6 | other 4; skipped (covered) 1; wrong pad 1; lone phone in reject 2; loop reports 1 operator item(s); clean-up found 1 strays, re-sorted 0; picks under another phone 2 of 21 while a free one was there; covered skips 1 of 22 hovers, fallback rounds 0 | scenario-heap_covered@post21-101@hs-canada-1-101.log |
| tight_stack@post21-101@hs-canada-1 | 101 | 12 | 11/11 | 9 | 2 | 0 | 0 | 0 | 0 | 4 | 14.0 | 4.6 | skipped (covered) 1; lone phone in reject 2; picks under another phone 9 of 20 while a free one was there; covered skips 9 of 20 hovers, fallback rounds 0 | scenario-tight_stack@post21-101@hs-canada-1-101.log |
| dumped_spill@post21-101@hs-canada-1 | 101 | 40 | 32/38 | 15 | 0 | 0 | 0 | 3 | 3 | 12 | 13.3 | 16.2 | approach 1; other 5; skipped (covered) 1; skipped (not seen) 1; strays 3; left 5; lone phone in reject 4; loop reports 8 operator item(s); clean-up found 12 strays, re-sorted 1; picks under another phone 9 of 45 while a free one was there; covered skips 11 of 53 hovers, fallback rounds 0 | scenario-dumped_spill@post21-101@hs-canada-1-101.log |
| reach_edge@post21-101@hs-canada-1 | 101 | 13 | 5/10 | 18 | 0 | 0 | 0 | 0 | 0 | 8 | 11.3 | 4.5 | other 5; skipped (not seen) 1; left 5; lone phone in reject 3; loop reports 11 operator item(s); clean-up found 13 strays, re-sorted 0 | scenario-reach_edge@post21-101@hs-canada-1-101.log |
| pads_full@post21-101@hs-canada-1 | 101 | 24 | 24/24 | 39 | 2 | 0 | 0 | 0 | 0 | 2 | 14.0 | 14.6 | skipped (covered) 1; skipped (not seen) 1; loop reports 1 operator item(s); clean-up found 9 strays, re-sorted 7; picks under another phone 35 of 54 while a free one was there; covered skips 35 of 63 hovers, fallback rounds 0 | scenario-pads_full@post21-101@hs-canada-1-101.log |
| off_camera@post21-101@hs-canada-1 | 101 | 8 | 7/9 | 2 | 0 | 0 | 1 | 0 | 0 | 2 | 12.4 | 3.5 | other 2; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; lone phone in reject 2; loop reports 1 operator item(s); clean-up found 4 strays, re-sorted 0; covered skips 1 of 11 hovers, fallback rounds 0 | scenario-off_camera@post21-101@hs-canada-1-101.log |
| sixty@post21-101@hs-canada-1 | 101 | 60 | 13/13 | 11 | 1 | 0 | 0 | 0 | 0 | 51 | 14.4 | 9.0 | skipped 1; left 47; lone phone in reject 3; EXCEPTION (TypeError: unsupported format string passed to NoneType.__format__); picks under another phone 5 of 25 while a free one was there | scenario-sixty@post21-101@hs-canada-1-101.log |
| clutter@post21-101@hs-canada-1 | 101 | 10 | 12/12 | 9 | 0 | 3 | 0 | 0 | 0 | 4 | 12.6 | 5.7 | skipped (covered) 1; left 3; non-phone objects moved 1; gripped 3 non-phone object(s); loop reports 3 operator item(s); clean-up found 6 strays, re-sorted 2; picks under another phone 4 of 13 while a free one was there; covered skips 9 of 21 hovers, fallback rounds 0 | scenario-clutter@post21-101@hs-canada-1-101.log |
| on_end@post21-101@hs-canada-1 | 101 | 10 | 9/9 | 1 | 0 | 0 | 0 | 0 | 0 | 3 | 12.9 | 2.7 | skipped (covered) 1; left 1; lone phone in reject 2; picks under another phone 4 of 10 while a free one was there; covered skips 1 of 10 hovers, fallback rounds 0 | scenario-on_end@post21-101@hs-canada-1-101.log |
| dark_backs@post21-101@hs-canada-1 | 101 | 8 | 8/9 | 1 | 7 | 0 | 0 | 0 | 0 | 8 | 14.6 | 3.0 | other 1; skipped (covered) 1; lone phone in reject 1; covered skips 1 of 10 hovers, fallback rounds 0 | scenario-dark_backs@post21-101@hs-canada-1-101.log |
| two_piles@post21-101@hs-canada-1 | 101 | 12 | 11/13 | 2 | 1 | 0 | 0 | 1 | 1 | 3 | 14.1 | 5.1 | other 2; skipped (covered) 1; skipped (not seen) 1; strays 1; lone phone in reject 1; loop reports 1 operator item(s); clean-up found 2 strays, re-sorted 0; covered skips 1 of 15 hovers, fallback rounds 0 | scenario-two_piles@post21-101@hs-canada-1-101.log |
| glare@post21-101@hs-canada-1 | 101 | 10 | 10/11 | 6 | 4 | 0 | 0 | 0 | 0 | 4 | 14.7 | 5.3 | other 1; skipped (covered) 1; skipped (not seen) 1; clean-up found 6 strays, re-sorted 2; picks under another phone 1 of 11 while a free one was there; covered skips 2 of 17 hovers, fallback rounds 0 | scenario-glare@post21-101@hs-canada-1-101.log |
| under_station@post21-101@hs-canada-1 | 101 | 8 | 7/8 | 3 | 0 | 0 | 0 | 0 | 0 | 2 | 12.9 | 3.6 | other 1; skipped (covered) 1; skipped (not seen) 1; left 1; lone phone in reject 1; clean-up found 2 strays, re-sorted 0; covered skips 2 of 11 hovers, fallback rounds 0 | scenario-under_station@post21-101@hs-canada-1-101.log |
| dim@post21-101@hs-canada-1 | 101 | 10 | 12/13 | 1 | 1 | 0 | 0 | 0 | 0 | 2 | 13.1 | 4.9 | other 1; skipped (not seen) 1; lone phone in reject 1; clean-up found 4 strays, re-sorted 2 | scenario-dim@post21-101@hs-canada-1-101.log |
| pads_preloaded@post21-101@hs-canada-1 | 101 | 10 | 9/11 | 3 | 0 | 0 | 0 | 1 | 1 | 2 | 12.5 | 4.5 | other 2; skipped (covered) 1; skipped (not seen) 1; strays 1; lone phone in reject 1; loop reports 1 operator item(s); clean-up found 5 strays, re-sorted 2; covered skips 2 of 14 hovers, fallback rounds 0 | scenario-pads_preloaded@post21-101@hs-canada-1-101.log |
| noise_x2@post21-101@hs-canada-1 | 101 | 10 | 10/11 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 13.4 | 3.5 | other 1 | scenario-noise_x2@post21-101@hs-canada-1-101.log |
| wrong_on_pad@post21-101@hs-canada-1 | 101 | 10 | 10/11 | 3 | 0 | 0 | 0 | 1 | 1 | 1 | 12.6 | 4.4 | other 1; skipped (covered) 1; strays 1; loop reports 1 operator item(s); clean-up found 3 strays, re-sorted 2; covered skips 3 of 14 hovers, fallback rounds 0 | scenario-wrong_on_pad@post21-101@hs-canada-1-101.log |
| noise_x4@post21-101@hs-canada-1 | 101 | 10 | 9/12 | 8 | 0 | 0 | 0 | 2 | 2 | 5 | 13.1 | 5.2 | other 3; skipped (covered) 1; skipped (not seen) 1; strays 2; lone phone in reject 3; loop reports 1 operator item(s); clean-up found 8 strays, re-sorted 0; picks under another phone 3 of 12 while a free one was there; covered skips 2 of 20 hovers, fallback rounds 0 | scenario-noise_x4@post21-101@hs-canada-1-101.log |
| extreme_yaw@post21-101@hs-canada-1 | 101 | 9 | 9/10 | 0 | 0 | 0 | 0 | 0 | 0 | 2 | 13.1 | 3.0 | other 1; lone phone in reject 2; clean-up found 1 strays, re-sorted 0 | scenario-extreme_yaw@post21-101@hs-canada-1-101.log |
| calib_off@post21-101@hs-canada-1 | 101 | 10 | 10/11 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 13.7 | 3.8 | other 1; skipped (covered) 1; picks under another phone 3 of 13 while a free one was there; covered skips 2 of 13 hovers, fallback rounds 0 | scenario-calib_off@post21-101@hs-canada-1-101.log |
| thin@post21-101@hs-canada-1 | 101 | 10 | 7/9 | 7 | 0 | 0 | 0 | 1 | 1 | 3 | 12.9 | 4.2 | other 2; skipped (not seen) 1; strays 1; left 2; loop reports 3 operator item(s); clean-up found 5 strays, re-sorted 0 | scenario-thin@post21-101@hs-canada-1-101.log |
| drop_30@post21-101@hs-canada-1 | 101 | 10 | 8/18 | 4 | 1 | 0 | 1 | 0 | 0 | 3 | 13.2 | 6.4 | other 10; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; lone phone in reject 2; drops injected 9; loop reports 1 operator item(s); clean-up found 6 strays, re-sorted 1; picks under another phone 4 of 16 while a free one was there; covered skips 2 of 22 hovers, fallback rounds 0 | scenario-drop_30@post21-101@hs-canada-1-101.log |
| stuck_stack@post21-101@hs-canada-1 | 101 | 8 | 7/10 | 1 | 0 | 2 | 0 | 0 | 0 | 1 | 12.6 | 3.2 | other 3; skipped (covered) 1; lone phone in reject 1; clean-up found 1 strays, re-sorted 0; covered skips 1 of 11 hovers, fallback rounds 0 | scenario-stuck_stack@post21-101@hs-canada-1-101.log |
| suction_leak@post21-101@hs-canada-1 | 101 | 10 | 9/13 | 3 | 0 | 0 | 0 | 1 | 1 | 2 | 14.0 | 4.8 | grip 2; other 2; skipped (covered) 1; skipped (not seen) 1; strays 1; lone phone in reject 1; seal leaks injected 7; clean-up found 4 strays, re-sorted 2; covered skips 2 of 16 hovers, fallback rounds 0 | scenario-suction_leak@post21-101@hs-canada-1-101.log |
| glare_hard@post21-101@hs-canada-1 | 101 | 10 | 10/12 | 2 | 0 | 0 | 0 | 0 | 0 | 1 | 14.4 | 4.8 | other 2; skipped (not seen) 1; lone phone in reject 1; clean-up found 6 strays, re-sorted 3; picks under another phone 1 of 8 while a free one was there | scenario-glare_hard@post21-101@hs-canada-1-101.log |
| screens_up@post75-101@hs-canada-1 | 101 | 10 | 12/14 | 4 | 0 | 0 | 0 | 0 | 0 | 2 | 13.4 | 5.6 | other 2; skipped (covered) 1; skipped (not seen) 1; lone phone in reject 2; clean-up found 4 strays, re-sorted 2; picks under another phone 2 of 14 while a free one was there; covered skips 2 of 18 hovers, fallback rounds 0 | scenario-screens_up@post75-101@hs-canada-1-101.log |
| controller_error@post75-101@hs-canada-1 | 101 | 6 | 1/3 | 1 | 0 | 0 | 0 | 1 | 1 | 5 | 10.6 | 0.9 | controller error 1; other 1; skipped (covered) 1; strays 1; left 4; loop stopped on controller error 31; covered skips 1 of 4 hovers, fallback rounds 0 | scenario-controller_error@post75-101@hs-canada-1-101.log |
| backs_up@post75-101@hs-canada-1 | 101 | 10 | 11/13 | 2 | 0 | 0 | 0 | 0 | 0 | 1 | 11.5 | 4.5 | other 2; skipped (covered) 1; lone phone in reject 1; clean-up found 2 strays, re-sorted 1; picks under another phone 1 of 13 while a free one was there; covered skips 2 of 15 hovers, fallback rounds 0 | scenario-backs_up@post75-101@hs-canada-1-101.log |
| stuck_pair@post75-101@hs-canada-1 | 101 | 8 | 5/8 | 0 | 0 | 4 | 0 | 1 | 1 | 1 | 13.0 | 3.2 | other 3; strays 1; loop reports 1 operator item(s); clean-up found 3 strays, re-sorted 1 | scenario-stuck_pair@post75-101@hs-canada-1-101.log |
| on_edge@post75-101@hs-canada-1 | 101 | 12 | 12/13 | 16 | 0 | 0 | 0 | 0 | 0 | 2 | 14.1 | 6.9 | other 1; skipped (covered) 1; skipped (not seen) 1; lone phone in reject 2; loop reports 1 operator item(s); clean-up found 6 strays, re-sorted 2; picks under another phone 12 of 23 while a free one was there; covered skips 8 of 29 hovers, fallback rounds 0 | scenario-on_edge@post75-101@hs-canada-1-101.log |
| heap_covered@post75-101@hs-canada-1 | 101 | 20 | 19/23 | 11 | 0 | 0 | 0 | 1 | 1 | 4 | 13.9 | 9.2 | other 4; skipped (covered) 1; skipped (not seen) 1; strays 1; lone phone in reject 3; loop reports 2 operator item(s); clean-up found 4 strays, re-sorted 0; picks under another phone 5 of 30 while a free one was there; covered skips 8 of 34 hovers, fallback rounds 0 | scenario-heap_covered@post75-101@hs-canada-1-101.log |
| tight_stack@post75-101@hs-canada-1 | 101 | 12 | 12/12 | 5 | 0 | 0 | 0 | 0 | 0 | 1 | 13.9 | 4.4 | skipped (covered) 1; skipped (not seen) 1; lone phone in reject 1; picks under another phone 8 of 17 while a free one was there; covered skips 3 of 17 hovers, fallback rounds 0 | scenario-tight_stack@post75-101@hs-canada-1-101.log |
| dumped_spill@post75-101@hs-canada-1 | 101 | 40 | 33/39 | 9 | 0 | 0 | 0 | 1 | 1 | 11 | 13.3 | 14.9 | other 6; skipped (covered) 1; skipped (not seen) 1; strays 1; left 5; lone phone in reject 5; loop reports 5 operator item(s); clean-up found 10 strays, re-sorted 1; picks under another phone 6 of 42 while a free one was there; covered skips 5 of 48 hovers, fallback rounds 0 | scenario-dumped_spill@post75-101@hs-canada-1-101.log |
| reach_edge@post75-101@hs-canada-1 | 101 | 13 | 5/30 | 0 | 0 | 0 | 0 | 0 | 0 | 7 | 11.3 | 3.7 | other 25; left 5; lone phone in reject 2; loop reports 10 operator item(s); clean-up found 10 strays, re-sorted 0 | scenario-reach_edge@post75-101@hs-canada-1-101.log |
| pads_full@post75-101@hs-canada-1 | 101 | 24 | 23/24 | 32 | 3 | 0 | 0 | 0 | 0 | 5 | 13.7 | 12.9 | other 1; skipped (covered) 1; skipped (not seen) 1; left 1; lone phone in reject 1; loop reports 3 operator item(s); clean-up found 8 strays, re-sorted 4; picks under another phone 23 of 48 while a free one was there; covered skips 21 of 56 hovers, fallback rounds 0 | scenario-pads_full@post75-101@hs-canada-1-101.log |
| off_camera@post75-101@hs-canada-1 | 101 | 8 | 7/9 | 2 | 0 | 0 | 1 | 0 | 0 | 2 | 12.7 | 3.6 | other 2; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; lone phone in reject 2; loop reports 1 operator item(s); clean-up found 4 strays, re-sorted 1; covered skips 1 of 11 hovers, fallback rounds 0 | scenario-off_camera@post75-101@hs-canada-1-101.log |
| sixty@post75-101@hs-canada-1 | 101 | 60 | 23/30 | 47 | 1 | 0 | 0 | 0 | 2 | 40 | 13.4 | 23.1 | failed 7; skipped 1; strays 2; left 34; lone phone in reject 3; CUT SHORT (wall budget 1380 s used); picks under another phone 32 of 79 while a free one was there | scenario-sixty@post75-101@hs-canada-1-101.log |
| clutter@post75-101@hs-canada-1 | 101 | 10 | 12/14 | 9 | 0 | 2 | 0 | 0 | 1 | 4 | 12.3 | 6.0 | other 2; skipped (covered) 1; skipped (not seen) 1; strays 1; lone phone in reject 1; non-phone objects moved 2; gripped 2 non-phone object(s); loop reports 2 operator item(s); clean-up found 8 strays, re-sorted 2; picks under another phone 2 of 13 while a free one was there; covered skips 5 of 23 hovers, fallback rounds 0 | scenario-clutter@post75-101@hs-canada-1-101.log |
| on_end@post75-101@hs-canada-1 | 101 | 10 | 9/9 | 1 | 0 | 0 | 0 | 0 | 0 | 3 | 12.9 | 2.8 | skipped (covered) 1; left 1; lone phone in reject 2; picks under another phone 4 of 10 while a free one was there; covered skips 1 of 10 hovers, fallback rounds 0 | scenario-on_end@post75-101@hs-canada-1-101.log |
| dark_backs@post75-101@hs-canada-1 | 101 | 8 | 8/9 | 1 | 8 | 0 | 0 | 0 | 0 | 8 | 14.4 | 3.2 | other 1; skipped (covered) 1; covered skips 1 of 10 hovers, fallback rounds 0 | scenario-dark_backs@post75-101@hs-canada-1-101.log |
| two_piles@post75-101@hs-canada-1 | 101 | 12 | 11/14 | 4 | 0 | 0 | 0 | 1 | 1 | 2 | 14.4 | 5.7 | other 3; skipped (covered) 1; skipped (not seen) 1; strays 1; lone phone in reject 1; loop reports 1 operator item(s); clean-up found 6 strays, re-sorted 3; picks under another phone 1 of 12 while a free one was there; covered skips 1 of 18 hovers, fallback rounds 0 | scenario-two_piles@post75-101@hs-canada-1-101.log |
| glare@post75-101@hs-canada-1 | 101 | 10 | 10/11 | 6 | 4 | 0 | 0 | 0 | 0 | 4 | 14.7 | 5.3 | other 1; skipped (covered) 1; skipped (not seen) 1; clean-up found 6 strays, re-sorted 2; picks under another phone 1 of 11 while a free one was there; covered skips 2 of 17 hovers, fallback rounds 0 | scenario-glare@post75-101@hs-canada-1-101.log |
| under_station@post75-101@hs-canada-1 | 101 | 8 | 6/7 | 3 | 0 | 0 | 0 | 1 | 1 | 3 | 13.0 | 2.5 | other 1; skipped (covered) 1; strays 1; left 1; lone phone in reject 1; loop reports 1 operator item(s); clean-up found 1 strays, re-sorted 0; covered skips 3 of 10 hovers, fallback rounds 0 | scenario-under_station@post75-101@hs-canada-1-101.log |
| dim@post75-101@hs-canada-1 | 101 | 10 | 11/13 | 3 | 0 | 0 | 0 | 1 | 1 | 2 | 12.9 | 5.0 | other 2; skipped (covered) 1; skipped (not seen) 1; strays 1; lone phone in reject 1; loop reports 1 operator item(s); clean-up found 4 strays, re-sorted 2; picks under another phone 1 of 12 while a free one was there; covered skips 1 of 16 hovers, fallback rounds 0 | scenario-dim@post75-101@hs-canada-1-101.log |
| pads_preloaded@post75-101@hs-canada-1 | 101 | 10 | 9/11 | 3 | 0 | 0 | 0 | 1 | 1 | 2 | 12.5 | 4.3 | other 2; skipped (covered) 1; skipped (not seen) 1; strays 1; lone phone in reject 1; loop reports 1 operator item(s); clean-up found 5 strays, re-sorted 2; covered skips 2 of 14 hovers, fallback rounds 0 | scenario-pads_preloaded@post75-101@hs-canada-1-101.log |
| noise_x2@post75-101@hs-canada-1 | 101 | 10 | 10/15 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 13.9 | 4.8 | other 5; skipped (not seen) 1 | scenario-noise_x2@post75-101@hs-canada-1-101.log |
| wrong_on_pad@post75-101@hs-canada-1 | 101 | 10 | 10/11 | 3 | 0 | 0 | 0 | 1 | 1 | 1 | 12.6 | 4.2 | other 1; skipped (covered) 1; strays 1; loop reports 1 operator item(s); clean-up found 3 strays, re-sorted 2; covered skips 3 of 14 hovers, fallback rounds 0 | scenario-wrong_on_pad@post75-101@hs-canada-1-101.log |
| noise_x4@post75-101@hs-canada-1 | 101 | 10 | 10/12 | 10 | 0 | 0 | 0 | 0 | 0 | 0 | 13.9 | 5.7 | other 2; skipped (covered) 1; skipped (not seen) 1; clean-up found 8 strays, re-sorted 2; picks under another phone 3 of 14 while a free one was there; covered skips 2 of 22 hovers, fallback rounds 0 | scenario-noise_x4@post75-101@hs-canada-1-101.log |
| extreme_yaw@post75-101@hs-canada-1 | 101 | 9 | 9/10 | 4 | 0 | 0 | 0 | 0 | 0 | 1 | 12.9 | 4.5 | other 1; skipped (not seen) 1; lone phone in reject 1; loop reports 1 operator item(s); clean-up found 4 strays, re-sorted 2 | scenario-extreme_yaw@post75-101@hs-canada-1-101.log |
| calib_off@post75-101@hs-canada-1 | 101 | 10 | 12/14 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 12.6 | 4.8 | other 2; lone phone in reject 1; clean-up found 3 strays, re-sorted 2; picks under another phone 1 of 11 while a free one was there | scenario-calib_off@post75-101@hs-canada-1-101.log |
| thin@post75-101@hs-canada-1 | 101 | 10 | 7/9 | 7 | 0 | 0 | 0 | 1 | 1 | 3 | 12.9 | 4.3 | other 2; skipped (not seen) 1; strays 1; left 2; loop reports 3 operator item(s); clean-up found 5 strays, re-sorted 0 | scenario-thin@post75-101@hs-canada-1-101.log |
| drop_30@post75-101@hs-canada-1 | 101 | 10 | 8/20 | 6 | 1 | 0 | 2 | 0 | 0 | 2 | 13.3 | 6.8 | other 12; skipped (covered) 1; skipped (not seen) 1; wrong pad 2; lone phone in reject 1; drops injected 10; loop reports 4 operator item(s); clean-up found 7 strays, re-sorted 1; picks under another phone 5 of 19 while a free one was there; covered skips 3 of 26 hovers, fallback rounds 0 | scenario-drop_30@post75-101@hs-canada-1-101.log |
| stuck_stack@post75-101@hs-canada-1 | 101 | 8 | 7/9 | 3 | 0 | 2 | 0 | 0 | 0 | 1 | 12.5 | 3.0 | other 2; skipped (covered) 1; skipped (not seen) 1; lone phone in reject 1; clean-up found 1 strays, re-sorted 0; covered skips 1 of 12 hovers, fallback rounds 0 | scenario-stuck_stack@post75-101@hs-canada-1-101.log |
| suction_leak@post75-101@hs-canada-1 | 101 | 10 | 12/15 | 0 | 1 | 0 | 0 | 0 | 0 | 2 | 13.1 | 4.7 | grip 2; other 1; lone phone in reject 1; seal leaks injected 7; clean-up found 5 strays, re-sorted 4 | scenario-suction_leak@post75-101@hs-canada-1-101.log |
| glare_hard@post75-101@hs-canada-1 | 101 | 10 | 8/12 | 5 | 0 | 0 | 0 | 0 | 0 | 1 | 14.6 | 4.8 | other 4; skipped (covered) 1; skipped (not seen) 1; left 1; loop reports 6 operator item(s); clean-up found 11 strays, re-sorted 4; picks under another phone 1 of 6 while a free one was there; covered skips 1 of 17 hovers, fallback rounds 0 | scenario-glare_hard@post75-101@hs-canada-1-101.log |
| high40@triggered@t62a1eda-3300@hs-canada-1 | 101 | 40 | 34/45 | 29 | 4 | 0 | 1 | 3 | 4 | 18 | 13.4 | 23.2 | other 10; set-down 1; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; strays 4; left 1; lone phone in reject 9; loop reports 9 operator item(s); clean-up found 21 strays, re-sorted 5; picks under another phone 20 of 54 while a free one was there; covered skips 15 of 74 hovers, fallback rounds 0 | scenario-high40@triggered@t62a1eda-3300@hs-canada-1-101.log |
| high40@prescan@t62a1eda-3300@hs-canada-1 | 101 | 40 | 24/37 | 33 | 1 | 0 | 2 | 3 | 5 | 17 | 13.5 | 27.5 | approach 3; controller error 1; other 9; skipped (covered) 1; skipped (not seen) 1; wrong pad 2; strays 5; left 8; lone phone in reject 3; loop stopped on controller error 0; loop reports 14 operator item(s); clean-up found 22 strays, re-sorted 1; picks under another phone 22 of 67 while a free one was there; covered skips 25 of 70 hovers, fallback rounds 0 | scenario-high40@prescan@t62a1eda-3300@hs-canada-1-101.log |
| high40@triggered@t62a1eda-3300@hs-canada-1 | 102 | 40 | 34/46 | 22 | 0 | 0 | 0 | 3 | 3 | 6 | 13.6 | 22.5 | other 11; set-down 1; skipped (covered) 1; skipped (not seen) 1; strays 3; lone phone in reject 3; loop reports 8 operator item(s); clean-up found 15 strays, re-sorted 1; picks under another phone 16 of 53 while a free one was there; covered skips 13 of 68 hovers, fallback rounds 0 | scenario-high40@triggered@t62a1eda-3300@hs-canada-1-102.log |
| high40@prescan@t62a1eda-3300@hs-canada-1 | 102 | 40 | 37/46 | 40 | 2 | 0 | 1 | 2 | 2 | 7 | 13.7 | 32.7 | other 8; set-down 1; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; strays 2; lone phone in reject 3; loop reports 5 operator item(s); clean-up found 12 strays, re-sorted 3; picks under another phone 31 of 74 while a free one was there; covered skips 22 of 86 hovers, fallback rounds 0 | scenario-high40@prescan@t62a1eda-3300@hs-canada-1-102.log |
| high40@triggered@t62a1eda-3300@hs-canada-1 | 103 | 40 | 33/50 | 47 | 2 | 0 | 3 | 4 | 4 | 12 | 13.3 | 32.0 | grip 2; other 14; set-down 1; skipped (covered) 1; skipped (not seen) 1; wrong pad 3; strays 4; lone phone in reject 6; loop reports 10 operator item(s); clean-up found 14 strays, re-sorted 0; picks under another phone 39 of 85 while a free one was there; covered skips 33 of 97 hovers, fallback rounds 0 | scenario-high40@triggered@t62a1eda-3300@hs-canada-1-103.log |
| high40@prescan@t62a1eda-3300@hs-canada-1 | 103 | 40 | 33/46 | 34 | 0 | 0 | 2 | 1 | 2 | 10 | 13.7 | 33.5 | grip 1; other 12; skipped (covered) 1; skipped (not seen) 1; wrong pad 2; strays 2; left 2; lone phone in reject 6; loop reports 5 operator item(s); clean-up found 12 strays, re-sorted 2; picks under another phone 23 of 68 while a free one was there; covered skips 20 of 80 hovers, fallback rounds 0 | scenario-high40@prescan@t62a1eda-3300@hs-canada-1-103.log |
| heap_covered@triggered@t62a1eda-3300@hs-canada-1 | 101 | 20 | 5/8 | 12 | 0 | 0 | 0 | 0 | 0 | 14 | 14.1 | 6.2 | controller error 1; other 2; skipped (covered) 1; skipped (not seen) 1; left 12; lone phone in reject 2; loop stopped on controller error 0; picks under another phone 5 of 20 while a free one was there; covered skips 10 of 20 hovers, fallback rounds 0 | scenario-heap_covered@triggered@t62a1eda-3300@hs-canada-1-101.log |
| heap_covered@prescan@t62a1eda-3300@hs-canada-1 | 101 | 20 | 18/26 | 23 | 1 | 0 | 0 | 0 | 0 | 4 | 13.9 | 18.0 | approach 1; other 7; skipped (covered) 1; skipped (not seen) 1; lone phone in reject 3; loop reports 3 operator item(s); clean-up found 5 strays, re-sorted 0; picks under another phone 21 of 44 while a free one was there; covered skips 19 of 49 hovers, fallback rounds 0 | scenario-heap_covered@prescan@t62a1eda-3300@hs-canada-1-101.log |
| heap_covered@triggered@t62a1eda-3300@hs-canada-1 | 102 | 20 | 18/25 | 6 | 0 | 0 | 0 | 2 | 2 | 4 | 14.1 | 10.4 | other 7; skipped (covered) 1; skipped (not seen) 1; strays 2; lone phone in reject 2; loop reports 2 operator item(s); clean-up found 4 strays, re-sorted 0; picks under another phone 8 of 27 while a free one was there; covered skips 4 of 31 hovers, fallback rounds 0 | scenario-heap_covered@triggered@t62a1eda-3300@hs-canada-1-102.log |
| heap_covered@prescan@t62a1eda-3300@hs-canada-1 | 102 | 20 | 15/23 | 8 | 0 | 0 | 1 | 4 | 4 | 7 | 13.1 | 12.5 | other 8; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; strays 4; lone phone in reject 3; loop reports 5 operator item(s); clean-up found 7 strays, re-sorted 1; picks under another phone 8 of 24 while a free one was there; covered skips 6 of 31 hovers, fallback rounds 0 | scenario-heap_covered@prescan@t62a1eda-3300@hs-canada-1-102.log |
| heap_covered@triggered@t62a1eda-3300@hs-canada-1 | 103 | 20 | 19/20 | 24 | 0 | 0 | 0 | 0 | 0 | 2 | 13.6 | 12.8 | other 1; skipped (covered) 1; skipped (not seen) 1; left 1; lone phone in reject 1; loop reports 2 operator item(s); clean-up found 7 strays, re-sorted 3; picks under another phone 17 of 37 while a free one was there; covered skips 14 of 44 hovers, fallback rounds 0 | scenario-heap_covered@triggered@t62a1eda-3300@hs-canada-1-103.log |
| heap_covered@prescan@t62a1eda-3300@hs-canada-1 | 103 | 20 | 20/21 | 23 | 1 | 0 | 0 | 0 | 0 | 6 | 13.9 | 16.2 | other 1; skipped (covered) 1; skipped (not seen) 1; left 1; lone phone in reject 4; loop reports 1 operator item(s); clean-up found 5 strays, re-sorted 2; picks under another phone 16 of 39 while a free one was there; covered skips 12 of 44 hovers, fallback rounds 0 | scenario-heap_covered@prescan@t62a1eda-3300@hs-canada-1-103.log |
| high40@off@t62a1eda-3300@hs-canada-1 | 101 | 40 | 33/41 | 56 | 1 | 0 | 1 | 6 | 8 | 11 | 13.2 | 22.0 | other 8; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; strays 8; lone phone in reject 2; loop reports 7 operator item(s); clean-up found 11 strays, re-sorted 1; picks under another phone 39 of 86 while a free one was there; covered skips 40 of 97 hovers, fallback rounds 0 | scenario-high40@off@t62a1eda-3300@hs-canada-1-101.log |
| high40@check1@t62a1eda-3300@hs-canada-1 | 100 | 40 | 37/45 | 17 | 3 | 0 | 0 | 0 | 0 | 12 | 13.4 | 17.1 | other 8; skipped (covered) 1; skipped (not seen) 1; left 4; lone phone in reject 5; loop reports 7 operator item(s); clean-up found 13 strays, re-sorted 3; picks under another phone 20 of 53 while a free one was there; covered skips 11 of 62 hovers, fallback rounds 0 | scenario-high40@check1@t62a1eda-3300@hs-canada-1-100.log |
| high40@check2@t62a1eda-3300@hs-canada-1 | 100 | 40 | 34/41 | 35 | 3 | 0 | 0 | 1 | 1 | 9 | 13.7 | 18.8 | other 7; skipped (covered) 1; skipped (not seen) 1; strays 1; left 4; lone phone in reject 1; loop reports 7 operator item(s); clean-up found 10 strays, re-sorted 2; picks under another phone 31 of 70 while a free one was there; covered skips 27 of 76 hovers, fallback rounds 0 | scenario-high40@check2@t62a1eda-3300@hs-canada-1-100.log |
| high40@off@t62a1eda-3300@hs-canada-1 | 102 | 40 | 35/43 | 39 | 0 | 0 | 0 | 2 | 3 | 11 | 13.6 | 20.7 | approach 1; other 7; skipped (covered) 1; skipped (not seen) 1; strays 3; left 4; lone phone in reject 4; loop reports 6 operator item(s); clean-up found 14 strays, re-sorted 3; picks under another phone 21 of 68 while a free one was there; covered skips 26 of 82 hovers, fallback rounds 0 | scenario-high40@off@t62a1eda-3300@hs-canada-1-102.log |
| high40@off@t62a1eda-3300@hs-canada-1 | 103 | 40 | 17/25 | 88 | 1 | 0 | 0 | 0 | 0 | 24 | 14.6 | 25.9 | other 8; skipped (covered) 1; skipped (not seen) 1; left 21; lone phone in reject 2; loop reports 22 operator item(s); clean-up found 27 strays, re-sorted 3; picks under another phone 52 of 86 while a free one was there; covered skips 58 of 113 hovers, fallback rounds 0 | scenario-high40@off@t62a1eda-3300@hs-canada-1-103.log |
| heap_covered@off@t62a1eda-3300@hs-canada-1 | 101 | 20 | 18/20 | 20 | 1 | 0 | 1 | 0 | 0 | 2 | 14.4 | 10.1 | other 1; set-down 1; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; lone phone in reject 1; loop reports 2 operator item(s); clean-up found 4 strays, re-sorted 4; picks under another phone 13 of 36 while a free one was there; covered skips 12 of 40 hovers, fallback rounds 0 | scenario-heap_covered@off@t62a1eda-3300@hs-canada-1-101.log |
| heap_covered@off@t62a1eda-3300@hs-canada-1 | 102 | 20 | 16/23 | 11 | 1 | 0 | 0 | 2 | 2 | 5 | 13.2 | 8.9 | grip 1; other 6; skipped (covered) 1; skipped (not seen) 1; strays 2; left 2; loop reports 5 operator item(s); clean-up found 12 strays, re-sorted 6; picks under another phone 11 of 22 while a free one was there; covered skips 5 of 34 hovers, fallback rounds 0 | scenario-heap_covered@off@t62a1eda-3300@hs-canada-1-102.log |
| heap_covered@off@t62a1eda-3300@hs-canada-1 | 103 | 20 | 19/23 | 14 | 1 | 0 | 1 | 0 | 0 | 3 | 13.7 | 9.7 | other 4; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; lone phone in reject 2; loop reports 3 operator item(s); clean-up found 5 strays, re-sorted 1; picks under another phone 11 of 32 while a free one was there; covered skips 11 of 37 hovers, fallback rounds 0 | scenario-heap_covered@off@t62a1eda-3300@hs-canada-1-103.log |
| backs_up@post1b63eb5-101@hs-canada-1 | 101 | 10 | 12/14 | 2 | 0 | 0 | 0 | 0 | 0 | 1 | 11.2 | 4.6 | other 2; skipped (covered) 1; lone phone in reject 1; clean-up found 3 strays, re-sorted 2; picks under another phone 1 of 13 while a free one was there; covered skips 2 of 16 hovers, fallback rounds 0 | scenario-backs_up@post1b63eb5-101@hs-canada-1-101.log |
| calib_off@post1b63eb5-101@hs-canada-1 | 101 | 10 | 10/11 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 13.7 | 3.6 | other 1; skipped (covered) 1; picks under another phone 3 of 13 while a free one was there; covered skips 2 of 13 hovers, fallback rounds 0 | scenario-calib_off@post1b63eb5-101@hs-canada-1-101.log |
| clutter@post1b63eb5-101@hs-canada-1 | 101 | 10 | 13/13 | 9 | 0 | 3 | 0 | 0 | 0 | 4 | 11.8 | 5.3 | skipped (covered) 1; skipped (not seen) 1; left 3; non-phone objects moved 1; gripped 3 non-phone object(s); loop reports 2 operator item(s); clean-up found 9 strays, re-sorted 5; picks under another phone 2 of 11 while a free one was there; covered skips 7 of 22 hovers, fallback rounds 0 | scenario-clutter@post1b63eb5-101@hs-canada-1-101.log |
| controller_error@post1b63eb5-101@hs-canada-1 | 101 | 6 | 1/3 | 1 | 0 | 0 | 0 | 1 | 1 | 5 | 10.6 | 0.9 | controller error 1; other 1; skipped (covered) 1; strays 1; left 4; loop stopped on controller error 31; covered skips 1 of 4 hovers, fallback rounds 0 | scenario-controller_error@post1b63eb5-101@hs-canada-1-101.log |
| dark_backs@post1b63eb5-101@hs-canada-1 | 101 | 8 | 8/9 | 3 | 8 | 0 | 0 | 0 | 0 | 8 | 15.2 | 3.3 | other 1; skipped (covered) 1; skipped (not seen) 1; covered skips 1 of 12 hovers, fallback rounds 0 | scenario-dark_backs@post1b63eb5-101@hs-canada-1-101.log |
| dim@post1b63eb5-101@hs-canada-1 | 101 | 10 | 11/13 | 3 | 0 | 0 | 0 | 1 | 1 | 2 | 12.9 | 4.7 | other 2; skipped (covered) 1; skipped (not seen) 1; strays 1; lone phone in reject 1; loop reports 1 operator item(s); clean-up found 4 strays, re-sorted 2; picks under another phone 1 of 12 while a free one was there; covered skips 1 of 16 hovers, fallback rounds 0 | scenario-dim@post1b63eb5-101@hs-canada-1-101.log |
| drop_30@post1b63eb5-101@hs-canada-1 | 101 | 10 | 7/20 | 4 | 1 | 0 | 2 | 0 | 0 | 3 | 13.0 | 6.4 | other 13; skipped (covered) 1; skipped (not seen) 1; wrong pad 2; lone phone in reject 2; drops injected 11; loop reports 5 operator item(s); clean-up found 7 strays, re-sorted 0; picks under another phone 4 of 17 while a free one was there; covered skips 3 of 24 hovers, fallback rounds 0 | scenario-drop_30@post1b63eb5-101@hs-canada-1-101.log |
| dumped_spill@post1b63eb5-101@hs-canada-1 | 101 | 40 | 32/39 | 9 | 0 | 0 | 0 | 2 | 2 | 11 | 13.2 | 14.2 | other 7; skipped (covered) 1; skipped (not seen) 1; strays 2; left 5; lone phone in reject 4; loop reports 6 operator item(s); clean-up found 10 strays, re-sorted 1; picks under another phone 6 of 42 while a free one was there; covered skips 5 of 48 hovers, fallback rounds 0 | scenario-dumped_spill@post1b63eb5-101@hs-canada-1-101.log |
| extreme_yaw@post1b63eb5-101@hs-canada-1 | 101 | 9 | 9/10 | 4 | 0 | 0 | 0 | 0 | 0 | 1 | 12.9 | 4.1 | other 1; skipped (not seen) 1; lone phone in reject 1; loop reports 1 operator item(s); clean-up found 4 strays, re-sorted 2 | scenario-extreme_yaw@post1b63eb5-101@hs-canada-1-101.log |
| glare@post1b63eb5-101@hs-canada-1 | 101 | 10 | 10/11 | 6 | 4 | 0 | 0 | 0 | 0 | 4 | 14.7 | 5.0 | other 1; skipped (covered) 1; skipped (not seen) 1; clean-up found 6 strays, re-sorted 2; picks under another phone 1 of 11 while a free one was there; covered skips 2 of 17 hovers, fallback rounds 0 | scenario-glare@post1b63eb5-101@hs-canada-1-101.log |
| glare_hard@post1b63eb5-101@hs-canada-1 | 101 | 10 | 8/12 | 5 | 0 | 0 | 0 | 0 | 0 | 1 | 14.6 | 4.6 | other 4; skipped (covered) 1; skipped (not seen) 1; left 1; loop reports 6 operator item(s); clean-up found 11 strays, re-sorted 4; picks under another phone 1 of 6 while a free one was there; covered skips 1 of 17 hovers, fallback rounds 0 | scenario-glare_hard@post1b63eb5-101@hs-canada-1-101.log |
| heap_covered@post1b63eb5-101@hs-canada-1 | 101 | 20 | 19/23 | 10 | 0 | 0 | 0 | 1 | 1 | 4 | 14.2 | 8.7 | other 4; skipped (covered) 1; skipped (not seen) 1; strays 1; lone phone in reject 3; loop reports 1 operator item(s); clean-up found 3 strays, re-sorted 0; picks under another phone 5 of 30 while a free one was there; covered skips 7 of 33 hovers, fallback rounds 0 | scenario-heap_covered@post1b63eb5-101@hs-canada-1-101.log |
| noise_x2@post1b63eb5-101@hs-canada-1 | 101 | 10 | 10/15 | 2 | 0 | 0 | 0 | 0 | 0 | 0 | 13.9 | 4.4 | other 5; skipped (not seen) 1 | scenario-noise_x2@post1b63eb5-101@hs-canada-1-101.log |
| noise_x4@post1b63eb5-101@hs-canada-1 | 101 | 10 | 10/12 | 11 | 0 | 0 | 0 | 0 | 0 | 0 | 13.5 | 5.3 | other 2; skipped (covered) 1; skipped (not seen) 1; clean-up found 9 strays, re-sorted 2; picks under another phone 3 of 14 while a free one was there; covered skips 2 of 23 hovers, fallback rounds 0 | scenario-noise_x4@post1b63eb5-101@hs-canada-1-101.log |
| off_camera@post1b63eb5-101@hs-canada-1 | 101 | 8 | 7/9 | 4 | 0 | 0 | 0 | 0 | 0 | 3 | 12.3 | 3.4 | other 2; skipped (covered) 1; skipped (not seen) 1; left 1; lone phone in reject 2; loop reports 1 operator item(s); clean-up found 6 strays, re-sorted 1; covered skips 1 of 13 hovers, fallback rounds 0 | scenario-off_camera@post1b63eb5-101@hs-canada-1-101.log |
| on_edge@post1b63eb5-101@hs-canada-1 | 101 | 12 | 13/15 | 9 | 1 | 0 | 0 | 1 | 1 | 3 | 13.5 | 6.1 | other 2; skipped (covered) 1; skipped (not seen) 1; strays 1; lone phone in reject 1; loop reports 2 operator item(s); clean-up found 5 strays, re-sorted 1; picks under another phone 7 of 19 while a free one was there; covered skips 5 of 24 hovers, fallback rounds 0 | scenario-on_edge@post1b63eb5-101@hs-canada-1-101.log |
| on_end@post1b63eb5-101@hs-canada-1 | 101 | 10 | 9/9 | 1 | 0 | 0 | 0 | 0 | 0 | 3 | 12.9 | 2.8 | skipped (covered) 1; left 1; lone phone in reject 2; picks under another phone 4 of 10 while a free one was there; covered skips 1 of 10 hovers, fallback rounds 0 | scenario-on_end@post1b63eb5-101@hs-canada-1-101.log |
| pads_full@post1b63eb5-101@hs-canada-1 | 101 | 24 | 24/24 | 24 | 1 | 0 | 0 | 0 | 0 | 1 | 13.7 | 11.1 | skipped (covered) 1; skipped (not seen) 1; picks under another phone 19 of 48 while a free one was there; covered skips 20 of 48 hovers, fallback rounds 0 | scenario-pads_full@post1b63eb5-101@hs-canada-1-101.log |
| pads_preloaded@post1b63eb5-101@hs-canada-1 | 101 | 10 | 9/11 | 3 | 0 | 0 | 0 | 1 | 1 | 2 | 12.5 | 4.1 | other 2; skipped (covered) 1; skipped (not seen) 1; strays 1; lone phone in reject 1; loop reports 1 operator item(s); clean-up found 5 strays, re-sorted 2; covered skips 2 of 14 hovers, fallback rounds 0 | scenario-pads_preloaded@post1b63eb5-101@hs-canada-1-101.log |
| reach_edge@post1b63eb5-101@hs-canada-1 | 101 | 13 | 5/31 | 0 | 0 | 0 | 0 | 0 | 0 | 7 | 11.2 | 3.5 | other 26; left 5; lone phone in reject 2; loop reports 10 operator item(s); clean-up found 10 strays, re-sorted 0 | scenario-reach_edge@post1b63eb5-101@hs-canada-1-101.log |
| screens_up@post1b63eb5-101@hs-canada-1 | 101 | 10 | 12/14 | 4 | 0 | 0 | 0 | 0 | 0 | 2 | 13.4 | 5.8 | other 2; skipped (covered) 1; skipped (not seen) 1; lone phone in reject 2; clean-up found 4 strays, re-sorted 2; picks under another phone 2 of 14 while a free one was there; covered skips 2 of 18 hovers, fallback rounds 0 | scenario-screens_up@post1b63eb5-101@hs-canada-1-101.log |
| stuck_stack@post1b63eb5-101@hs-canada-1 | 101 | 8 | 7/9 | 3 | 0 | 2 | 0 | 0 | 0 | 1 | 12.5 | 3.1 | other 2; skipped (covered) 1; skipped (not seen) 1; lone phone in reject 1; clean-up found 1 strays, re-sorted 0; covered skips 1 of 12 hovers, fallback rounds 0 | scenario-stuck_stack@post1b63eb5-101@hs-canada-1-101.log |
| stuck_pair@post1b63eb5-101@hs-canada-1 | 101 | 8 | 5/8 | 0 | 0 | 4 | 0 | 1 | 1 | 1 | 13.0 | 3.2 | other 3; strays 1; loop reports 1 operator item(s); clean-up found 3 strays, re-sorted 1 | scenario-stuck_pair@post1b63eb5-101@hs-canada-1-101.log |
| thin@post1b63eb5-101@hs-canada-1 | 101 | 10 | 7/9 | 7 | 0 | 0 | 0 | 1 | 1 | 3 | 12.9 | 4.4 | other 2; skipped (not seen) 1; strays 1; left 2; loop reports 3 operator item(s); clean-up found 5 strays, re-sorted 0 | scenario-thin@post1b63eb5-101@hs-canada-1-101.log |
| suction_leak@post1b63eb5-101@hs-canada-1 | 101 | 10 | 10/16 | 4 | 0 | 0 | 0 | 2 | 2 | 2 | 13.1 | 5.9 | grip 2; other 4; skipped (covered) 1; skipped (not seen) 1; strays 2; seal leaks injected 7; loop reports 2 operator item(s); clean-up found 5 strays, re-sorted 3; covered skips 2 of 20 hovers, fallback rounds 0 | scenario-suction_leak@post1b63eb5-101@hs-canada-1-101.log |
| two_piles@post1b63eb5-101@hs-canada-1 | 101 | 12 | 12/14 | 6 | 0 | 0 | 0 | 0 | 0 | 2 | 14.0 | 4.9 | other 2; skipped (covered) 1; skipped (not seen) 1; lone phone in reject 2; picks under another phone 6 of 20 while a free one was there; covered skips 4 of 20 hovers, fallback rounds 0 | scenario-two_piles@post1b63eb5-101@hs-canada-1-101.log |
| tight_stack@post1b63eb5-101@hs-canada-1 | 101 | 12 | 11/11 | 17 | 1 | 0 | 0 | 0 | 0 | 3 | 14.3 | 6.4 | skipped (covered) 1; skipped (not seen) 1; left 1; lone phone in reject 1; loop reports 3 operator item(s); clean-up found 6 strays, re-sorted 2; picks under another phone 12 of 22 while a free one was there; covered skips 5 of 28 hovers, fallback rounds 0 | scenario-tight_stack@post1b63eb5-101@hs-canada-1-101.log |
| wrong_on_pad@post1b63eb5-101@hs-canada-1 | 101 | 10 | 10/11 | 3 | 0 | 0 | 0 | 1 | 1 | 1 | 12.6 | 4.1 | other 1; skipped (covered) 1; strays 1; loop reports 1 operator item(s); clean-up found 3 strays, re-sorted 2; covered skips 3 of 14 hovers, fallback rounds 0 | scenario-wrong_on_pad@post1b63eb5-101@hs-canada-1-101.log |
| under_station@post1b63eb5-101@hs-canada-1 | 101 | 8 | 6/7 | 3 | 0 | 0 | 0 | 1 | 1 | 3 | 13.0 | 2.5 | other 1; skipped (covered) 1; strays 1; left 1; lone phone in reject 1; loop reports 1 operator item(s); clean-up found 1 strays, re-sorted 0; covered skips 3 of 10 hovers, fallback rounds 0 | scenario-under_station@post1b63eb5-101@hs-canada-1-101.log |
| sixty_cap8@post1b63eb5-101@hs-canada-1 | 101 | 60 | 32/35 | 43 | 1 | 0 | 0 | 1 | 2 | 32 | 13.4 | 23.2 | failed 3; skipped 1; strays 2; left 24; lone phone in reject 5; CUT SHORT (wall budget 1380 s used); picks under another phone 30 of 81 while a free one was there | scenario-sixty_cap8@post1b63eb5-101@hs-canada-1-101.log |
| sixty@post1b63eb5-101@hs-canada-1 | 101 | 60 | 26/28 | 55 | 1 | 0 | 0 | 1 | 1 | 39 | 13.8 | 23.0 | failed 2; skipped 1; strays 1; left 33; lone phone in reject 4; CUT SHORT (wall budget 1380 s used); picks under another phone 30 of 84 while a free one was there | scenario-sixty@post1b63eb5-101@hs-canada-1-101.log |
| high40@old@t1b63eb5-3300@hs-canada-1 | 101 | 40 | 37/44 | 16 | 0 | 0 | 1 | 2 | 2 | 5 | 13.3 | 17.7 | other 7; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; strays 2; lone phone in reject 3; loop reports 3 operator item(s); clean-up found 6 strays, re-sorted 1; picks under another phone 16 of 54 while a free one was there; covered skips 6 of 60 hovers, fallback rounds 0 | scenario-high40@old@t1b63eb5-3300@hs-canada-1-101.log |
| high40@topness@t1b63eb5-3300@hs-canada-1 | 101 | 40 | 32/44 | 26 | 0 | 0 | 1 | 4 | 4 | 11 | 13.0 | 19.2 | other 11; set-down 1; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; strays 4; lone phone in reject 7; loop reports 4 operator item(s); clean-up found 9 strays, re-sorted 0; picks under another phone 24 of 61 while a free one was there; covered skips 17 of 70 hovers, fallback rounds 0 | scenario-high40@topness@t1b63eb5-3300@hs-canada-1-101.log |
| high40@old@t1b63eb5-3300@hs-canada-1 | 102 | 40 | 36/44 | 34 | 0 | 0 | 0 | 3 | 3 | 7 | 13.6 | 20.3 | other 8; skipped (covered) 1; skipped (not seen) 1; strays 3; left 1; lone phone in reject 3; loop reports 3 operator item(s); clean-up found 11 strays, re-sorted 3; picks under another phone 23 of 67 while a free one was there; covered skips 22 of 78 hovers, fallback rounds 0 | scenario-high40@old@t1b63eb5-3300@hs-canada-1-102.log |
| high40@topness@t1b63eb5-3300@hs-canada-1 | 102 | 40 | 34/43 | 43 | 0 | 0 | 0 | 4 | 4 | 9 | 13.6 | 21.2 | other 8; set-down 1; skipped (covered) 1; skipped (not seen) 1; strays 4; left 1; lone phone in reject 4; loop reports 5 operator item(s); clean-up found 13 strays, re-sorted 5; picks under another phone 29 of 73 while a free one was there; covered skips 22 of 86 hovers, fallback rounds 0 | scenario-high40@topness@t1b63eb5-3300@hs-canada-1-102.log |
| high40@old@t1b63eb5-3300@hs-canada-1 | 103 | 40 | 32/48 | 62 | 0 | 0 | 0 | 2 | 2 | 8 | 13.6 | 27.6 | grip 1; other 13; set-down 2; skipped (covered) 1; skipped (not seen) 1; strays 2; lone phone in reject 6; loop reports 12 operator item(s); clean-up found 26 strays, re-sorted 10; picks under another phone 46 of 85 while a free one was there; covered skips 38 of 110 hovers, fallback rounds 0 | scenario-high40@old@t1b63eb5-3300@hs-canada-1-103.log |
| high40@topness@t1b63eb5-3300@hs-canada-1 | 103 | 40 | 25/41 | 72 | 5 | 0 | 0 | 3 | 3 | 21 | 14.0 | 27.2 | approach 1; grip 1; other 14; skipped (covered) 1; skipped (not seen) 1; strays 3; left 9; lone phone in reject 4; loop reports 17 operator item(s); clean-up found 27 strays, re-sorted 8; picks under another phone 60 of 86 while a free one was there; covered skips 43 of 113 hovers, fallback rounds 0 | scenario-high40@topness@t1b63eb5-3300@hs-canada-1-103.log |
| heap_covered@old@t1b63eb5-3300@hs-canada-1 | 101 | 20 | 15/23 | 33 | 1 | 0 | 0 | 0 | 0 | 6 | 14.9 | 12.8 | approach 4; other 4; skipped (covered) 1; skipped (not seen) 1; left 3; lone phone in reject 2; loop reports 4 operator item(s); clean-up found 10 strays, re-sorted 3; picks under another phone 21 of 46 while a free one was there; covered skips 28 of 56 hovers, fallback rounds 0 | scenario-heap_covered@old@t1b63eb5-3300@hs-canada-1-101.log |
| heap_covered@topness@t1b63eb5-3300@hs-canada-1 | 101 | 20 | 19/23 | 10 | 0 | 0 | 0 | 1 | 1 | 4 | 14.2 | 8.5 | other 4; skipped (covered) 1; skipped (not seen) 1; strays 1; lone phone in reject 3; loop reports 1 operator item(s); clean-up found 3 strays, re-sorted 0; picks under another phone 5 of 30 while a free one was there; covered skips 7 of 33 hovers, fallback rounds 0 | scenario-heap_covered@topness@t1b63eb5-3300@hs-canada-1-101.log |
| heap_covered@old@t1b63eb5-3300@hs-canada-1 | 102 | 20 | 19/20 | 13 | 1 | 0 | 1 | 0 | 0 | 2 | 13.2 | 7.7 | other 1; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; lone phone in reject 1; picks under another phone 5 of 33 while a free one was there; covered skips 11 of 33 hovers, fallback rounds 0 | scenario-heap_covered@old@t1b63eb5-3300@hs-canada-1-102.log |
| heap_covered@topness@t1b63eb5-3300@hs-canada-1 | 102 | 20 | 20/24 | 3 | 3 | 0 | 0 | 1 | 1 | 5 | 13.3 | 8.1 | other 4; skipped (covered) 1; skipped (not seen) 1; strays 1; lone phone in reject 1; loop reports 1 operator item(s); clean-up found 7 strays, re-sorted 5; picks under another phone 5 of 20 while a free one was there; covered skips 1 of 27 hovers, fallback rounds 0 | scenario-heap_covered@topness@t1b63eb5-3300@hs-canada-1-102.log |
| heap_covered@old@t1b63eb5-3300@hs-canada-1 | 103 | 20 | 20/20 | 26 | 0 | 0 | 0 | 0 | 0 | 1 | 14.4 | 10.2 | skipped (covered) 1; skipped (not seen) 1; lone phone in reject 1; picks under another phone 18 of 46 while a free one was there; covered skips 20 of 46 hovers, fallback rounds 0 | scenario-heap_covered@old@t1b63eb5-3300@hs-canada-1-103.log |
| heap_covered@topness@t1b63eb5-3300@hs-canada-1 | 103 | 20 | 20/22 | 37 | 2 | 0 | 0 | 0 | 0 | 3 | 14.0 | 12.9 | grip 2; skipped (covered) 1; skipped (not seen) 1; lone phone in reject 1; loop reports 2 operator item(s); clean-up found 14 strays, re-sorted 10; picks under another phone 29 of 45 while a free one was there; covered skips 21 of 59 hovers, fallback rounds 0 | scenario-heap_covered@topness@t1b63eb5-3300@hs-canada-1-103.log |
| high40@off-rep@tf2c7913-3300@hs-canada-1 | 103 | 40 | 39/44 | 23 | 4 | 0 | 2 | 2 | 6 | 13.1 | 17.9 | approach 1; other 3; set-down 1; skipped (covered) 1; strays 2; loop reports 1 operator item(s); picks under another phone 21 of 67 while a free one was there; covered skips 23 of 67 hovers, fallback rounds 0 | scenario-high40@off-rep@tf2c7913-3300@hs-canada-1-103.log |
| high40@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 40 | 33/43 | 42 | 2 | 0 | 3 | 2 | 2 | 10 | 13.3 | 19.8 | approach 1; other 9; skipped (covered) 1; skipped (not seen) 1; wrong pad 3; strays 2; left 1; lone phone in reject 5; loop reports 7 operator item(s); clean-up found 12 strays, re-sorted 2; picks under another phone 27 of 73 while a free one was there; covered skips 28 of 85 hovers, fallback rounds 0 | scenario-high40@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| high40@d455-1.2m@t69778c2-3300@hs-canada-1 | 102 | 40 | 37/46 | 46 | 0 | 0 | 0 | 0 | 0 | 6 | 13.3 | 21.9 | other 9; skipped (covered) 1; skipped (not seen) 1; lone phone in reject 6; loop reports 4 operator item(s); clean-up found 10 strays, re-sorted 2; picks under another phone 27 of 82 while a free one was there; covered skips 33 of 92 hovers, fallback rounds 0 | scenario-high40@d455-1.2m@t69778c2-3300@hs-canada-1-102.log |
| high40@d455-1.2m@t69778c2-3300@hs-canada-1 | 103 | 40 | 33/47 | 28 | 3 | 0 | 0 | 5 | 5 | 12 | 13.7 | 19.5 | grip 1; other 13; skipped (covered) 1; skipped (not seen) 1; strays 5; left 1; lone phone in reject 3; loop reports 6 operator item(s); clean-up found 11 strays, re-sorted 1; picks under another phone 16 of 64 while a free one was there; covered skips 21 of 75 hovers, fallback rounds 0 | scenario-high40@d455-1.2m@t69778c2-3300@hs-canada-1-103.log |
| heap_covered@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 20 | 18/24 | 14 | 2 | 0 | 0 | 2 | 2 | 6 | 13.7 | 9.9 | approach 1; other 5; skipped (covered) 1; skipped (not seen) 1; strays 2; lone phone in reject 2; loop reports 4 operator item(s); clean-up found 10 strays, re-sorted 4; picks under another phone 8 of 28 while a free one was there; covered skips 6 of 38 hovers, fallback rounds 0 | scenario-heap_covered@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| heap_covered@d455-1.2m@t69778c2-3300@hs-canada-1 | 102 | 20 | 19/21 | 11 | 1 | 0 | 0 | 0 | 0 | 3 | 13.4 | 8.2 | other 2; skipped (covered) 1; skipped (not seen) 1; lone phone in reject 2; loop reports 1 operator item(s); clean-up found 2 strays, re-sorted 0; picks under another phone 2 of 30 while a free one was there; covered skips 5 of 32 hovers, fallback rounds 0 | scenario-heap_covered@d455-1.2m@t69778c2-3300@hs-canada-1-102.log |
| heap_covered@d455-1.2m@t69778c2-3300@hs-canada-1 | 103 | 20 | 20/21 | 15 | 0 | 0 | 0 | 0 | 0 | 3 | 13.8 | 8.4 | other 1; skipped (covered) 1; skipped (not seen) 1; lone phone in reject 3; clean-up found 1 strays, re-sorted 0; picks under another phone 17 of 35 while a free one was there; covered skips 14 of 36 hovers, fallback rounds 0 | scenario-heap_covered@d455-1.2m@t69778c2-3300@hs-canada-1-103.log |
| backs_up@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 10 | 11/14 | 2 | 0 | 0 | 0 | 0 | 0 | 2 | 11.2 | 4.5 | other 3; skipped (covered) 1; skipped (not seen) 1; lone phone in reject 2; clean-up found 3 strays, re-sorted 2; picks under another phone 1 of 13 while a free one was there; covered skips 1 of 16 hovers, fallback rounds 0 | scenario-backs_up@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| calib_off@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 10 | 10/13 | 2 | 0 | 0 | 0 | 1 | 1 | 2 | 13.4 | 4.8 | other 3; skipped (covered) 1; skipped (not seen) 1; strays 1; lone phone in reject 1; loop reports 1 operator item(s); clean-up found 2 strays, re-sorted 0; picks under another phone 2 of 13 while a free one was there; covered skips 1 of 15 hovers, fallback rounds 0 | scenario-calib_off@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| clutter@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 10 | 7/11 | 17 | 0 | 1 | 0 | 1 | 1 | 6 | 13.2 | 6.1 | approach 1; other 3; skipped (covered) 1; skipped (not seen) 1; strays 1; left 3; lone phone in reject 1; non-phone objects moved 1; gripped 1 non-phone object(s); loop reports 5 operator item(s); clean-up found 8 strays, re-sorted 0; picks under another phone 1 of 17 while a free one was there; covered skips 9 of 28 hovers, fallback rounds 0 | scenario-clutter@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| controller_error@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 6 | 2/3 | 1 | 1 | 0 | 0 | 0 | 0 | 5 | 14.6 | 1.0 | controller error 1; skipped (covered) 1; left 4; loop stopped on controller error 31; covered skips 1 of 4 hovers, fallback rounds 0 | scenario-controller_error@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| dark_backs@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 8 | 9/10 | 2 | 8 | 0 | 0 | 0 | 0 | 8 | 14.7 | 4.0 | other 1; skipped (not seen) 1; clean-up found 3 strays, re-sorted 3 | scenario-dark_backs@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| dim@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 10 | 12/14 | 3 | 0 | 0 | 0 | 0 | 0 | 1 | 12.7 | 4.9 | other 2; skipped (not seen) 1; lone phone in reject 1; clean-up found 5 strays, re-sorted 3 | scenario-dim@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| drop_30@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 10 | 5/13 | 4 | 1 | 0 | 1 | 0 | 0 | 3 | 13.6 | 5.1 | other 8; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; left 2; drops injected 8; loop reports 5 operator item(s); clean-up found 10 strays, re-sorted 4; picks under another phone 1 of 7 while a free one was there; covered skips 2 of 17 hovers, fallback rounds 0 | scenario-drop_30@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| dumped_spill@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 40 | 33/42 | 7 | 0 | 0 | 0 | 1 | 1 | 11 | 13.3 | 15.3 | other 9; skipped (covered) 1; skipped (not seen) 1; strays 1; left 5; lone phone in reject 5; loop reports 5 operator item(s); clean-up found 12 strays, re-sorted 2; picks under another phone 4 of 41 while a free one was there; covered skips 2 of 49 hovers, fallback rounds 0 | scenario-dumped_spill@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| extreme_yaw@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 9 | 11/11 | 4 | 0 | 0 | 0 | 0 | 0 | 1 | 12.5 | 4.3 | skipped (not seen) 1; lone phone in reject 1; loop reports 1 operator item(s); clean-up found 5 strays, re-sorted 3 | scenario-extreme_yaw@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| glare@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 10 | 10/11 | 3 | 4 | 0 | 0 | 0 | 0 | 4 | 14.3 | 4.0 | other 1; skipped (not seen) 1 | scenario-glare@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| glare_hard@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 10 | 12/14 | 0 | 0 | 0 | 0 | 0 | 0 | 1 | 14.1 | 4.7 | other 2; lone phone in reject 1; loop reports 2 operator item(s); clean-up found 5 strays, re-sorted 2 | scenario-glare_hard@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| noise_x4@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 10 | 10/10 | 4 | 1 | 0 | 0 | 0 | 0 | 2 | 13.2 | 3.5 | skipped (covered) 1; skipped (not seen) 1; lone phone in reject 1; picks under another phone 1 of 14 while a free one was there; covered skips 2 of 14 hovers, fallback rounds 0 | scenario-noise_x4@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| noise_x2@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 10 | 12/13 | 7 | 0 | 0 | 0 | 0 | 0 | 1 | 12.4 | 5.0 | other 1; skipped (covered) 1; skipped (not seen) 1; lone phone in reject 1; clean-up found 8 strays, re-sorted 3; picks under another phone 1 of 12 while a free one was there; covered skips 1 of 20 hovers, fallback rounds 0 | scenario-noise_x2@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| on_edge@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 12 | 11/12 | 11 | 0 | 0 | 1 | 1 | 1 | 1 | 14.3 | 5.7 | other 1; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; strays 1; loop reports 2 operator item(s); clean-up found 5 strays, re-sorted 3; picks under another phone 9 of 18 while a free one was there; covered skips 7 of 23 hovers, fallback rounds 0 | scenario-on_edge@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| off_camera@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 8 | 7/9 | 2 | 0 | 0 | 1 | 0 | 0 | 2 | 12.4 | 3.4 | other 2; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; lone phone in reject 2; loop reports 1 operator item(s); clean-up found 4 strays, re-sorted 0; covered skips 1 of 11 hovers, fallback rounds 0 | scenario-off_camera@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| pads_full@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 24 | 21/21 | 24 | 2 | 0 | 0 | 0 | 0 | 6 | 14.0 | 10.4 | skipped (covered) 1; skipped (not seen) 1; left 3; lone phone in reject 1; loop reports 5 operator item(s); clean-up found 7 strays, re-sorted 2; picks under another phone 18 of 38 while a free one was there; covered skips 13 of 45 hovers, fallback rounds 0 | scenario-pads_full@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| on_end@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 10 | 9/9 | 2 | 0 | 0 | 0 | 0 | 0 | 2 | 13.6 | 2.9 | skipped (covered) 1; skipped (not seen) 1; left 1; lone phone in reject 1; picks under another phone 3 of 11 while a free one was there; covered skips 1 of 11 hovers, fallback rounds 0 | scenario-on_end@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| reach_edge@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 13 | 5/26 | 1 | 0 | 0 | 0 | 0 | 0 | 7 | 11.4 | 3.3 | other 21; skipped (not seen) 1; left 5; lone phone in reject 2; loop reports 11 operator item(s); clean-up found 11 strays, re-sorted 0 | scenario-reach_edge@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| pads_preloaded@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 10 | 9/12 | 5 | 0 | 0 | 0 | 1 | 1 | 3 | 12.3 | 4.8 | other 3; skipped (covered) 1; skipped (not seen) 1; strays 1; lone phone in reject 2; loop reports 1 operator item(s); clean-up found 6 strays, re-sorted 3; covered skips 1 of 17 hovers, fallback rounds 0 | scenario-pads_preloaded@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| stuck_stack@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 8 | 7/8 | 2 | 1 | 2 | 0 | 0 | 0 | 1 | 12.7 | 2.4 | approach 1; skipped (covered) 1; covered skips 2 of 10 hovers, fallback rounds 0 | scenario-stuck_stack@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| screens_up@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 10 | 11/12 | 4 | 0 | 0 | 0 | 0 | 0 | 0 | 14.3 | 4.9 | other 1; skipped (covered) 1; skipped (not seen) 1; clean-up found 2 strays, re-sorted 2; picks under another phone 3 of 14 while a free one was there; covered skips 2 of 16 hovers, fallback rounds 0 | scenario-screens_up@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| thin@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 10 | 8/8 | 9 | 0 | 0 | 0 | 0 | 0 | 2 | 13.7 | 4.3 | skipped (not seen) 1; left 2; loop reports 2 operator item(s); clean-up found 4 strays, re-sorted 1 | scenario-thin@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| stuck_pair@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 8 | 6/6 | 1 | 0 | 4 | 0 | 0 | 0 | 0 | 13.3 | 2.1 | skipped (covered) 1; covered skips 1 of 7 hovers, fallback rounds 0 | scenario-stuck_pair@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| two_piles@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 12 | 11/12 | 4 | 0 | 0 | 0 | 0 | 0 | 3 | 14.2 | 4.3 | other 1; skipped (covered) 1; skipped (not seen) 1; lone phone in reject 3; picks under another phone 3 of 16 while a free one was there; covered skips 2 of 16 hovers, fallback rounds 0 | scenario-two_piles@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| suction_leak@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 10 | 12/16 | 4 | 0 | 0 | 0 | 0 | 0 | 1 | 12.8 | 5.5 | grip 2; other 2; skipped (covered) 1; skipped (not seen) 1; lone phone in reject 1; seal leaks injected 7; clean-up found 4 strays, re-sorted 3; picks under another phone 2 of 16 while a free one was there; covered skips 2 of 20 hovers, fallback rounds 0 | scenario-suction_leak@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| wrong_on_pad@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 10 | 11/14 | 1 | 1 | 0 | 0 | 0 | 0 | 1 | 12.9 | 4.8 | other 3; skipped (not seen) 1; loop reports 1 operator item(s); clean-up found 5 strays, re-sorted 4 | scenario-wrong_on_pad@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| tight_stack@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 12 | 12/12 | 5 | 1 | 0 | 0 | 0 | 0 | 2 | 14.2 | 4.4 | skipped (covered) 1; skipped (not seen) 1; lone phone in reject 1; picks under another phone 7 of 17 while a free one was there; covered skips 3 of 17 hovers, fallback rounds 0 | scenario-tight_stack@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| sixty_cap8@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 60 | 54/70 | 67 | 9 | 0 | 1 | 4 | 5 | 20 | 13.3 | 41.1 | approach 1; other 14; set-down 1; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; strays 5; lone phone in reject 6; loop reports 15 operator item(s); clean-up found 22 strays, re-sorted 8; picks under another phone 44 of 117 while a free one was there; covered skips 54 of 137 hovers, fallback rounds 0 | scenario-sixty_cap8@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| under_station@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 8 | 7/9 | 5 | 0 | 0 | 0 | 0 | 0 | 2 | 13.0 | 4.1 | other 2; skipped (covered) 1; skipped (not seen) 1; left 1; lone phone in reject 1; clean-up found 3 strays, re-sorted 2; covered skips 1 of 14 hovers, fallback rounds 0 | scenario-under_station@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| sixty@d455-1.2m@t69778c2-3300@hs-canada-1 | 101 | 60 | 58/75 | 33 | 8 | 0 | 0 | 5 | 5 | 18 | 13.2 | 32.8 | approach 2; grip 1; other 14; skipped (covered) 1; skipped (not seen) 1; strays 5; lone phone in reject 5; loop reports 11 operator item(s); clean-up found 20 strays, re-sorted 9; picks under another phone 15 of 88 while a free one was there; covered skips 20 of 108 hovers, fallback rounds 0 | scenario-sixty@d455-1.2m@t69778c2-3300@hs-canada-1-101.log |
| high40@d455-1.2m@prescan-triggered@t69778c2-3300@hs-canada-1 | 101 | 40 | 41/46 | 30 | 3 | 0 | 0 | 0 | 0 | 8 | 13.2 | 23.9 | approach 1; other 4; skipped (covered) 1; skipped (not seen) 1; left 1; lone phone in reject 4; loop reports 2 operator item(s); clean-up found 11 strays, re-sorted 4; picks under another phone 23 of 65 while a free one was there; covered skips 14 of 76 hovers, fallback rounds 0 | scenario-high40@d455-1.2m@prescan-triggered@t69778c2-3300@hs-canada-1-101.log |
| high40@d455-1.2m@prescan-every@t69778c2-3300@hs-canada-1 | 101 | 40 | 33/44 | 25 | 0 | 0 | 3 | 2 | 2 | 7 | 13.1 | 26.5 | other 10; set-down 1; skipped (covered) 1; skipped (not seen) 1; wrong pad 3; strays 2; left 2; lone phone in reject 3; loop reports 9 operator item(s); clean-up found 13 strays, re-sorted 2; picks under another phone 19 of 56 while a free one was there; covered skips 16 of 69 hovers, fallback rounds 0 | scenario-high40@d455-1.2m@prescan-every@t69778c2-3300@hs-canada-1-101.log |
| high40@d455-1.2m@prescan-triggered@t69778c2-3300@hs-canada-1 | 102 | 40 | 36/52 | 35 | 0 | 0 | 0 | 7 | 7 | 12 | 13.6 | 28.1 | approach 1; grip 1; other 13; set-down 1; skipped (covered) 1; skipped (not seen) 1; strays 7; lone phone in reject 5; loop reports 10 operator item(s); clean-up found 16 strays, re-sorted 2; picks under another phone 29 of 71 while a free one was there; covered skips 20 of 87 hovers, fallback rounds 0 | scenario-high40@d455-1.2m@prescan-triggered@t69778c2-3300@hs-canada-1-102.log |
| high40@d455-1.2m@prescan-every@t69778c2-3300@hs-canada-1 | 102 | 40 | 36/51 | 37 | 1 | 0 | 3 | 5 | 5 | 8 | 13.9 | 36.1 | other 15; skipped (covered) 1; skipped (not seen) 1; wrong pad 3; strays 5; lone phone in reject 2; loop reports 10 operator item(s); clean-up found 15 strays, re-sorted 3; picks under another phone 24 of 73 while a free one was there; covered skips 27 of 88 hovers, fallback rounds 0 | scenario-high40@d455-1.2m@prescan-every@t69778c2-3300@hs-canada-1-102.log |
| high40@d455-1.2m@prescan-triggered@t69778c2-3300@hs-canada-1 | 103 | 40 | 31/50 | 41 | 1 | 0 | 1 | 7 | 7 | 14 | 14.2 | 31.5 | grip 1; other 18; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; strays 7; lone phone in reject 6; loop reports 12 operator item(s); clean-up found 14 strays, re-sorted 0; picks under another phone 38 of 77 while a free one was there; covered skips 28 of 91 hovers, fallback rounds 0 | scenario-high40@d455-1.2m@prescan-triggered@t69778c2-3300@hs-canada-1-103.log |
| high40@d455-1.2m@prescan-every@t69778c2-3300@hs-canada-1 | 103 | 40 | 37/49 | 49 | 2 | 0 | 3 | 2 | 2 | 10 | 13.7 | 38.9 | grip 1; other 11; skipped (covered) 1; skipped (not seen) 1; wrong pad 3; strays 2; lone phone in reject 6; loop reports 5 operator item(s); clean-up found 12 strays, re-sorted 4; picks under another phone 53 of 86 while a free one was there; covered skips 38 of 98 hovers, fallback rounds 0 | scenario-high40@d455-1.2m@prescan-every@t69778c2-3300@hs-canada-1-103.log |
| heap_covered@d455-1.2m@prescan-triggered@t69778c2-3300@hs-canada-1 | 101 | 20 | 18/26 | 14 | 1 | 0 | 0 | 0 | 0 | 2 | 14.5 | 13.4 | approach 1; other 7; skipped (covered) 1; skipped (not seen) 1; lone phone in reject 1; loop reports 4 operator item(s); clean-up found 6 strays, re-sorted 0; picks under another phone 14 of 34 while a free one was there; covered skips 10 of 40 hovers, fallback rounds 0 | scenario-heap_covered@d455-1.2m@prescan-triggered@t69778c2-3300@hs-canada-1-101.log |
| heap_covered@d455-1.2m@prescan-every@t69778c2-3300@hs-canada-1 | 101 | 20 | 13/20 | 37 | 1 | 0 | 0 | 1 | 1 | 7 | 15.0 | 19.3 | approach 2; other 5; skipped (covered) 1; skipped (not seen) 1; strays 1; left 4; lone phone in reject 1; loop reports 9 operator item(s); clean-up found 11 strays, re-sorted 2; picks under another phone 21 of 46 while a free one was there; covered skips 29 of 57 hovers, fallback rounds 0 | scenario-heap_covered@d455-1.2m@prescan-every@t69778c2-3300@hs-canada-1-101.log |
| heap_covered@d455-1.2m@prescan-triggered@t69778c2-3300@hs-canada-1 | 102 | 20 | 18/23 | 5 | 0 | 0 | 1 | 1 | 1 | 4 | 13.3 | 10.0 | other 5; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; strays 1; lone phone in reject 3; clean-up found 4 strays, re-sorted 0; picks under another phone 9 of 24 while a free one was there; covered skips 3 of 28 hovers, fallback rounds 0 | scenario-heap_covered@d455-1.2m@prescan-triggered@t69778c2-3300@hs-canada-1-102.log |
| heap_covered@d455-1.2m@prescan-every@t69778c2-3300@hs-canada-1 | 102 | 20 | 16/24 | 7 | 0 | 0 | 1 | 3 | 3 | 3 | 13.6 | 12.4 | other 8; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; strays 3; loop reports 4 operator item(s); clean-up found 5 strays, re-sorted 1; picks under another phone 7 of 26 while a free one was there; covered skips 5 of 31 hovers, fallback rounds 0 | scenario-heap_covered@d455-1.2m@prescan-every@t69778c2-3300@hs-canada-1-102.log |
| heap_covered@d455-1.2m@prescan-triggered@t69778c2-3300@hs-canada-1 | 103 | 20 | 16/17 | 22 | 0 | 0 | 0 | 0 | 0 | 6 | 14.5 | 11.8 | other 1; skipped (covered) 1; skipped (not seen) 1; left 4; lone phone in reject 2; loop reports 5 operator item(s); clean-up found 9 strays, re-sorted 3; picks under another phone 14 of 30 while a free one was there; covered skips 12 of 39 hovers, fallback rounds 0 | scenario-heap_covered@d455-1.2m@prescan-triggered@t69778c2-3300@hs-canada-1-103.log |
| heap_covered@d455-1.2m@prescan-every@t69778c2-3300@hs-canada-1 | 103 | 20 | 19/21 | 15 | 1 | 0 | 1 | 0 | 0 | 3 | 14.0 | 14.4 | other 2; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; lone phone in reject 2; clean-up found 0 strays, re-sorted 0; picks under another phone 11 of 36 while a free one was there; covered skips 6 of 36 hovers, fallback rounds 0 | scenario-heap_covered@d455-1.2m@prescan-every@t69778c2-3300@hs-canada-1-103.log |
| high40@spread-r1@t20c46bd-3300@hs-canada-1 | 101 | 40 | 33/42 | 39 | 1 | 0 | 1 | 3 | 3 | 10 | 13.5 | 20.6 | other 8; set-down 1; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; strays 3; lone phone in reject 6; loop reports 4 operator item(s); clean-up found 8 strays, re-sorted 1; picks under another phone 24 of 73 while a free one was there; covered skips 28 of 81 hovers, fallback rounds 0 | scenario-high40@spread-r1@t20c46bd-3300@hs-canada-1-101.log |
| high40@spread-r2@t20c46bd-3300@hs-canada-1 | 101 | 40 | 31/43 | 41 | 2 | 0 | 3 | 1 | 1 | 9 | 13.5 | 20.0 | approach 1; other 10; set-down 1; skipped (covered) 1; skipped (not seen) 1; wrong pad 3; strays 1; left 1; lone phone in reject 5; loop reports 7 operator item(s); clean-up found 10 strays, re-sorted 2; picks under another phone 27 of 74 while a free one was there; covered skips 27 of 84 hovers, fallback rounds 0 | scenario-high40@spread-r2@t20c46bd-3300@hs-canada-1-101.log |
| high40@spread-r3@t20c46bd-3300@hs-canada-1 | 101 | 40 | 30/37 | 43 | 0 | 0 | 3 | 2 | 3 | 10 | 13.3 | 19.9 | other 7; skipped (covered) 1; skipped (not seen) 1; wrong pad 3; strays 3; lone phone in reject 7; loop reports 7 operator item(s); clean-up found 13 strays, re-sorted 3; picks under another phone 21 of 68 while a free one was there; covered skips 33 of 80 hovers, fallback rounds 0 | scenario-high40@spread-r3@t20c46bd-3300@hs-canada-1-101.log |
| high40@spread-r1@t20c46bd-3300@hs-canada-1 | 102 | 40 | 36/43 | 54 | 2 | 0 | 0 | 2 | 2 | 6 | 14.5 | 24.1 | other 6; set-down 1; skipped (covered) 1; skipped (not seen) 1; strays 2; lone phone in reject 2; loop reports 4 operator item(s); clean-up found 11 strays, re-sorted 5; picks under another phone 45 of 86 while a free one was there; covered skips 43 of 97 hovers, fallback rounds 0 | scenario-high40@spread-r1@t20c46bd-3300@hs-canada-1-102.log |
| high40@spread-r2@t20c46bd-3300@hs-canada-1 | 102 | 40 | 35/46 | 25 | 0 | 0 | 1 | 3 | 3 | 10 | 13.5 | 19.9 | other 9; set-down 2; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; strays 3; left 1; lone phone in reject 6; loop reports 3 operator item(s); clean-up found 11 strays, re-sorted 5; picks under another phone 20 of 60 while a free one was there; covered skips 17 of 71 hovers, fallback rounds 0 | scenario-high40@spread-r2@t20c46bd-3300@hs-canada-1-102.log |
| high40@spread-r3@t20c46bd-3300@hs-canada-1 | 102 | 40 | 39/46 | 19 | 1 | 0 | 0 | 1 | 1 | 5 | 13.5 | 18.6 | other 6; set-down 1; skipped (covered) 1; skipped (not seen) 1; strays 1; lone phone in reject 3; loop reports 2 operator item(s); clean-up found 7 strays, re-sorted 4; picks under another phone 20 of 58 while a free one was there; covered skips 12 of 65 hovers, fallback rounds 0 | scenario-high40@spread-r3@t20c46bd-3300@hs-canada-1-102.log |
| high40@spread-r1@t20c46bd-3300@hs-canada-1 | 103 | 40 | 34/49 | 60 | 3 | 0 | 2 | 3 | 4 | 11 | 14.6 | 28.4 | other 14; set-down 1; skipped (covered) 1; skipped (not seen) 1; wrong pad 2; strays 4; lone phone in reject 4; loop reports 9 operator item(s); clean-up found 23 strays, re-sorted 11; picks under another phone 58 of 86 while a free one was there; covered skips 34 of 109 hovers, fallback rounds 0 | scenario-high40@spread-r1@t20c46bd-3300@hs-canada-1-103.log |
| high40@spread-r2@t20c46bd-3300@hs-canada-1 | 103 | 40 | 37/47 | 46 | 3 | 0 | 0 | 1 | 2 | 9 | 14.0 | 23.9 | other 10; skipped (covered) 1; skipped (not seen) 1; strays 2; lone phone in reject 4; loop reports 5 operator item(s); clean-up found 12 strays, re-sorted 4; picks under another phone 29 of 81 while a free one was there; covered skips 28 of 93 hovers, fallback rounds 0 | scenario-high40@spread-r2@t20c46bd-3300@hs-canada-1-103.log |
| high40@spread-r3@t20c46bd-3300@hs-canada-1 | 103 | 40 | 36/44 | 69 | 4 | 0 | 1 | 2 | 2 | 13 | 14.7 | 28.1 | other 7; set-down 1; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; strays 2; left 4; lone phone in reject 3; loop reports 7 operator item(s); clean-up found 27 strays, re-sorted 14; picks under another phone 62 of 86 while a free one was there; covered skips 44 of 113 hovers, fallback rounds 0 | scenario-high40@spread-r3@t20c46bd-3300@hs-canada-1-103.log |

## Recorded trials (2026-12-19)

Five scenarios recorded with demo-record-v1.py SCENARIO=<name> (detector perception, seed 100), on the campaign's fixed code; clips in demo/ and on the console.

| scenario | seed | picks ok | wrong pad | unknown | operator | cycle s | video | size | clip |
|---|---|---|---|---|---|---|---|---|---|
| tight_stack | 100 | 12/13 | 0 | 1 | 1 | 14.0 | 221 s | 34.7 MB | demo/phone-sort-scn-tight_stack.mp4 |
| clutter | 100 | 7/11 | 0 | 3 | 7 | 15.7 | 273 s | 42.8 MB | demo/phone-sort-scn-clutter.mp4 |
| stuck_pair | 100 | 6/10 | 0 | 4 | 4 | 13.6 | 133 s | 18.4 MB | demo/phone-sort-scn-stuck_pair.mp4 |
| on_edge | 100 | 11/12 | 0 | 0 | 1 | 14.1 | 178 s | 26.8 MB | demo/phone-sort-scn-on_edge.mp4 |
| drop_30 | 100 | 7/13 | 0 | 1 | 3 | 15.1 | 176 s | 25.5 MB | demo/phone-sort-scn-drop_30.mp4 |

## Reject area

Owner's decision 2026-12-19 (PLAN.md decisions of that date, docs/cell-decisions.md 29 and 30): a REJECT area, a holding place for
what is not a sortable phone, separate from the unknown pads. Implemented in commits 118e0ba (zone, routing, accounting),
bd7e547 (scoring, captions) and 8917c68 (three pads per brand, drop watch).

**Behaviour.** A unit the after-lift check refuses goes straight to `reject` (one set-back first only when the refusal is on
thickness alone and within 1 mm of the limit). A gripped non-phone is lifted and carried there when the gripper reports a hold and
the after-lift check still holds; otherwise it is released where it lies and marked a stray, which the clean-up tries once more
(it is added to the scan's strays if the scans did not find it) and otherwise lists for the operator ("an object that is not a phone,
the hold was not sound twice"). The clean-up follows the same rules and ignores detections inside the reject area. Set-downs are flat
at the zone centre on a 3 x 3 offset grid (`G.reject_spot`, nine objects, then the loop falls back to the old rules). Nothing goes
from reject to a brand pad. The RESULT accounting line reads `placed + rejected (n phones in refused units, m non-phone objects) +
operator + unaccounted = N + non-phone objects`.

**Geometry.** Six-pad layout of the first runs below: reject at azimuth 174 deg, 0.65 m, 0.22 x 0.16 m, 78 mm from the apple pad.
Final layout (owner's three pads per brand, same day): reject at the west end of the outer arc, azimuth 174 deg, 0.70 m,
0.20 x 0.14 m, long side along the arc, 55 mm from apple-2, 585 mm from the station envelope, corners 0.776 m from the base, wholly inside
cam2's footprint (`layout-v1.py` RESULT reject line; `layout-v1.png`). The 60 mm clearance asked for the first layout is 55 mm in the 18-pad layout
(the owner's rule there is 50 mm between neighbours); no position at the west end under cam2 (y < +0.182) gives 60 mm with the
outer arc where it is.

**Before and after, seed 100 (before = the rows of the baseline and the reruns above; after = the first runs of the reject
area on the six-pad layout, logs `scenario-<name>-100.log` of commit bd7e547, rows at the top of the table below).**

| scenario | before: picks ok / operator / unknown | after (reject, six pads): picks ok / rejected / operator |
|---|---|---|
| clutter | 6/13, 5 operator (4 non-phone objects gripped and let go, 7 wrong-object picks) | 9/9, 2 non-phone objects rejected (flat_box, charger) and 1 refused unit of two loose phones; operator 6 (covered phones not picked up, 2 phones left; the loop's operator list still counts the same phone more than once: accounting OVER by 4) |
| stuck_pair | 6/8, 4 on the unknown pad, 4 operator | 6/6, both pairs in reject (4 phones), 0 operator, 1.6 min |
| stuck_stack | 6/9, 1 wrong pad, 1 left, an exception in an earlier run | 7/8, the stack refused after the lift and sent to reject at once (accounting reconciles 8 = 6 + 2); one phone of the stack scored as a lone phone in reject (weld broke or only half in the 0.15 m radius), 1 wrong pad that is a classifier miss (pixel_3 on other) |

Not fixed here: a loose pair of phones lifted together (not welded) is refused by the unit check and rejected, so two good phones sit in
reject (clutter, pick 34: a unit 134 x 106 mm); the scorer lists them as operator items ("lone phone in reject"), which is honest.

**Drop watch (owner follow-on, same day).** Tests only so far: `tests/test_hold_watch.py` (FakeArm step hook, `HoldWatcher`
thread, the loop's drop record, locator and predicted-spot clean-up). SimArm checks the held state at every physics step in
a carry (`SimArm.set_servo_angle`, `hold_watch`), stops the move at that step and returns `CODE_HOLD_LOST` (101, a soft code); the
loop logs `RESULT   drop detected in carry at (x, y, z) mm after <segment> <fraction>`, takes one wrist frame (`drop_seen_at`) and the
clean-up flies to `drop_seen_at` or the TCP ground point first, reports strays found at predicted spots against the full scan, and skips
the full serpentine when every drop is found there and the count reconciles (`SortSettings.cleanup_early_exit`). `HOLD_WATCH=0`
runs the old behaviour (hold read after each segment, no locator, no early exit) for the before numbers. MirrorArm and ViamArm: the
hook is `cell.arm.HoldWatcher`, not wired. The before and after runs of drop_30 (`HOLD_WATCH=0 TAG=@nowatch` and default) were
queued behind the campaign (see the hand-over below).

**Not done.** The third follow-on (on-edge phones: classification, hover check, topple manoeuvre) is not implemented. Design for the next
step: a detection with tilt above about 70 deg, or a face narrower than 20 mm with a top above 40 mm, is `on edge` and the hover check
(`WristDepthRefiner`, "patch points within 20 mm of the expected height") looks for the thin ridge at its height instead of a flat face;
the topple pushes at two thirds of the standing height, 50 mm/s for 40 mm across the thin axis away from neighbours, the pads (use
`G.zone_size`) and the station, retreats, re-looks, picks if tilt is under 20 deg; at most two attempts, then the operator list "standing
on edge at (x, y)". on_edge seed 100 with that fix is the check.

**Hand-over.** Done: reject area (geometry, loop, clean-up, accounting, scoring, captions, tests: 635 pass), three pads per brand
with the fill-in-order loop and cap 8, drop watch with locator and predicted-spot clean-up, layout drawing, decisions rows. The reruns on
the 18-pad layout (`scripts/scenarios.sh clutter stuck_pair stuck_stack`, then drop_30 with and without the watch, then the
scn-clutter-reject recording) were started by /tmp scratchpad chain.sh and wait behind the campaign queue, whose wrapper polls the GPU lock every 2 s
against the 30 s of scripts/with-gpu-lock.sh; rows append below, logs and `demo/` files appear in this worktree when they run.
Next step: read those rows, extract the reject frame (`ffmpeg`, `demo/scn-clutter-reject-frame.png`), then the on-edge work above.


| scenario | seed | N | picks ok | skipped | unknown | rejected | wrong pad | drops | strays | operator | cycle s | wall min | failure causes | log |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| clutter | 100 | 10 | 9/9 | 29 | 1 | 2 | 0 | 0 | 0 | 6 | 14.1 | 6.6 | skipped (covered) 1; skipped (not seen) 1; left 2; lone phone in reject 2; non-phone objects moved 1; gripped 2 non-phone object(s); loop reports 6 operator item(s); clean-up found 12 strays, re-sorted 2; picks under another phone 10 of 25 while a free one was there; covered skips 27 of 38 hovers, fallback rounds 0 | scenario-clutter-100.log |
| stuck_pair | 100 | 8 | 6/6 | 0 | 0 | 4 | 0 | 0 | 0 | 0 | 13.0 | 1.6 | none | scenario-stuck_pair-100.log |
| stuck_stack | 100 | 8 | 7/8 | 1 | 0 | 0 | 1 | 0 | 0 | 1 | 13.7 | 2.4 | approach 1; skipped (covered) 1; wrong pad 1; lone phone in reject 1; picks under another phone 1 of 9 while a free one was there; covered skips 1 of 9 hovers, fallback rounds 0 | scenario-stuck_stack-100.log |
| clutter | 100 | 10 | 12/14 | 21 | 0 | 4 | 0 | 0 | 0 | 3 | 13.2 | 7.2 | other 1; skipped (covered) 1; skipped (not seen) 1; wrong object 1; lone phone in reject 2; non-phone objects moved 1; gripped 4 non-phone object(s); loop reports 2 operator item(s); clean-up found 9 strays, re-sorted 2; picks under another phone 8 of 25 while a free one was there; covered skips 19 of 35 hovers, fallback rounds 0 | scenario-clutter-100.log |
| stuck_pair | 100 | 8 | 6/6 | 0 | 0 | 4 | 0 | 0 | 0 | 0 | 12.5 | 1.8 | none | scenario-stuck_pair-100.log |
| stuck_stack | 100 | 8 | 10/11 | 1 | 0 | 2 | 0 | 0 | 0 | 3 | 12.3 | 3.7 | other 1; skipped (covered) 1; lone phone in reject 3; clean-up found 4 strays, re-sorted 1; picks under another phone 2 of 8 while a free one was there; covered skips 1 of 12 hovers, fallback rounds 0 | scenario-stuck_stack-100.log |
| drop_30@nowatch | 100 | 10 | 8/14 | 0 | 0 | 0 | 1 | 0 | 0 | 1 | 12.4 | 4.2 | other 6; wrong pad 1; lone phone in reject 1; drops injected 6; loop reports 2 operator item(s); clean-up found 3 strays, re-sorted 0 | scenario-drop_30@nowatch-100.log |
| drop_30 | 100 | 10 | 6/13 | 1 | 0 | 0 | 2 | 0 | 0 | 2 | 12.6 | 4.1 | other 7; skipped (not seen) 1; wrong pad 2; lone phone in reject 2; drops injected 5; loop reports 3 operator item(s); clean-up found 3 strays, re-sorted 0 | scenario-drop_30-100.log |
| clutter | 100 | 10 | 12/13 | 19 | 0 | 4 | 0 | 1 | 2 | 3 | 13.0 | 8.8 | other 1; skipped (covered) 1; skipped (not seen) 1; strays 2; non-phone objects moved 1; gripped 4 non-phone object(s); loop reports 2 operator item(s); clean-up found 6 strays, re-sorted 1; picks under another phone 8 of 25 while a free one was there; covered skips 16 of 32 hovers, fallback rounds 0 | scenario-clutter-100.log |
| stuck_pair | 100 | 8 | 6/6 | 0 | 0 | 4 | 0 | 0 | 0 | 0 | 12.5 | 1.7 | none | scenario-stuck_pair-100.log |
| stuck_stack | 100 | 8 | 7/7 | 1 | 0 | 0 | 1 | 0 | 0 | 1 | 12.9 | 2.0 | skipped (covered) 1; wrong pad 1; lone phone in reject 1; picks under another phone 2 of 8 while a free one was there; covered skips 1 of 8 hovers, fallback rounds 0 | scenario-stuck_stack-100.log |
| drop_30 | 100 | 10 | 5/12 | 2 | 0 | 0 | 2 | 1 | 1 | 2 | 13.1 | 3.7 | other 7; skipped (covered) 1; wrong pad 2; strays 1; lone phone in reject 1; drops injected 5; loop reports 5 operator item(s); clean-up found 3 strays, re-sorted 0; covered skips 2 of 14 hovers, fallback rounds 0 | scenario-drop_30-100.log |

The last four rows above (clutter, stuck_pair, stuck_stack, drop_30 at seed 100, 2026-12-19 21:34 to 2026-12-20 00:09 UTC) are the
rerun on branch `issue-2-reject-zone` at commit a7aafca: the reject/pads/cap work rebased onto `fix/wrist-cam-tilt` after the
force-sensor merge (#3), guarded flags off (the default). Chain log `logs/issue-2-chain.log`, run logs `logs/scenario-<name>-100.log`.
The four rows before them are the same chain on the old branch (`area-4-reject-zone-wip`, commit e87142c, before the rebase).

**Hand-over (issue #2, 2026-12-20).** Done: the stopped agent's work is salvaged onto `issue-2-reject-zone` (10 commits
cherry-picked onto `fix/wrist-cam-tilt`, plus the uncommitted chain results and the logs moved into `logs/`); its stale edits to
`cell/locks.py` and `scripts/with-*-lock.sh` and its untracked `scripts/lock-lib.sh`, `with-lock.sh`, `test-locks.sh` were dropped
(main's FIFO lock queue stands). Conflicts were resolved toward main: `SortSettings` keeps the force fields and adds `reject_area`;
`pick_and_place` takes both `stack_tops` and `reject_k`/`locate`; the pile set-back keeps the hold-watched transit and then uses
main's `put_down`; on the force branch's set-down path the reject area is always flat (planned top 0, source `flat`, no stack
record), so a guarded set-down there never plans on a reject "stack". `cell/pad_height.py` now takes each pad's own footprint from
`geometry.zone_size` (PAD_SIZE 0.17 x 0.09 m for the 18 pads) and by default watches the 18 brand pads, not the reject area; its tests
use `legacy_pad_layout()`, plus a new test over the 18-pad layout (all 18 measured within 4 mm at 1.20 m with D435 noise). The empty
prim path (`Path must be an absolute path: <>`) was already fixed on the old branch (e87142c, `B.zone_path`, a test builds every zone
plate) and did not recur. Suite: 724 passed, 2 skipped. Rerun numbers (seed 100): clutter 12/13 picks, 4 rejected, 3 operator, 8.8 min;
stuck_pair 6/6, both pairs (4 phones) in reject, 0 operator, 1.7 min; stuck_stack 7/7, the welded stack refused (face 128 x 92 mm) and
rejected, accounting reconciles 8 = 6 + 2, but the scorer finds only one phone of it in the reject area (rejected 0, "lone phone in
reject 1", as in the earlier runs: the weld breaks or half the unit lies outside the 0.15 m radius) and 1 wrong pad (pixel_3 on
other-1, a classifier miss); drop_30 5/12, 5 drops injected, 3 found at predicted spots, 0 re-sorted, 5 operator items, 3.7 min.
Not done: the on-edge follow-on; drop_30@nowatch was not rerun after the rebase; the drop record's `detect_delay_s` has negative
values (-34 to -95 s) in this run, which looks like a timing bug in the scorer or the injection clock, not checked. Next step:
the stuck_stack scoring of a refused stack, the drop-delay values, then the on-edge work.

Note (2026-12-20, after the rebase onto f2c7913): drop_30@nowatch was not rerun after the rebase (its only row is the old branch's), and `detect_delay_s` in the drop_30 record is negative (-34 to -95 s), a scorer or injection-clock timing bug: issue #86.

## Rerun of the #36 suite on 2d2bf84 against 6ff0b5a (2026-12-20, A6000)

Same VM, same 30 scenarios, seed 101, same `TIMEOUT` (default 1500 s), same `scripts/scenarios.sh` through
`cloud/hs-lane/run-queue.sh`; 6ff0b5a rows are the earlier @hs-canada-1 rows (22:26 to 01:19 UTC), 2d2bf84 rows are
tagged `@post21-101@hs-canada-1` (05:25 to 08:07 UTC; VM `git rev-parse HEAD` confirmed 2d2bf84 before the first run).
2d2bf84 holds the surface-aligned pick on by default (#21), the adapters (#74), the reject area with 18 pads and cap 8
and the fill-in-order pad choice (#2); 6ff0b5a holds none of the reject-area work, so the two trees differ in more than
#21. All 30 runs exited 0 and no run hit the wall budget; one run (`sixty`) crashed, see below.

Columns: good picks = `picks_ok` (the numerator of picks ok); placed = phones on a pad by truth at the end;
accounted = placed + units rejected + lone phones in the reject area (6ff0b5a has no reject area, so there accounted
equals placed); stop reason is derived from the run JSON: all attempted (the loop ran to its end, with the phones left
over), the controller-error stop, the wall budget, or an exception. Phones in the reject area count as good picks but
not as placed, which is why placed alone falls on the newer tree.

| scenario | N | good picks 6ff0b5a | good picks 2d2bf84 | placed 6ff0b5a | placed 2d2bf84 | accounted 6ff0b5a | accounted 2d2bf84 | stop reason 6ff0b5a | stop reason 2d2bf84 | wall min 6ff0b5a | wall min 2d2bf84 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| screens_up | 10 | 10 | 10 | 10 | 8 | 10 | 10 | all attempted | all attempted | 3.7 | 3.7 |
| backs_up | 10 | 10 | 12 | 10 | 9 | 10 | 10 | all attempted | all attempted | 3.0 | 4.8 |
| on_edge | 12 | 12 | 12 | 12 | 10 | 12 | 12 | all attempted | all attempted | 5.0 | 5.1 |
| tight_stack | 12 | 12 | 11 | 12 | 10 | 12 | 12 | all attempted | all attempted | 5.0 | 4.6 |
| reach_edge | 13 | 7 | 5 | 7 | 5 | 7 | 8 | all attempted, 6 left | all attempted, 5 left | 4.0 | 4.5 |
| off_camera | 8 | 7 | 7 | 7 | 6 | 7 | 8 | all attempted | all attempted | 3.6 | 3.5 |
| clutter | 10 | 7 | 12 | 6 | 7 | 6 | 10 | all attempted, 4 left | all attempted, 3 left | 6.0 | 5.7 |
| dark_backs | 8 | 8 | 8 | 8 | 7 | 8 | 8 | all attempted | all attempted | 3.4 | 3.0 |
| glare | 10 | 10 | 10 | 10 | 10 | 10 | 10 | all attempted | all attempted | 5.1 | 5.3 |
| dim | 10 | 10 | 12 | 10 | 9 | 10 | 10 | all attempted | all attempted | 3.7 | 4.9 |
| noise_x2 | 10 | 10 | 10 | 10 | 10 | 10 | 10 | all attempted | all attempted | 3.8 | 3.5 |
| noise_x4 | 10 | 10 | 9 | 10 | 5 | 10 | 8 | all attempted | all attempted | 5.3 | 5.2 |
| calib_off | 10 | 10 | 10 | 10 | 10 | 10 | 10 | all attempted | all attempted | 3.7 | 3.8 |
| drop_30 | 10 | 6 | 8 | 7 | 8 | 7 | 10 | all attempted | all attempted | 5.0 | 6.4 |
| suction_leak | 10 | 10 | 9 | 10 | 8 | 10 | 9 | all attempted | all attempted | 3.9 | 4.8 |
| controller_error | 6 | 2 | 1 | 2 | 1 | 2 | 1 | loop stopped on controller error 31 | loop stopped on controller error 31 | 1.1 | 0.9 |
| stuck_pair | 8 | 6 | 5 | 8 | 3 | 8 | 7 | all attempted | all attempted | 3.8 | 2.2 |
| heap_covered | 20 | 20 | 17 | 20 | 18 | 20 | 20 | all attempted | all attempted | 8.2 | 7.6 |
| dumped_spill | 40 | 36 | 32 | 35 | 28 | 35 | 32 | all attempted, 5 left | all attempted, 5 left | 15.1 | 16.2 |
| pads_full | 24 | 22 | 24 | 22 | 24 | 22 | 24 | all attempted, 2 left | all attempted | 15.5 | 14.6 |
| sixty | 60 | 29 | 13 | 28 | 10 | 28 | 13 | wall budget | exception (TypeError at cell/sorting.py:1081) | 23.1 | 9.0 |
| on_end | 10 | 10 | 9 | 9 | 7 | 9 | 9 | all attempted, 1 left | all attempted, 1 left | 4.6 | 2.7 |
| two_piles | 12 | 12 | 11 | 12 | 10 | 12 | 11 | all attempted | all attempted | 4.5 | 5.1 |
| under_station | 8 | 7 | 7 | 7 | 6 | 7 | 7 | all attempted, 1 left | all attempted, 1 left | 3.1 | 3.6 |
| pads_preloaded | 10 | 10 | 9 | 10 | 8 | 10 | 9 | all attempted | all attempted | 3.8 | 4.5 |
| wrong_on_pad | 10 | 11 | 10 | 10 | 9 | 10 | 9 | all attempted | all attempted | 4.2 | 4.4 |
| extreme_yaw | 9 | 9 | 9 | 9 | 7 | 9 | 9 | all attempted | all attempted | 3.1 | 3.0 |
| thin | 10 | 8 | 7 | 8 | 7 | 8 | 7 | all attempted, 2 left | all attempted, 2 left | 4.1 | 4.2 |
| stuck_stack | 8 | 7 | 7 | 8 | 5 | 8 | 8 | all attempted | all attempted | 2.7 | 3.2 |
| glare_hard | 10 | 10 | 10 | 10 | 9 | 10 | 10 | all attempted | all attempted | 4.6 | 4.8 |
| total | | 338 | 316 | | | 337 | 321 | | | | |

Worse by 2 or more (good picks or accounted): reach_edge (good picks 7 to 5, accounted 7 to 8); noise_x4 (good picks 10 to 9, accounted 10 to 8); heap_covered (good picks 20 to 17, accounted 20 to 20); dumped_spill (good picks 36 to 32, accounted 35 to 32); sixty (good picks 29 to 13, accounted 28 to 13).

Reading: over the 30 scenarios the good picks fall from 338 to 316 (22 fewer) and accounted from 337 to 321 (16 fewer);
`sixty` alone accounts for 16 of the 22 and all 16, because it crashed after 13 picks: `TypeError: unsupported format
string passed to NoneType.__format__` at `cell/sorting.py:1081` in `_pick_and_place`, the "could not reach the pick pose"
message formats `errs[-1][1]` (millimetres) with `:.0f`, and that value is None when the failed pose has no error
figures (`logs/scenario-sixty@post21-101@hs-canada-1-101.log`; the run ended with 47 phones left, row failure cause
"EXCEPTION"). Without `sixty` the totals are 309 to 303 good picks and 309 to 308 accounted, so the other 29 scenarios
are within a pick of each other overall. Per scenario, the ones that got worse by 2 or more: heap_covered (good picks
20 to 17, accounted 20 to 20), dumped_spill (36 to 32, accounted 35 to 32), noise_x4 (10 to 9, accounted 10 to 8),
reach_edge (7 to 5 good picks, accounted 7 to 8), and `sixty`. Better by 2 or more on good picks: clutter (7 to 12 of
12 attempts) and backs_up (10 to 12); pads_full 22 to 24 of 24, all attempted. The wall minutes are within about a
minute of each other except `sixty` (crash) and `drop_30` (5.0 to 6.4). One seed per scenario, as in the first rerun;
a per-scenario change of 1 to 2 picks is inside what the seed repeats showed (`high40`, seeds 101 to 103: picks ok spread over 4 picks with
pre-scan off, 12 with it on), so read only the crash and the larger moves as findings.

## Suite on 94e06a7 (after #71, #72, #73, #75, #96) against 2d2bf84 and 6ff0b5a (2026-12-20, A6000)

Same VM, same 30 scenarios, seed 101, default `TIMEOUT`, `cloud/hs-lane/run-queue.sh` with tag `@post75-101`; started
08:22 UTC, last run ended 11:25 UTC; the VM was on 94e06a7 (`git rev-parse --short HEAD` checked before the queues
started and again after). Two earlier starts on d55db3a were killed after about 3 minutes, before any run finished,
and their logs were deleted: no d55db3a row is in the table. Each cell is 6ff0b5a / 2d2bf84 / 94e06a7. Columns as in
the 2d2bf84 section above (good picks = `picks_ok`; accounted = placed + rejected + lone phones in the reject area;
stop reason: end = the loop ran to its end with the phones left over, wall budget, controller error, exception).

| scenario | N | good picks | placed | accounted | stop reason | wall min |
|---|---|---|---|---|---|---|
| screens_up | 10 | 10 / 10 / 12 | 10 / 8 / 8 | 10 / 10 / 10 | end / end / end | 3.7 / 3.7 / 5.6 |
| backs_up | 10 | 10 / 12 / 11 | 10 / 9 / 9 | 10 / 10 / 10 | end / end / end | 3.0 / 4.8 / 4.5 |
| on_edge | 12 | 12 / 12 / 12 | 12 / 10 / 10 | 12 / 12 / 12 | end / end / end | 5.0 / 5.1 / 6.9 |
| tight_stack | 12 | 12 / 11 / 12 | 12 / 10 / 11 | 12 / 12 / 12 | end / end / end | 5.0 / 4.6 / 4.4 |
| reach_edge | 13 | 7 / 5 / 5 | 7 / 5 / 6 | 7 / 8 / 8 | end (6 left) / end (5 left) / end (5 left) | 4.0 / 4.5 / 3.7 |
| off_camera | 8 | 7 / 7 / 7 | 7 / 6 / 6 | 7 / 8 / 8 | end / end / end | 3.6 / 3.5 / 3.6 |
| clutter | 10 | 7 / 12 / 12 | 6 / 7 / 8 | 6 / 10 / 11 | end (4 left) / end (3 left) / end | 6.0 / 5.7 / 6.0 |
| dark_backs | 8 | 8 / 8 / 8 | 8 / 7 / 8 | 8 / 8 / 8 | end / end / end | 3.4 / 3.0 / 3.2 |
| glare | 10 | 10 / 10 / 10 | 10 / 10 / 10 | 10 / 10 / 10 | end / end / end | 5.1 / 5.3 / 5.3 |
| dim | 10 | 10 / 12 / 11 | 10 / 9 / 8 | 10 / 10 / 9 | end / end / end | 3.7 / 4.9 / 5.0 |
| noise_x2 | 10 | 10 / 10 / 10 | 10 / 10 / 10 | 10 / 10 / 10 | end / end / end | 3.8 / 3.5 / 4.8 |
| noise_x4 | 10 | 10 / 9 / 10 | 10 / 5 / 10 | 10 / 8 / 10 | end / end / end | 5.3 / 5.2 / 5.7 |
| calib_off | 10 | 10 / 10 / 12 | 10 / 10 / 9 | 10 / 10 / 10 | end / end / end | 3.7 / 3.8 / 4.8 |
| drop_30 | 10 | 6 / 8 / 8 | 7 / 8 / 9 | 7 / 10 / 10 | end / end / end | 5.0 / 6.4 / 6.8 |
| suction_leak | 10 | 10 / 9 / 12 | 10 / 8 / 9 | 10 / 9 / 10 | end / end / end | 3.9 / 4.8 / 4.7 |
| controller_error | 6 | 2 / 1 / 1 | 2 / 1 / 1 | 2 / 1 / 1 | controller error / controller error / controller error | 1.1 / 0.9 / 0.9 |
| stuck_pair | 8 | 6 / 5 / 5 | 8 / 3 / 3 | 8 / 7 / 7 | end / end / end | 3.8 / 2.2 / 3.2 |
| heap_covered | 20 | 20 / 17 / 19 | 20 / 18 / 16 | 20 / 20 / 19 | end / end / end | 8.2 / 7.6 / 9.2 |
| dumped_spill | 40 | 36 / 32 / 33 | 35 / 28 / 29 | 35 / 32 / 34 | end (5 left) / end (5 left) / end (5 left) | 15.1 / 16.2 / 14.9 |
| pads_full | 24 | 22 / 24 / 23 | 22 / 24 / 22 | 22 / 24 / 23 | end (2 left) / end / end (1 left) | 15.5 / 14.6 / 12.9 |
| sixty | 60 | 29 / 13 / 23 | 28 / 10 / 21 | 28 / 13 / 24 | wall budget / exception / wall budget | 23.1 / 9.0 / 23.1 |
| on_end | 10 | 10 / 9 / 9 | 9 / 7 / 7 | 9 / 9 / 9 | end (1 left) / end (1 left) / end (1 left) | 4.6 / 2.7 / 2.8 |
| two_piles | 12 | 12 / 11 / 11 | 12 / 10 / 10 | 12 / 11 / 11 | end / end / end | 4.5 / 5.1 / 5.7 |
| under_station | 8 | 7 / 7 / 6 | 7 / 6 / 5 | 7 / 7 / 6 | end (1 left) / end (1 left) / end (1 left) | 3.1 / 3.6 / 2.5 |
| pads_preloaded | 10 | 10 / 9 / 9 | 10 / 8 / 8 | 10 / 9 / 9 | end / end / end | 3.8 / 4.5 / 4.3 |
| wrong_on_pad | 10 | 11 / 10 / 10 | 10 / 9 / 9 | 10 / 9 / 9 | end / end / end | 4.2 / 4.4 / 4.2 |
| extreme_yaw | 9 | 9 / 9 / 9 | 9 / 7 / 8 | 9 / 9 / 9 | end / end / end | 3.1 / 3.0 / 4.5 |
| thin | 10 | 8 / 7 / 7 | 8 / 7 / 7 | 8 / 7 / 7 | end (2 left) / end (2 left) / end (2 left) | 4.1 / 4.2 / 4.3 |
| stuck_stack | 8 | 7 / 7 / 7 | 8 / 5 / 5 | 8 / 8 / 8 | end / end / end | 2.7 / 3.2 / 3.0 |
| glare_hard | 10 | 10 / 10 / 8 | 10 / 9 / 9 | 10 / 10 / 9 | end / end / end (1 left) | 4.6 / 4.8 / 4.8 |
| total | | 338 / 316 / 332 | | 337 / 321 / 333 | | |

Down by 2 or more between any two columns: reach_edge: good picks 7 to 5 (6ff0b5a to 2d2bf84), good picks 7 to 5 (6ff0b5a to 94e06a7); noise_x4: accounted 10 to 8 (6ff0b5a to 2d2bf84); heap_covered: good picks 20 to 17 (6ff0b5a to 2d2bf84); dumped_spill: good picks 36 to 32 (6ff0b5a to 2d2bf84), good picks 36 to 33 (6ff0b5a to 94e06a7), accounted 35 to 32 (6ff0b5a to 2d2bf84); sixty: good picks 29 to 13 (6ff0b5a to 2d2bf84), good picks 29 to 23 (6ff0b5a to 94e06a7), accounted 28 to 13 (6ff0b5a to 2d2bf84), accounted 28 to 24 (6ff0b5a to 94e06a7); glare_hard: good picks 10 to 8 (2d2bf84 to 94e06a7), good picks 10 to 8 (6ff0b5a to 94e06a7).

Reading: good picks 338 / 316 / 332 and accounted 337 / 321 / 333 over the 30 scenarios. Against 2d2bf84 the newest tree
gains 16 good picks, 10 of them `sixty` (13 to 23): it no longer crashes. It reached "could not reach the pick pose: 45 mm,
13.0 deg off (code 100)" twice (picks 63 and 69, `logs/scenario-sixty@post75-101@hs-canada-1-101.log`), the message that
used to raise the TypeError, and carried on; the run ended at the 1380 s wall budget with 23/30 picks ok, 47 skipped, 34
left, 40 operator items, against 6ff0b5a's 29/29 at the same budget. The other gains over 2d2bf84 are heap_covered
(17 to 19 good picks) and the small ones; the drops from 2d2bf84 to 94e06a7 are glare_hard (10 to 8 good picks, 10 to 9
accounted, one phone left) and pads_full by one (24 to 23). Against 6ff0b5a the persistent drops of 2 or more are
reach_edge (7 to 5), dumped_spill (36 to 33), `sixty` (budget-limited), and glare_hard (10 to 8).

New stop reasons since the fixes: none. Searching all 30 logs for "no destination", "release failed", "grip unknown",
"guarded descent" and "capacity" finds none; the only run that ends with a stop reason is controller_error, as before:
`RESULT stop reason: fault: controller error (code 1, controller error 31) on line to (-56, 407, 150) rpy (175, 4, 121)`
(`RESULT scenario: controller_error seed 101: picks_ok 1/3 ... loop stopped on controller error 31`). All 30 runs
exited 0 and no log has a Traceback. One seed per scenario: a change of 1 to 2 picks is within the seed spread.


## Pre-scan triggered and on, high40 and heap_covered, seeds 101 to 103, on 62a1eda (2026-12-20, A6000)

Twelve runs, `TIMEOUT=3300` (wall budget 3180 s), tree 62a1eda (same code as bfc4d18), the Hyperstack A6000, 13:56 to 18:07 UTC. Two queues (triggered `PRESCAN=triggered`, tag `@triggered@t62a1eda-3300@hs-canada-1`; every-round `PRESCAN=1`, tag `@prescan@t62a1eda-3300@hs-canada-1`) shared the GPU lock. Both queues exited 0, no Traceback in any log, no hang, nothing cut short by the budget (longest run 33.5 min). The 12 rows are in the Scenario runs table above.

Per arm, per seed: picks ok / attempted, operator items, wall minutes. The "off" and "on (a39abbe)" rows are the overnight runs (tree a39abbe, budget 1380 s, where the pre-scan "on" runs were cut short at 23 min). Those rows predate the reject area, so their operator counts are not on the same footing as the new rows. Seed 101 of heap_covered has two off rows (20/21 and 20/22); the table uses the later one.

high40: picks ok / attempted, operator items, wall min, per seed 101 / 102 / 103, then the total

| arm | tree, budget | 101 | 102 | 103 | picks ok total | operator total | wall min total |
|---|---|---|---|---|---|---|---|
| off | a39abbe, 1380 s | 41/41, op 2, 23.2 | 42/45, op 1, 18.4 | 38/44, op 4, 17.2 | 121/130 | 7 | 58.8 |
| on | a39abbe, 1380 s | 33/35, op 7, 23.1 | 34/37, op 7, 23.0 | 22/22, op 22, 23.4 | 89/94 | 36 | 69.5 |
| triggered | 62a1eda, 3180 s | 34/45, op 18, 23.2 | 34/46, op 6, 22.5 | 33/50, op 12, 32.0 | 101/141 | 36 | 77.7 |
| on | 62a1eda, 3180 s | 24/37, op 17, 27.5 | 37/46, op 7, 32.7 | 33/46, op 10, 33.5 | 94/129 | 34 | 93.7 |

heap_covered: picks ok / attempted, operator items, wall min, per seed 101 / 102 / 103, then the total

| arm | tree, budget | 101 | 102 | 103 | picks ok total | operator total | wall min total |
|---|---|---|---|---|---|---|---|
| off | a39abbe, 1380 s | 20/22, op 0, 8.2 | 20/22, op 1, 7.4 | 20/21, op 2, 7.9 | 60/65 | 3 | 23.5 |
| on | a39abbe, 1380 s | 20/22, op 1, 11.1 | 20/22, op 1, 11.1 | 19/19, op 3, 12.6 | 59/63 | 5 | 34.8 |
| triggered | 62a1eda, 3180 s | 5/8, op 14, 6.2 | 18/25, op 4, 10.4 | 19/20, op 2, 12.8 | 42/53 | 20 | 29.4 |
| on | 62a1eda, 3180 s | 18/26, op 4, 18.0 | 15/23, op 7, 12.5 | 20/21, op 6, 16.2 | 53/70 | 17 | 46.7 |

Reading (one seed per cell, three seeds per arm; differences of a few picks are inside the seed spread):
- No arm beats off on this tree pair. high40 off picked 121/130 with 7 operator items against 101/141 triggered and 94/129 every-round on the new tree, but the off rows are from a39abbe, not from 62a1eda, so part of the gap is the tree. The only off rows on a nearby tree are the local-card high40 runs on d55db3a (seed 101 23/26, seed 102 22/23, both cut short at 1380 s, 19 operator items each; `logs/scenario-high40@post75-101.log`, `-102.log`); the pre-scan arms did more picks than those in the longer budget (34/45 and 34/46 triggered, 24/37 and 37/46 on). A same-tree off arm at `TIMEOUT=3300` is not run.
- Triggered against every-round, same tree and budget: high40 101/141 against 94/129 picks ok, 36 against 34 operator items, 77.7 against 93.7 wall minutes (the triggered arm is 17% shorter); heap_covered 42/53 against 53/70, 20 against 17 operator items, 29.4 against 46.7 wall minutes. Triggered is cheaper in wall time in both scenarios; its picks-ok rate is 72% against 73% on high40, and 79% against 76% on heap_covered, with the heap_covered triggered total pulled down by one run that stopped (below).
- On heap_covered the old tree had 19 to 20 picks ok per seed with off and with pre-scan on; on the new tree the picks ok are 5 (stopped), 18, 19 for triggered and 18, 15, 20 for every-round. The attempted count is higher on the new tree (23 to 26 against 19 to 22 on a39abbe), so picks ok / attempted is the fairer number.
- Cost: every-round costs +59% wall on high40 against off at a39abbe (93.7 against 58.8 min) and +99% on heap_covered (46.7 against 23.5); triggered +32% and +25%.

### New stop reason in two runs: `set-down not verified` at the reject pad

Both runs stopped the loop with the same message (the loop ended with picks left and the arm standing):
- `logs/scenario-heap_covered@triggered@t62a1eda-3300@hs-canada-1-101.log`: `RESULT stop reason: fault: set-down not verified (code -913, controller error 0) on set-down at pad reject ended with code 100, 9.2 mm from the target; backed up to the hover (code 0); no release, the phone is on the cup`. 5 of 8 picks, 12 left in the pile, 6.2 wall minutes.
- `logs/scenario-high40@prescan@t62a1eda-3300@hs-canada-1-101.log`: same text with 8.6 mm from the target. 24 of 37 picks, 8 left, 27.5 wall minutes.

The message comes from the set-down gate of cell/sorting.py:1198 (area-4-grip-release.md, "set-down gate"): code 100 with the TCP 8.6 and 9.2 mm from the target is outside `setdown_arrived_mm`, so the vacuum stays on and the run stops. No earlier cloud log has this message (`grep` over `logs/scenario-*.log` finds it in these two only), and the 94e06a7 suite's only stop reason was `controller_error`. Both happened on the reject pad, in the runs whose pre-scan is on (triggered or every-round), seed 101. The open question is whether a stop is the right outcome for a near miss on the reject pad (a retry or an operator hand-off would leave the other 8 to 12 phones sorted); that is a decision for the owner, not taken here.

### Hand-over

Done: 12 runs, rows and this section, `plan.json` set to done. Not done: a same-tree off arm at the longer budget; a repeat of the two stopped runs to see whether the reject-pad near miss recurs; the budget comparison on one tree. VM `isaac-lane-1` is up with an empty queue and checked out at 62a1eda; estimated spend for this set about $2.1 (4.2 h at $0.51/h).


### Pre-scan off on the same tree and budget (set A, 2026-12-21, A6000)

Six runs, `high40` and `heap_covered`, seeds 101 to 103, `PRESCAN=0`, `TIMEOUT=3300` (budget 3180 s), tree 62a1eda, tag `@off@t62a1eda-3300@hs-canada-1`, 23:46 to 01:39 UTC. The queue exited 0, no Traceback, no stop reason, nothing cut short by the budget. The three arms now share one tree and one budget; the a39abbe rows (other tree, 1380 s, before the reject area) stay for reference and are marked as such.

high40: picks ok / attempted, operator items, wall min

| arm | 101 | 102 | 103 | picks ok | operator | wall min |
|---|---|---|---|---|---|---|
| off, 62a1eda | 33/41, op 11, 22.0 | 35/43, op 11, 20.7 | 17/25, op 24, 25.9 | 85/109 | 46 | 68.6 |
| triggered, 62a1eda | 34/45, op 18, 23.2 | 34/46, op 6, 22.5 | 33/50, op 12, 32.0 | 101/141 | 36 | 77.7 |
| every round, 62a1eda | 24/37, op 17, 27.5 | 37/46, op 7, 32.7 | 33/46, op 10, 33.5 | 94/129 | 34 | 93.7 |
| off, a39abbe (other tree, 1380 s) | 41/41, op 2, 23.2 | 42/45, op 1, 18.4 | 38/44, op 4, 17.2 | 121/130 | 7 | 58.8 |
| every round, a39abbe (other tree, 1380 s) | 33/35, op 7, 23.1 | 34/37, op 7, 23.0 | 22/22, op 22, 23.4 | 89/94 | 36 | 69.5 |

heap_covered: picks ok / attempted, operator items, wall min

| arm | 101 | 102 | 103 | picks ok | operator | wall min |
|---|---|---|---|---|---|---|
| off, 62a1eda | 18/20, op 2, 10.1 | 16/23, op 5, 8.9 | 19/23, op 3, 9.7 | 53/66 | 10 | 28.7 |
| triggered, 62a1eda | 5/8, op 14, 6.2 | 18/25, op 4, 10.4 | 19/20, op 2, 12.8 | 42/53 | 20 | 29.4 |
| every round, 62a1eda | 18/26, op 4, 18.0 | 15/23, op 7, 12.5 | 20/21, op 6, 16.2 | 53/70 | 17 | 46.7 |
| off, a39abbe (other tree, 1380 s) | 20/22, op 0, 8.2 | 20/22, op 1, 7.4 | 20/21, op 2, 7.9 | 60/65 | 3 | 23.5 |
| every round, a39abbe (other tree, 1380 s) | 20/22, op 1, 11.1 | 20/22, op 1, 11.1 | 19/19, op 3, 12.6 | 59/63 | 5 | 34.8 |

Reading (three seeds per cell, one seed spread of up to 10 picks inside a cell, so only large gaps count):
- high40, same tree: picks ok 85/109 off, 101/141 triggered, 94/129 every-round; operator items 46, 36, 34; wall 68.6, 77.7, 93.7 min. The gap comes from seed 103: off ended at 17/25 (88 skipped at the hover, 21 phones left, 24 operator items, `logs/scenario-high40@off@t62a1eda-3300@hs-canada-1-103.log`) against 33 picks ok for both pre-scan arms. On seeds 101 and 102 alone the three arms are level: off 68/84 with 22 operator items, triggered 68/91 with 24, every-round 61/83 with 24.
- heap_covered, same tree: off 53/66 with 10 operator items in 28.7 min, every-round 53/70 with 17 in 46.7 min, triggered 42/53 with 20 in 29.4 min; the triggered total includes the seed 101 run that stopped on `set-down not verified` after 8 picks. On seeds 102 and 103 alone: off 35/46 (8 operator items), triggered 37/45 (6), every-round 35/44 (13).
- So on this tree the pre-scan is neither clearly better nor worse than off at three seeds, except that it helps the one seed where off gave up (high40 103), costs +13% (triggered) or +37% (every-round) wall on high40, and +2% or +63% on heap_covered. Triggered is the cheaper of the two pre-scan modes in every case; it is not shown to be better than off.
- Off on 62a1eda is worse than off on a39abbe in both scenes (high40 85/109 against 121/130, operator 46 against 7; heap_covered 53/66 against 60/65, operator 10 against 3). That is a tree change between a39abbe and 62a1eda (the reject area and the later layers) and not a pre-scan effect; with three seeds and the seed-103 outlier it is a flag, not a measured regression.


## Suite on 1b63eb5 (after #98 pads full, #66 layers 1-2 ceiling refusal) against 94e06a7 and 6ff0b5a (2026-12-21, A6000)

The 30 scenarios of the two earlier suites plus the new `sixty_cap8` (31 runs), seed 101, default `TIMEOUT` (wall budget 1380 s, as the 94e06a7 run), `cloud/hs-lane/run-queue.sh` with tag `@post1b63eb5-101`, two queues, 01:45 to 05:05 UTC. The VM was checked out on d7107f9 (`git rev-parse --short HEAD` before the queues started and again at set D's start); d7107f9 only adds logs to 1b63eb5, so the code is 1b63eb5. Both queues exited 0, 31 of 31 runs wrote a `RESULT scenario:` line, no log has a Traceback. Each cell is 94e06a7 / 1b63eb5; the 94e06a7 values are from the section above.

| scenario | good picks (tried) 94e06a7 / 1b63eb5 | operator items | stop reason | wall min |
|---|---|---|---|---|
| backs_up | 11 (13) / 12 (14) | 1 / 1 | end / end | 4.5 / 4.6 |
| calib_off | 12 (14) / 10 (11) | 1 / 0 | end / end | 4.8 / 3.6 |
| clutter | 12 (14) / 13 (13) | 4 / 4 | end / end (3 left) | 6.0 / 5.3 |
| controller_error | 1 (3) / 1 (3) | 5 / 5 | controller error 31 / controller error 31 | 0.9 / 0.9 |
| dark_backs | 8 (9) / 8 (9) | 8 / 8 | end / end | 3.2 / 3.3 |
| dim | 11 (13) / 11 (13) | 2 / 2 | end / end | 5.0 / 4.7 |
| drop_30 | 8 (20) / 7 (20) | 2 / 3 | end / end | 6.8 / 6.4 |
| dumped_spill | 33 (39) / 32 (39) | 11 / 11 | end (5 left) / end (5 left) | 14.9 / 14.2 |
| extreme_yaw | 9 (10) / 9 (10) | 1 / 1 | end / end | 4.5 / 4.1 |
| glare | 10 (11) / 10 (11) | 4 / 4 | end / end | 5.3 / 5.0 |
| glare_hard | 8 (12) / 8 (12) | 1 / 1 | end (1 left) / end (1 left) | 4.8 / 4.6 |
| heap_covered | 19 (23) / 19 (23) | 4 / 4 | end / end | 9.2 / 8.7 |
| noise_x2 | 10 (15) / 10 (15) | 0 / 0 | end / end | 4.8 / 4.4 |
| noise_x4 | 10 (12) / 10 (12) | 0 / 0 | end / end | 5.7 / 5.3 |
| off_camera | 7 (9) / 7 (9) | 2 / 3 | end / end (1 left) | 3.6 / 3.4 |
| on_edge | 12 (13) / 13 (15) | 2 / 3 | end / end | 6.9 / 6.1 |
| on_end | 9 (9) / 9 (9) | 3 / 3 | end (1 left) / end (1 left) | 2.8 / 2.8 |
| pads_full | 23 (24) / 24 (24) | 5 / 1 | end (1 left) / end | 12.9 / 11.1 |
| pads_preloaded | 9 (11) / 9 (11) | 2 / 2 | end / end | 4.3 / 4.1 |
| reach_edge | 5 (30) / 5 (31) | 7 / 7 | end (5 left) / end (5 left) | 3.7 / 3.5 |
| screens_up | 12 (14) / 12 (14) | 2 / 2 | end / end | 5.6 / 5.8 |
| sixty | 23 (30) / 26 (28) | 40 / 39 | wall budget / wall budget | 23.1 / 23.0 |
| stuck_pair | 5 (8) / 5 (8) | 1 / 1 | end / end | 3.2 / 3.2 |
| stuck_stack | 7 (9) / 7 (9) | 1 / 1 | end / end | 3.0 / 3.1 |
| suction_leak | 12 (15) / 10 (16) | 2 / 2 | end / end | 4.7 / 5.9 |
| thin | 7 (9) / 7 (9) | 3 / 3 | end (2 left) / end (2 left) | 4.3 / 4.4 |
| tight_stack | 12 (12) / 11 (11) | 1 / 3 | end / end (1 left) | 4.4 / 6.4 |
| two_piles | 11 (14) / 12 (14) | 2 / 2 | end / end | 5.7 / 4.9 |
| under_station | 6 (7) / 6 (7) | 3 / 3 | end (1 left) / end (1 left) | 2.5 / 2.5 |
| wrong_on_pad | 10 (11) / 10 (11) | 1 / 1 | end / end | 4.2 / 4.1 |
| sixty_cap8 | - (-) / 32 (35) | - / 32 | - / wall budget | - / 23.2 |
| total, the 30 common | 332 / 333 | 121 / 120 | | |

Reading:
- No regression in the total: good picks 332 on 94e06a7 and 333 on 1b63eb5 over the 30 common scenarios (338 on 6ff0b5a, the 19 to 20 Dec suite), operator items 121 and 120. Against 6ff0b5a the persistent drops of 2 or more are the same as before: reach_edge 7 to 5, dumped_spill 36 to 32 (one more than on 94e06a7), glare_hard 10 to 8, and `sixty` 29 to 26 (both cut at the 1380 s budget); clutter 7 to 13, backs_up 10 to 12, screens_up 10 to 12 and pads_full 22 to 24 are up.
- Against 94e06a7 only calib_off (12 to 10) and suction_leak (12 to 10) lose 2 good picks; `sixty` gains 3 (23 to 26) and pads_full 1. One seed per scenario: 1 to 2 picks is inside the seed spread.
- The point of the run, early -915 or -920 stops: none. Every run ended in "end", "end (n left)" or "wall budget"; the only run with a `RESULT stop reason:` line is controller_error, unchanged (`fault: controller error (code 1, controller error 31) on line to (-56, 407, 150) rpy (175, 4, 121)`). `pads_full` placed all 24 phones on its three pads with 1 operator item (`RESULT accounting: N 24 = placed 24 + operator 0 ...; reconciles`), so the pads-full refusal never had a 25th phone to refuse. `sixty` and `sixty_cap8` ran to the wall budget (26/28 and 32/35 picks ok, 39 and 32 operator items, 33 and 24 phones left) without a stop reason. The ceiling refusal (-920) did not show up either.
- `sixty_cap8` is new on this suite (no earlier column): 32 picks ok of 35 in 23.2 min, cut short at the budget, against `sixty` 26 of 28 in 23.0 min.

## Issue #158 bisect: high40 seed 103 with the pre-scan off, five trees between a39abbe and 62a1eda (2026-12-21, A6000)

The question (#158): pre-scan off is worse on 62a1eda than on a39abbe (set A against the 19 Dec rows). The CPU log diff of PR #160 ranked #2 (aa6f962 against f2c7913), then #75 (1a1e615 against e06d5a7), then #21 (290c4cd) as the suspects. One scenario, `high40` seed 103 (`SEEDS=103 PRESCAN=0 TIMEOUT=3300`, budget 3180 s), the collapse seed of set A, run on the VM after a `git checkout -f --detach` of each commit (`git rev-parse --short HEAD` printed back each time), tag `@off@t<commit>-3300@hs-canada-1`, `@off-rep@...` for a repeat. 08:28 to 11:10 UTC (6 new runs, plus set A's run on 62a1eda; 2 h 42 min of VM time, about $1.4 at $0.51/h). Every run exited 0, no Traceback, none cut short. The per-run rows in the VM's table were lost to the next checkout (a forced checkout resets the tracked results file there); the logs and the per-run JSON under `results/scenarios/` are the evidence.

| tree | merge at the tip | picks ok / tried | skipped | operator items | wall min | log |
|---|---|---|---|---|---|---|
| a39abbe (19 Dec, `@hs-canada-1`, TIMEOUT 1500) | reference | 38/44 | 16 | 4 | 17.2 | `logs/scenario-high40@hs-canada-1-103.log` |
| f2c7913 | #70, the parent of #2 | 40/43 | 26 | 2 | 17.0 | `logs/scenario-high40@off@tf2c7913-3300@hs-canada-1-103.log` |
| f2c7913, repeat | same | 39/44 | 23 | 6 | 17.9 | `logs/scenario-high40@off-rep@tf2c7913-3300@hs-canada-1-103.log` |
| aa6f962 | #2 reject area and cap 8 | 38/47 | 34 | 11 (6 lone phones in reject) | 22.2 | `logs/scenario-high40@off@taa6f962-3300@hs-canada-1-103.log` |
| e06d5a7 | #73 three-state grip | 31/47 | 55 | 16 | 24.8 | `logs/scenario-high40@off@te06d5a7-3300@hs-canada-1-103.log` |
| 1a1e615 | #75 capacity recheck | 32/39 | 70 | 15 | 25.3 | `logs/scenario-high40@off@t1a1e615-3300@hs-canada-1-103.log` |
| 62a1eda (set A) | 1a1e615 plus the 94e06a7 message fix | 17/25 | 88 | 24 | 25.9 | `logs/scenario-high40@off@t62a1eda-3300@hs-canada-1-103.log` |
| 62a1eda, repeat | same | 23/38 | 76 | 22 | 26.0 | `logs/scenario-high40@off-rep@t62a1eda-3300@hs-canada-1-103.log` |

Reading (one seed; the repeats give the spread):
- No single merge is the cause. The two f2c7913 runs agree within a pick (40/43 and 39/44) and match a39abbe's 38/44: the trees before #2 are fine on this seed. #2 itself does not collapse it (38/47); six of its 11 operator items are lone phones in the reject area, which is by design of #2.
- The decline is gradual and the large steps are on single runs: 38 to 31 picks ok between aa6f962 and e06d5a7 (five merges in between: #21, #74, #71, #72, #73), 32 to 17 or 23 between 1a1e615 and 62a1eda, whose code differs only by the 7-line message fix of 94e06a7 in `cell/sorting.py`. So three runs of effectively one code gave 32, 17 and 23: a spread of about 15 picks on this seed, and the 62a1eda pair is poor twice while 1a1e615 is one run.
- Operator items and hover skips rise with each step (2 and 6, 11, 16, 15, 24 and 22 operator items; 26, 34, 55, 70, 88 skips), the signature of the second-look skips of #75 and the refusal paths, but that is the trend of one scenario seed, not an attribution.
- Why the bisect stopped (2026-12-21, orchestrating session): one seed gives about 15 picks ok of run-to-run spread on the same code (1a1e615 against 62a1eda: 32, 23 and 17 picks ok), so neither repeats nor a bisect over 290c4cd, ecc1c26 and 2bdc797 can resolve a step of 10 to 20 picks on one seed; no more bisect runs are queued, and the question goes to the owner as variance, not a regression, unless more seeds say otherwise.
- (Superseded plan, kept for the record) The next step was: repeat aa6f962, e06d5a7 and 1a1e615 once each (three runs, 80 min) to see whether their order holds, then bisect aa6f962 to e06d5a7 over 290c4cd, ecc1c26 and 2bdc797 on seeds 103 and 101 (four to six runs, about 2 h). Confirmation with seed 101 on either side of a merge was not run because no merge was found.


## Overhead D455 pair at 1.2 m, high40 and heap_covered, seeds 101 to 103, on 69778c2 (set E, 2026-12-21, A6000)

Six runs, `TIMEOUT=3300` (budget 3180 s), 11:10 to 12:40 UTC, tag `@d455-1.2m@t69778c2-3300@hs-canada-1`. The tree is the tip of PR #156 (issue #152, branch issue-152-d455-cell), commit 69778c2: base 1b63eb5 plus the D455 optics, noise profile and the 1.2 m lens height (`cell/geometry.py`: `OVERHEAD_CAMERA_MODEL` default D455, `OVERHEAD_CAMERA_HEIGHTS` D455 1.2 m; owner decision 2026-12-21, #162), plus its edits to `cell/scenarios.py` and `scenario-v1.py`. No commit landed on that branch after 69778c2 (checked at the end of the queue; the PR merged at 2bfc5c1 with the tip unchanged). The VM was on 69778c2 before the first start and at the end. The queue exited 0, no Traceback, no stop reason, nothing cut short by the budget. The run uses the tree's defaults (TOPNESS=1, pre-scan off), so the baseline is `@topness@t1b63eb5-3300` (D435 optics at 1.64 m, same seeds, same budget, from the TOPNESS section above); the pre-scan arms are on 62a1eda, not the same tree.

high40: picks ok / tried, operator items, picks under another phone, wall min

| arm | 101 | 102 | 103 | picks ok | operator | under another phone | wall min |
|---|---|---|---|---|---|---|---|
| topness baseline, 1b63eb5, D435 optics at 1.64 m | 32/44, op 11, 24 of 61, 19.2 | 34/43, op 9, 29 of 73, 21.2 | 25/41, op 21, 60 of 86, 27.2 | 91/128 | 41 | 113 of 220 | 67.6 |
| D455 at 1.2 m, 69778c2 | 33/43, op 10, 27 of 73, 19.8 | 37/46, op 6, 27 of 82, 21.9 | 33/47, op 12, 16 of 64, 19.5 | 103/136 | 28 | 70 of 219 | 61.2 |
| pre-scan off, 62a1eda (set A) | 33/41, op 11, 39 of 86, 22.0 | 35/43, op 11, 21 of 68, 20.7 | 17/25, op 24, 52 of 86, 25.9 | 85/109 | 46 | 112 of 240 | 68.6 |
| pre-scan triggered, 62a1eda | 34/45, op 18, 20 of 54, 23.2 | 34/46, op 6, 16 of 53, 22.5 | 33/50, op 12, 39 of 85, 32.0 | 101/141 | 36 | 75 of 192 | 77.7 |
| pre-scan every round, 62a1eda | 24/37, op 17, 22 of 67, 27.5 | 37/46, op 7, 31 of 74, 32.7 | 33/46, op 10, 23 of 68, 33.5 | 94/129 | 34 | 76 of 209 | 93.7 |

heap_covered: picks ok / tried, operator items, picks under another phone, wall min

| arm | 101 | 102 | 103 | picks ok | operator | under another phone | wall min |
|---|---|---|---|---|---|---|---|
| topness baseline, 1b63eb5, D435 optics at 1.64 m | 19/23, op 4, 5 of 30, 8.5 | 20/24, op 5, 5 of 20, 8.1 | 20/22, op 3, 29 of 45, 12.9 | 59/69 | 12 | 39 of 95 | 29.5 |
| D455 at 1.2 m, 69778c2 | 18/24, op 6, 8 of 28, 9.9 | 19/21, op 3, 2 of 30, 8.2 | 20/21, op 3, 17 of 35, 8.4 | 57/66 | 12 | 27 of 93 | 26.5 |
| pre-scan off, 62a1eda (set A) | 18/20, op 2, 13 of 36, 10.1 | 16/23, op 5, 11 of 22, 8.9 | 19/23, op 3, 11 of 32, 9.7 | 53/66 | 10 | 35 of 90 | 28.7 |
| pre-scan triggered, 62a1eda | 5/8, op 14, 5 of 20, 6.2 | 18/25, op 4, 8 of 27, 10.4 | 19/20, op 2, 17 of 37, 12.8 | 42/53 | 20 | 30 of 84 | 29.4 |
| pre-scan every round, 62a1eda | 18/26, op 4, 21 of 44, 18.0 | 15/23, op 7, 8 of 24, 12.5 | 20/21, op 6, 16 of 39, 16.2 | 53/70 | 17 | 45 of 107 | 46.7 |

Reading (three seeds per cell, a cell can spread by 10 to 15 picks, so only large gaps count):
- high40: the D455 pair at 1.2 m is ahead of the D435 baseline at 1.64 m: picks ok 103/136 against 91/128, operator items 28 against 41, picks under another phone 70 of 219 (32%) against 113 of 220 (51%), wall 61.2 against 67.6 min. Two of the three seeds are close (33/43 and 32/44, 37/46 and 34/43); the gap comes from seed 103 (33/47 with 12 operator items against 25/41 with 21), which is also the seed with the large spread in the #158 runs, so this is not shown to be a camera effect.
- heap_covered: level: 57/66 against 59/69 picks ok, 12 operator items in both, under another phone 27 of 93 against 39 of 95, wall 26.5 against 29.5 min.
- Against the pre-scan arms (62a1eda): the D455 run at 1.2 m with no pre-scan has the most picks ok on high40 (103) of any arm, ahead of triggered (101), every-round (94) and off (85, with the 17/25 seed), and fewer operator items (28 against 34 to 46), in 61.2 min against 68.6 to 93.7. On heap_covered it is level with off and every-round (57 against 53 and 53) and 15 ahead of triggered (42, which includes the stopped run).
- Not run: the D455 at 1.2 m with the triggered pre-scan, which the camera-day decision (#150) pairs it with; the numbers above are with the pre-scan off.


## Suite at D455 1.2 m on 69778c2 against the suite on 1b63eb5 (set F block 1, 2026-12-21, A6000)

The 31 scenarios of the 1b63eb5 suite (30 plus `sixty_cap8`), seed 101, `TIMEOUT=3300` (wall budget 3180 s; the 1b63eb5 suite used the default 1500, budget 1380 s), tag `@d455-1.2m@t69778c2-3300@hs-canada-1`, 12:46 to 16:22 UTC, two queues (`heap_covered` is the seed 101 row of set E above). The VM was on 69778c2 (the tip of PR #156, the same code as the merged 2bfc5c1) before the first start and when block 2 was queued. Both queues exited 0, 31 of 31 runs wrote a `RESULT scenario:` line, no log has a Traceback. Each cell is 1b63eb5 (D435 optics at 1.64 m, from the section above) / 69778c2 (D455 at 1.2 m).

| scenario | good picks (tried) 1b63eb5 D435 1.64 m / 69778c2 D455 1.2 m | operator items | stop reason | wall min |
|---|---|---|---|---|
| backs_up | 12 (14) / 11 (14) | 1 / 2 | end / end | 4.6 / 4.5 |
| calib_off | 10 (11) / 10 (13) | 0 / 2 | end / end | 3.6 / 4.8 |
| clutter | 13 (13) / 7 (11) | 4 / 6 | end (3 left) / end (3 left) | 5.3 / 6.1 |
| controller_error | 1 (3) / 2 (3) | 5 / 5 | controller error 31 / controller error 31 | 0.9 / 1.0 |
| dark_backs | 8 (9) / 9 (10) | 8 / 8 | end / end | 3.3 / 4.0 |
| dim | 11 (13) / 12 (14) | 2 / 1 | end / end | 4.7 / 4.9 |
| drop_30 | 7 (20) / 5 (13) | 3 / 3 | end / end (2 left) | 6.4 / 5.1 |
| dumped_spill | 32 (39) / 33 (42) | 11 / 11 | end (5 left) / end (5 left) | 14.2 / 15.3 |
| extreme_yaw | 9 (10) / 11 (11) | 1 / 1 | end / end | 4.1 / 4.3 |
| glare | 10 (11) / 10 (11) | 4 / 4 | end / end | 5.0 / 4.0 |
| glare_hard | 8 (12) / 12 (14) | 1 / 1 | end (1 left) / end | 4.6 / 4.7 |
| heap_covered | 19 (23) / 18 (24) | 4 / 6 | end / end | 8.7 / 9.9 |
| noise_x2 | 10 (15) / 12 (13) | 0 / 1 | end / end | 4.4 / 5.0 |
| noise_x4 | 10 (12) / 10 (10) | 0 / 2 | end / end | 5.3 / 3.5 |
| off_camera | 7 (9) / 7 (9) | 3 / 2 | end (1 left) / end | 3.4 / 3.4 |
| on_edge | 13 (15) / 11 (12) | 3 / 1 | end / end | 6.1 / 5.7 |
| on_end | 9 (9) / 9 (9) | 3 / 2 | end (1 left) / end (1 left) | 2.8 / 2.9 |
| pads_full | 24 (24) / 21 (21) | 1 / 6 | end / end (3 left) | 11.1 / 10.4 |
| pads_preloaded | 9 (11) / 9 (12) | 2 / 3 | end / end | 4.1 / 4.8 |
| reach_edge | 5 (31) / 5 (26) | 7 / 7 | end (5 left) / end (5 left) | 3.5 / 3.3 |
| screens_up | 12 (14) / 11 (12) | 2 / 0 | end / end | 5.8 / 4.9 |
| sixty | 26 (28) / 58 (75) | 39 / 18 | wall budget / end | 23.0 / 32.8 |
| stuck_pair | 5 (8) / 6 (6) | 1 / 0 | end / end | 3.2 / 2.1 |
| stuck_stack | 7 (9) / 7 (8) | 1 / 1 | end / end | 3.1 / 2.4 |
| suction_leak | 10 (16) / 12 (16) | 2 / 1 | end / end | 5.9 / 5.5 |
| thin | 7 (9) / 8 (8) | 3 / 2 | end (2 left) / end (2 left) | 4.4 / 4.3 |
| tight_stack | 11 (11) / 12 (12) | 3 / 2 | end (1 left) / end | 6.4 / 4.4 |
| two_piles | 12 (14) / 11 (12) | 2 / 3 | end / end | 4.9 / 4.3 |
| under_station | 6 (7) / 7 (9) | 3 / 2 | end (1 left) / end (1 left) | 2.5 / 4.1 |
| wrong_on_pad | 10 (11) / 11 (14) | 1 / 1 | end / end | 4.1 / 4.8 |
| sixty_cap8 | 32 (35) / 54 (70) | 32 / 20 | wall budget / end | 23.2 / 41.1 |
| total, 29 scenarios without sixty and sixty_cap8 | 307 / 309 | 81 / 86 | | |

Reading (one seed per scenario: 1 to 2 picks is inside the seed spread, and #158 measured about 15 picks of spread on one high40 seed):
- Without the two sixty runs (whose budget changed from 1380 s to 3180 s, so they are not comparable), good picks are 307 on 1b63eb5 and 309 on the D455 tree over 29 scenarios, and operator items 81 and 86: no regression from the camera change. The sixty runs now end on their own (`sixty` 58 of 75 picks in 32.8 min, `sixty_cap8` 54 of 70 in 41.1 min) instead of at the 1380 s wall budget (26 and 32), which is a budget effect, not a camera effect.
- Down by 2 or more good picks: clutter 13 to 7 (3 phones left, 1 non-phone object gripped, 6 operator items against 4), pads_full 24 to 21 (3 left, 6 operator items against 1, `OVER by 3` in its accounting line; no stop reason), drop_30 7 to 5 (8 drops injected, 2 left) and on_edge 13 to 11. Up by 2 or more: glare_hard 8 to 12, extreme_yaw 9 to 11, noise_x2 10 to 12, suction_leak 10 to 12.
- Stop reasons: the only run with a `RESULT stop reason:` line is controller_error, as on every tree (`fault: controller error (code 1, controller error 31) on line to (48, 454, 150) rpy (-176, 5, -150)`, a different target than the earlier one because the scene differs). No -915 or -920 stop, no `set-down not verified`.
- The scenarios that the D455 at 1.2 m changes in the picture (clutter, pads_full, drop_30) are the ones that lost picks; with one seed each that is a list to repeat with more seeds, not a finding.


## Pre-scan A/B at D455 1.2 m on 69778c2 (set F block 2, 2026-12-21, A6000)

The pre-scan default decision on one tree: `high40` and `heap_covered`, seeds 101 to 103, `TIMEOUT=3300` (budget 3180 s), D455 pair at 1.2 m, tree 69778c2 (VM checked out before the queues were started). Triggered (`PRESCAN=triggered`, tag `@d455-1.2m@prescan-triggered@t69778c2-3300@hs-canada-1`) and every round (`PRESCAN=1`, tag `@d455-1.2m@prescan-every@t69778c2-3300@hs-canada-1`), 12 runs, 16:07 to 20:51 UTC; the off arm is set E (`@d455-1.2m@t69778c2-3300`). Both queues exited 0, no Traceback, no stop reason, nothing cut short by the budget.

high40 at D455 1.2 m, 69778c2: picks ok / tried, operator items, wall min

| arm | 101 | 102 | 103 | picks ok | operator | wall min |
|---|---|---|---|---|---|---|
| pre-scan off (set E) | 33/43, op 10, 19.8 | 37/46, op 6, 21.9 | 33/47, op 12, 19.5 | 103/136 | 28 | 61.2 |
| pre-scan triggered | 41/46, op 8, 23.9 | 36/52, op 12, 28.1 | 31/50, op 14, 31.5 | 108/148 | 34 | 83.5 |
| pre-scan every round | 33/44, op 7, 26.5 | 36/51, op 8, 36.1 | 37/49, op 10, 38.9 | 106/144 | 25 | 101.5 |

heap_covered at D455 1.2 m, 69778c2: picks ok / tried, operator items, wall min

| arm | 101 | 102 | 103 | picks ok | operator | wall min |
|---|---|---|---|---|---|---|
| pre-scan off (set E) | 18/24, op 6, 9.9 | 19/21, op 3, 8.2 | 20/21, op 3, 8.4 | 57/66 | 12 | 26.5 |
| pre-scan triggered | 18/26, op 2, 13.4 | 18/23, op 4, 10.0 | 16/17, op 6, 11.8 | 52/66 | 12 | 35.2 |
| pre-scan every round | 13/20, op 7, 19.3 | 16/24, op 3, 12.4 | 19/21, op 3, 14.4 | 48/65 | 13 | 46.1 |

Reading (three seeds per cell; one `high40` seed spreads by about 15 picks ok on the same code, #158):
- high40: picks ok 103/136 off, 108/148 triggered, 106/144 every round, operator items 28, 34, 25. The three arms are within the per-seed spread of each other; no arm is shown better. The wall cost is clear: 61.2 min off, 83.5 triggered (+36%), 101.5 every round (+66%).
- heap_covered: picks ok 57/66 off, 52/66 triggered, 48/65 every round, operator items 12, 12, 13; wall 26.5, 35.2 (+33%), 46.1 min (+74%). The pre-scan is not ahead of off on the small mound either; the gaps (5 and 9 picks over three seeds) are inside the spread.
- So at 1.2 m on one tree the pre-scan gives no measured gain on these two scenes at three seeds and costs 33 to 74 percent more wall time; triggered is the cheaper of the two modes in every cell. This agrees with the 62a1eda arms above (no arm clearly better than off there either).

## Run-to-run spread, heap_covered on 20c46bd (local card, 2026-12-21 19:39 to 20:11 UTC)

Three repeats of each seed on the same tree and settings (TIMEOUT 3300, tags @spread-r1/r2/r3@t20c46bd-3300, `scripts/spread-queue-v1.sh`), to put a measured spread under the comparison tables; the high40 half ran on the cloud lane (its rows below when it reports). From the RESULT lines: picks ok per seed 101: 20, 19, 19; 102: 19, 19, 16; 103: 20, 21, 20. The spread on this 20-phone scene is 1 to 3 picks per seed, in line with a binomial spread of about 2 to 3 (project review PR #182, finding 3), not the 15 seen on high40 seed 103 in the #158 bisect: that swing is a symptom to trace (reject-area trips, inner-pad drops), not noise.

| seed | picks ok, r1 / r2 / r3 | operator items, r1 / r2 / r3 | picks ok min / median / max |
|---|---|---|---|
| 101 | 20/23 / 19/21 / 19/21 | 6 / 3 / 2 | 19 / 19 / 20 |
| 102 | 19/25 / 19/24 / 16/23 | 4 / 4 / 4 | 16 / 19 / 19 |
| 103 | 20/20 / 21/23 / 20/20 | 1 / 5 / 1 | 20 / 20 / 21 |

Rows:

| heap_covered@spread-r1@t20c46bd-3300 | 101 | 20 | 20/23 | 19 | 2 | 0 | 0 | 2 | 2 | 6 | 14.4 | 13.9 | other 3; skipped (covered) 1; skipped (not seen) 1; strays 2; lone phone in reject 2; loop reports 2 operator item(s); clean-up found 4 strays, re-sorted 1; picks under another phone 12 of 38 while a free one was there; covered skips 15 of 42 hovers, fallback rounds 0 | scenario-heap_covered@spread-r1@t20c46bd-3300-101.log |
| heap_covered@spread-r1@t20c46bd-3300 | 102 | 20 | 19/25 | 28 | 0 | 0 | 1 | 1 | 1 | 4 | 13.5 | 20.5 | other 6; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; strays 1; lone phone in reject 3; loop reports 3 operator item(s); clean-up found 7 strays, re-sorted 2; picks under another phone 23 of 46 while a free one was there; covered skips 27 of 53 hovers, fallback rounds 0 | scenario-heap_covered@spread-r1@t20c46bd-3300-102.log |
| heap_covered@spread-r1@t20c46bd-3300 | 103 | 20 | 20/20 | 19 | 1 | 0 | 0 | 0 | 0 | 1 | 14.2 | 12.7 | skipped (covered) 1; skipped (not seen) 1; clean-up found 1 strays, re-sorted 1; picks under another phone 14 of 38 while a free one was there; covered skips 17 of 39 hovers, fallback rounds 0 | scenario-heap_covered@spread-r1@t20c46bd-3300-103.log |
| heap_covered@spread-r2@t20c46bd-3300 | 101 | 20 | 19/21 | 21 | 0 | 0 | 1 | 0 | 0 | 3 | 13.6 | 13.7 | approach 1; other 1; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; lone phone in reject 3; clean-up found 1 strays, re-sorted 0; picks under another phone 12 of 41 while a free one was there; covered skips 17 of 42 hovers, fallback rounds 0 | scenario-heap_covered@spread-r2@t20c46bd-3300-101.log |
| heap_covered@spread-r2@t20c46bd-3300 | 102 | 20 | 19/24 | 30 | 2 | 0 | 1 | 0 | 0 | 4 | 13.2 | 20.0 | grip 1; other 4; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; lone phone in reject 2; loop reports 2 operator item(s); clean-up found 8 strays, re-sorted 4; picks under another phone 13 of 46 while a free one was there; covered skips 25 of 54 hovers, fallback rounds 0 | scenario-heap_covered@spread-r2@t20c46bd-3300-102.log |
| heap_covered@spread-r2@t20c46bd-3300 | 103 | 20 | 21/23 | 23 | 0 | 0 | 0 | 0 | 0 | 5 | 13.3 | 17.0 | other 2; skipped (covered) 1; skipped (not seen) 1; lone phone in reject 5; loop reports 1 operator item(s); clean-up found 5 strays, re-sorted 0; picks under another phone 13 of 41 while a free one was there; covered skips 18 of 46 hovers, fallback rounds 0 | scenario-heap_covered@spread-r2@t20c46bd-3300-103.log |
| heap_covered@spread-r3@t20c46bd-3300 | 101 | 20 | 19/21 | 13 | 0 | 0 | 0 | 0 | 0 | 2 | 13.8 | 7.3 | other 2; skipped (covered) 1; skipped (not seen) 1; lone phone in reject 2; loop reports 1 operator item(s); clean-up found 2 strays, re-sorted 0; picks under another phone 6 of 32 while a free one was there; covered skips 9 of 34 hovers, fallback rounds 0 | scenario-heap_covered@spread-r3@t20c46bd-3300-101.log |
| heap_covered@spread-r3@t20c46bd-3300 | 102 | 20 | 16/23 | 28 | 0 | 0 | 1 | 2 | 2 | 4 | 13.4 | 19.1 | other 7; skipped (covered) 1; skipped (not seen) 1; wrong pad 1; strays 2; left 1; lone phone in reject 1; loop reports 3 operator item(s); clean-up found 5 strays, re-sorted 1; picks under another phone 26 of 46 while a free one was there; covered skips 26 of 51 hovers, fallback rounds 0 | scenario-heap_covered@spread-r3@t20c46bd-3300-102.log |
| heap_covered@spread-r3@t20c46bd-3300 | 103 | 20 | 20/20 | 19 | 1 | 0 | 0 | 0 | 0 | 1 | 14.1 | 12.1 | skipped (covered) 1; skipped (not seen) 1; clean-up found 1 strays, re-sorted 1; picks under another phone 15 of 38 while a free one was there; covered skips 17 of 39 hovers, fallback rounds 0 | scenario-heap_covered@spread-r3@t20c46bd-3300-103.log |


## Run-to-run spread, high40 seeds 101 to 103, three repeats on 20c46bd (set F block 3, 2026-12-21 to 22, A6000)

Nine runs: `high40` seeds 101, 102, 103, three repeats each (`@spread-r1`, `@spread-r2`, `@spread-r3`, tag `@spread-r<n>@t20c46bd-3300@hs-canada-1`), `TIMEOUT=3300` (budget 3180 s), tree 20c46bd (the merged tip of fix/wrist-cam-tilt; it adds #165 fiducials, off by default, and #170 tall-pile heights, which act only above a 0.10 m measured top), the VM checked out and printed back before the queues were started, 20:58 to 00:24 UTC, three queues sharing the GPU lock. All three queues exited 0, no Traceback, no stop reason, nothing cut short by the budget. Pre-scan off, D455 pair at 1.2 m (the tree's defaults). The heap_covered half of the study runs on the local card (same tags without `@hs-canada-1`).

Per seed, picks ok / tried, operator items, wall min per repeat, then min / median / max over the three repeats:

| seed | r1 | r2 | r3 | picks ok min / median / max | operator items min / median / max | wall min (min / max) |
|---|---|---|---|---|---|---|
| 101 | 33/42, op 10, 20.6 | 31/43, op 9, 20.0 | 30/37, op 10, 19.9 | 30 / 31 / 33 | 9 / 10 / 10 | 19.9 / 20.6 |
| 102 | 36/43, op 6, 24.1 | 35/46, op 10, 19.9 | 39/46, op 5, 18.6 | 35 / 36 / 39 | 5 / 6 / 10 | 18.6 / 24.1 |
| 103 | 34/49, op 11, 28.4 | 37/47, op 9, 23.9 | 36/44, op 13, 28.1 | 34 / 36 / 37 | 9 / 11 / 13 | 23.9 / 28.4 |

all nine: picks ok 30 / 35 / 39, operator items 5 / 10 / 13; per-seed range (max minus min): 101: 3, 102: 4, 103: 3

Other trees, same seeds, one run each, for scale (picks ok / tried, from the sections above): 1b63eb5 topness 32/44, 34/43, 25/41; 69778c2 pre-scan off 33/43, 37/46, 33/47; 62a1eda pre-scan off 33/41, 35/43, 17/25; seed 103 on 62a1eda also 23/38 (repeat). There is no earlier run of these seeds on 20c46bd.

Reading:
- On one tree the three repeats of a seed spread by 3 to 4 picks ok (101: 30 to 33, 102: 35 to 39, 103: 34 to 37) and by 1 to 5 operator items (median 10, 6 and 11): much less than the 15 picks seen between 1a1e615, 62a1eda and its repeat (32, 17, 23 on seed 103), which were different trees or a tree with different timing. With three repeats per seed the range is an underestimate of the true spread (a range of three draws catches about 80 percent of it at best), so read 3 to 4 as a floor and the 15 as a ceiling.
- Seed 103 on 20c46bd (34, 36, 37) is far above seed 103 on 62a1eda (17, 23): the 62a1eda collapse did not reproduce on this tree; whether the code since 62a1eda (#165, #170, the D455 default, #98 and #66 layers) is the cause was not isolated and the earlier trees were not rerun here.
- For comparison tables: treat a difference of 5 picks ok on one seed, or 15 over three seeds summed, as inside the spread on this tree; that bounds the earlier A/B tables (pre-scan, TOPNESS) from below and not from above.
