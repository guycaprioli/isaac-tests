# Area 11: edge cases and limits (overnight campaign, started 2026-12-18)

The sorting system's limits and the odd situations it does not handle yet, found by running the headline
pipeline (`scenario-v1.py`: catalogue phones, YOLO detector perception, RealSense depth noise, brand
classifier `runs/classify-v2`, the under-view station, brand pads plus the unknown bin, no ground truth in
the loop) on one deliberately awkward situation at a time. Each run is one pile, one seed, one scenario;
the rows below are appended by `scripts/scenarios.sh`, one per run, and each run's full record is
`results/scenarios/<scenario>-<seed>.json` with the overhead frame before and after.

## Morning summary

First baseline: all 21 scenarios at seed 100, run 01:21 to 02:40 from a frozen copy of the tree before the fixes below
(rows in "Baseline run", frames, JSON and logs in `results/baseline/`). Reruns of the failed ones from the fixed tree are
in the Change log and in "Scenario runs" (this update is written at 02:45; reruns of tight_stack and noise_x4 were still
queued for the GPU, the rest of the list follows).

- Passed cleanly (10/10 or all picked, 0 wrong pad): dim, screens_up, backs_up, noise_x2, calib_off, suction_leak (3 leaks injected, all retried), glare (4 of 10 to unknown, 0 wrong), dark_backs (8 of 8 to unknown, 0 wrong), off_camera (6 of 6 seen picked, the 2 unseen reported), sixty (57 of 57 picked in 20.6 min, 4 unknown, 3 left), on_edge (11 of 11, 1 left), heap_covered (19 of 19, 1 left), controller_error (stopped at once on code 31, 4 left).
- Exposed a limit: the stack. pads_full reached 1 of 24 and tight_stack 1 of 12 (the covered test skipped 53 of 54 and 29 of 30 hovers); noise_x4 0 of 10 (26 of 26 hovers covered). No fallback round fired in any run (0 of 0).
- Exposed a bug: (1) dumped_spill and reach_edge crashed with `ValueError: negative dimensions` at hover 3 (fixed before the baseline, 16a3111); (2) the hold on a covered phone was keyed at the wrist-shifted position, so the next overhead frame re-offered the same phone as a new one and burned the 30 tries (tight_stack, pads_full, noise_x4 share the signature; fixed in bfca867); (3) cover test used a fixed 3 mm height regardless of depth noise (fixed in 88c22b8); (4) clutter: 4 of 10 picked, 3 non-phone objects gripped and 6 phones wrong-object, loop change pending (a gripped non-phone is not released); (5) drop_30: 8 of 14 attempts, 6 drops injected, clean-up found 4 strays and re-sorted 2, 2 strays remain, 1 on unknown; (6) stuck_pair: 2 wrong-pad phones (pixel_3 google and iphone_6 apple ended on the other pad): the welded pair was carried as one and the oversize check did not stop it, needs a deeper look.
- Harness at fault: the first runs of the campaign exited 127 (pxr loaded before Kit, ICU on LD_LIBRARY_PATH): fixed in 76a0858, 033e226. off_camera "left 2" is by design (only cam1 is simulated).

### For the owner to decide

- The 12-phone pad cap (`SortSettings.max_stack`) and what happens when a pad is full (now: the phones go to the operator); the baseline never reached a full pad, so the cap is untested.
- The glare lamp intensity (5000, 6 degrees off vertical) and the lean angle of on_edge are guesses; glare put 4 of 10 on unknown and 0 on a wrong pad, so the lamp may be too weak to break anything.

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

pads_full with #3 and #5 only (before #7): 20/20 picked, 12 covered skips of 32 hovers, 3 unknown, 1 drop, 1 stray, 8 for the operator, apple pad at 16 phones.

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
