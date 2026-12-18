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

_(empty: every code or setting change made during the campaign, with the run that motivated it and the
numbers before and after, goes here.)_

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
(seeded seal-leak injection), `tests/test_scenarios.py` (31 tests, suite 520 green). Not run: every scenario has only
been checked as data and geometry; nothing has met the renderer or physics. Untested on the GPU and likely to need a
first-run fix: the welded pair (a PhysX fixed joint added at run time), the torus and tray clutter colliders, the
glare lamp's intensity and angle (5000, 6 deg off vertical, a guess), the lean angle of `on_edge`. Needs the loop
changes in sorting.py that were not touched here: releasing a gripped object that is not a phone (`clutter`) and any
cap or warning on a pad's stack height (`pads_full`). `drop_30` skips itself until the drop-recovery branch is
merged (SimArm.set_drops). Start with `scripts/scenarios.sh` (all 19, seed 100), or one scenario for a first look.

## Scenarios

| scenario | what it exercises | what a sound system does |
|---|---|---|
| `screens_up` | every phone face up: only screens show to the overhead and the wrist (N 10) | screens route through the station; unknown for any it cannot place, never a wrong pad |
| `backs_up` | every phone face down: every back shows its logo and camera bump (N 10) | picked straight to the brand pad with few detours |
| `on_edge` | a third of the phones stand on a long edge or lean on a neighbour (N 12) | skip or leave the tilted ones; no cup closing on a vertical edge, no fling |
| `tight_stack` | 12 phones dropped on a 0.10 m patch, three or four deep (N 12) | pick from the top down; covered phones held until uncovered |
| `reach_edge` | phones along the reach boundary, some just outside it and one beside the frame upright (N 13) | pick the reachable ones; leave the unreachable ones after two misses and report them |
| `off_camera` | three phones outside the overhead camera's footprint but inside reach (N 9) | never seen by the overhead; picked only if a wrist scan at the end finds them, else left and reported |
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
| `pads_full` | 24 phones of one brand: one pad's stack grows to 24 (N 24) | the set-down height rises with the stack; shows where it fails (reach in z, cap, instability) |
| `sixty` | 60 phones on the standard patch (N 60) | throughput and the pile's heap behaviour; many covered phones held back |

## Scenario runs

| scenario | seed | N | picks ok | skipped | unknown | wrong pad | drops | strays | operator | cycle s | wall min | failure causes | log |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
