# Area 3: the arm-transit ceiling check for the 1.2 m quad (issue #1)

Question: the owner decided four D435s straight down at 1.2 m (PLAN.md "Overhead layout") on condition that the
arm never crosses the camera underside. The 850 reaches about 1.414 m straight up (tool tip) and the frame's camera
rule is an underside at 1.50 m or higher, so a 1.2 m mount is only safe if the sorting loop's own moves stay under it.
Camera at 1.2 m (lens reference) with a 30 mm body (`CAMERA_BODY_M`) puts the underside at about 1.17 m: that is the ceiling used.

## What was built
- `cell/link_watch.py` (committed from the area-3-quad-low WIP): forward kinematics of the arm from the stage's
  revolute joints (`ChainFK`, hull points of every link and the tool), `CeilingCheck` (checks each planned joint-space
  transit by FK along the straight joint path every 2 degrees, before it runs), `LinkWatch` (per-frame variant, not
  wired in here), phase classifier from the call stack.
- `SortSettings.ceiling_z_m` / `ceiling_raise` hook it into `SimArm.set_servo_angle` (`transit_checks`); detection
  only, the motion is not changed. `scenario-v1.py` takes `CEILING_Z_M=1.17` and writes `ceiling` into its row JSON
  (highest point per phase, crossings with their events). `tests/test_link_watch.py`: 7 tests on a synthetic chain.

## Run
`CEILING_Z_M=1.17 SEED=100 HEADLESS=1 STATION=1 SCENARIO=heap_covered python scenario-v1.py`, under the GPU lock
(log `logs/ceiling-heap_covered-100.log`, row `results/scenarios/heap_covered@ceiling-100.json`). The scenario is the
full detector pipeline on 20 phones in a mound: picks_ok 20/24, 3 to the unknown bin, 0 wrong pad, 0 drops, wall 8.7 min.

| phase | highest planned point of any link or the tool (m) | margin to 1.17 m (mm) |
|---|---|---|
| station detour | 0.889 (link3, at x 0.064, y -0.094) | 281 |
| transit to pile | 0.884 | 286 |
| carry | 0.884 | 286 |
| loop other | 0.880 | 290 |
| park | 0.878 | 292 |
| unit set-back | 0.808 | 362 |

83 planned joint transits checked, 0 would cross 1.17 m. The overall highest point is the elbow (link3), at 0.889 m, 281 mm
under the ceiling and 611 mm under the 1.50 m rule. Its xy is within 0.1 m of the base, nowhere near a
quad camera (cameras at x +-0.55, y +-0.457), so the arm is also never under a camera body when it is that high.

## high40 seed 100 (second run; the first crashed)
`SCENARIO=high40`, same settings, log `logs/ceiling-high40-100-run2.log`, row `results/scenarios/high40@ceiling-100.json`: picks_ok 40/44, 3 unknown,
0 wrong pad, 0 drops, wall 21.3 min. 179 planned joint transits, 0 cross 1.17 m. Highest point 0.903 m (link3, clean-up scan, at x -0.036, y -0.152),
267 mm under the ceiling. Per phase: transit to pile 0.893, station detour 0.890, clean-up station detour 0.884, carry 0.883, loop other 0.882,
park 0.876, unit set-back 0.820. Over both runs the maximum is 0.903 m, margin 267 mm.

## Not covered
- Only joint-space transits are checked (`set_servo_angle`); Cartesian lines (`set_position`: the pick descent, the
  lift, the set-down) are not. They run with the tool within about 0.5 m of the table, where the links are far lower than the
  transits above, so they cannot be the maximum, but this is reasoning, not a measurement.
- Two scenarios at seed 100. The first high40 seed 100 run on this tree crashed Isaac (an `ld.so` dl-close assertion
  after 78 clean-up tries, no summary printed; logs/ceiling-high40-100.log) before the check's summary printed, so it
  has no numbers; the rerun above is the high40 result. The check now logs every new per-phase maximum as a `RESULT ceiling high:` line.
- The 1.414 m reach is the straight-up pose, which the loop never plans; a human jogging or a fault recovery could still reach it.

## Verdict
The 1.2 m decision holds for the routine loop: the highest point on a full detector-pipeline sort is 0.889 m (heap_covered) and 0.903 m (high40), 267 mm under the
1.17 m underside, with no transit crossing it. It does not hold against the arm's full reach (1.414 m), so a planner
ceiling is still worth having as a guard: set `SortSettings.ceiling_z_m=1.17` with `ceiling_raise=True` in sim now, and
put the same limit into the Viam / SDK planner (a joint limit on joints 2 and 3 or a Cartesian z limit on the tool) before
the quad is mounted. Reaching 1.17 m would need link3 about 280 mm higher than anything the loop plans.

## Hand-over
Done: link_watch committed with tests, the check wired into SortSettings and scenario-v1, two full runs measured. Not done: Cartesian lines, the real arm. Next: the controller-side z limit.
