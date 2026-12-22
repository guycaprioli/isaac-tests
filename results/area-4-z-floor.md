# Area 4: a software z floor per region (issue #118, FMEA E8)

Branch `issue-118-z-floor`, cut from `fix/wrist-cam-tilt` at 020d61d. CPU only: no simulator, camera, arm or
controller run was made for this work.

## The owner decision
PLAN.md row "Software z floor per region" (2026-12-22, Phase 2 plan Q15 option a, FMEA decision 3): a software z
floor per region before arm day; a move below it is refused with its own stop code, like the ceiling refusal (-920).
Before this, `TCP_LIMITS_850_MM` let a TCP target go down to -400 mm on the SDK path, so a height that failed low, a
wrong TCP offset or an empty spot could send the tool into the table top with nothing refusing it.

## FMEA first
Commit 51bdb09 amends row E8 of `docs/fmea-review-2026-12-20.md` before any code: failure mode, effect, detection and
response for the floor as built, and what it does not cover. No other row was touched.

## What the floor does
- `cell/arm.py`: `TABLE_TOP_Z_M = 0.0` (the tabletop is world z 0, which is also the SDK base frame's z 0, see
  `cell/geometry.py`), `FLOOR_MARGIN_M = 0.005`, `DEFAULT_FLOOR_Z_M = -0.005`. `Arm.floor_z_m` is the floor outside
  every region; `Arm.floor_regions` holds `FloorRegion` rectangles (centre, yaw of the long side, size, own floor).
  Where a point lies in more than one region the highest floor holds.
- Regions: `floor_regions_for_zones(zones)` makes one per zone from `cell.geometry.pad_layout()` (default) or the
  zones a sort gets, sized by `cell.geometry.zone_size` (pads 170 x 90 mm, reject area 200 x 140 mm, legacy zones
  220 x 130 mm). Each region's floor is its surface minus the margin; the surface defaults to the tabletop (the pads
  and the reject area are painted on the table, owner 2026-12-22), and `surfaces_m={name: z}` sets a raised or
  measured surface per zone (for the cell profile, #184).
- Refusal: `CODE_FLOOR = -921`, next to the ceiling's -920 (taken codes checked: -901..-907 `cell.guarded`,
  -911..-918 `cell.sorting` and `cell.pile_top`, -920). A target below the floor returns -921 before anything is sent,
  prints one line `RESULT floor refused: ... would take the TCP to z Z mm, D mm below the F mm floor (region); target
  [...]; code -921, nothing sent`, and is kept in `arm.floor_refusals`. At the floor passes.
- `cell/motion_outcome.py`: -921 is a fault (`fault_kind` "floor refusal"); negative, so auto-recovery never clears
  it and the run stops with a stop reason.
- Where it is checked: inside `Arm.check_ceiling_poses`, which every wrapper already calls on every Cartesian target
  (FakeArm, SimArm and RealArm `set_position`, MirrorArm `set_position`, ViamArm `set_position`, the joint-space
  transit target in RealArm, SimArm, ViamMirrorArm and `Arm.move_joint_space_to_pose_rpy_mm`). The floor rides on the
  ceiling's call sites, so no new call was added to a wrapper. RealArm `_ceiling_pose` and MirrorArm `set_position`
  skipped resolving the target when the ceiling was off; they now skip only when both are off
  (`Arm.pose_limits_off()`). The dry-run RealArm's stand-in FakeArm has its floor off, as its ceiling, so a refusal
  is not counted twice. ViamArm needed no edit (same one-line pattern).
- `arm.set_floor(None)` switches the floor off, regions included, for a script that must go lower;
  `arm.set_floor(z, regions)` sets it. `arm.set_floor_for_layout(zones, surfaces_m=None)` sets the tabletop floor
  and the zone regions and logs `RESULT floor: TCP z floor -5.0 mm (table top 0.0 minus 5.0), 19 regions (highest
  -5.0 mm); below it a move is refused, code -921`.
- `cell/sorting.py`: one call at the start of `sort_pile`, `arm.set_floor_for_layout(zones, log=log)` (for any arm
  whose class has it), so a run starts with the floor on even if an earlier script switched it off.

## The margin: 5 mm, and the evidence that it refuses no legitimate move
The lowest commanded TCP z of routine moves, from the code and from the run logs in `logs/` (763 `.log` files read,
read-only; the scan scripts were scratch files, not committed):

| Move | Lowest TCP z | Where |
|---|---|---|
| Cup grip (est top + `approach_mm` 2) | 8.4 mm | 872 `pick descent` lines; lowest `demo-record-base-high40.log` (est top 6.4 mm) |
| Cup grip, guard records | 8.85 mm | 581 `guard {"kind": "pick"}` records; lowest `scenario-high40@audit_old-100.log` |
| Cup in-pick retry (`retry_lower_mm` 1.5 lower; not logged) | 6.9 mm | derived from the 8.4 mm grip |
| Cup set-down (est top + `place_clearance_m` 4 + carry) | 10.7 mm | reject area, `scenario-clutter@post21-101@hs-canada-1-101.log` |
| Jaw set-down (carry 1 mm) | 5.0 mm | 5922 `set-down at` lines in all; `scenario-clutter@tool-fingers@camy@bodyhidden@v3-100.log` and two `tool-bio` logs |
| Jaw grip on a phone flat on the table | 1.0 mm | `cell.tools.jaw_grip_depth`: the pads stop 1 mm over what the phone rests on |
| Jaw in-pick retry | -0.5 mm | the 1.0 mm grip less 1.5 mm; also the lowest target the CPU test suite commands (`tests/test_tools.py::test_fingers_close_on_nothing_is_a_failed_grip_with_a_retry`) |
| Nudge of the last phone | 20 mm | `nudge_phone`: never under 20 mm |
| Guarded descents | never below their `z_end` | `cell.guarded.guarded_descent` (the press stops at `z_end`) |

In `scenario-high40@c158-before@te277e97-3300@hs-104.log` (the example named in the brief) the lowest set-down target
is 15.0 mm over 33 set-downs; its picks log no grip height.

The lowest legitimate target is -0.5 mm (a jaw retry on a phone flat on the table); the lowest for the cup the cell
will use is 6.9 mm. A 5 mm margin puts the floor at -5.0 mm: 4.5 mm under the jaw retry and 11.9 mm under the cup's
lowest. The 4.5 mm also leaves room for a jaw grip on a phone whose top is read a few mm low (the lowest top read in
the logs is 6.4 mm; the true thickness of that phone was not looked up). I instrumented the whole CPU suite (1179 tests, `check_floor_poses` wrapped): 1899 checked targets, none
refused, lowest -0.5 mm.

What 5 mm does not catch: an error that puts the target less than 5 mm (cup: less than 7 mm counting the 2 mm
approach) under the surface. The guarded descent (E1) and the controller boundary (arm day D) are the layers for that.

## Tests
`tests/test_arm_floor.py`, 26 tests, fake arm and stubs only:
- default (-5 mm) and validation, `set_floor(None)`, the code (-921, not taken, a fault, never auto-recovered);
- regions from the pad layout (19, sizes from `zone_size`, long side along the yaw), the highest of overlapping
  regions;
- refusal below the table floor and below a raised pad and reject area, each with its region named, nothing moved;
  relative and partial targets resolved first; every pose move and the transit target; any waypoint;
- no refusal at the heights in the table above (8.4, 6.9, 5.0, 1.0, -0.5 and 2.0 mm) at the pile centre, every pad
  centre and all nine reject spots;
- `sort_pile` sets the floor at start (after a `set_floor(None)`), and a pick whose top is read 30 mm under the
  table stops the run with -921 and the arm never goes under the floor;
- RealArm dry run and over a stub controller (nothing reaches the controller, not even the IK), with the ceiling off
  too; ViamArm with a mocked transport; SimArm, MirrorArm and ViamMirrorArm with their Isaac parts stubbed.

`scripts/check.sh` (no `--smoke`): 1205 passed, 2 skipped (Isaac venv), 9 passed (Viam venv), CHECK OK.

## Not done, and what has not been checked
- **No simulator run has checked the floor against a full sort.** The evidence above is code and existing logs. One
  headless GPU smoke run (for example `scripts/check.sh --smoke`, or one `scenario-v1.py` high40 seed) is needed before
  the merge, to show no `RESULT floor refused` line on a routine sort.
- A raw joint move (`set_servo_angle`) is not checked against the floor, only pose targets. A straight line that
  crosses from one region into a higher one is checked at its ends; today every region is at the tabletop, so the
  floors are equal and the end check covers the line.
- The station box is not a region: no target goes into it, and a rim-height floor there would be new behaviour
  without its own FMEA row.
- The real tabletop's z in the SDK base frame and the real pad surfaces are not measured; `TABLE_TOP_Z_M` and
  `surfaces_m` take them when the cell profile (#184) has them.
- Root experiment scripts were not each audited for targets below -5 mm; a grep of their pose calls found none. A
  script that needs to go lower calls `arm.set_floor(None)`.

## Hand-over
Done: a software z floor in every arm wrapper, the tabletop minus 5 mm everywhere and each pad and the reject area at
its own surface minus 5 mm, refused before sending with code -921, a fault in `cell.motion_outcome`;
`arm.set_floor(None)` switches it off and `sort_pile` sets it at start; FMEA E8 amended first; 26 new CPU tests,
`scripts/check.sh` green (1205 passed). The 5 mm margin sits 4.5 mm under the lowest legitimate target found (a jaw
retry at -0.5 mm; cup 6.9 mm), from 872 pick, 581 guard and 5922 set-down log lines and the code. Not done: a
headless GPU smoke run of a full sort with the floor on (needed before the merge), joint-path checking, the station as
a region, measured surfaces. Merge note: PR #196 (issue #158) changes `cell/arm.py`, `cell/arm_real.py`,
`cell/arm_mirror.py`, `cell/sorting.py` and `docs/fmea-review-2026-12-20.md` heavily; this branch touches the same
files in small places (the floor block after the ceiling block in `cell/arm.py`, one line each in `arm_real.py` and
`arm_mirror.py`, one call at the top of `sort_pile`, row E8), so whichever merges second rebases. The next step starts
with the smoke run, then the cell profile's measured table and pad surfaces (#184) into `TABLE_TOP_Z_M` and
`surfaces_m`.
