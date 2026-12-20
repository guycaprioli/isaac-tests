# Area 4: surface-aligned pick in the loop (issue #21, branch issue-21-tilt-pick, 2026-12-19)

Owner, 2026-12-19 22:50: align the tool to the surface being picked BY DEFAULT and do not depend on the
suction cup's compliance unless required; the bench seal measurement only sets the threshold. The study,
the seal model and the reach map are in results/area-4-tilt-pick.md; this file is the loop change and the
before/after runs.

## What was built

Policy (all `SortSettings`, on by default; `SortSettings(tilt_approach=False)` is the one-line way back to
the old vertical loop; in scenario-v1 `TILT_PICK=0`):

- The face's tilt and its direction come from the wrist plane fit at the hover (new
  `Detection.tilt_dir_deg`, the direction the outward normal leans; `WristDepthRefiner` sets it with
  `tilt_deg`); the overhead face fit is the fallback (detector, cloud and mask perceptions, and
  `GroundTruthPerception` from the phone's z axis). The detector at real-camera noise reports tilt 0 and no
  direction from the overhead ("locate" policy), so in the scenarios the wrist decides.
- Above `tilt_align_min_deg` (3) a cup tool is turned toward the face normal by up to `tool_tilt_max_deg`
  (20, the gripper body's limit): `cell.tilt_pick.plan_tilt` asks the arm's IK (the controller oracle in the
  sim) for `tilt_yaw_candidates` (12) tool yaws 30 deg apart (the cup is round), keeps the one whose
  solution at the hover keeps joint 5 at least `wrist_margin_deg` (10) off zero, then the least joint travel,
  refuses a yaw whose hover-to-contact line would turn joint 4 or 6 by more than a quarter turn, needs every
  joint `tilt_ik_margin_deg` (2) inside the 850's limits at both ends, and steps the tilt down by
  `tilt_step_deg` (5) when nothing is reachable. No IK on the backend (FakeArm, a dry run): the pose is taken
  unchecked (the reach map found every pose over the pile reachable to 40 deg).
- The motion: at the hover a joint-space move (`Arm.move_joint_space_to_pose_rpy_mm`, new: IK, nearest
  branch, `set_servo_angle`) to the tilted pose on the tool axis at hover height; one straight line along
  the axis (`Arm.move_to_pose_rpy_mm`, new) to the contact point, the cup `approach_mm` (2 mm) off the face
  centre; grip (a retry goes `retry_lower_mm` further along the axis); the same line back; the tool levelled
  at the hover in joint space; from there the loop is unchanged. The carried phone's sag (`held_sag_m`) takes
  the residual (face tilt minus tool tilt), not the face tilt.
- The vertical descend stays for faces at or under 3 deg, faces with no direction, jaw tools, and faces whose
  tilt cannot be reached at all while the residual is within the cup's working limit.
- Defer: a face over `defer_tilt_deg` (28.5 = the 20 deg cap plus the stiff cup's 8.5 deg working residual),
  or one the IK cannot bring within 8.5 deg, is skipped at the hover and held until the pile changes, with no
  miss counted (`PickResult.deferred_tilt`, `PhoneLedger.defer_tilt`). The rank (`Perception.pick_order`, and
  `topness.RankedPerception`) puts only phones past 28.5 deg last with the approach on (the old 10 deg rule
  with it off).
- Last item (PLAN.md "Phone on its edge"): when the deferred phone is the only one left on the table,
  `tilt_last_item` decides: "nudge" (default) tries at the reachable tilt when the residual there is under the
  cup's no-seal angle (10.4), else pushes its top edge over with a vertical tool (`nudge_phone`; unguarded,
  `tilt_max_nudges` 2 per run, then "try") and the overhead is re-read at the next look; "try"; "leave".
- The sim seal (`cell/tools.py`, `cell/arm_sim.py`): `ToolSpec.seal_full_deg` / `seal_none_deg` (A 4.8, B
  10.4 deg on cup30, vacuum5, vacuum5_dp15 and `cup_spec`; estimates until the bench replaces them, e.g. with
  `dataclasses.replace`). After a grip, each cup on a phone measures the angle between its axis and the
  phone's face normal: at B and over the cup opens; between A and B it opens with probability 1 - seal
  fraction (cos^2 roll-off; seeded, `SimArm.set_tilt_seal(on, seed)`); `SimArm.tilt_seal = False` restores
  the any-tilt seal (scenario-v1 `STIFF_SEAL=0`). The grip event and the after-grip line carry the residual.
- scenario-v1: `TILT_PICK`, `STIFF_SEAL` (both default 1), `VERBOSE=1` (every loop line in the log); the JSON
  records carry `pick_tilt_deg`, `tilted`, `tool_tilt_deg`, `residual_deg`, `deferred_tilt`, `nudged`,
  `gripped`, the move codes, and the row `tilt_unsealed` and `setdown_faults`. `tilt-loop-stats-v1.py`
  prints the table below from the JSON rows.

Tests (CPU, no simulator): tests/test_tilt_pick.py (plan: full alignment and the axis line, capped at 20,
IK step-down to 10, deferral with the reachable pose kept, vertical fallback, no-IK backend, the wrist-clear
yaw), tests/test_sorting.py (3 deg vertical; 20 deg leaning +y: joint move to a pose whose axis is within 0.5
deg of -normal at hover height, line to the contact 2 mm off the face, line back, levelled before any
transit; IK refusing over 10 deg gives 10; `tilt_approach=False` and an unknown direction reproduce the
vertical move list exactly; a 35 deg phone deferred without a miss and picked after the others; the last
phone on edge nudged once, then tried; a 29 deg last phone tried at 20 (residual 9 under 10.4), not nudged;
no nudge while another phone is on the table; the residual sets the carry sag), tests/test_tools.py (the
seal angles on every cup spec, the switch-off and a bench replacement), tests/test_perception.py (the tilt
direction of a phone rolled 20 deg, face up and down; the rank key with the approach on and off).

## Before/after runs (scenario-v1, the stiff seal on in both arms)

Each pair: the same scene, seed and settings, `STIFF_SEAL=1` in both, `TILT_PICK=0` (the vertical loop)
then `TILT_PICK=1`; `VERBOSE=1`; detector perception at RealSense noise, the controller oracle attached,
station on; headless under the GPU lock (owners `issue-21-tilt-*`), run from a detached checkout of this
branch so edits during the queue could not leak into a run. "high30" is `SCENARIO=high40 N_PHONES=30
SEED=100` (the high pile kind at 30 phones; the owner's iPhone 6 case was the demo replay at seed 12, which
was not rerun). WALL_BUDGET_S 1320 (high30) and 900 (on_edge). The table is `python tilt-loop-stats-v1.py
logs/scenario-<run>.log ...`; a "try" is a hover that went to the descend (skips are separate); "face tilt"
is the wrist refine's at the hover.

| run | tree | placed (truth) | picks OK / tries | skips | tilted picks (OK) | deferred | nudged | tries at >= 10 deg | of those sealed | sealed at >= 10 deg that failed or dropped | no seal at >= 10 deg | code-100 picks | OK cycle mean / median s | set-down faults | sim tilt-unsealed grips | sim s | wall min |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| high30 vertical (cut short) | aa6f962 + branch (d835265) | 3 | 5 / 42 | 27 | 0 | 0 | 0 | 32 | 0 | - | 32 | 1 | 12.0 / 12.2 | 0 | 72 | 522 | 22.3 |
| high30 aligned (cut short) | same | **19** | 20 / 23 | 38 | 22 (19) | 0 | 0 | 12 | 11 | **0 (0 %)** | 1 | 0 | 14.3 / 14.1 | 0 | 2 | 568 | 22.5 |
| high30 vertical (cut short) | before the reject-zone merge (3970ff3) | 4 | 4 / 47 | 20 | 0 | 0 | 0 | 38 | 0 | - | 38 | 1 | 11.9 / 11.4 | 0 | 82 | 534 | 23.2 |
| high30 aligned | same | **29 of 30** | 29 / 31 | 19 | 21 (19) | 1 | 0 | 8 | 8 | **0 (0 %)** | 0 | 0 | 14.2 / 13.8 | 0 | 0 | 573 | 21.9 |
| high40 vertical (cut short) | d835265 | 5 | 5 / 31 | 42 | 0 | 0 | 0 | 22 | 0 | - | 22 | 0 | 11.9 / 11.5 | 0 | 52 | 531 | 23.4 |
| high40 aligned (cut short) | d835265 | **24** | 25 / 27 | 32 | 21 (20) | 0 | 0 | 19 | 19 | 1 (5 %): the unit check's set-back of a two-phone unit, not a seal loss | 0 | 0 | 14.2 / 14.2 | 0 | 0 | 592 | 23.5 |
| on_edge vertical | d835265 | 6 | 9 / 18 | 8 | 0 | 0 | 0 | 6 | 0 | - | 6 | 0 | 13.7 / 14.5 | 0 | 10 | 282 | 5.9 |
| on_edge aligned | d835265 | **10 of 12** | 11 / 12 | 8 | 4 (4) | 0 | 0 | 1 | 1 | 0 (0 %) | 0 | 0 | 13.3 / 13.2 | 0 | 0 | 241 | 4.9 |

Face tilts of the OK picks at 10 deg and over: high30 aligned on d835265 11, 12, 13, 15, 15, 16, 16, 20, 20,
24, 28 deg; on 3970ff3 11, 11, 13, 15, 18, 18, 19, 23 deg; on_edge 12 deg. The two high30 trees differ by the
reject-zone merge (18 pads, cap 8, fill-in-order); both arms of a pair ran on the same tree.

What the numbers say:
- With a stiff cup the vertical loop cannot pick a high pile: 32 and 38 tries at 10 deg or more, none sealed
  (the sim opened 72 and 82 grips on the tilt rule, retries included), so 3 and 4 phones were placed and both
  runs spent their wall budget on failed grips and the clean-up. This is the honest "before": the old any-tilt
  seal hid it (high40 seed 100 with the old seal placed 36 of 40, results/scenarios/high40-100.json).
- Aligned: 19 and 29 phones placed. Every tilted pick sealed with a residual of 0.1 to 6.5 deg between the cup
  axis and the face (the after-grip lines), i.e. the wrist plane fit's tilt and direction are good to a few
  degrees. Carried picks at 10 deg and over: 11 and 8, none failed at the pad or dropped (0 %, the issue's
  target is under 37.5 %; the tilt-stats baseline with the any-tilt seal was 18 of 48). One aligned try at 10
  deg+ on d835265 did not seal (pick 51: face 13.4 deg, tool 13.4, suction timeout; the sim's residual is
  not logged on a failed grip, so the cause is open).
- Cost: the reorientation at the hover took a median 0.43 s and the re-level 0.53 s (max 1.03 and 1.27) on
  high30 d835265 (0.35 and 0.45 on 3970ff3, 0.33 and 0.33 on on_edge); the line along the axis is no slower than
  the vertical descend (1.67 vs 1.88 s median: the high faces are nearer the hover). The OK-pick cycle of 14.2
  to 14.3 s against 11.9 to 12.0 s is not a like-for-like cost: the vertical arm placed only flat phones and
  made 2 station detours (d835265), the aligned arm 16 detours of 3.4 s mean. Per tilted pick the added motion is about
  1 s.
- No code-100 pick ("could not reach the pick pose", issue #57) in any aligned run, one in each vertical high30
  run; no set-down fault in any run. The yaw choice found 12 of 12 candidates reachable on every tilted pick.
- Deferral fired once (high30 on 3970ff3: a 29 deg face, tool 20, residual 9 over 8.5); whether the phone placed
  later was that one cannot be told from the per-frame box names (29 of 30 placed in the end). The last-item nudge never fired: on_edge's standing phones
  settle or fall in physics, and the wrist sees the narrow top edge of a standing phone as a near-level face, so
  no on_edge phone reached the defer threshold. The nudge is exercised only by the unit tests.
- Both high30 runs on d835265 were cut at the wall budget with 7 (aligned) and 25 (vertical) phones left; the
  aligned run spent its time on 38 covered skips (the ranking, not the pick). "lone phone in reject" (2 and 4
  on d835265) is the reject-zone merge's scoring of phones lying in the reject area, in both arms.

high40 seed 100 (40 phones, WALL_BUDGET_S 1380, d835265): vertical 5 placed, aligned 24 (both cut short; the
aligned run left 14 phones, with 32 covered skips). The aligned run carried 19 picks at 10 deg and over, face
tilts 11 to 21 deg, 18 placed; the 19th was a two-phone unit the one-phone test set back in the pile (pick 16,
face 21.3 deg, tool 20, residual 1.3). Its one drop (pick 55) was a flat pick (0.3 deg) lost in the pad
transit. Reorient median 0.50 s, re-level 0.52 s.

## Hand-over

Done: surface alignment is the default pick (issue #21): the wrist plane fit gives tilt and direction
(`Detection.tilt_dir_deg`), above 3 deg the tool turns at the hover in joint space toward the face normal (cap 20
deg, yaw chosen from 12 controller-IK candidates away from the wrist singularity), comes in and goes back along
the tool axis, levels at the hover, and the carry sag uses the residual; faces past 28.5 deg (or out of reach of
8.5 deg residual) are deferred without a miss, the last phone on the table gets the nudge-or-try rule; the sim
cup seals by the stiff-cup model (A 4.8, B 10.4 deg, on the tool specs). `SortSettings(tilt_approach=False)` /
`TILT_PICK=0` and `SimArm.tilt_seal=False` / `STIFF_SEAL=0` switch them off. Numbers, stiff seal in both arms:
high30 seed 100 placed 3 vertical vs 19 aligned (cut short, current tree) and 4 vs 29 of 30 (pre-merge tree);
on_edge 6 vs 10 of 12; carried picks at 10 deg and over failed or dropped 0 of 11 and 0 of 8 aligned (target
under 37.5 %); about +1 s per tilted pick; no code-100 picks and no set-down faults aligned. high40 seed 100: 5 vs 24
placed (cut short), 0 seal losses in 19 carried picks at 10 deg+. Not done: the nudge has never run in the sim (no on_edge phone reached the defer threshold, and the cup30
stalk passes through phones unless `cup_contact` is on); the nudge is unguarded (cell.guarded is vertical only);
the gripper-body clearance to neighbours at 20 deg is geometry only. Unverified on hardware: A and B (bench),
the controller's speed on the reorientation near the wrist singularity (SimArm does not apply joint speed
limits). Next: measure A and B on the bench and set them on the tool specs; run high40 seed 101 and the on_end scenario, with a longer wall budget; a guarded sideways push for the nudge.
