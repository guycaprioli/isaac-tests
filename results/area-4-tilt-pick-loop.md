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
