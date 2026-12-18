# Area 4: throughput and motion (2026-12-18)

PLAN-v2 Area 4, two pieces: the set-down fault (a tool-down set-down at some pads ends with code
100 and the TCP 18 to 50 mm short, "near the wrist singularity", logged since sort-bench-v1 and
again in area 1 and area 3), and the Viam transit cap (40 deg/s, from controller error C60 "linear
speed exceeds limit in ServoJ mode" when the ufactory module streams servo targets). Branch
`area-4-motion`. Everything below was measured on agent1 against UFACTORY's 850 controller in
Docker (firmware v2.4.0) and Isaac Sim 6.2.0-rc.14; numbers carry the script and log that made them.

## Piece 2 first: the Viam transit cap (viam-speed-v1.py)

### What the module does with a speed
From `~/viam/src/viam-ufactory-xarm/arm` (the module built from source with the simulator patch):
- `do_command {"set_speed": v}` stores `v` degrees per second as radians (`xarm.go`, `setSpeedKey`);
  `set_acceleration` the same. Both persist until changed; the config attributes
  `speed_degs_per_sec` and `acceleration_degs_per_sec_per_sec` (60 and 600 in
  `viam/cell-local-vision.json`) are the starting values.
- A pose move (`move_to_position`) is the motion service's `Move` (`comm.go` `MoveToPosition`:
  "cannot do MoveToPosition without specifying a motion service"), so the module's own move and
  a planned one differ only in what the planner is told (world state, constraints).
- A joint move (`move_to_joint_positions`, and the plan the motion service hands over) is run by
  `createRawJointSteps`: a trapezoid at the stored speed and acceleration, discretised at
  `move_hz` = 100 steps a second, each step sent as the controller's `MoveJoints` servo command in
  mode 1 (`servoMotionMode = 1`), with the stored speed and acceleration in the packet. The
  controller follows each target as given, so the Cartesian speed is whatever the joint speed
  works out to at the arm's reach; that is where C60 comes from.
- `extra {"direct": true}` on a joint move (one target only) switches to mode 0 and the
  controller's `P2PJoint` command: the controller plans the move itself at the stored speed and
  acceleration (`start(ctx, direct)`, `sendJointStep`). `extra {"interpolate": false}` sends the
  goal as one servo step (a jump). A streamed trajectory (`MoveThroughJointPositionsStreamed`)
  is always servo mode and is paced by the caller's timestamps.
- The module clears controller errors itself in `checkReadyState` (the log line "cleared
  controller error: ... (C60)"), re-enables and re-arms; on the simulator that recovery takes a
  few seconds and a move started inside it fails at once with the same text (the "failed before
  moving" column below).

### The sweep
`viam-speed-v1.py` (env_viam, viam-server on `cell-local-vision`, controller lock): the loop's
transits tool down at the 150 mm hover (flange z 350), pile hover to each brand pad hover and
back (12 legs, chords 0.86 to 1.22 m, joint 1 swinging 90 to 150 deg), at joint speeds 40 to
120 deg/s (acceleration 10x), three ways: `planned` (motion service with the cell declared,
`ViamArm.world_state`, what `plan_transits` does), `module` (`move_to_position`, the motion
service with nothing declared), `direct` (`move_to_joint_positions` with `{"direct": true}` to
the joints the first pass found at each hover). Per leg: time, the controller error, and the
peak flange speed from `get_end_position` sampled at 20 Hz over 100 ms windows (a lower bound on
the instantaneous peak). Pass 1 `viam-speed-v1.log` / `viam-speed-v1-pass1.json` (188 moves,
9.3 min); pass 2 `viam-speed-v1-pass2.log` / `-pass2.json` at 70, 80, 90 with the recovery
wait fixed (80 moves, 2.7 min).

| mode | deg/s | legs | C60 trips (+failed before moving) | clean mean s | clean max s | clean peak mm/s |
|---|---|---|---|---|---|---|
| planned | 40 | 13 | 0 | 4.01 | 5.16 | 512 |
| planned | 60 | 12 | 0 | 2.62 | 3.28 | 756 |
| planned | 70 | 12 | 0 | 2.31 | 2.84 | 888 |
| planned | 80 | 24 | 1 (+2) | 2.02 to 2.09 | 2.53 | 989 |
| planned | 90 | 12 | 0 | 1.81 | 2.22 | 1090 |
| planned | 100 | 12 | 0 (+4) | 1.65 | 2.00 | 1198 |
| planned | 120 | 12 | 7 (+2) | 1.39 | 1.65 | 984 |
| module | 40 | 12 | 0 | 4.15 | 6.29 | 742 |
| module | 60 | 12 | 0 | 2.61 | 3.21 | 758 |
| module | 70 | 12 | 1 | 2.25 | 2.80 | 876 |
| module | 80 | 24 | 0 | 1.99 to 2.00 | 2.48 | 986 |
| module | 90 | 12 | 0 | 1.79 | 2.22 | 1098 |
| module | 100 | 12 | 0 | 1.61 | 1.97 | 1203 |
| module | 120 | 12 | 8 (+1) | 1.23 | 1.24 | 1187 |
| direct | 40 | 12 | 0 | 4.89 | 8.51 | 491 |
| direct | 60 | 12 | 0 | 3.05 | 4.19 | 721 |
| direct | 80 | 12 | 0 | 2.36 | 3.20 | 957 |
| direct | 100 | 12 | 0 | 1.94 | 2.63 | 1200 |
| direct | 120 | 12 | 0 | 1.67 | 2.22 | 1429 |

Readings:
- C60 is a Cartesian speed limit of the controller's servo mode. The trips sit where the sampled
  flange peak passes about 1000 mm/s (1162 to 1396 on the 120 deg/s trips, 1304 on the 80 deg/s
  planned trip) and the clean legs top out at 1090 to 1203; the sampled peak smooths the
  instantaneous one, so the controller's threshold is in the 1000 to 1200 mm/s band, consistent
  with the SDK's 1000 mm/s TCP speed cap. Flange speed per joint speed on these transits is 11
  to 13 mm/s per deg/s (the pads at 0.68 m, the pile at 0.54 m), so 80 deg/s is the edge and
  100 is over it on average; the two clean 100 deg/s module and planned sets show the check is
  not on the mean speed but on single servo steps, which also explains the one trip at 70 deg/s
  (module, the google leg, 0.26 s in): a late step followed by the next on time.
- Planned paths trip no less than the module's own interpolation: both are servo streams at the
  same joint speed; the planner's detours round the declared cell swing the flange farther (path
  1.6 to 2.2 m for a 1.2 m chord at 40 deg/s on the first visit), which is where the 80 deg/s
  planned trip came from (1304 mm/s on the way to the unknown pad). The planner gives obstacle
  avoidance, not speed safety.
- Direct mode (controller planner, mode 0) never tripped at any speed: 120 deg/s ran all 12 legs
  clean at 1.67 s a leg (peak 1429 mm/s, which the controller's own planner is allowed), against
  3.05 s at 60 and 4.89 s at the old 40 deg/s cap. The cost is a joint target: there is no IK in
  the Viam arm API, so the caller needs the controller's solver (the xArm SDK as IK oracle, as
  SimArm already uses it) or its own.
- The cap with margin for servo-mode transits is 60 deg/s: 72 legs at 60 (both modes, two
  passes) with no trip and a peak of 758 mm/s, about 70 percent of the lowest speed that tripped.
  70 tripped once in 12. So `ViamMirrorArm.MAX_TRANSIT_DEG_S` goes from 40 to 60 and
  `ViamArm.MAX_SERVO_DEG_S = 60` caps every servo-mode move the backend sends (pose moves and
  plain joint moves); `set_servo_angle(..., direct=True)` and `submit_joint_move(..., direct=True)`
  send the module's direct mode-0 move at the speed asked. `ViamMirrorArm.move_joint_space_to_pose_mm`
  uses direct moves when an IK oracle is attached (`attach_ik_oracle`, inherited from SimArm),
  the branch chosen by `nearest_branch` as in the SDK mirror, and the capped planned pose move
  otherwise.

### Mirror cycle time
(mirror-v2.py, GPU and controller locks: see below once run.)

## Piece 1: the set-down fault

### What was known
- sort-bench-v1 first pass (results/phase-2-sorting.md): set-downs at bravo and delta "stopped
  44 to 48 mm short: the straight line to those poses crosses a wrist branch change and the
  fallback tracker cannot finish it"; the loop got the half-turn retry.
- area 1 (results/area-1-brands.md): pixel_4a at the unknown pad, code 100, "near the wrist
  singularity"; motorola pad 42 mm off.
- area 3 (results/area-3-perception.md): google pad, code 100 with the TCP 50 mm short, the
  yaw+180 retry placed nothing and the held phone blew up (PhysX put it at 122 km); the other pad
  at 17.8 mm.
- Every record has the move's `ang_err_deg` exactly 0.0, which only `SimArm._oracle_line`
  writes: the fault happens on the oracle-knot path, not the Jacobian fallback.

### The controller's own answer (ik_study, reads only, no lock)
The controller's `get_inverse_kinematics` along the descent from the 150 mm hover to 15 mm at
every pad (model and brand layouts) and 8 yaws: the solution is the same at every pad up to
joint 1 and joint 6 (the pads sit on one arc): joints 2 and 3 at -44.9/-89.2 at the hover and
-56.0/-88.8 at the set-down, joint 4 at 0, joint 5 at -44.3 at the hover and -32.8 at the
set-down, joint 6 = yaw - joint 1 + 90. Joint 5 is never nearer than 32.8 deg to zero on any
of the 112 descents, and no knot steps joint 4 or 6 at all. So the set-down pose is not at the
wrist singularity for the 850 with a 200 mm tool, and the straight line down does not cross a
branch change in the controller's solutions.

### setdown-v1.py: the loop's set-down pattern without a phone
`setdown-v1.py` (GPU lock, oracle attached): for every pad and 8 yaws, a joint-space transit to
the pile hover at a random yaw, a descend and lift there, a joint-space transit to the pad hover,
the straight line down to 15 mm at the slow speed, the line back up at the fast speed, logging
the oracle's knot chain, joint 5, the settle state and the code. Result (`setdown-v1-nofix.log`,
`setdown-v1-nofix.json`, `FIX=0` so the yaw is used as given): 0 faults in 112 set-downs,
every set-down 1.83 s, every chain 7 knots with no fallback, |joint 5| at least 32.8 deg, no
joint 4 or 6 step. The arm sat in the wrist family joint 4 = 180, joint 5 = +44 (the twin of the
controller's own answer) from its first transit out of the zero pose, and `nearest_branch` kept
it there throughout.

So the fault needs something the pattern lacks. `HOLD=1` grips a flat phone first and carries it
through 48 set-downs at the brand pads (`setdown-v1-hold.log`): again 0 faults, every set-down
1.83 s, the phone still held after each. A flat carried phone is not it either.

### The reproduction: sort-bench layout 0, and what the diagnostics say
`sort-bench-v1.py ZONES=model LAYOUTS=4 N_PHONES=8 PLACE_YAW_CHOICE=0` (ground truth, the
Phase 2 layout, `sort-bench-truth-area4.log`): 30 of 32, and layout 0's picks 1 and 2 fail
exactly as the first-pass benchmark did in Phase 2: bravo code 100 at 43.9 mm, delta code 100.
Bit for bit the same numbers on a rerun (`sort-bench-truth-l0-nochoice.log`) and with the yaw
choice on (`sort-bench-truth-l0-choice.log`): deterministic, and not a yaw matter. The loop
now logs a `RESULT   set-down fault:` line (`cell.sorting.setdown_diagnostics`) when a set-down
ends with a code; the two lines:

- bravo (phone_07, picked first from the top of the pile): TCP ended at (-374, 540, -16) against
  the target (-404, 547, 15.7), 16 mm below the table top, 29 mm inward; joint 1 off by 2 deg,
  joint 2 3 deg past its knot; the oracle chain was clean (7 knots, |J5| min 32.8, no joint 4 or
  6 step); the settle ran its 3 s with 40.5 mm, 6.0 deg and the drives 8.6 deg behind their
  targets; the held phone lay flat on the table (centre z 3.8 mm) 32 mm from the target.
- delta (phone_05, picked second): TCP exactly on target, 0.00 mm, 0.00 deg, yet the drives
  1.5 deg behind their targets after 3 s (the settle wants 0.57), the phone on the table at the
  target, tilt 0.6 deg.

Both are a phone pressed into the table before the arm reached the set-down height, not a wrist
problem: the drives wind up against the contact (lead 1.5 to 8.6 deg), the Isaac seal yields or
the arm bends round it (bravo: dragged 2 deg in joint 1 and pushed 16 mm into the table once the
phone came off; the area 3 case where the phone "left the world" is the same contact blowing up
in PhysX). The reason the phone reaches the table early: the two phones were the top two of the
pile, lying tilted on the others, and a cup grip is rigid, so the phone keeps its tilt on the cup.
The carry height was `thickness + hang`, with the hang measured at the phone's centre after the
lift; a 150 x 75 mm phone tilted 12 deg has its low corner 17 mm below that, and 20 deg puts it
29 mm below. The set-down descends to put the level model's bottom 4 mm above the stack, and the
low corner meets the stack 13 to 45 mm early. Later picks at the same pads work because the
phones left lie flat. That is also why the half-turn retry "sometimes flings the phone": the
retry lifts a phone that is already resting on its corner, or no phone at all.

### The fix (cell/sorting.py), and the two preventive rules
1. `held_sag_m(det)`: half the face diagonal times sin(tilt) of the held phone, from the live
   measurement after the lift (ground truth, or the wrist camera's `held_phone`, whose tilt is
   0 until it measures one); the carry height adds it, so the set-down height puts the lowest
   corner 4 mm above the stack. The `after lift` log line names the tilt and the sag.
2. A set-down whose wait times out within `setdown_arrived_mm` (5 mm) of the target has arrived:
   the sim's settle insists on the drives within 0.57 deg of their targets, which a phone already
   resting on the stack denies; the controller's wait returns on state, and the release puts the
   phone down. (The delta case: 0.00 mm, code 100.) Farther than 10 mm the half-turn retry
   remains the last resort.
3. `place_yaw_for` (per-pad yaw, PLAN step): a pad takes the phone at its yaw or half a turn
   round. With an IK the choice keeps joint 5 at least `wrist_margin_deg` (10) from zero and then
   takes the smaller joint travel; without one, the yaw nearer the tool's current yaw. Joint 5 at
   these pads sits at 33 to 44 deg whatever the yaw, so the rule's effect here is the shorter
   wrist turn: sort-v5 exact 13.4 s to 13.0 s a cycle (`sort-v5-exact-area4-nochoice.log`,
   `sort-v5-exact-area4.log`, both 10 of 10), the station detour's second leg 6.9 to 3.9 s.
4. `nearest_branch(..., allow_flip=False)` and `wrist_half_turn`: `_oracle_line` keeps the
   wrist family the arm is in for every knot of a straight line and falls back if a knot would
   turn joint 4 or 6 more than a quarter turn (`last_oracle["fallback"]` says so). Transits keep
   the free choice. The controller's solver answered one family throughout these runs, so the rule
   changed nothing measured; it closes the hypothesis the first-pass note made.

### Verification
(bench runs below, filled in from `sort-bench-truth-fixed.log` and `sort-bench-area4-fixed.log`.)
