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
the instantaneous peak). Pass 1 `logs/viam-speed-v1.log` / `logs/viam-speed-v1-pass1.json` (188 moves,
9.3 min); pass 2 `logs/viam-speed-v1-pass2.log` / `-pass2.json` at 70, 80, 90 with the recovery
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

### Mirror cycle time (mirror-v2.py, GPU and controller locks, viam-server restarted first)
`mirror-v2.py` now takes `TRANSIT_DEG_S`, `ORACLE=1` (attach the SDK oracle for direct transits)
and `TAG`. Same pile (SEED 5, 8 phones) as the Phase 2 passes.

| run | transits | picks | cycle s (wall) | log |
|---|---|---|---|---|
| pass 4 (results/viam.md) | servo pose moves, cap 40 | 8 of 8 | 13.2 (10.3 to 14.8) | `logs/mirror-v2-pass4.log` |
| cap 60 | servo pose moves, cap 60 | 6 of 8 | 11.9 (9.6 to 13.8) over the 6 | `logs/mirror-v2-cap60.log` |
| direct 120 | oracle IK + direct mode-0 joint moves at 120 | 8 of 8 | 30.0 (24.0 to 32.4) | `logs/mirror-v2-direct120.log` |

- Cap 60: 1.3 s a cycle less than cap 40, no C60. The two failed picks were the first two
  transits after the fresh start: each errored at once (code 1) and the loop's recovery and the
  module's re-enable took the move past its budget (35.8 and 39.3 s cycles); the module's log
  shows a cleared controller error at 17:24 and 17:25 and nothing after. results/viam.md saw the
  same one-time start-up cost; here it took two moves. Picks 3 to 8 ran clean.
- Direct 120: every pick succeeded (the controller's planner, no C60) but at 30 s a cycle, and
  the module's log says why: 36 "servo enable (0x0B) timed out" lines in the 5 minutes, one per
  switch between mode 0 (the direct transit) and mode 1 (the servo-mode lines; the audit found these were module moves, not planned), each a 5 s wait on
  this simulator (`VIAM_XARM_TOLERATE_ENABLE_TIMEOUT` lets the module carry on). The loop
  switches three times a pick. The speed sweep hid this because its direct legs ran back to back
  (only the first, 8.51 s, paid it). On the real controller the enable write answers, so the
  switch should cost the module's set-up round trips, not 5 s; that is for the arm-day checks
  (area 6) to measure before direct transits are worth having. Until then the Viam path runs
  servo-mode transits at 60 deg/s.
- An earlier pair of mirror runs without the viam-server restart (17:02 to 17:05, the first
  `=== mirror ... start` block in each of the two logs) found the module stuck in its re-enable
  loop after the SDK oracle of the preceding sort-bench run had put the controller in mode 0:
  three picks of eight, then a TimeoutError out of a Viam read. `ViamArm.get_position`
  and `get_servo_angle` now return a code instead of raising when the module answers late, and
  a Viam run after an SDK-oracle run should start with `viam/run.sh` (the mirror runs above did).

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
the oracle's knot chain, joint 5, the settle state and the code. Result (`logs/setdown-v1-nofix.log`,
`logs/setdown-v1-nofix.json`, `FIX=0` so the yaw is used as given): 0 faults in 112 set-downs,
every set-down 1.83 s, every chain 7 knots with no fallback, |joint 5| at least 32.8 deg, no
joint 4 or 6 step. The arm sat in the wrist family joint 4 = 180, joint 5 = +44 (the twin of the
controller's own answer) from its first transit out of the zero pose, and `nearest_branch` kept
it there throughout.

So the fault needs something the pattern lacks. `HOLD=1` grips a flat phone first and carries it
through 48 set-downs at the brand pads (`logs/setdown-v1-hold.log`): again 0 faults, every set-down
1.83 s, the phone still held after each. A flat carried phone is not it either.

### The reproduction: sort-bench layout 0, and what the diagnostics say
`sort-bench-v1.py ZONES=model LAYOUTS=4 N_PHONES=8 PLACE_YAW_CHOICE=0` (ground truth, the
Phase 2 layout, `logs/sort-bench-truth-area4.log`): 30 of 32, and layout 0's picks 1 and 2 fail
exactly as the first-pass benchmark did in Phase 2: bravo code 100 at 43.9 mm, delta code 100.
Bit for bit the same numbers on a rerun (`logs/sort-bench-truth-l0-nochoice.log`) and with the yaw
choice on (`logs/sort-bench-truth-l0-choice.log`): deterministic, and not a yaw matter. The loop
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
   wrist turn: sort-v5 exact 13.4 s to 13.0 s a cycle (`logs/sort-v5-exact-area4-nochoice.log`,
   `logs/sort-v5-exact-area4.log`, both 10 of 10), the station detour's second leg 6.9 to 3.9 s.
4. `nearest_branch(..., allow_flip=False)` and `wrist_half_turn`: `_oracle_line` keeps the
   wrist family the arm is in for every knot of a straight line and falls back if a knot would
   turn joint 4 or 6 more than a quarter turn (`last_oracle["fallback"]` says so). Transits keep
   the free choice. The controller's solver answered one family throughout these runs, so the rule
   changed nothing measured; it closes the hypothesis the first-pass note made.

### Verification
- `setdown-v1.py`: 0 faults in 112 set-downs (14 pads x 8 yaws, no phone) and 0 in 48 with a
  flat phone held, 1.83 s a set-down; with the yaw as given, since the choice does not change the
  outcome here. These runs are the proof that the set-down itself is sound.
- `sort-bench-v1.py ZONES=model LAYOUTS=4 N_PHONES=8` (ground truth): 32 of 32, 11.7 s a cycle
  (9.3 to 14.0), 309 phones/hour (`logs/sort-bench-truth-fixed.log`), against 30 of 32 before the fix
  on the same piles (`logs/sort-bench-truth-area4.log`); layout 0's picks 1 and 2 now land (9.3 and
  11.5 s, 4 and 5 mm off centre).
- `sort-bench-v1.py ZONES=brand PHONE_SET=catalogue PERCEPTION=detector STATION=1
  DEPTH_NOISE=realsense LAYOUTS=3 N_PHONES=8`: before the fix (`sort-bench-area4.log`) 24 of 25
  attempts, 24 phones on their pads, 0 set-down faults, 13.2 s a cycle; with the tilt rule from
  the live view only (`logs/sort-bench-area4-fixed.log`) 23 of 25, one set-down fault left: layout 1's
  first pick at the other pad stopped 63 mm high and 50 mm out with the tool 11 deg off, the
  half-turn retry then placed it. The wrist camera's held-phone measurement carries no tilt, so
  the rule had nothing to add there; the tilt the phone was picked at (the wrist refiner's
  measurement at the hover) now stands in. Rerun with that (`logs/sort-bench-area4-fixed2.log`):
  24 of 25 attempts, all 24 phones on the right pads (3 in the unknown bin, 0 wrong), 0 set-down
  faults, 13.3 s a cycle (11.4 to 18.1), 12.5 s without the station detour and 14.5 s with it,
  271 phones/hour, 6.8 min wall. The one failure is a cup that closed on the table top at a
  detector box with no phone under it (area 3's business); the one skip is a covered phone,
  picked later. That is the area's done criterion: the bench keeps its 24 placements with no
  set-down fault, and the ground-truth bench that carried the fault since Phase 2 is 32 of 32.

## Hand-over
Done: the set-down fault is explained and fixed. It was never the wrist singularity (joint 5
stays 33 to 44 deg from zero at every pad, whatever the yaw; `ik_study`, 112 descents): a phone
gripped as it lay tilted in the pile keeps the tilt on the cup and its low corner meets the stack
13 to 45 mm before the level carry model says, the drives wind up against the contact and the
settle times out (code 100), the seal yields or the arm bends round it. `cell/sorting.py` adds
the low corner's sag (half the diagonal times sin tilt, from the live view after the lift or the
tilt the phone was picked at) to the carry height, counts a set-down wait timeout within 5 mm as
arrived, logs a `set-down fault` diagnostics line, chooses the set-down yaw per pad
(`place_yaw_for`: wrist clearance, then the shorter turn), and keeps one wrist family along any
straight line (`nearest_branch(..., allow_flip=False)`, `wrist_half_turn`). Ground-truth bench
32 of 32 at 11.7 s (was 30 of 32); detector bench at RealSense noise 24 of 24 placed, 0
set-down faults, 13.3 s (12.5 s without the detour); `setdown-v1.py` 0 faults in 160
set-downs. The Viam cap: C60 is the controller's servo-mode Cartesian limit (1000 to 1200 mm/s
of flange speed as sampled); 60 deg/s is the clean cap with margin (72 legs, peak 758 mm/s; 70
tripped once, 80 and up as a rule), planned paths are no safer than the module's own
interpolation, and the module's `direct` mode-0 moves never trip (120 deg/s at 1.67 s a transit)
but need an IK and cost a mode switch per transit that the simulator turns into a 5 s
servo-enable timeout (30 s cycles). Caps set: `ViamArm.MAX_SERVO_DEG_S` and
`ViamMirrorArm.MAX_TRANSIT_DEG_S` 60; the Viam mirror sort 11.9 s a cycle against 13.2 s.
Tests: 13 added (371 on the area branch before the rebase, 433 after it on fix/wrist-cam-tilt, 6 in env_viam). Not done: PLAN steps 1 (the SDK speed
sweep, `speed-v1.py`), 2 (the blended approach and faster retreat) and 4 (the decision memo);
the two start-up transits the Viam mirror lost after a fresh viam-server (the module's
re-enable at its first moves) and the cost of a mode switch on the real controller are open
questions for area 6's arm day; the detector bench's one miss (a box with no phone, the cup on
the table) belongs to area 3. Where the next step starts: `speed-v1.py` for step 1 can reuse
`setdown-v1.py`'s cycle (transit, line down, line up) with `SortSettings.fast`, `slow`,
`transit_deg_s` swept and `setdown_diagnostics` on every fault; for the Viam decision memo the
numbers are in the two tables above and in results/viam.md.

# Area 4 steps 1, 2 and 4 (2026-12-18, branch `area-4-speed`)

The pieces left after the set-down fix and the Viam cap: the SDK speed sweep, the blended
approach, and the decision memo (`docs/sdk-vs-viam.md`). Same controller simulator (firmware
v2.4.0) and Isaac Sim 6.2.0-rc.14; every run under the GPU and controller locks with viam-server
stopped for the SDK runs and restarted on `cell-local-vision` afterwards (`viam/run.sh`).

## Step 1: the SDK speed sweep (speed-v1.py)

The sorting loop through the SDK mirror (`cell/arm_mirror.py`: the controller plans and runs every
move in mode 0, Isaac replays its joint angles and supplies the physics, the cup and the phones),
2 piles x 8 catalogue phones (seeds 100 and 101), brand pads, ground-truth perception, the same
piles at every setting. Per setting: picks placed, the wall cycle, the controller's own motion
time per pick (`MirrorArm.last_ctrl_s`, the wall time from each send to the controller reporting
the move finished, summed over the pick's moves and so free of Isaac's replay catch-up),
controller errors (the code is read before the loop clears it), set-down faults (the loop's
diagnostics line), and the Isaac side: a phone no longer held after the lift, a phone set down
off its pad, a phone left neither on a pad nor in the pile, a phone off the table or in the air.
Joint acceleration is 10x the speed capped at the SDK's 1100 deg/s^2; Cartesian acceleration 10x
the speed (at least 1000 mm/s^2). `logs/speed-v1.log`, `logs/speed-v1.json` (per pick cycle and controller
times); 23.8 min in all. An earlier start (`logs/speed-v1-aborted-park.log`) was stopped after one
setting because the script's own park move between piles was a straight line from the far pads
to (500, 0, 250), which the controller refuses with its self-collision error 22; the park is a
joint-space move now, and the first setting's 15 of 16 in that log is that artefact.

| transit deg/s (deg/s^2) | lines mm/s | slow mm/s | placed | cycle s wall (min to max) | controller motion s a pick (min to max) | phones/hour by controller time | controller errors | set-down faults | drops (lift, pad, lost, flung) |
|---|---|---|---|---|---|---|---|---|---|
| 60 (600), the default | 250 | 80 | 16 of 16 | 12.6 (11.5 to 14.1) | 11.8 (10.7 to 13.3) | 305 | 0 | 0 | 0, 0, 0, 0 |
| 90 (900) | 250 | 80 | 16 of 16 | 12.0 (10.9 to 13.6) | 10.2 (9.4 to 11.3) | 352 | 0 | 0 | 0, 0, 0, 0 |
| 120 (1100) | 250 | 80 | 16 of 16 | 12.1 (10.7 to 14.5) | 9.5 (8.9 to 10.3) | 381 | 0 | 0 | 0, 0, 0, 0 |
| 150 (1100) | 250 | 80 | 16 of 16 | 12.2 (11.0 to 14.2) | 9.0 (8.4 to 9.7) | 400 | 0 | 0 | 0, 0, 0, 0 |
| 150 (1100) | 150 | 80 | 16 of 16 | 12.3 (11.1 to 14.0) | 9.3 (8.6 to 10.0) | 389 | 0 | 0 | 0, 0, 0, 0 |
| 150 (1100) | 400 | 80 | 16 of 16 | 11.7 (10.5 to 13.3) | 8.9 (8.4 to 9.6) | 405 | 0 | 0 | 0, 0, 0, 0 |
| 150 (1100) | 250 | 150 | 16 of 16 | 10.0 (8.7 to 11.8) | 6.9 (6.5 to 7.6) | 519 | 0 | 0 | 0, 0, 0, 0 |

Readings:
- Nothing broke inside the SDK's caps: 112 of 112 picks placed, no controller error, no set-down
  fault, no drop and no fling at any setting, the worst mirror lag 0.23 deg throughout. The
  first break the sweep was to find is not inside the grid; the next things to push are the
  joint speed past 150 deg/s (the SDK allows 229, the 850's rated speed is 180) and the lines
  past 400 mm/s (the SDK's 1000 mm/s), and those belong to the real arm (area 6 step 5), since
  the simulator takes any acceleration the SDK passes and knows nothing of the tool's mass.
- The controller's own motion per pick goes from 11.8 s at the defaults to 9.0 s at 150 deg/s
  transits (the two transits are 5.5 s of the default cycle, 2.6 s at 150), to 6.9 s with the
  approach and set-down at 150 mm/s as well; the lines' speed (lift and retreat, 150 to 400
  mm/s) is worth 0.4 s. Against the sim-only benchmark of results/phase-2-sorting.md (6.9 s at
  twice the settings, 23 of 24), the controller lands on the same figure with no failure: the
  one failure there was Isaac's drives not settling a 74 deg transit in 3 s, not the arm.
- The wall cycle barely moves (12.6 to 12.2 s) while the controller gets faster, and the gap grows
  from 0.8 to 3.2 s a pick: that is the mirror's replay, which feeds Isaac the controller's
  angles at most 1 deg a frame (`MirrorArm.MAX_STEP_DEG`, 60 deg/s of simulated motion, so the cup
  never flings what it holds) and then waits for the model to catch up (`_catch_up`) before the
  next command. It is a property of the mirror, not of the arm; the controller time column is
  the one the real cell will see. The slow speed is the exception: Isaac follows a 150 mm/s line
  as easily as an 80 mm/s one, so that row's wall cycle drops too (10.0 s).
- Recommended setting, written as `SortSettings.swept()`: transit 150 deg/s at 1100 deg/s^2,
  lines 250 mm/s, slow 150 mm/s (6.9 s a pick on the controller, 519 phones/hour). Not the
  defaults: every existing benchmark number is at the defaults, the real arm runs in reduced
  mode (200 mm/s, 60 deg/s) for its first days, and acceleration limits follow from the tool
  mass the owner has yet to name.

## Step 2: the blended approach and the fast lift

### On the controller (blend-probe-v1.py, SDK only, 3 repeats each)
From the 150 mm hover at (500, 0) straight down to 12 mm, timed from the first send to the
controller still within 1 mm of the target (`logs/blend-probe-v1.log`):

| descend | s |
|---|---|
| one line at 80 mm/s, 1000 mm/s^2 (the loop today) | 1.95 |
| `set_position` to 32 mm at 250 mm/s, `radius=0`, `wait=False`, then the slow line to 12 mm | 0.93 |
| the same with `radius=5` | 1.13 |
| the same two lines with `wait=True` on the first (a stop at 32 mm) | 1.33 |
| lift 138 mm at 80 mm/s / at 250 mm/s | 1.95 / 0.94 |

The controller runs a `radius >= 0` line (MoveArcLine) into the next command without stopping:
0.93 s is the continuous two-speed profile's 0.85 s plus the settle, 0.4 s under the two-move
version with its stop; a 5 mm radius on a colinear path costs 0.2 s more than radius 0, so the
default is 0. Codes 0 throughout, no controller error, z 12.0 mm every time. A first run of the
probe failed every move with error 22 because its first line to the hover crossed the base from
where the aborted sweep had left the arm; the probe now starts with a joint-space move.

### In the loop (sort-bench-v1.py, SimArm with the oracle)

The loop's descend was one straight line from the 150 mm hover to 2 mm above the face at the
slow speed (80 mm/s, 1000 mm/s^2): 1.86 s for about 140 mm, and the lift back to the hover the
same line the other way at the same speed. `SortSettings.blended_approach` sends the descend as
the SDK's blended line: `set_position` to `blend_slow_mm` (20 mm) above the end point at the fast
speed with `radius=blend_radius_mm` (5 mm) and `wait=False`, then the slow line to the end point
with `wait=True`; the controller runs a MoveArcLine into the next command without a stop, and
SimArm runs the two as one path under one speed profile (`cell/profile.py` `multi_trapezoid`:
the speed is continuous at the junction, 80 mm/s there, and the only stop is at the end; the
oracle knots and the Jacobian tracker both consume it). `SortSettings.lift_fast` lifts at the
fast speed. The loop logs `RESULT   phase <name> <s>` per phase; sort-bench averages them per
layout and sums the cup's grip and release events (`seal_summary`).

`ZONES=brand PHONE_SET=catalogue LAYOUTS=1 N_PHONES=8` (seed 100, ground truth, defaults
elsewhere), one run each:

| run | approach | lift | picks | cycle s (min to max) | descend s | lift s | set-down s | transits s | grips sealed | empty releases | log |
|---|---|---|---|---|---|---|---|---|---|---|---|
| base | one slow line | slow | 8 of 8 | 12.1 (10.6 to 14.9) | 1.86 | 1.84 | 1.74 | 2.59 + 2.92 | 8 of 8, 0 overhang | 0 | `logs/sort-bench-step2-base.log` |
| blended | fast to 20 mm above, slow below | slow | 8 of 8 | 11.2 (9.6 to 13.9) | 0.92 | 1.84 | 1.74 | 2.59 + 2.92 | 8 of 8, 0 overhang | 0 | `logs/sort-bench-step2-blended.log` |
| blended + lift | the same | fast | 8 of 8 | 10.1 (8.5 to 12.8) | 0.92 | 0.73 | 1.74 | 2.63 + 2.91 | 8 of 8, 0 overhang | 0 | `logs/sort-bench-step2-blended-lift.log` |

- The blend saves 0.94 s a descend (1.86 to 0.92 s, what the profile predicts: 0.85 s of motion
  plus the settle) and 0.9 s a cycle; the fast lift another 1.1 s (1.84 to 0.73 s) and 1.1 s a
  cycle: 12.1 to 10.1 s, 298 to 357 phones/hour, on the same 8 picks with the same landings (the
  placement offsets are identical pick for pick, 2 to 5 mm off centre) and no change at the cup:
  8 of 8 grips sealed, no overhang, no release that found the phone already gone, no approach
  guard trip, no oracle fallback.
- The set-down (1.74 s) and the two transits (2.6 and 2.9 s at 60 deg/s) are now the cycle: the
  set-down could take the same blend (the carry height is tilt-aware since piece 1), the
  transits are step 1's business.
- `SortSettings.blended_approach` and `lift_fast` stay off by default: the task's bar for a new
  default is clearly better, and 8 picks of one ground-truth pile plus the controller probe show
  the time saved and no cost, but not the detector bench at RealSense noise, where the descend's
  fast segment ends 20 mm above a face height that came from a depth image. That bench (3
  layouts x 8 phones, `BLENDED=1 LIFT_FAST=1`, the run of `logs/sort-bench-area4-fixed2.log` with the
  two switches) is the one measurement that should flip them; see the hand-over.

## Step 4: the decision memo
`docs/sdk-vs-viam.md`: what the SDK and Viam paths measured (cycle times, accuracy, failure
modes, the servo cap, planning, tool and cell geometry, error handling, what runs where), what
each costs to operate, what the real controller changes, and the recommendation: the SDK path
(`RealArm`) for the first real runs with Viam on the cameras, vision and data capture; the
production choice after two arm-day measurements (the cost of a mode switch on the real
controller, whether the module's self-recovery can be turned off), with the conditions that flip
it. Done when the owner has read it and chosen.

## Hand-over (steps 1, 2 and 4)
Done: the SDK speed sweep (`speed-v1.py`, 7 settings x 16 picks through the SDK mirror): 112 of
112 placed with no controller error, set-down fault, drop or fling anywhere inside the SDK's
caps; the controller's motion per pick 11.8 s at the defaults, 9.0 s at 150 deg/s transits, 6.9 s
with the approach and set-down at 150 mm/s (519 phones/hour by controller time), the setting
written as `SortSettings.swept()`; the first break is beyond the grid and belongs to the real arm.
The blended approach (`SortSettings.blended_approach`, the SDK's `radius` line into the slow last
20 mm; `SimArm` runs blended paths under one speed profile, `cell/profile.py`; `MirrorArm` passes
the blend through): the descend 1.86 to 0.92 s in the sim and 1.95 to 0.93 s on the controller,
the cycle 12.1 to 11.2 s, and 10.1 s with `lift_fast` (1.84 to 0.73 s), 8 of 8 with identical
landings and seals; both off by default. The memo `docs/sdk-vs-viam.md`. `MirrorArm.connect` sets
the motion state before the TCP offset (a paused controller never answers it, seen after
viam-server was stopped mid-connection), `scripts/with-controller-lock.sh`, `MirrorArm` move
records carry `ctrl_s`. Tests 453 (12 added). Not done: the detector bench at RealSense noise
with `BLENDED=1 LIFT_FAST=1` (not run: the GPU stayed with area 5's live runs and a demo
recording for the rest of the session; the weights live in the main checkout's `runs/`, so pass
`CLASSIFIER=/home/guy/code/isaac-tests/runs/classify-v1
DETECTOR=/home/guy/code/isaac-tests/runs/phone-detector-v2/weights/best.pt` from a worktree); the
same blend on the set-down (1.74 s a cycle, the carry height is tilt-aware now); the owner's
choice on the memo. Where the next step starts: run that bench; if it keeps the 24 placements and
0 set-down faults of `logs/sort-bench-area4-fixed2.log`, flip the two defaults and rerun
`sort-bench-truth-fixed` (32 of 32 at 11.7 s) for the new reference numbers; then area 6 step 5
re-measures the swept speeds on the arm in reduced mode first.

## Issue #23: the detector bench at RealSense noise, blended and fast lift (2026-12-21)
Tree `d7107f9` (includes #21 surface-aligned pick and #72 guarded arrival). Nothing flipped: the
defaults stay off. Three runs, one pile set (3 layouts x 8 phones, seeds 100 to 102), under
`scripts/with-gpu-lock.sh --wait-max 7200 issue-23`, from the worktree with absolute paths to the
main checkout's weights (`M=/home/guy/code/isaac-tests`). Common settings:
`PERCEPTION=detector STATION=1 DEPTH_NOISE=realsense LAYOUTS=3 N_PHONES=8 HEADLESS=1
CLASSIFIER=$M/runs/classify-v1 DETECTOR=$M/runs/phone-detector-v2/weights/best.pt`. Note the
task's command line left out `DEPTH_NOISE=realsense`, which the 24/25 reference used and which the
bench's default (`none`) would drop; it is in all three runs here.
1. `BLENDED=1 LIFT_FAST=1 TAG=area4-blended` -> `logs/sort-bench-area4-blended.log`
2. `BLENDED=0 LIFT_FAST=0 TAG=area4-unblended` -> `logs/sort-bench-area4-unblended.log` (control)
3. `BLENDED=0 LIFT_FAST=1 TAG=area4-liftfast` -> `logs/sort-bench-area4-liftfast.log`

| run | picks ok | mean cycle s (min-max) | descend s | lift s | dropped in transit | code 100 | seal losses |
|---|---|---|---|---|---|---|---|
| blended + lift | 21 of 28 (2 skipped) | 11.3 (9.0-17.0) | 0.92 | 0.73 | 7 | 0 | 0 (28 of 28 grips sealed) |
| control, both off | 23 of 27 (2 skipped) | 13.2 (10.4-17.6) | 1.87 | 1.85 | 3 | 0 | 0 (27 of 27 sealed) |
| lift fast only | 15 of 20 (2 skipped; layout 2 never started) | 12.3 (9.4-16.2) | 1.88 | 0.73 | 3 | 0 | 0 (19 of 19 sealed) |

No set-down faults in any run (0 after the grip). Tilted-pick phases (descend 1.7 s, lift 0.7 s)
are the same in all runs; the blend applies to the upright picks.

Comparison with the old reference `logs/sort-bench-area4-fixed2.log` (24 of 25, 13.3 s): not
same-tree (it predates #21 and #72), so it is context only. The same-tree control is 23 of 27 at
13.2 s: the cycle matches, and the pick count differs because of failures that are not in the old
run (see below).

Failures. Three "dropped in transit" losses are identical in all three runs (layout 0 pick 6
moto_g_power; layout 1 picks 1 and 2 htc_one_m8, lumia_920): they come from the tree, not from the
two switches, and are not area 4's set-down fault. The control has one more failure (lumia_920,
13.4 mm thick, "not one phone", set back down); lift-fast shows it too. The blended run lost 4
more phones in transit (layout 1 picks 4, 7, 12 and layout 2 pick 8, all motorola droid_razr or
moto_g5_plus at the motorola pad), 7 in all against 3, with 2 phones left for the operator in
layout 1. All seals held (grips sealed 28 of 28), so these are carries that let go after the seal,
on the way to a pad. The lift-fast-only run stopped layout 2 at its first transit with a ceiling
refusal (code -920, the tool would reach z 1246 mm against the 1120 mm ceiling on a
`set_servo_angle` toward (-54, 557, 150) yaw 179; nothing sent); that layout's 8 phones were not
sorted, so its 15 of 20 is not comparable. It is a start-of-layout refusal before any pick, with
no lift involved, and it did not happen in the other two runs on the same pile.

### Hand-over (#23)
Speed: the blend and the fast lift do what the ground-truth runs said. Blend takes the upright
descend from 1.87 to 0.92 s and the fast lift 1.85 to 0.73 s (both at RealSense noise); the
mean cycle falls from 13.2 s (control) to 11.3 s (both), 1.9 s or 14 percent; lift-fast alone
reads 12.3 s, but its run lost a whole layout so that figure is on 15 picks and is only indicative
(from the phase times the lift is worth about 1.1 s per upright pick). Reliability: this is the
catch. With both on, 7 phones were dropped in transit against 3 on the same piles with both off,
and no seal or set-down fault explains it; the extra four are all motorola handsets. One run per
setting cannot say whether the blend causes it (the sim has a small run-to-run spread, and the
control itself differs from the old 24 of 25 reference by the three transit drops and the
thickness rejection), so the next step is to repeat the blended and control runs on other seeds
(`SEED0`) and look at the dropped phones' carry acceleration, before anything is decided. Not
done: a lift-fast-only number on all three layouts (the ceiling refusal on layout 2 needs its own
look; it is not caused by the lift). The defaults are not flipped: that is a separate issue and
needs its FMEA row in `docs/fmea-review-2026-12-20.md` (on PR #141) first.
