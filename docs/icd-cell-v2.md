# Interface control document: the phone-sorting cell (v2, 2026-12-21)

v1 scope, kept for history. Owner request 2026-12-20 (the documents an integrator writes before hardware; the failure-mode review runs in parallel on
branch `fmea-review`, docs/fmea-review-2026-12-20.md). Branch `icd-cell`, cut from `fix/wrist-cam-tilt` at 224a1c1. It
covers the tree at that commit plus the two open PRs that change interfaces: guycaprioli/isaac-tests#99 (stop code -915,
pads full at pick time) and guycaprioli/isaac-tests#100 (the arm ceiling, refusal code -920, Viam `ceiling` frame). Rows
that exist only in a PR say so.

**Version 2, 2026-12-21 (issue #163).** v1 (`docs/icd-cell-v1.md`, PR #102) and the failure-mode review (PR #141) were
merged as written on 2026-12-21; v1 is left untouched and this file is v2 (a copy with the owner's decisions of 2026-12-20
and 21 put in, not v1 edited in place). Branch `issue-163-icd-v2`, cut from `fix/wrist-cam-tilt` at b9a4ce6. PR #99 (stop
code −915) and PR #100 (arm ceiling, −920, Viam `ceiling` frame) merged on 2026-12-20, so rows tagged "(PR #99)" or
"(PR #100)" describe code now in the tree; the tags stay for traceability. The geometry of frame v4 and the D455 sim model
(`OVERHEAD_CAMERA_HEIGHTS`, per-model fields of view) are still on PR #156 (branch `issue-152-d455-cell`, tip e4c227f,
open): the tree this file was written against still has `OVERHEAD_CAMERA_Z = 1.64` and 66 in columns in `cell/geometry.py`.
Where a row quotes a sim figure at 1.2 m it says so.

### Change log, v1 → v2

| # | What changed | Rows and sections | Source |
|---|---|---|---|
| 1 | The overhead cameras are two RealSense D455 at a lens height of 1.2 m on frame v4, replacing the D435 pair at 1.64 m (v1 section 10 follow-on) and the quad of four D435 at 1.2 m before it. Fields of view 87 × 58° depth and 90 × 65° colour; footprint 2.28 × 1.33 m per camera, about 0.4 m of overlap at the seam; 0.56 px/mm; noise model b = 0.0021 /m, about 3.5 mm at 1.2 m, a baseline-scaled model, not a D455 measurement | CAM-01..05, CAM-10..12, CAM-17, CAM-18; section 1 text; section 2 matrix; section 4 diagram | owner decision 2026-12-21 (issue #162); docs/frame-build-v4-2026-12-21.md; PLAN.md "Overhead layout (2026-12-21)"; `cell/geometry.py` and `cell/depth_noise.py` (PR #156 tip e4c227f) |
| 2 | Section 10 of v1 folded into the rows above and removed. Two proposed rows added, not counted in section 1 (as v1 treated CAM-19): CAM-19 (USB topology, from v1 section 10) and CAL-08 (fiducial tag solve) | 3.6, 3.7; old section 10 | v1 section 10; issue #142 |
| 3 | Ceiling stays 1120 mm; the derivation is now the D455 housings, not the quad: minimum underside 46 in (1.168 m) minus 50 mm. Design underside about 1.187 m, so 67 mm of margin. The 1.25 m default decided and withdrawn the same morning is not in this document | ARM-19, COD-29, VMO-04, VMO-05 | issue #157 (owner comments of 2026-12-21, the second superseding the first); frame v4 section 1 |
| 4 | A refused transit (−920) stops the run for the operator: nothing sent, no re-plan, no skip | COD-29, ARM-19 | issue #157, owner decision 2026-12-21 |
| 5 | Reduced-mode TCP boundary x, y within ±1050 mm (v1: ±1100), because frame v4's lower ring at 0.627 m is within a tool-horizontal stretch | ARM-18 | frame v4 section 3; issue #162 |
| 6 | Calibration rows reference the fiducial tags on the table (sim first, tag sizing at 0.56 px/mm, corner tags inside 1.1 m along x) | CAM-04, CAL-02, CAL-03, CAL-07, CAL-08 | issue #142 (owner comments of 2026-12-21) |
| 7 | Hover, carry, approach and swing-back heights from the measured pile top, for piles up to 12 in: noted as planned handling; the rows still describe the fixed-height tree | ARM-01, ARM-02, ARM-04, VAC-09, note under 3.1 | issues #114 and #161 (owner decision 2026-12-21) |
| 8 | The upstream process removes charger cables and powers phones off before a pile reaches the cell; the cell checks for stragglers only (planned) | CAM-06, DET-09, section 5 | FMEA owner decision 7 (2026-12-21); issue #112 |
| 9 | Bench day moved to about 5 January 2027, after the frame is built | sections 5, 8 | PLAN.md "Bench day"; owner decisions of 2026-12-21 |
| 10 | Section 5 marks what the owner answered on 2026-12-21; section 8 hand-over and section 9 sources extended | sections 5, 8, 9 | the issues named above |
| 11 | Recount. One Exists letter changed: CAM-03 B → U (no D455 intrinsics exist; the D435 files do not apply). Section 1 shows 150 rows, **63** undefined or partly defined on the real path (v1: 62) | section 1 | counted from the tables by script (section 8) |
| 12 | The tool stack from the vendor CAD: flange → F/T sensor (61.6 mm flange to flange, vendor STEP, to confirm on the real sensor) → UFACTORY camera stand plate (3 mm) → tool. The wrist D405 on the stand: design `T_flange_cam` (51.5, −9, 83.9) mm, yaw 90° (was (60, 0, 0) mm). TCP offset = the tool's own length + 64.6 mm (vacuum gripper 126.5 mm own length from its STEP, not 95). With the full stack a tool-horizontal stretch at the lower ring reaches 1.144 m, 48 mm past the rail, so the ±1050 mm boundary protects the ring only with the full TCP offset in the controller. No Exists letter changed | ARM-15, ARM-16, ARM-18, FT-11, CAM-09 | issue #168; results/area-3-tool-stack.md; docs/vendor/README.md |

Nothing in this document has run on a real 850, a real F/T sensor or the real vacuum gripper. "Real path" means the code
that would drive the hardware today: `cell/arm_real.py` (xArm Python SDK 1.18.16 against the UFACTORY controller, tested
only against UFACTORY's Docker controller simulator, firmware 2.4.0), the RealSense cameras through `capture-v1.py` or
the Viam `viam:camera:realsense` module, and the Viam motion path `cell/arm_viam.py`. Controller-side facts come from
UFACTORY's documentation and the installed SDK, cited by URL in section 9. Where the two disagree, both are given.

## How to read the tables

Every signal row carries an ID (`ARM-03`, `CAM-12`) so issues and code can cite it. Columns:

| Column | Meaning |
|---|---|
| Source → sink | who produces the signal, who consumes it |
| Type, units | data type and units on the wire or in Python |
| Rate / trigger | how often, or what event produces it |
| Timing | the constraint the consumer depends on (deadline, settle, timeout, age) |
| Valid range | what the consumer accepts |
| Failure state | what the consumer does when the signal is missing, stale, out of range or contradictory |
| Implemented | file and function (line numbers only where a function is long) |
| Exists | **B** both sim and real path, **S** sim only, **R** real path only, **N** neither (defined here, not in code), **U** undefined on the real path (the hardware side is not chosen or not known) |

Sim-only signals that must never reach a deployed control decision are in section 3.11 and are marked **SIM** in their own
column. They are not counted as undefined; they are counted as things the real path must not depend on.

---------------------------------------------------------------------------------------------------------------------------

## 1. Summary

The cell has eleven interfaces. Each has a table in section 3.

| # | Interface | Rows | Real path defined | Real path partly defined or undefined | Headline |
|---|---|---|---|---|---|
| 3.1 | Sorting loop ↔ arm controller (xArm SDK) | ARM-01..24 | 11 | 13 | The motion calls and units are defined and tested against the Docker controller. Readiness, heartbeat, reconnect, timeouts on real moves, the TCP offset and the hold watch are not. |
| 3.2 | Return codes, outcome classes, stop codes | COD-01..30 | 28 (+1 reserved) | 1 | One classifier (`cell/motion_outcome.py`) maps every code to ok, soft, refused or fault. The repo's code 101 collides with the SDK's 101 (CHECK_FAILED). |
| 3.3 | Loop ↔ Viam motion service | VMO-01..10 | 8 | 2 | Opt-in, motion through Viam is not the bench-day path. The module clears controller errors itself, a dropped link reports as code 1. |
| 3.4 | Vacuum gripper and grip state | VAC-01..10 | 5 | 5 | The hardware is chosen (xArm Vacuum Gripper, one DP-30 cup). The held bit's timing, the settle before the release read-back, `hardware_version` and the hold watch are not defined on the real arm. |
| 3.5 | F/T sensor and the guards | FT-01..12 | 6 | 6 | Guards are off by default. Zeroing, load identification, enable, read rate over TCP, the frozen-sample case and the mount stack-up are not defined. |
| 3.6 | Cameras (overhead, wrist, station) | CAM-01..18 (CAM-19 proposed) | 1 | 17 | No real camera feeds the loop today. The overhead pair is two D455 at 1.2 m, ordered 2026-12-21, none on hand: no D455 intrinsics, serials or depth scale exist. The station camera is not chosen. No frame carries a timestamp, the wrist serial is blank. |
| 3.7 | Calibration | CAL-01..07 (CAL-08 proposed) | 1 | 6 | The solvers exist. The file the loop would load (`calib/table-frame-<serial>.json`) has no loader. Table fiducials (CAL-08) are planned, sim first (#142). |
| 3.8 | Detector and classifier | DET-01..12 | 10 | 2 | The loop and the Viam vision service use different detectors. Thresholds disagree by default. Weights are not hashed into the run record. |
| 3.9 | Operator | OPR-01..17 | 12 | 5 | Stops, operator items and RESULT lines exist as text. There is no pause, resume, acknowledge or restart with state. |
| 3.10 | Logging, audit, review page | LOG-01..10 | 4 | 6 | Run JSON and the audit are written by the sim scripts only. The real path writes RESULT lines to stdout. |
| 3.11 | Simulator-only interfaces | SIM-01..14 | (n/a) | (n/a) | Eleven of the fourteen reach a control decision in some runs (issue #80 and its neighbours); each has a real-path fallback named. |

Counts are tallied from the tables in section 3 (a script counts the ID rows and their Exists column): 150 rows, of
which 120 are signals and 30 are code values, plus 14 SIM rows. Of the 150, **63 are undefined or only partly defined on
the real path** (Exists S, N or U: 62 signals and 1 code, the 101 collision; v1 counted 62, the difference is CAM-03, now U).
The proposed rows CAM-19 and CAL-08 are not counted. The count for each interface is in the
table above. "Defined" means the real-path code exists and its hardware side is documented; it does not mean tested on
the 850, which nothing is. The SIM rows are listed so the real path can be checked against them; they are not counted.

What is undefined on the real path, by kind:

- **Hardware not chosen:** the station camera (CAM-13..15). The vacuum feedback's meaning past the one bit is also open
  (VAC-04, VAC-05). The gripper is chosen; whether one low/normal pressure bit is enough is the owner's question.
- **Hardware chosen, behaviour unknown until the bench:** the held bit's delay after vacuum on and off (VAC-05, VAC-07),
  `hardware_version` 1 or 2 for the 850's gripper (VAC-02). Also the F/T height and stack order with the gripper (FT-11),
  the controller's stop latency (FT-09), controller state 0 during a move (ARM-10), D405 depth scale and intrinsics
  (CAM-08, CAL-04), and everything about the D455 pair: depth noise at 1.2 m (CAM-12, a model until measured), depth scale
  and intrinsics (CAM-02, CAM-03), serials (CAM-10), stream modes with three USB 3 streams on one host (CAM-11, CAM-19).
- **Software not written:** a real frame source in the loop (CAM-16), frame timestamps and stale-frame checks (CAM-17,
  CAM-18). Also a calibration loader (CAL-05), real-arm readiness, heartbeat and reconnect (ARM-20..22), the real hold
  watch (VAC-09), operator pause, resume and restart with state (OPR-13..17), and a run record on the real path (LOG-09).

Owner decisions are in section 5 (seven still open, in priority order, and the ones answered on 2026-12-21). Engineering
gaps are filed as issues in section 6.

---------------------------------------------------------------------------------------------------------------------------

## 2. Context: sources and sinks

Processes on the cell PC: the loop (one Python process, `cell/sorting.py` `sort_pile` under a script), the detector worker
(`cell/detector_worker.py` in `~/env_gputest`), viam-server with the realsense, arm and vision modules (optional), the
review server (`review/review-server-v1.py`). Off the PC: the UFACTORY control box (TCP 502 and 30000 to 30003), the
arm, the tool (F/T sensor on the flange pogo pins, vacuum gripper), the RealSense cameras on USB.

| Source ↓ / sink → | Loop | Arm controller | Vacuum gripper | F/T sensor | Detector worker | Viam server | Operator | Logs / audit / review |
|---|---|---|---|---|---|---|---|---|
| **Loop** | | motion, state, IK, vacuum and F/T commands (ARM, VAC, FT) | via controller tool I/O (VAC-01) | zero via controller (FT-03) | RGB frames (DET-02) | motion requests (VMO), camera reads (CAM-16, planned) | stop reasons, operator items, RESULT lines (OPR) | RESULT lines, run JSON, audit hooks (LOG) |
| **Arm controller** | return codes, poses, angles, state, error and warning codes (ARM, COD) | | 24 V tool power, tool I/O | power and RS-485 on pogo pins (FT-01) | | via arm module (VMO-03) | e-stop, protective stop (OPR-12, not wired to the loop) | |
| **Vacuum gripper** | held bit via controller (VAC-03) | low/normal pressure feedback on tool I/O | | | | | IO LED | |
| **F/T sensor** | Fx..Tz via controller (FT-04) | 200 Hz samples | | | | | | |
| **Cameras (D455 ×2, D405, station)** | frames (CAM, sim render today) | | | | | frames via realsense module | | captures (`capture-v1.py`) |
| **Detector worker** | boxes, conf, ms (DET-03) | | | | | | | |
| **Viam server** | images, point clouds, detections, motion results (VMO, CAM, DET-08) | servo targets via arm module | | | | | | data manager captures |
| **Operator** | start (script), restart after a clear (OPR-13..17) | clear error in Studio, e-stop | empties pads | | | | | feedback, decisions (review page) |
| **Simulator (Isaac)** | truth, gripped prim, sim clock (SIM) | mirrors the controller's joints (mirror backends) | surface gripper | F/T model | rendered frames | sim camera module | | recordings, audit recorder |

---------------------------------------------------------------------------------------------------------------------------

## 3. Signal tables

### 3.1 Sorting loop ↔ arm controller (xArm SDK shape)

The contract is `cell/arm.py` (`Arm`): SDK-shaped, millimetres and degrees, `is_radian` must stay None or False (a radian
request is refused with 12 before anything is sent), speeds mm/s and deg/s, accelerations mm/s² and deg/s², SDK base
frame = sim world frame with the tabletop at z 0 (the arm base sits on it), tool down = roll 180, pitch 0. Getters
return `(code, value)`; the value is valid only with code 0. Seven backends implement it: `Arm` (base), `FakeArm`,
`SimArm`, `RealArm`, `ViamArm`, `MirrorArm` (Isaac follows the controller over the SDK) and `ViamMirrorArm`. The loop
never selects a backend; a script constructs one and hands it to `sort_pile` already connected and enabled.

| ID | Signal | Source → sink | Type, units | Rate / trigger | Timing | Valid range | Failure state | Implemented | Exists |
|---|---|---|---|---|---|---|---|---|---|
| ARM-01 | Cartesian move `set_position` | loop → controller | x, y, z mm; roll, pitch, yaw deg; speed mm/s; mvacc mm/s²; radius mm (blend, default 0 = none); wait bool; timeout s | every linear segment (descend, lift, approach, set-down, retreat); about 10 per pick; planned: hover, carry and approach heights from the measured pile top (note under this table) | loop speeds fast (250 mm/s, 2500 mm/s²), slow (80, 1000), guarded 25 mm/s; SDK cap 1000 mm/s, 50000 mm/s² | \|x\|, \|y\| ≤ 1000 mm, z −400..1300 mm (client check); with PR #100 also z ≤ 1120 mm for TCP and flange | client refusal −6, −8, 12 before sending (refused class); controller codes classified by COD rows; fault stops the run | `cell/arm.py` `move_to_pose_mm`, `check_pose_args`; `cell/arm_real.py` `RealArm.set_position` → `XArmAPI.set_position` (no unit translation) | B |
| ARM-02 | Joint-space transit (`move_joint_space_to_pose_mm`) | loop → controller | target pose mm/deg; speed deg/s (default `transit_deg_s` 60), acc deg/s² (600) | every transit between hover, station, pad; planned: the swing-back (return) transit height derived from the pile top and the tallest known stack (note under this table) | joint speed ≤ 229.18 deg/s, acc ≤ 1145.9 deg/s² | 850 joint limits (ARM-09) | IK failure returns the SDK code; in dry run or without a controller it falls back to a straight line | `cell/arm_real.py` `move_joint_space_to_pose_mm`: `get_inverse_kinematics` → `nearest_branch` → `set_servo_angle` | B (ViamArm has no joint-space transit; it goes through the planner) |
| ARM-03 | Joint move `set_servo_angle` | loop → controller | angles deg (list of 6, servo_id None or 8), speed deg/s, mvacc deg/s², wait, timeout, radius | via ARM-02, tilt pick, pre-scan | as ARM-02 | joint limits ARM-09 | −7 joint limit refused before sending; PR #100: joint path above the ceiling −920 (RealArm samples the controller FK every 5°, fails closed if FK does not answer) | `cell/arm_real.py` `set_servo_angle` | B |
| ARM-04 | TCP pose read `get_position` | controller → loop | (code, [x, y, z, roll, pitch, yaw]) mm, deg | before and after every move (hover gate, set-down check), guard polls; the hover z the gate checks against becomes pile-top-derived (note under this table) | the hover gate needs the TCP within `hover_verify_mm` 5 mm of the commanded hover before any descent | finite, code 0 | non-zero code or non-finite: the descent is not permitted (`descent_permitted`), the guard reports LOST_FEEDBACK (−902) | `cell/sorting.py` `read_tcp`, `at_mm`; `cell/guarded.py` `_xyz`; `RealArm.get_position` | B |
| ARM-05 | Joint angles `get_servo_angle` | controller → loop | (code, [j1..j6] deg) | place-yaw choice, tilt pick, set-down diagnostics | none | finite, code 0 | missing: the place-yaw choice falls back to the default yaw | `cell/sorting.py` `place_yaw_for`; `RealArm.get_servo_angle` | B |
| ARM-06 | Controller IK `get_inverse_kinematics` | loop → controller → loop | pose mm/deg → (code, 6 joints deg) | every transit and tilt candidate; also the "IK oracle" in sim scripts | none | code 0 | (−2, None) = no IK: callers fall back to a straight line or skip the candidate | `RealArm.inverse_kinematics`; `cell/arm_sim.py` `attach_ik_oracle` | B |
| ARM-07 | Arrival record (`arm.moves[-1]` pos_err_mm, ang_err_deg) | backend → loop | dict, mm, deg | every move | read right after the move returns | pos_err ≤ 5 mm (hover), ≤ `setdown_arrived_mm` 5 mm (set-down) | **absent on RealArm and ViamArm**: the hover gate uses the live `get_position` only, and a set-down ending in code 100 can never count as arrived there (it stops with −913) | `cell/sorting.py` `_mv`, `setdown_arrived`; SimArm, MirrorArm only | S |
| ARM-08 | Motion timeout (`timeout` on moves with wait=True) | loop → SDK | seconds or None | every waited move | the loop passes `timeout=None` | > 0 | **SDK `wait_move(timeout=None)` waits without a limit** until the state leaves moving, an error appears or the link drops, so a hung real move never returns 100; SimArm treats `timeout` as a settle limit after the nominal move time (3 s default), MirrorArm as `max(5, 3·dist/speed + 5)` s | `cell/sorting.py` `_mv`; SDK `xarm/x3/base.py` `wait_move` | U |
| ARM-09 | Joint limits | controller (constants copied in repo) → client check | deg | constant | n/a | J1 ±360, J2 ±132, J3 −242..3.5, J4 ±360, J5 ±124, J6 ±360 (matches the 850 spec page) | −7 before sending | `cell/arm.py` `JOINT_LIMITS_850_DEG`, `check_joint_args` | B |
| ARM-10 | Controller state `get_state` | controller → guard | (code, state): 1 moving, 2 sleeping/idle, 3 suspended, 4 stopping (SDK doc); the SDK's own wait loop also treats 0 as moving | guard poll every 5 ms during a guarded descent; nothing else in the loop reads it | ≤ `stale_s` 0.05 s between good reads in a guard | 1..4 | state 3 or 4 before arrival → INTERRUPTED (−904); **any other value (0, 2, 5) counts as not moving**: on a real controller that reports 0 during motion a guarded descent could look finished (unverified) | `cell/guarded.py` `_state`, `guarded_move` | U |
| ARM-11 | Stop `set_state(4)` then resume `set_state(0)` | guard → controller | int | guard trip, timeout or stall | the arm must be at rest within 0.5 s, within 0.1 mm, and at most 3 mm (or 0.1 s of travel) from the last position read before the stop, else STOP_FAILED (−905). No `set_state(0)` when the arm was already paused or stopped by somebody else (issue 204) | 0, 3, 4 (FakeArm also 6) | not verified: the arm is left where it stopped, no back-up, whatever the outcome | `cell/guarded.py` `stop_arm`; `RealArm.set_state` | B (ViamArm: no-op) |
| ARM-12 | Controller error and warning `get_err_warn_code` | controller → loop | (code, [error, warn]) ints | read only after a fault, to put the number in the stop reason | none | code 0 | unreadable → error 0 in the stop reason; the stop still happens | `cell/motion_outcome.py` `err_code`; `RealArm.get_err_warn_code` | B |
| ARM-13 | Recovery `clean_error` → `motion_enable(True)` → `set_mode(0)` → `set_state(0)` | loop → controller | sequence | only on a positive fault code when `SortSettings.auto_recover` AND `arm.auto_recover_allowed` | none | n/a | **never on the real arm**: `RealArm.auto_recover_allowed` is False, ViamArm and the mirrors only with `sim=True`; the error is left standing for a person | `cell/arm.py` `Arm.recover`; `cell/motion_outcome.py` `check` | S (by design) |
| ARM-14 | Emergency stop `emergency_stop()` | script → controller | none | Ctrl-C in `real-v1.py`; no loop caller | none | n/a | installed SDK 1.18.16 code sets state 4 (retried 3 s) and does not re-enable; the SDK docstring says it re-enables and returns to state 0. `cell/arm.py` documents state 4 and a manual resume. Check on the real controller | `cell/arm.py` `Arm.emergency_stop`; SDK `xarm/x3/xarm.py` `emergency_stop` | B (script only) |
| ARM-15 | TCP offset `set_tcp_offset` | script → controller | [x, y, z, roll, pitch, yaw] mm, deg | once at start | before the first move | the tool's own length + 64.6 mm (F/T sensor 61.6 mm from its STEP + camera stand plate 3 mm; v2 #12): xArm Vacuum Gripper 126.5 mm own length to the cup lips (its STEP) → **191.1 mm**; Gripper G2 176.3 mm → 240.9 mm; the sim's 0.200 m cup → 264.6 mm. Sim default still 0.200 m (`STACK=legacy`); `STACK=stand` carries the stack (`cell/tools.py` `ToolStack`). v1 said about 95 mm for the vacuum gripper (an estimate) plus the then-unpublished F/T height | **not wrapped by RealArm**: set only by SimArm's IK oracle and MirrorArm on connect, scripts would use `RealArm.api`; a wrong offset moves every TCP target by the error | `cell/arm_sim.py` `attach_ik_oracle`; `cell/arm_mirror.py` `connect` | U |
| ARM-16 | Tool load `set_tcp_load` | script → controller | kg, centre of gravity mm | once at start, and when the F/T load identification runs | before motion | gripper 0.61 to 0.62 kg (two UFACTORY pages differ), F/T 0.60 kg, camera stand plate about 0.04 kg (15.7 cm³ aluminium, its STEP), D405 0.058 kg (datasheet table 3-54), phone 0.10 to 0.23 kg | **not called anywhere**: the controller's collision detection and dynamics run with whatever load is stored | none | N |
| ARM-17 | Collision sensitivity `set_collision_sensitivity` | script → controller | 0..5 | once | before motion | 0..5 | **not called**; arm-day checklist only (docs/arm-day.md section D) | none | N |
| ARM-18 | Reduced mode (TCP speed, joint speed, TCP boundary) | script → controller | mm/s, deg/s, boundary list | arm day stage 1 | before motion | plan: 200 mm/s, 60 deg/s, x, y within **±1050 mm** (v1 and docs/arm-day.md D say ±1100; see below), z −50..1300 mm (docs/arm-day.md D) | **not called in code**; the boundary list's format is not in the SDK doc as read; layer 3 of the ceiling (#76). **Why ±1050 (v2):** frame v4's lower ring rails are at 0.627 m with their nearest surface 1.096 m from the arm centre, and the tool tip's farthest horizontal reach at that height is 1.10 m (an upper bound from the link lengths that ignores joint limits; frame v4 section 3), so a tool-horizontal stretch straight out could touch a rail. ±1050 mm keeps the tip 46 mm inside the rail surface at every height. **With the tool stack (v2 #12)** the tip sits 64.6 mm farther out: the sim's IK reach at the ring height becomes about 1.144 m, 48 mm past the rail (98 mm with the base 50 mm off centre). The boundary bounds the TCP, so it keeps the tip 46 mm inside only if the controller's TCP offset carries the full stack (ARM-15); with the bare tool length the tip would end 18.6 mm past the rail. The sorting loop never commands a tool-horizontal pose (its outermost targets are the pads and the reject area at 0.70 m); the boundary is the controller-side backstop. The upper z limit of 1300 mm is above the housing underside (about 1.187 m) and the 1.12 m ceiling: whether layer 3 should carry the ceiling is an open question for #76 and arm day, not decided here | none | N |
| ARM-19 | Arm ceiling (PR #100) | loop config → every backend | metres, `Arm.ceiling_z_m` default 1.12 (v2 derivation: the D455 housings' minimum underside, 46 in = 1.168 m, the frame v4 rule, minus 50 mm; the design underside is about 1.187 m, 67 mm above the ceiling; the constant `QUAD_UNDERSIDE_Z_M` = 1.17 in `cell/arm.py` keeps its old name, PR #156 changes its comment to the D455 derivation and not its value) | every pose target and joint path | before sending | target and path z ≤ 1120 mm; at the ceiling passes | −920, fault, nothing sent, **the run stops for the operator** (owner 2026-12-21, #157: no re-plan, no skip); RealArm fails closed if the controller FK does not answer; ViamArm cannot check joint paths (notes once and passes); scripts that go high call `arm.set_ceiling(None)`. The tool tip reaches 1.25 to 1.30 m straight up (frame v4 section 3), so tool-up poses and a 1.25 m lift-fast transit are refused; the lift-fast layout 2 bench needs a lower transit, not a higher ceiling (#157) | PR #100 `cell/arm.py` `check_ceiling_poses`, `check_ceiling_joints`; `RealArm` FK sampling | B (PR #100) |
| ARM-20 | Readiness before the first move | controller → loop | state, error, warn, mode, angles | once per run | before any motion | state 2 idle, error 0, warn 0, six finite angles, then enable, mode 0, state 0 each returning 0 | **exists only in `real-v1.py` `do_move`** (results/area-5-first-motion-guard.md); `sort_pile` has no readiness check and learns of trouble from the first return code | `real-v1.py` `do_move` | U |
| ARM-21 | Link health (heartbeat, connect-changed callback) | controller ↔ loop | bool | continuous | n/a | connected | **none**: `XArmAPI(enable_heartbeat=False)` by default, no `register_connect_changed_callback`; a dropped link shows up as −1 on the next call (fault, stop) | none | N |
| ARM-22 | Reconnect after a drop | loop → controller | n/a | after −1 | n/a | n/a | **none**: the run stops; restart is manual (OPR-15) | none | N |
| ARM-23 | Report stream (ports 30000 at 250 Hz, 200 Hz with the F/T sensor, firmware ≥ 2.7.101; 30003 at 100 Hz; 30001/30002 at 5 Hz) | controller → loop | binary packets: joints, TCP, currents, F/T, gripper state, error codes | continuous | n/a | n/a | **not used**: every read is a request over port 502. Candidate source for the hold watch (VAC-09) and the guard's F/T samples (FT-06) | none | N |
| ARM-24 | Physical e-stop and protective stop | control box safety inputs (EI1, EI2, SI0, SI1) → controller → loop | controller state ≥ 4, error 1 to 3 | operator action | the loop sees it only as −9 in a wait, state 4, or error 1/2/3 on the next call | n/a | fault, stop reason "emergency stop" or "controller error"; no distinct operator item | `cell/motion_outcome.py` `_FAULT_KINDS` | U (which inputs are wired: owner decision 6) |

**Planned handling: heights from the measured pile top (issues #114 and #161; being built, not in the tree at this
revision).** The rows above describe the fixed-height loop in the tree (hover, carry, approach and clean-up scan heights
set from a fixed 150 mm). The planned handling derives the hover, carry, approach and clean-up scan heights, and the
swing-back (return transit) height, from the measured pile top and the tallest known stack plus the held phone's hang
(FMEA rows B21, D8, G4). The owner's envelope (2026-12-21) is piles up to 12 in (0.305 m). Arm-height figures from #161: a
12 in pile's pre-scan pose puts the arm's highest point at 0.98 m, 140 mm under the 1.12 m ceiling; the hover is 190 mm
under it; the far-edge reach limit is unchanged. Camera side, from the same issue: the D455 near limit of 0.52 m leaves
0.9 m to a 12 in pile top at a lens height of 1.2 m. Until it lands, ARM-04's hover gate and VAC-09's carry read the fixed
values. The −920 refusal (COD-29) is the backstop if a derived height would exceed the ceiling.

### 3.2 Return codes, outcome classes, stop codes

Every arm command's return code goes through `cell/motion_outcome.py` `classify`:

- **ok**: 0, the command ran.
- **soft**: 100 (wait timeout), 41 (suction timeout or no object), 101 (repo: carry stopped by the hold watch). Not a
  controller fault; the caller retries or checks the result.
- **refused**: −6, −7, −8, 12, turned down before any motion; the arm is where it was. Retried only from a verified safe pose
  with another candidate. A refusal below the hover or with a phone on the cup escalates to a stop.
- **fault**: everything else, including a non-integer. The sequence ends; no further move or gripper command; the run ends
  with a stop reason. On sim backends only, a positive code may be auto-recovered (ARM-13).

`check` raises `ControllerError`, which `pick_and_place` turns into `PickResult(stopped=True)`. `sort_pile` `stop_run`
then records `stop_reason` and `stop_code`, prints `RESULT stop reason: <reason>`, skips the clean-up pass and leaves the
arm where it is. **Every stop ends the run**; the loop never resumes by itself. The one exception is a guarded pick
descent that times out with nothing on the cup and backs up cleanly: that pick is abandoned and the run continues.

Stop-reason text: `fault: <kind> (code N, controller error E) on <where>`; `refused: code N on <where>, <reason>`;
prefixes `pre-scan ` and `clean-up `; PR #99 `pads full for <brand> (code -915)`.

| ID | Code | Name (file) | Produced by | Meaning | Class | Loop action | Operator action | Exists |
|---|---|---|---|---|---|---|---|---|
| COD-01 | 0 | `CODE_OK` (cell/arm.py) | all | success | ok | continue | none | B |
| COD-02 | 1 | `CODE_HAS_ERROR` | controller; ViamArm for any gRPC failure | uncleared controller error | fault ("controller error") | stop; error left standing | read the error number in the stop reason, clear it in UFACTORY Studio, check the cell, restart | B |
| COD-03 | 2 | `CODE_HAS_WARN` | controller | uncleared warning | fault ("controller warning") | stop. Open: if the real 850 returns 2 on completed moves, move it to soft (results/area-4-refusal-policy.md) | clear the warning, restart | B (bench) |
| COD-04 | 9 | `CODE_STATE_NOT_READY` | controller | not enabled, wrong mode or state | fault | stop | enable the arm, restart | B |
| COD-05 | 12 | `CODE_PARAM_ERROR` | client checks, controller | bad parameter (non-finite, radians, bad servo id) | refused | another candidate or abandon the pick | none (a loop bug if it recurs) | B |
| COD-06 | 41 | `CODE_SUCTION_CUP_TOUT` (also `CODE_NO_OBJECT` for jaws) | SDK `set_vacuum_gripper(wait=True)`; sim seal rule | no held bit within `suction_timeout_s` 1.5 s | soft | one retry 1.5 mm lower, then "no grip", ledger miss | none | B |
| COD-07 | 100 | `CODE_WAIT_FINISH_TIMEOUT` | SDK `wait_move` with a timeout; sim settle; mirror wait | move not finished in time | soft | accepted as arrival for the reorient and guarded approach; at a set-down only if within 5 mm (needs ARM-07, so never on the real arm); see ARM-08 | none | B |
| COD-08 | 101 | `CODE_HOLD_LOST` (repo, "not an SDK code") | FakeArm, SimArm hold watch | carry stopped because the hold was lost | soft → drop path | `lost(segment)`: pump off where the arm is, locate the drop, clean-up later | none | S. **Collision**: the SDK defines 101 as `CHECK_FAILED` (state check failed too often while waiting, `xarm/x3/code.py`); a real 101 would be read as a hold loss |
| COD-09 | −1 | `CODE_NOT_CONNECTED` | SDK, all backends | disconnected | fault ("not connected") | stop | check the network and controller, restart | B (ViamArm reports a dropped link as 1, not −1) |
| COD-10 | −2 | `CODE_NOT_READY` | SDK; repo also "no sensor, no IK, no pose" | not enabled, state not set | fault ("not ready") unless the caller intercepts the no-IK case | stop | enable, restart | B |
| COD-11 | −6 | `CODE_TCP_LIMIT` | client check, SDK | TCP outside the envelope | refused | another candidate; escalates below the hover | none | B |
| COD-12 | −7 | `CODE_JOINT_LIMIT` | client check, SDK | joint limit | refused | as −6 | none | B |
| COD-13 | −8 | `CODE_OUT_OF_RANGE` | client check, SDK | speed or acceleration out of range | refused | as −6 | none | B |
| COD-14 | −9 | `CODE_EMERGENCY_STOP` | SDK wait (state ≥ 4) | stopped | fault ("emergency stop") | stop, never recovered | release the e-stop, clear, check the phone on the cup, restart | B |
| COD-15 | other SDK codes (3, 10, 11, 31..34, 51, 102, 103 ...) and controller error numbers (C1..C111) | none in repo | SDK, controller | see the SDK code table (section 9) | fault ("controller error" if positive, "unknown state" if negative) | stop | read the number, look it up in the SDK table, clear | B (no C-code text table in the repo) |
| COD-16 | non-integer | `ControllerError.code` −999 | any | unreadable | fault ("unknown state") | stop | engineer | B |
| COD-17 | −901 | `GUARD_CODES[TIMEOUT]` (cell/guarded.py) | guarded descent | no ARRIVED or CONTACT within 2 × nominal + 3 s | fault | back up to the hover if the arm answers, stop; a pick descent with nothing held and a clean back-up abandons that pick only | inspect the arm and phone, restart | B (guards off by default) |
| COD-18 | −902 | `[LOST_FEEDBACK]` | guard | position or state read failed, or no finite F/T sample for 0.05 s | fault | back up, stop | check the F/T sensor and the link | B |
| COD-19 | −903 | `[STALLED]` | guard | moving but TCP moved < 0.2 mm in 0.3 s | fault | back up, stop | look for an obstruction | B |
| COD-20 | −904 | `[INTERRUPTED]` | guard | paused or stopped before arrival | fault | left stopped when somebody paused or stopped it, else back up; stop | clear, restart | B |
| COD-21 | −905 | `[STOP_FAILED]` | guard | stop command failed or the arm did not come to rest | fault | stop, **no back-up**, left where it stopped | check the arm by hand before any motion | B |
| COD-22 | −906 | `[NO_BASELINE]` | guard | F/T zero failed or no finite sample before the descent | fault | refused, nothing moved, stop | check and zero the F/T sensor | B |
| COD-23 | −907 | `CODE_GUARD_UNAVAILABLE` | `_pick_and_place` start | guards on and no F/T sensor answers | fault | refused before any motion, stop | fix the sensor or turn the guards off | B |
| COD-23a | −908 | `[LOAD_LOST]` | guard, one-phone put-down only | the holding signal read empty twice, or could not be read three times, on the way down | fault | stop; empty: recorded as dropped; unreadable: vacuum left on, −954 | take the phone off, restart | B |
| COD-24 | −911 | `CODE_GRIP_UNKNOWN` (cell/sorting.py) | `after_carry`, release at hover | grip state unreadable after 3 reads after the lift or a carry | fault | stop, phone treated as held, **vacuum left on** | take the phone off the cup, restart | B |
| COD-25 | −912 | `CODE_RELEASE_FAILED` | `release_checked` | vacuum off did not let go after a second off command | fault | lift 20 mm slowly with the phone on the cup, stop; no pad record, no `released` event | remove the phone, check the valve, restart | B (on the real arm the read-back has no settle wait: VAC-07) |
| COD-26 | −913 | `CODE_SETDOWN_UNVERIFIED` | `unverified_setdown` | final set-down did not arrive (code not 0, not within 5 mm) | fault | back up to the hover slowly, vacuum on, stop | take the phone off, restart | B |
| COD-27 | −914 | `CODE_NO_DESTINATION` | `held_destination` | held phone has no pad below the cap, no fallback, no reject room | fault | carry back over the pick's hover, vacuum on, `no_destination` hook, stop | empty pads or the reject area, take the phone, restart | B |
| COD-28 | −915 | `CODE_PADS_FULL` (PR #99) | `sort_pile` main loop and clean-up pass | every pad of the next phone's known brand is at `max_stack` 8 | stop (not an arm code) | no pick, nothing held, one operator item, stop. Full unknown pads are not a stop | "empty or swap the <brand> pads and restart" (quoted) | B (PR #99) |
| COD-29 | −920 | `CODE_CEILING` (PR #100) | every backend's ceiling check | target or joint path above 1120 mm (the D455 housings' minimum underside, 1.168 m, minus 50 mm; ARM-19) | fault ("ceiling refusal"), never recovered | nothing sent, **the run stops for the operator** (owner 2026-12-21, #157): no re-plan, no skip, no loop behaviour added | engineer: a planner or config error; on the lift-fast layout 2 re-run, lower the transit, do not raise the ceiling | B (PR #100) |
| COD-30 | −908..−910 | unused | | | | | | n/a (reserved) |

### 3.3 Sorting loop ↔ Viam motion service (opt-in)

Nothing selects `ViamArm` except scripts that construct it by name. The bench-day recommendation is the SDK path for
motion and Viam for cameras (docs/sdk-vs-viam.md).

| ID | Signal | Source → sink | Type, units | Rate / trigger | Timing | Valid range | Failure state | Implemented | Exists |
|---|---|---|---|---|---|---|---|---|---|
| VMO-01 | Planned move `MotionClient.move` | loop → viam-server `builtin` motion → module `viam:ufactory:xArm850` → controller (Modbus TCP 502) | `PoseInFrame("world", Pose)` mm, orientation vector + theta deg; `WorldState`; optional linear constraint 2 mm / 2° | every move that is linear or a planned transit | move `timeout` default None = no limit | reachable, collision-free against the world state | `False` → 1; exception text with "timeout" → 100, else 1 | `cell/arm_viam.py` `_move_coro`, `set_position` | B (sim and Docker only) |
| VMO-02 | Joint move `move_to_joint_positions` (`extra.direct` = module mode 0) | loop → module | degrees | joint moves | as VMO-01 | joint limits | as VMO-01. **No collision check** (Viam doc warning); PR #100's ceiling cannot check these paths | `ViamArm.set_servo_angle` | B |
| VMO-03 | Arm resource and tool frame | viam config → loop | `arm850` (model `viam:ufactory:xArm850`, 127.0.0.1:502, 60 deg/s, 600 deg/s²); `cup` generic frame child of `arm850`, z 200 mm, capsule r 15 l 200 | config load | n/a | n/a | missing motion service: every move goes through the module's own `move_to_position` with a warning | `viam/cell-local*.json`; `ViamArm.connect` | B |
| VMO-04 | World state (tables, 22 frame pipes at v4 heights once `cell/geometry.py` carries them, live obstacle boxes from cam1, PR #100 ceiling slab 4000 × 4000 × 100 mm) | loop → planner | geometries mm | each planned move; live refresh budget 0.3 s | n/a | n/a | failed live fetch keeps the previous boxes, logs once; `n_unrefreshed` counts planned moves without a refresh; live obstacles off by default | `ViamArm.world_state`, `refresh_live_obstacles`; `cell/obstacles.py` | B |
| VMO-05 | Static `ceiling` frame in the frame system (PR #100) | viam config → planner | box centre z 1170 mm, 100 mm thick (underside 1120, top 1220), unchanged in v2: the underside is the ceiling (D455 housings' minimum underside 1.168 m minus 50 mm); the slab spans the D455 housings (design underside about 1.187 m, lens 1.2 m), so a planned path through a housing is refused. The `viam/*.json` configs were not re-read for frame v4 in this revision | config load | n/a | n/a | running copies in `~/viam/config` are not updated by the PR (viam/run.sh reports a difference) | PR #100 `viam/cell-local*.json` | B (PR #100) |
| VMO-06 | Speed translation | loop → module | mm/s × 0.15 → deg/s, clipped 3..180; servo transits capped at 60 deg/s (C60 above it) | every move | n/a | n/a | above 60 deg/s in servo mode the controller trips C60 | `ViamArm._servo_speed` | B |
| VMO-07 | State, mode, enable | module → loop | `do_command` `get_state`; `motion_enable`, `set_mode`, `set_state` are no-ops returning 0 | on demand | 10 s per command | n/a | the module owns enable and mode and **clears controller errors itself** in `checkReadyState`, so the loop's "left standing" policy relies on the loop stopping first | `ViamArm.get_state` etc. | U (can the module's self-recovery be turned off: docs/sdk-vs-viam.md) |
| VMO-08 | Error read and clear | module → loop | `do_command` `get_error` (warn always 0), `clear_error` | after a fault | 10 s | n/a | gRPC exception → (1, [0, 0]) | `ViamArm.get_err_warn_code`, `clean_error` | B |
| VMO-09 | Link state `connected` | loop | **a method on ViamArm, a property elsewhere** (`arm.connected` without parentheses is always truthy) | n/a | n/a | n/a | a dropped gRPC link keeps `_arm` set; calls raise, are returned as code 1 (controller error) rather than −1 | `ViamArm.connected`, `_warn_once` | U |
| VMO-10 | Viam readiness | viam-server → operator | resource `STATE_READY` per component and service | `viam/run.sh` at start | cold start 7.3 s | all resources ready | a missing resource fails start; resource state is not frame freshness (issue #85 V4) | `viam/run.sh`, `viam/status.py` | B |

### 3.4 Vacuum gripper and grip state

Hardware (docs/cell-decisions.md section 14): the xArm Vacuum Gripper with one DP-30 cup in the centre port and the
four outer ports plugged. UFACTORY's data: 24 V DC, −55 kPa, > 4 L/min, digital I/O, feedback "air pressure (low or
normal)", 20 mA quiescent, 500 mA peak. The SDK reads that feedback as `get_vacuum_gripper` → −1 off, 0 on with no
object, 1 on with an object.

| ID | Signal | Source → sink | Type, units | Rate / trigger | Timing | Valid range | Failure state | Implemented | Exists |
|---|---|---|---|---|---|---|---|---|---|
| VAC-01 | Vacuum on `set_vacuum_gripper(True, wait=True, timeout=1.5)` | loop → controller → gripper | bool, s | once per grasp attempt (two at most) | `suction_timeout_s` 1.5 s (SDK default 3) | n/a | 41 (soft): retry 1.5 mm lower, then "no grip"; fault codes stop | `cell/sorting.py` `grasp`; `RealArm.set_vacuum_gripper`; ViamArm `do_command grab_vacuum` then polls the state every 0.1 s | B |
| VAC-02 | `hardware_version` argument | loop → SDK | 1 plug-in (default), 2 contact | every vacuum call | n/a | 1 or 2 | the loop always sends the default 1. **The 850's gripper mounts on the flange contacts; whether it needs 2 is unknown** | `cell/arm.py` `set_vacuum_gripper`, `get_vacuum_gripper` | U (bench) |
| VAC-03 | Held bit `get_vacuum_gripper` | gripper pressure switch → controller → loop | (code, state) int: −1 off, 0 on/empty, 1 holding | after the lift, after every carry segment, after vacuum off | one read; while unknown, up to 2 more reads 0.1 s apart (`grip_read_retries`, `grip_read_pause_s`) | exactly −1, 0 or 1 with code 0 | non-zero code, non-finite, any other value or an exception → UNKNOWN; UNKNOWN is never a drop | `cell/sorting.py` `grip_state`, `read_grip` | B (sim reads the gripped prim first: SIM-02) |
| VAC-04 | What "holding" means (pressure threshold of the feedback bit) | gripper → loop | binary low/normal | n/a | n/a | n/a | one bit cannot tell a sealed phone from a blocked or plugged port, or a partial seal that will let go in the carry | gripper firmware | U (owner decision 1) |
| VAC-05 | Delay from vacuum on to held bit = 1 | gripper → loop | s | each grasp | must be < 1.5 s or the grasp reads 41 | n/a | unmeasured; the Docker controller has no gripper and always answers −1 (docs/arm-day.md section E) | none | U (bench) |
| VAC-06 | Vacuum off `set_vacuum_gripper(False)` | loop → gripper | bool | each release (at most two), drop, failed grasp | no wait, no timeout | n/a | non-zero code: −912 path | `cell/sorting.py` `release`, `release_checked` | B |
| VAC-07 | Settle before the release read-back | loop | s | after each vacuum off | sim waits 0.3 s of sim time; **real arm: none** (`settle_release` runs only when the arm has `run`) | n/a | on the real arm the read can still show 1 while the cup vents, triggering a second off command and then a false −912 | `cell/sorting.py` `settle_release` | S |
| VAC-08 | Grip state | loop internal | `holding`, `empty`, `unknown` | after lift, each carry segment, release | n/a | n/a | lift or carry: empty → drop path (`lost`), unknown → −911 with the vacuum on. Release: holding → second off, then −912; empty → retreat, record, `released`; unknown → `release_uncertain`, read again at the hover, then operator item or stop | `cell/sorting.py` `after_carry`, `release_checked` | B |
| VAC-09 | Hold watch during a carry | backend → loop | event `{tcp_mm, t, frac, move}`, code 101 | sim: every physics step (1/60 s); fake: 0.05 s | stop the carry at the step the hold is lost; the carry height becomes pile-top-derived (note under 3.1) | n/a | **real and Viam backends accept the flag and do nothing** (`HoldWatcher` exists, "a hook, not wired yet"); on hardware a drop is seen only at the next `after_carry` read | `cell/arm.py` `HoldWatcher`; SimArm, FakeArm | S |
| VAC-10 | `released` event | loop → hooks (scorer, audit) | `guard_hook("released", pad, x_mm, y_mm, yaw_deg, held, record_mm)` | after a verified set-down, an empty read-back, the retreat and the pad record | n/a | n/a | not fired on −912 or `release_uncertain`; `held` is the sim prim path, None on the real arm | `cell/sorting.py` `_pick_and_place` (hook kind `released`) | B (`held` sim only) |

### 3.5 F/T sensor and the guards

Hardware: UFACTORY six-axis F/T sensor (spec page model AI1500), pogo-pin variant for the 850 (24 V, GND, R_A, R_B,
< 2.5 W). Range Fx, Fy, Fz 400 N; Tx, Ty, Tz 20 Nm. Resolution 0.4 N and 0.01 Nm, 200 Hz (5 Hz filtered stream in
Studio), overload ±150 %, 600 g with adapter (docs/force-sensor-2026-12-19.md). Guards are **off by default**: owner
2026-12-19, confirmed 2026-12-20 14:10 UTC, off until the bench day and on for the real arm once the sensor is zeroed.

| ID | Signal | Source → sink | Type, units | Rate / trigger | Timing | Valid range | Failure state | Implemented | Exists |
|---|---|---|---|---|---|---|---|---|---|
| FT-01 | Sensor power and data | controller flange pogo pins → sensor | 24 V, RS-485-type pair (R_A, R_B; protocol not named by UFACTORY) | continuous | n/a | n/a | controller errors 18 (F/T communication), 50 to 53 (read, set mode, set zero, overload) | hardware | U (bench: stack-up with the gripper, FT-11) |
| FT-02 | Enable `set_ft_sensor_enable(1)` | script → controller | 0/1 | once at start | before any guarded move | 1 | **no caller in the loop or the real scripts**; `has_ft_sensor` only checks that a read returns code 0 | `RealArm.set_ft_sensor_enable` | N |
| FT-03 | Zero `set_ft_sensor_zero` | guard → controller | none | once at the start of every guarded descent | then 0.1 s settle | code 0 | non-zero or exception → NO_BASELINE (−906), nothing moved | `cell/guarded.py` `guarded_move` (zero=True) | B |
| FT-04 | Force sample `get_ft_sensor_data()` | controller → guard | (code, [Fx, Fy, Fz, Tx, Ty, Tz]) N, Nm, sensor frame, zero subtracted; the SDK says filtered and load- and offset-compensated | polled every `poll_s` 5 ms during a guarded descent | a finite sample within `stale_s` 0.05 s while moving | code 0, length ≥ 3, finite | none for 0.05 s → LOST_FEEDBACK (−902). **A frozen sensor that keeps returning the same value with code 0 is not caught** | `cell/guarded.py` `fz` | B |
| FT-05 | Signal the guard uses | guard internal | \|Fz − baseline\| N; baseline = median of the last ≤ 5 finite samples after the zero | each sample | 2 consecutive samples over the threshold confirm a trip | threshold `contact_force_n` 3.0 N; press stops at `guarded_press_max_n` 10 N or `guarded_press_mm` 2 mm | Fx, Fy and torques are ignored; sign does not matter | `cell/guarded.py`; `SortSettings` | B |
| FT-06 | Read path and rate | controller → guard | request per sample over TCP 502 | 200 Hz assumed | per-request latency unmeasured; the report port 30000 streams F/T at 200 Hz (firmware ≥ 2.7.101) | n/a | if the request rate falls below 200 Hz the guard sees fewer samples per mm (0.13 mm at 25 mm/s and 200 Hz) | `cell/guarded.py`; ARM-23 | U |
| FT-07 | Guard outcome `GuardResult` | guard → loop | outcome (arrived, contact, timeout, lost feedback, stalled, interrupted, stop failed, no baseline, rejected, load lost), z_contact_mm, peak_n, press_mm, trace | per guarded descent | n/a | n/a | only arrived and contact let a grip or release follow; rejected feeds the move code back to `check_move`; the rest map to −901..−906 and −908 | `cell/guarded.py` `GuardResult`, `GUARD_CODES` | B |
| FT-08 | Guard availability | loop → controller | bool from `has_ft_sensor` | start of every pick when guards are on | before any motion | true | −907, refused before motion | `cell/sorting.py` `_pick_and_place`; `cell/arm.py` `has_ft_sensor` | B |
| FT-09 | Stop latency (trip → arm at rest) | controller | ms, mm | per trip | sets the press depth, not the sensor | unknown | unmeasured (issue #38) | none | U (bench) |
| FT-10 | Load identification `iden_ft_sensor_load_offset` / `set_ft_sensor_load_offset` | script → controller | mass kg, centroid mm, force and torque offsets | after mounting the tool (about 5 min of motions in Studio) | before the first guarded run | n/a | **not called**; without it the "compensated" Fz carries the tool's weight error into the baseline | none | N |
| FT-11 | Mechanical stack-up | flange → F/T → gripper | height mm, mass g | at assembly | n/a | n/a | order flange → F/T sensor → camera stand plate (3 mm, 14 pogo pins carry the contacts through) → tool. F/T sensor **61.6 mm** mounting face to mounting face, 77.6 mm across, from its vendor STEP (FT-Sensor-AI1500-20260413; the manual v2.7.0 has no dimensioned drawing): confirm with a caliper on arrival; it goes into the TCP offset (ARM-15) and `cell/tools.py` `FT_SENSOR_HEIGHT_M`. Whether the gripper's I/O passes through the F/T adapter and the stand's pogo pins is not documented | none | U (bench) |
| FT-12 | Implausible-trip check | loop | `implausible_trip_mm` 10 mm, `ft_capacity_n` 400 N | per trip | n/a | trip within 10 mm of the planned contact | a trip far above the planned contact is logged `implausible` | `cell/sorting.py` `put_down` | B |

### 3.6 Cameras

Sim: overhead `cam1` and `cam2` are D455 (87° HFOV, the depth stream's field, one 16:9 pinhole per camera; the Isaac prim
renders 87 × 56.2°, f ≈ 674 px at 1280 px, computed) at (0, ±0.457, 1.2) m, looking down. The height and field per model are
`OVERHEAD_CAMERA_HEIGHTS` (D455 1.2 m, D435 1.64 m) and `D455_HFOV_DEG` in `cell/geometry.py` on PR #156 (open, tip e4c227f);
`OVERHEAD_CAMERA_MODEL=D435` reproduces the old cell, and the tree at b9a4ce6 still has 1.64 m. Wrist D405 field (87°) on
link 6 offset (0.06, 0, 0) m along the tool axis; station D405 field (87°) at (0, −0.33, 0.02) m looking up. All render
1280 × 720 on demand (8 warm-up steps). Real: two RealSense D455 ordered 2026-12-21, **none on hand, no serials**, hung from
clamps under the two camera pipes on frame v4 (pipe axis 1.280 m, lens 1.20 m ±10 mm, housing 124 × 26 × 29 mm with its
underside at least 46 in = 1.168 m, design about 1.187 m; docs/frame-build-v4-2026-12-21.md); one D405 seen (serial
261122272404, firmware 5.15.1.55, in no config); station not chosen. The two D435 (serials 244222072115 and 243322071016,
firmware 5.13.0.55) are no longer in the plan: they were the stand-ins, their serials, intrinsics and noise figures in the
repo belong to them and do not carry over to the D455s.

At 1.2 m with the depth stream's 87 × 58° each D455 sees 2.28 × 1.33 m of tabletop (the sim's 87 × 56.2° prim: 2.278 × 1.281
m, issue #162 and results/area-3-d455-cell.md on PR #156), 0.56 px/mm, a 150 × 75 mm phone 84 × 42 px; the pair overlaps by
about 0.4 m across the seam (the sim figure is 0.367 m). The colour stream at 90 × 65° would see 2.40 × 1.53 m at 0.53 px/mm
(computed from the stated field, not measured). Table corners at 1.22 m along the seam are just outside each view.

| ID | Signal | Source → sink | Type, units | Rate / trigger | Timing | Valid range | Failure state | Implemented | Exists |
|---|---|---|---|---|---|---|---|---|---|
| CAM-01 | Overhead colour frame | cam1 → detector, classifier | sim: uint8 RGB 1280 × 720; real D455 colour stream: 1280 × 800, global shutter (as stated in the owner's decision 2026-12-20; the datasheet was not re-read for v2) | each look at the pile (on demand) | sim: rendered fresh; real: 30 fps on USB 3, depth 6 fps on USB 2 (a D435 observation; not measured on a D455) | 3 channels; scale at the table 0.56 px/mm for the depth-stream field the sim renders, about 0.53 px/mm for the colour field (computed); a 150 × 75 mm phone is 84 × 42 px in the sim at 1.2 m (PR #156) | sim: an empty render would raise (no check). Real: **the detector input (imgsz 1280, DET-01) and the sim camera model are 16:9 at 1280 × 720; how the real 1280 × 800 frame is cropped, letterboxed or rendered at 1280 × 800 in the sim is undefined** | `cell/perception_detector.py` `RigFrames.__call__` | S |
| CAM-02 | Overhead depth frame | cam1 → perception | float m along the optical axis (sim); uint16 at the device depth scale (real; the 1.000 mm in v1 was measured on a D435, the D455's is not measured) | with CAM-01 | aligned to colour | finite, > 0.01 m; D455 minimum depth 0.52 m (as stated in the owner's decision; not re-read in the datasheet), against 1.2 m to the tabletop and 0.9 m to the top of a 12 in pile (#161) | box with < 150 valid pixels → "no depth", no detection. **Derived, not tested:** a surface higher than 0.68 m above the table (1.2 m − 0.52 m) under a lens is inside the minimum range and reads invalid, so the arm where it passes under a camera at the pre-scan pose (0.98 m for a 12 in pile, #161) or at the hover leaves holes in the depth image; whether the point-cloud code reads them as "nothing there" is not checked | `RigFrames`; `DetectorPerception` | S (real capture in `capture-v1.py` only) |
| CAM-03 | Overhead intrinsics | cam1, cam2 → perception | fx, fy, cx, cy px, distortion | at start | n/a | **D455: none exist.** v1's measured cam1 file (fx 910.69, fy 911.00, pp (624.97, 364.58), inverse Brown-Conrady, zero coefficients, 1280 × 720) belongs to a D435 and does not apply; the D455 colour stream (1280 × 800) will need its own, measured on camera day | sim computes from HFOV: f ≈ 674.4 px at 87° and 1280 px, pp (W−1)/2 (computed); the Viam sim publisher uses W/2 (0.9 mm at table range in v1's 1.64 m geometry, not recomputed for 1.2 m) | `cell/perception_vision.py` `CameraModel`; D435 files in results/area-6-hardware/usb3/*-intrinsics.json | U (the D455 files do not exist; nothing would load them in any case: CAL-05) |
| CAM-04 | Overhead pose (extrinsics) | calibration → perception | 4 × 4, per camera | at start | n/a | camera-to-camera agreement 2 mm, 0.2°, reprojection < 0.5 px (acceptance), checked where the two views overlap (about 0.4 m across the seam at 1.2 m). The table fiducials (CAL-08, #142) are the planned second, independent solve | sim reads the prim pose (exact, SIM-07); real: undefined until the D455s hang on frame v4 | CAL rows | S |
| CAM-05 | cam2 (pad and drop camera) frames | cam2 → pad height, obstacles | as CAM-01/02 | not instantiated in the sort scripts | n/a | n/a | cam2 is the pad camera by decision (owner 2026-12-20). The gap stays: `stack_top_fn` (pad heights from cam2) is wired by no script. Coverage at 1.2 m, computed with `in_camera_view` over `pad_layout()` (PR #156, not rendered): all 19 pad zones have their centre in cam2's view, 18 with a 0.14 m margin | `cell/pad_height.py` | N |
| CAM-06 | Wrist colour and depth frame | wrist → refiner, brand, held phone, pre-scan, drop locator | sim 1280 × 720; **real configs 640 × 480** | at the hover, after the lift, after a drop, pre-scan poses | the arm must be still: the sim reads the camera pose at call time, not at capture time | depth 0.05..1.0 m; D405 min-Z 100 mm at 1280 × 720, 70 mm at 848 × 480 | wrist not seen: `wrist_seen=False` with a reason; re-image once (`reimage`), then skip the phone. **Planned (issue #112, not started):** a cable check on this view at the hover that refuses the pick and lists the phone for the operator; scope is stragglers only, because the upstream process removes charger cables and powers phones off before a pile reaches the cell (FMEA owner decision 7, 2026-12-21) | `cell/perception_vision.py` `WristDepthRefiner.capture`, `refine` | S |
| CAM-07 | Wrist intrinsics | wrist → perception | px, Brown-Conrady with real coefficients (D405) | at start | n/a | n/a | sim f ≈ 674.4 px; **no real file saved** (docs/camera-day.md) | `CameraModel` | U |
| CAM-08 | Wrist depth scale | D405 → perception | m per unit | at start | n/a | n/a | **not recorded anywhere**; the D400 default for the D405 is not confirmed from an official page; `capture-v1.py` reads it from the device | `capture-v1.py` | U (bench) |
| CAM-09 | Wrist mount pose | design / hand-eye → perception | `T_flange_cam` design (v2 #12): depth origin at (67.5, −17.5, 85.4) mm in the flange frame for the D435 (corrected 2026-12-22, results/area-3-plate-correction.md), yaw 90° (image x along flange +y, optical axis along the tool): plate CAD (two M3 holes 67.5 mm out), datasheet (left imager 17.5 mm off the body centreline, depth start 4.2 mm behind the glass), F/T 61.6 mm + plate 3 mm; yaw and the plate's quarter turn assumed. `nominal_wrist_camera(stack="stand")`. v1: (60, 0, 0) mm | at start | n/a | sim hand-eye recovered (60.4, 0.3, 0.0) mm, 0.27 mm, 0.033° (on the v1 pose) | real result none | `cell/calibration.py` `nominal_wrist_camera`, `solve_wrist_camera` | U |
| CAM-10 | Serial binding | config → realsense module | string | at start | n/a | cam1 and cam2: **the D455 serials, unknown until the pair is delivered** (ordered 2026-12-21); the configs still carry the D435 serials 244222072115 and 243322071016 until then | **wrist serial blank** in every config; blank = "first unassigned device", so cameras can swap (issue #85) | `viam/cell-local-cameras-real.json` | U |
| CAM-11 | Real overhead and wrist stream mode | module → loop | overhead D455: depth 1280 × 720 (up to 90 fps), colour 1280 × 800, USB 3.2 Gen 1 Type-C; wrist D405: 1280 × 720 colour and depth config today; 1280 × 720 at 30 on USB 3 unless the recommendation of docs/cell-decisions.md section 20 (15 fps) is taken | n/a | n/a | D455 per the owner's decision (not re-read in the datasheet); D405 depth 1280 × 720 at 5/15/30. **Three USB 3 streams on one host** (two D455, one D405): the host controller each lands on and the bandwidth left are unmeasured (CAM-19) | USB 2 drops depth to 6 fps (observed on a D435, not on a D455) | Viam config, `capture-v1.py` | B (mechanism only: the D455 modes have not been exercised) |
| CAM-12 | Depth noise model (sim) | sim → perception | σ(z) = a + b·z²; D455 a 0.0005 b 0.0021 /m (the D435's b 0.004 × 50 mm / 95 mm baseline; a not scaled): 3.5 mm at 1.2 m, 6.2 mm at 1.64 m; D435 a 0.0005 b 0.004 (11 mm at 1.64 m), kept so `OVERHEAD_CAMERA_MODEL=D435` reproduces the old cell; D405 a 0.0003 b 0.002 | each sim frame when on | n/a | n/a | **a model scaled from the baseline, not a measurement of a D455** (PR #151, issue #150): the layout at 1.2 m rests on it until camera day step 5b measures a D455 at 1.2 m against it. Off by default (`noise=False`); on in scenario-v1. The thresholds in `cell/sorting.py` were tuned for the D435's 11 mm at 1.64 m and are conservative against 3.5 mm | `cell/depth_noise.py` `PROFILES` | S |
| CAM-13 | Station frame | station → brand classifier | RGB (sim 1280 × 720; real config 640 × 480) | once per station detour, after `station_pause_s` 0.3 s | the held phone must stop swinging | n/a | only RGB used; no detector runs on it; the crop comes from the overhead size and yaw plus the TCP pose | `cell/perception_vision.py` `StationView` | U (model not chosen: owner decision 2) |
| CAM-14 | Station intrinsics and pose | station → classifier | px, 4 × 4 | at start | n/a | n/a | sim from prim; real none, and no calibration routine | `StationView` | U |
| CAM-15 | Station serial / device | config | string | at start | n/a | n/a | blank serial, `viam:camera:realsense` stanza in cell-local-real.json; absent from the camera-only profile | viam config | U |
| CAM-16 | Real frame source for the loop | camera (Viam or librealsense) → `DetectorPerception.frames` | `(rgb, depth_m, CameraModel, key)` | each look | n/a | n/a | **does not exist**: the only implementation is `RigFrames` (Isaac); real capture exists only in stand-alone scripts | `cell/perception_detector.py` (docstring "a Viam camera later") | N |
| CAM-17 | Capture timestamp and camera id on each frame and detection | camera → loop | time s (device or host clock), serial | each frame | n/a | n/a | **none**: `Detection` has no time, camera or frame id (v2: with two overhead cameras a pair of frames has two capture times; the D455's wired inter-camera sync connector could align them, whether it is wired is undefined); the sim camera module's `captured_at` is dropped by the vision service; RealSense metadata (`FRAME_TIMESTAMP`, `TIME_OF_ARRIVAL`) is not read | none | N |
| CAM-18 | Stale or frozen frame check | loop | age s | each frame | proposed: reject a frame older than the last commanded motion end, or older than 1 frame period × N (67 ms per frame at 15 fps, 33 ms at 30) | n/a | **none in the loop**; only the Viam sim camera refuses frames older than `max_age_s` 5 s; the realsense module logs "no recent depth frame" | `viam/sim_camera/sim_camera.py` `_meta` | N |
| CAM-19 (proposed, not counted) | USB topology and bandwidth | hosts → cameras | which host controller carries each of the three streams, and the bandwidth left at the chosen modes | at set-up | n/a | n/a | undefined; a bench check (camera-day step 3): without it two D455 and the D405 may share one controller and drop frames or fall to USB 2 | none | U (bench) |

### 3.7 Calibration

| ID | Signal | Source → sink | Type, units | Rate / trigger | Timing | Valid range | Failure state | Implemented | Exists |
|---|---|---|---|---|---|---|---|---|---|
| CAL-01 | Calibration board | print → solvers | ChArUco 10 × 7, square 40.0 mm, marker 30.0 mm, DICT_5X5_100, 400 × 280 mm on A3 | per calibration | n/a | flat, measured square size | n/a | `calib-v1-board.png`, `calib-v1-poses.json` | B |
| CAL-02 | Table-frame camera pose (option A, no arm) | `calib-table-v1.py` → `calib/table-frame-<serial>.json` | `T_base_cam` (OpenCV), K, distortion, rms, per-placement spread, `camera_world_rowvec` | bench day, then after any camera move | n/a | 2 mm, 0.2° between cameras; reprojection < 0.5 px; the table fiducials (CAL-08) give an independent per-camera solve to check it against | file format specified (docs/camera-day.md); `calib/` does not exist yet | `cell/calibration.py` `solve_table_camera` | N (no file yet; the files will be named by the D455 serials) |
| CAL-03 | Hand-eye, overhead (eye-to-hand, board on the flange) | arm poses + board poses → `T_base_cam` | 4 × 4 | arm day | needs the arm's FK at each capture | sim 0.40 mm, 0.034° (v1 figure, not re-run for the D455 pair at 1.2 m) | real none | `solve_overhead_camera`, `refine_hand_eye` | S |
| CAL-04 | Hand-eye, wrist (eye-in-hand) | → `T_cam_flange` | 4 × 4 | arm day | the frame and the pose read must be at the same instant (no timestamps: CAM-17) | sim 0.27 mm, 0.033° | real none | `solve_wrist_camera`; `calib-v4.py` | S |
| CAL-05 | Calibration loader | `calib/*.json` → `CameraModel` | `CameraModel.from_intrinsics(...)` | at start | before the first look | file present, rms in range, serial matches | **no loader**; `from_intrinsics` is called by no production code | `cell/perception_vision.py` `CameraModel.from_intrinsics` | N |
| CAL-06 | xArm pose convention | controller → calibration | [x, y, z, roll, pitch, yaw] mm, deg; R = Rz(yaw) Ry(pitch) Rx(roll) | n/a | n/a | n/a | "to be checked against `get_position()` on the real arm before the first run" | `cell/calibration.py` | U (bench) |
| CAL-07 | Recalibration trigger | operator / check → calibration | event | after a camera bump, a move, or a failed plane check | n/a | `camera-check-v1.py` plane fit: height, roll, pitch within tolerance | no trigger defined; the vision study that would set it is on hold (#101). Planned trigger: the fiducial drift flag (CAL-08, #142), alongside the plane check | `camera-check-v1.py` | N |
| CAL-08 (proposed, not counted) | Table fiducials: per-camera pose solve and drift flag | printed tags on the table → `cell/fiducials.py` → calibration, loop | AprilTag detections (family and size set under #142), a per-camera pose solve, a drift flag | at start and per look, once built | n/a | each overhead camera sees at least three tags (camera-day section 2b); tag size for 0.56 px/mm (87° over 1280 px at 1.2 m); each footprint is 2.28 × 1.33 m, so the table corners at 1.22 m along the seam are just outside the view and the corner tags go inside 1.1 m from the arm centre along x; none under the pile patch, the pads or the station | **planned, sim first (owner 2026-12-21, #142)**: tags rendered on the sim table and tested in scenario runs before camera day; no real tag solve exists; what the loop does on a drift flag is not defined | `cell/fiducials.py` (being written under #142, not in the tree) | N |

### 3.8 Detector and classifier

| ID | Signal | Source → sink | Type, units | Rate / trigger | Timing | Valid range | Failure state | Implemented | Exists |
|---|---|---|---|---|---|---|---|---|---|
| DET-01 | Loop detector model | file → worker | YOLO11n, one class `phone`, `runs/phone-detector-v2/weights/best.pt` (5,569,306 bytes, sha256 prefix 8f74432e3b47), imgsz 1280 | worker start | n/a | n/a | missing file: worker fails to start ("detector worker did not start") | `cell/loop_detector.py`; `cell/detector_worker.py` | B (same code would run on real frames) |
| DET-02 | Worker request | loop → worker | `<III` h, w, c + raw RGB uint8 over stdin | each look | one request at a time; about 3 MB per frame | 3 channels | zero height or EOF ends the worker | `cell/perception_detector.py` `SubprocessBoxes.boxes` | B |
| DET-03 | Worker response | worker → loop | `<I` length + JSON `{"boxes": [[x0, y0, x1, y1, conf, label]], "ms"}` pixels, conf 0..1 | per request, about 38 to 40 ms | **no timeout on either side** | conf ≥ 0.25 | a dead worker raises EOFError out of the loop; a hung worker blocks it; no restart, no error envelope | `cell/detector_worker.py`; `SubprocessBoxes._read` | B |
| DET-04 | Detection record | perception → loop | `Detection`: x, y, z_top (m, base frame), yaw_deg, tilt_deg, tilt_dir_deg, covered, confidence, length, width, thickness, brand fields, wrist fields | each look, per phone | n/a | inside the pile area (`hypot` < `PILE_SIZE`, z_top < 0.10 m) | box reasons kept in `DetectorPerception.last` only; no frame or camera id, no time, no covariance; ids are per frame (`cam1:box3`), matched across frames by position (`match_mm` 25) | `cell/perception.py` `Detection`; `cell/perception_detector.py` | B |
| DET-05 | Ranking | perception → loop | sort key (tilt deferred > 28.5°, under-score ≥ 0.08, −z_top, tilt) | each look | n/a | n/a | all covered: sort all by height | `cell/perception.py` `pick_order`; `cell/topness.py` (optional cloud) | B |
| DET-06 | Wrist refine | wrist frame → `Detection` (mutated) | x, y, z_top, yaw, tilt, covered, confidence = min(1, n_face/2000) | at the hover | n/a | ≥ 50 depth pixels, ≥ 20 face points | not seen → re-image once then skip; moved > 15 mm → re-hover | `WristDepthRefiner.refine` | B (needs CAM-06 real) |
| DET-07 | Held phone and unit check | wrist frame → loop | hang height m, confidence min(1, n/500); `HeldUnit` length, width, clipped, co_lifted | after the lift | n/a | ≥ 30 points | None → `hang_unseen`; fails the one-phone test twice → reject area or operator | `held_phone`, `held_unit`; `cell/loop_detector.py` `live` | B |
| DET-08 | Viam vision service detector | file → `yolo`, `yolo-wrist` | `runs/detector-v1` (eight stand-in classes alpha..hotel) | n/a | n/a | n/a | **a different checkpoint and class set from the loop's** (issue #85 V2); `capture_all_from_camera` fetches a second frame (issue #84) | `viam/sim_vision/vision_yolo.py`; viam configs | B (inconsistent) |
| DET-09 | Brand classifier | crops → brand | resnet18, 224 px crops (+15 % margin), classes from the calibration file: classify-v1 5 brands (T 0.9982, threshold 0.82598), classify-v2 + `screen` (T 0.52814, threshold 0.95) | per view: overhead, wrist, station | n/a | probabilities 0..1 | crops touching the image border are skipped. Planned (issue #112): a lit-screen class in the brand training set, because phones arrive powered off by the upstream process and a lit screen is a straggler (FMEA decision 7) | `cell/brand.py` `BrandClassifier`, `fuse` | B |
| DET-10 | Brand decision and unknown | classifier → routing | fused confidence (product of experts, weights cam1 0.5, wrist 0.5, station 1.0); below threshold → `unknown` pad | per phone | n/a | threshold from the loaded classifier | defaults disagree: `BRAND_THRESHOLD` 0.8, `station_threshold` 0.826, classify-v2 0.95; scripts override with the classifier's own | `cell/sorting.py` `brand_zone_of`, `wants_station` | B |
| DET-11 | Model identity in the run record | loop → run JSON / RESULT start line | classifier folder name, threshold, git sha | each run | n/a | n/a | **no weights hash, no calibration-file hash, no detector checkpoint id** in the record | `scenario-v1.py`, `sort-bench-v1.py`; `DetectorLoop.describe` (printed only) | N |
| DET-12 | Held-object identity hook (`identify`) | loop → `lookup(held)` | maps the held object to a detection | after the grip | n/a | n/a | the sim version reads truth (SIM-01, issue #80); the deployable rule is "the cup holds the intended phone" (`det.path if grip == 0`); cameras-only verification is issue #89 | `cell/loop_detector.py` `identify`; `cell/sorting.py` `lookup` | S (truth) / B (fallback) |

### 3.9 Operator

There is no operator interface process today. The operator sees RESULT lines on the console (or the log), the summary at
the end, and the review page after the fact. Start is running a script; there is no pause or resume; a restart is a
fresh run.

| ID | Signal | Source → sink | Type, units | Rate / trigger | Timing | Valid range | Failure state | Implemented | Exists |
|---|---|---|---|---|---|---|---|---|---|
| OPR-01 | Stop reason | loop → operator, run record | one line string + `stop_code` int | first stop only (`stop_run`) | at the stop | forms in section 3.2 | n/a | `cell/sorting.py` `stop_run`; `SortResults.stop_reason`, `stop_code` | B |
| OPR-02 | Operator item: non-phone left where it lay | loop → operator | free text `(<x>, <y>) mm an object that is not a phone, the hold was not sound` | when no clean-up ran | end of run | n/a | operator collects it | `sort_pile` | B (the non-phone decision is sim truth today: SIM-02) |
| OPR-03 | Operator item: not one phone | loop → operator | `(<x>, <y>) mm not one phone (failed the one-phone test <n> times)` | unit failed the test twice, no unknown pad | end of run | n/a | split or remove the unit | `sort_pile` | B |
| OPR-04 | Operator item: unit on a pad | loop → operator | `... unit of more than one phone on the <zone> pad ...` | unit routed to a pad on the second trip | end of run | n/a | split by hand; the pad count is short | `sort_pile` | B |
| OPR-05 | Operator item: release not confirmed | loop → operator | `pad <zone>: release not confirmed (pick <n>), check the pad and its count` | `release_uncertain` | end of run | n/a | look at the pad, reconcile its count (`pads_uncertain`) | `sort_pile` | B |
| OPR-06 | Operator item: pads full for a zone | loop → operator | `(<x>, <y>) mm pads full for <zone> (<stack> phones, limit <max> per pad)` | phone skipped (unknown pads full, reservation failed) | end of run | n/a | empty the pad, take the phone | `sort_pile` | B |
| OPR-07 | Operator item: pads full, run stopped (PR #99) | loop → operator | `pads full for <brand>: run stopped (...); <k> phone(s) left in <where>: empty or swap the <brand> pads and restart` | −915 | at the stop | n/a | empty or swap the brand's pads, restart (OPR-15) | `sort_pile`, `pads_full_reason` | B (PR #99) |
| OPR-08 | Operator items from the clean-up: out of reach, no pad for brand, controller error, non-phone twice, not picked up | loop → operator | five text forms `(<x>, <y>) mm <reason>` | clean-up pass | end of run | n/a | collect by hand; clear the error | `_cleanup_pass_body` | B |
| OPR-09 | Operator item: not seen | loop → operator | literal `not seen`, repeated | `expected_phones` shortfall (sim count) or drops minus strays found | end of run | n/a | search the table. **Depends on a count the real cell does not have** (SIM-05) | `_cleanup_pass_body` | S |
| OPR-10 | Operator summary line | loop → operator | `RESULT operator: <n> phone(s) to collect by hand: <items; ...>` and `RESULT summary: ...` | end of run | n/a | n/a | items have no kind field, no code, no structured location: issue #81 covers the batch result | `sort_pile`, `summarize` | B |
| OPR-11 | RESULT lines (per pick, phases, stops, grip, capacity, clean-up, accounting) | loop → console, log | text, about 70 templates in `cell/sorting.py` | per event | n/a | parsed by the audit, demo recorder and review page (LOG-06) | case and format drift breaks parsers: PR #99 prints `RESULT STOP: pads full`, the demo parser looks for `RESULT stop:` | `cell/sorting.py` (log callable) | B |
| OPR-12 | Hook events | loop → instruments | `guard_hook` kinds `pick_plan`, `pick`, `setdown_plan`, `setdown`, `released`, `release_uncertain`, `no_destination`; `attempt_hook(det)`; `on_cleanup_start()` | per event | n/a | n/a | "never steers": an exception in a hook is logged and ignored | `_pick_and_place` `hook`; `SortSettings` | B |
| OPR-13 | Start | operator → loop | run a script (`sort-v5.py`, `scenario-v1.py`, ...) with env settings | per run | n/a | n/a | no pre-start checklist in the loop (ARM-20); pad counts start at zero | scripts | B (scripts only) |
| OPR-14 | Pause and resume | operator → loop | none | n/a | n/a | n/a | **does not exist**; `set_state(3)` pause is in the contract but no caller; the physical e-stop is the only stop | none | N |
| OPR-15 | Restart after a stop | operator → loop | clear the error (Studio or a deliberate `arm.recover()`), re-run the script | after any stop | n/a | n/a | **no state carried**: pad counts, reservations, uncertain pads and the ledger are lost; a phone left on the cup is not known to the new run | none | N (owner decision 3) |
| OPR-16 | Acknowledge an operator item or stop | operator → loop | none | n/a | n/a | n/a | **does not exist** | none | N |
| OPR-17 | Software stop (Ctrl-C → `emergency_stop`) | operator → loop → controller | SIGINT | any time | n/a | n/a | exists in `real-v1.py`; an open arm-day checklist item for every arm-moving script; scenario-v1 has a wall budget and SIGTERM that end and score, not stop the arm | `real-v1.py`; `scenario-v1.py` `_on_term` | U |

### 3.10 Logging, audit, recordings, review page

| ID | Signal | Source → sink | Type, units | Rate / trigger | Timing | Valid range | Failure state | Implemented | Exists |
|---|---|---|---|---|---|---|---|---|---|
| LOG-01 | Scenario run JSON | scenario-v1.py → `results/scenarios/<scenario><TAG>-<seed>.json` | JSON: scenario, seed, git, summary, records per pick, loop_report (with PR #99 stop_reason, stop_code, pads_full_stop), drops, seals, ... | end of run (and on skip) | n/a | n/a | written from truth and loop results; sim only | `scenario-v1.py` `write_row` | S |
| LOG-02 | Demo JSON and media | demo-record-v1.py → `demo/phone-sort-<TAG>.json`, `.mp4`, highlight, poster | JSON (marks, timing, numbers) + video | end of recording | n/a | n/a | mp4 gitignored | `demo-record-v1.py` | S |
| LOG-03 | Audit sidecar `logs/<run>.audit.json` (format run-audit-v1) | `cell/run_audit.py` → review, issues | JSON: column, checks (18), picks, pads, settings; PR #99 adds stop_reason, stop_code | end of run with `AUDIT=1` | n/a | thresholds in `AuditSettings` | reports a stop, does not flag it; opens a `run-audit` issue per flagged run only with `AUDIT_ISSUES=1` | `cell/run_audit.py` `AuditReport` | S (log-only mode `source: log` could run on a real log) |
| LOG-04 | Audit raw records `*.audit-records.json` | `cell/audit_sim.py` → auditor | per pick boxes, forces, codes, timings | per pick | n/a | n/a | reads the Isaac stage: sim only | `AuditRecorder` | S |
| LOG-05 | Run log | script → `logs/<name>.log` via tee | text, RESULT lines | per run | n/a | n/a | scripts outside the tidy rule write to the root; `scripts/tidy-root.sh` moves them | CLAUDE.md run pattern | B |
| LOG-06 | Log parsers | log → audit, scenario rows, demo marks, review page | regexes (`PICK_RE`, `STOP_RE`, `_PICK_LINE`, review `RESULT pick \d+: ... -> (\w+)`) | on read | n/a | n/a | **the review page's `\w+` cannot match pad names with a hyphen (`apple-1`)**; the demo parser misses `RESULT STOP:` | `cell/run_audit.py`, `cell/scenarios.py`, `demo-record-v1.py`, `review/review-server-v1.py` | B |
| LOG-07 | Review page inputs | files → page | demo JSON and mp4, `logs/demo-record-*.log`, `logs/scenario-*.log`, area-11 tables, `*.vlm.json`, GitHub issues, lock queue | on page load | n/a | n/a | does not read `*.audit.json`, the stop reason or the operator items | `review/review-server-v1.py` | S |
| LOG-08 | Review page outputs | page → repo, GitHub | `review/feedback.jsonl`, `review/decisions.jsonl`, issues and comments | operator action | n/a | n/a | controls no run, lock, camera or arm | `review/review-server-v1.py` | B |
| LOG-09 | Run record on the real path | real-arm run → file | none | n/a | n/a | n/a | **no JSON writer**: `real-v1.py` and the loop print RESULT lines only; no tree commit, settings, model hashes, camera serials or calibration ids are written for a real run | none | N |
| LOG-10 | Camera captures | `capture-v1.py` → folder with PNGs and `meta.json` | colour PNG, depth uint16 mm PNG, meta: serial, intrinsics, depth unit, `time` (host clock), `epoch` | per capture (median of 5 frames) | 5 s frame timeout | n/a | hardware timestamps not read | `capture-v1.py` | R |

### 3.11 Simulator-only interfaces (never deployable inputs; issue #80)

Each row is something the simulator provides that the real cell will not. "Reaches control" means it changes a motion,
a pick or skip, a zone choice or a stop. The real path must take the fallback named in the last column, and a replay
with scoring on and off must give the same commands (issue #80, done-when).

| ID | Interface | SIM | Reads | Reaches control? | Where | Real-path fallback |
|---|---|---|---|---|---|---|
| SIM-01 | `DetectorLoop.identify` | SIM | `truth.find_phones()` matched to the held prim | **yes**: neighbour re-route, release and re-grip 1.5 mm lower (#80) | `cell/loop_detector.py` `identify`; `cell/sorting.py` `lookup` | the intended detection (`det.path if grip == 0`); cameras-only verification #89 |
| SIM-02 | `arm.gripped_object()` | SIM | the physics engine's held prim path | **yes**: `grip_state` uses it before the vacuum bit; non-phone and wrong-phone routing; `held` in hooks | `cell/arm_sim.py` `gripped_object`; `cell/sorting.py` `grip_state` | the held bit (VAC-03); no non-phone detection by the cup |
| SIM-03 | `SortSettings.expected_phones` | SIM | the spawned phone count | **yes**: shortfall clean-up, early exit, "not seen" items | `cell/sorting.py` `_cleanup_pass_body`, `_accounting`; `scenario-v1.py` | none yet: empty scene vs missed detection vs failed camera must be told apart without it (#80) |
| SIM-04 | Camera pose from the USD prim | SIM | exact extrinsics | **yes**: every pixel-to-world conversion | `cell/perception_vision.py` `CameraModel` | CAL-05 loader |
| SIM-05 | Wrist pose at call time | SIM | the simulated link transform | **yes**: wrist height, tilt, held phone | `WristDepthRefiner.model` | hand-eye (CAL-04) + the arm pose read at capture (CAM-17) |
| SIM-06 | Perfect depth (noise off by default) | SIM | renderer depth | **yes** in noise-off runs | `cell/loop_detector.py` (noise=False) | real depth; the noise model only approximates it |
| SIM-07 | `arm.moves` arrival record | SIM | sim pose error per move | **yes**: hover gate, set-down arrival with code 100 | `cell/sorting.py` `_mv`, `setdown_arrived` | live `get_position` only (ARM-07) |
| SIM-08 | Sim clock and stepping (`run`, `step_once`, `sim_time`, `advance`) | SIM | sim time | **yes**: settle waits (VAC-07), guard tick | `cell/sorting.py` `_pause`, `settle_release`; `cell/guarded.py` | wall clock; a real settle time must be set |
| SIM-09 | Hold watch at every physics step | SIM | surface-gripper status | **yes**: stops the carry at the drop | SimArm, FakeArm | VAC-09 (not wired) |
| SIM-10 | Injected drops, seal failures, controller errors | SIM | scenario settings | inputs to the sim; the loop reacts to their effect only | `cell/arm_sim.py` `set_drops`, `set_seal_failures`; `cell/scenarios.py` | none needed |
| SIM-11 | Isaac F/T model (incoming joint force, 0.4 N quantisation, 200 Hz, no noise, hysteresis, crosstalk or filter) | SIM | physics | **yes** when guards are on in sim; mirrors use it too | `cell/arm_sim.py` `_ft_setup` | FT-04 (the SDK's filtered, compensated value is a different signal) |
| SIM-12 | Scorer truth (`attempt_hook` scoring, `guard_hook` truth fields, `Recorder`, `classify_final`, audit recorder) | SIM | stage poses and bounds | no ("never steers") | `scenario-v1.py`, `cell/audit_sim.py` | none needed |
| SIM-13 | Viam sim camera `meta` (`truth` list, `camera_world_usd_rowvector`) | SIM | stage truth | the camera pose reaches the Viam obstacle planner | `viam-cam-pub-v2.py`; `cell/arm_viam.py` `_fetch_cloud` | `live_camera_world` from calibration |
| SIM-14 | `GroundTruthPerception` and `phone:brand` attributes | SIM | USD attributes | **yes** in ground-truth runs (sort-bench truth mode), not in detector runs | `cell/perception.py` | the detector and classifier |

---------------------------------------------------------------------------------------------------------------------------

## 4. Interface diagram (text)

```
                    ┌──────────────── operator ───────────────┐
                    │ runs a script · reads RESULT lines ·     │
                    │ clears errors in Studio · e-stop         │
                    └───┬───────────────▲─────────────────┬────┘
                        │ start (OPR-13)│ stops, items    │ e-stop (ARM-24)
                        ▼               │ (OPR-01..12)    ▼
 ┌──────────┐ frames  ┌─┴───────────────┴──┐  SDK TCP 502  ┌────────────────────┐ pogo  ┌──────────┐
 │ cameras  ├────────►│  sorting loop      ├──────────────►│ UFACTORY control   ├──────►│ F/T      │
 │ D455 x2  │ CAM-01..│  cell/sorting.py   │ ARM-01..24    │ box (850 firmware) │ FT-01 │ sensor   │
 │ D405     │ 18      │  sort_pile         │◄──────────────┤                    │◄──────┤ 200 Hz   │
 │ station ?│         │                    │ codes COD-*   │ ports 30000-30003  │       └──────────┘
 └────┬─────┘         │  detector worker ◄─┤ DET-02/03     │ (unused: ARM-23)   │ tool  ┌──────────┐
      │ USB           │  (env_gputest)     │               │                    ├──────►│ vacuum   │
      ▼               │                    │               └─────────▲──────────┘ I/O   │ gripper  │
 ┌──────────┐ gRPC    │  RESULT lines,     │  Viam motion (opt-in)   │ Modbus 502       │ DP-30    │
 │ viam-    ├────────►│  hooks ────────────┼──► logs/, audit,        │                  └──────────┘
 │ server   │◄────────┤                    │    review page (LOG)    │
 └──────────┴─────────┴────────────────────┘ VMO-01..10 ─────────────┘
```

Real-path gaps on the arrows: cameras → loop (CAM-16, no real source), frame time (CAM-17, CAM-18), report ports
(ARM-23), F/T enable and load identification (FT-02, FT-10), the hold watch (VAC-09), operator → loop beyond start
(OPR-14..16).

---------------------------------------------------------------------------------------------------------------------------

## 5. Owner decisions (priority order, one question each)

1. **Grip confirmation on the real cell: is the vacuum gripper's one low/normal pressure bit enough?** It feeds every
   grip, carry and release decision (VAC-03, VAC-04, COD-24, COD-25). Options:
   (a) the bit alone, with the delays measured on the bench (VAC-05, VAC-07);
   (b) the bit plus a camera check after the lift (issue #89);
   (c) add an analog vacuum transducer on a tool analog input (AI0, 0..3.3 V or 4..20 mA), so a falling seal is seen before
   it lets go.
2. **Which station camera?** CAM-13..15 are undefined until it is chosen. Options:
   (a) a D405 on the RealSense module, like the wrist;
   (b) a USB (UVC) colour camera module, RGB only, which is all the station uses;
   (c) no station camera, if issue #82 shows overhead plus wrist is enough.
3. **What does a restart after a stop keep?** OPR-15 has no state today: pad counts and uncertain pads are lost. Options:
   (a) the operator empties every pad and clears the table before each restart;
   (b) the loop writes pad counts, uncertain pads and the last stop to a state file, and the operator confirms it at start;
   (c) the loop re-measures pad heights with cam2 at start (`cell/pad_height.py`), with (b) as the fallback.
4. **How does the guard read the F/T sensor on the real arm?** FT-04, FT-06, ARM-23. Options:
   (a) poll `get_ft_sensor_data` over port 502, as today, if the bench shows ≥ 200 Hz;
   (b) a reader thread on report port 30000, 200 Hz with the sensor (firmware ≥ 2.7.101);
   (c) the controller's own F/T collision detection (`set_ft_collision_detection`, thresholds 5 to 200 N) as a backstop
   under (a) or (b).
5. **What does the operator get during bench week and the first runs?** OPR-10, OPR-14, OPR-16. The full HMI
   specification is on hold in #101; this is only the interim interface. Options:
   (a) console RESULT lines and the summary, as today;
   (b) a read-only status panel on the review page (stop reason, operator items, pad counts);
   (c) a minimal operator page with pause, resume and acknowledge.
6. **Which safety inputs are wired, and does the loop see them separately?** ARM-24. Options:
   (a) the control box e-stop only, seen by the loop as −9 or state 4;
   (b) add a protective-stop input (door or light curtain on SI0/SI1) and map it to its own stop reason;
   (c) as (b), plus controller outputs (Error, Collision, Robot Moving) on a stack light.
7. **Tool stack order: F/T sensor between the flange and the gripper?** FT-11, ARM-15, ARM-16. Options:
   (a) flange → F/T → vacuum gripper, the TCP offset including the F/T height measured on arrival;
   (b) gripper on the flange until guards are needed, F/T added later, with the TCP and load re-set;
   (c) decide at assembly, after checking that the gripper's I/O passes through the F/T adapter.

### Answered on 2026-12-21 (owner decisions since v1)

None of the seven questions above was answered. These were decided, each with the rows it changes:

| Decision | Answer | Rows | Source |
|---|---|---|---|
| Overhead cameras | two RealSense D455 at a lens height of 1.2 m on frame v4 (columns 48-3/4 in); the D455 pair was ordered 2026-12-21 | CAM-01..05, 10..12, 17, 18 | issue #162; docs/frame-build-v4-2026-12-21.md |
| Software ceiling | stays 1.12 m (the 1.25 m decision of the same morning was withdrawn: at 1.2 m the housings are within the tool's reach) | ARM-19, COD-29, VMO-04, VMO-05 | issue #157 |
| What a refused transit does | stop for the operator: −920 stays a fault, nothing sent, no re-plan, no skip | COD-29, ARM-19 | issue #157 |
| Reduced-mode TCP boundary | x, y within ±1050 mm | ARM-18 | frame v4 section 3 |
| Fiducials on the table | sim first, now; tags sized for 0.56 px/mm; corner tags inside 1.1 m along x | CAL-08, CAL-02, CAL-07 | issue #142 |
| Tall piles | prepare for piles up to 12 in (0.305 m); heights from the measured pile top, swing-back height too | ARM-01, ARM-02, ARM-04, VAC-09 (planned) | issues #114, #161 |
| Cables and powered phones | yes, the upstream process removes charger cables and powers phones off before a pile reaches the cell; the cell handles stragglers only (a wrist-view cable check, a lit-screen class). FMEA owner decision 7 | CAM-06, DET-09 (planned) | issue #112; docs/fmea-review-2026-12-20.md |
| Bench day | moved to about 5 January 2027, after the frame is built (v1 section 8 says "the bench day" without a date). Decision 5 above ("bench week") therefore falls then; PLAN.md's Bench day row still carries the 2026-12-19 wording | section 8 | owner decisions of 2026-12-21 |

---------------------------------------------------------------------------------------------------------------------------

## 6. Engineering gaps, filed as issues

Each issue cites its rows here. `needs-bench` marks what only the hardware can settle; `agent-ok` marks CPU-only work an
outside agent may take.

Filed 2026-12-20 from this document (12 open, one closed as a duplicate):

| Issue | Rows | Gap | Labels |
|---|---|---|---|
| #128 | COD-08, VAC-09 | the repo's hold-lost code 101 is the SDK's CHECK_FAILED; a real 101 reads as a dropped phone | area-5, area-4, agent-ok |
| #129 | ARM-07, ARM-08, COD-07, SIM-07 | real-arm moves wait without a deadline; a set-down ending in 100 cannot be verified without `arm.moves` | area-5, area-4, agent-ok |
| #130 | VAC-02, VAC-05, VAC-07, COD-25 | held-bit timing on the real gripper: no settle before the release read-back (false −912), delays and `hardware_version` unmeasured | area-4, needs-bench |
| #131 | VAC-09, ARM-23 | closed as a duplicate of #119 (filed by the FMEA review minutes earlier) | |
| #132 | ARM-20..22, VMO-09, COD-09 | readiness check in the loop, link health, ViamArm's dropped link as 1 and `.connected` as a method | area-5, agent-ok |
| #133 | ARM-15..18, FT-11 | controller tool settings set from one place, F/T height and gripper mass measured (read-back half is #103, #107) | area-5, area-8, needs-bench |
| #134 | FT-02, FT-04, FT-06, FT-10, ARM-10 | F/T enable, load identification, achieved sample rate, controller state 0 during a move (frozen-sample half is #124) | area-4, needs-bench |
| #135 | CAM-16..18, CAL-04, SIM-05 | a real frame source for the loop, camera serial and calibration id on every frame and Detection (age gate is #110) | area-6, area-3, agent-ok |
| #136 | CAL-02, CAL-05, CAM-03, CAM-06..08, SIM-04 | calibration loader, D405 intrinsics and depth scale, wrist resolution | area-6, needs-bench |
| #137 | DET-01, DET-09..11 | detector, classifier and calibration hashes in every run record; one brand-threshold source | area-3, area-1, agent-ok |
| #138 | DET-02, DET-03 | detector worker timeout, error message, restart | area-3, agent-ok |
| #139 | LOG-06, OPR-11 | review page regex misses hyphenated pads; demo marks miss `RESULT STOP` from #99 | area-10, agent-ok |
| #140 | LOG-09, OPR-01, OPR-10 | a JSON run record on the real path | area-10, agent-ok |

Filed the same afternoon by the FMEA review (docs/fmea-review-2026-12-20.md) and touching rows here: #103 and #107
(start-up read-back of TCP, payload and safety configuration: ARM-15..18), #104 (retreat first at start and after a stop:
OPR-15), #105 (vacuum self-test at start: VAC-03, VAC-04), #108 (pad inventory from cam2 at start: OPR-15, owner decision
3 c), #110 (frame-age gate: CAM-18), #115 (per-frame quality check: CAM-06, CAM-13), #119 (HoldWatcher on the real
backends: VAC-09), #122 (pause protocol: OPR-14), #124 (F/T staleness by sample counter: FT-04), #125 (stop requests between
picks: OPR-17).

Already filed before this document and covered by it: #38 (stop latency, FT-09), #76 (the controller boundary, ARM-18),
#80 (scorer truth, SIM-01, SIM-03), #81 (structured batch result, OPR-10), #84 (one acquisition per Viam request,
DET-08), #85 (Viam camera profile, serials, authoritative detector, fresh-frame readiness: CAM-10, DET-08, VMO-10),
#89 (held-object verification by camera, DET-12), #97 (wrist look after an unconfirmed release, VAC-08).

---------------------------------------------------------------------------------------------------------------------------

## 7. Proposed rule for CLAUDE.md (not applied here)

> **Interfaces before code (added <date>).** A new signal between two parts of the cell (loop, controller, gripper, F/T
> sensor, cameras, detector, classifier, operator, logs) gets its row in docs/icd-cell-v2.md (or its successor) before
> the code that produces or consumes it is written. The row gives source, sink, type and units, rate, timing, valid
> range, the consumer's behaviour when the signal is missing, stale, out of range or contradictory, and where it is or
> will be implemented, with Exists set honestly (S, R, B, N, U). A PR that adds or changes a signal updates the row in the
> same PR, and a reviewer refuses one that does not. A simulator-only signal goes in the SIM table with its real-path
> fallback, and must not reach a control decision.

---------------------------------------------------------------------------------------------------------------------------

## 8. Hand-over

What is done (v1, 2026-12-20): every interface in the tree at 224a1c1 plus PRs #99 and #100 is tabulated. Owner decisions
are in section 5 and the issues are in section 6. Code line numbers were read from the tree; the sub-surveys that produced
the rows were checked against the code for the claims that drive issues: the 101 collision, the SDK's `emergency_stop`,
`settle_release`, the regexes, the F/T calls and `wait_move`.

What is done (v2, 2026-12-21, issue #163): the rows the owner's decisions of 2026-12-20 and 21 change are rewritten (the
change log at the top lists each with its source); v1's section 10 is folded into them and removed; v1 is untouched. The
counts were redone by script over the tables of this file (not including the two proposed rows): 150 rows, of which 85 are
B, 19 S, 24 U, 20 N and 1 R (plus COD-30, reserved); 63 undefined or only partly defined on the real path, against 62 in v1,
the one difference being CAM-03.

What is not done: nothing here was run against hardware. No D455 is on hand: every D455 figure is the owner's decision as
written, an arithmetic result (marked computed), a sim figure from PR #156 (marked sim), or the baseline-scaled noise model
(CAM-12, not a measurement). The D455's minimum depth 0.52 m, stream modes and colour shutter are as the owner's decision
states them and were not re-read in Intel's datasheet for v2. The D405 default depth unit was not confirmed from an official
page (v1). The SDK's reduced-mode boundary format and the meanings of controller codes C54 and C60 were not found in the SDK
doc as read. Figures marked "to measure" in the rows: D455 depth scale, intrinsics, serials and depth noise at 1.2 m; USB
topology; the real 1280 × 800 colour handling in the detector; the lens offset under the camera pipe (the 80 mm in frame v4
is the v3 D435 figure). `docs/arm-day.md` still says ±1100 mm for the boundary; `cell/geometry.py` on the tree still has
1.64 m and 66 in columns until PR #156 / issue #162 land; the `viam/*.json` configs were not re-read for frame v4.

Where the next step starts: answer owner decisions 1 to 3 before the arm day. The bench day, about 5 January 2027 after the
frame is built, settles the `needs-bench` rows: VAC-02, VAC-05, VAC-07, FT-06, FT-09, FT-11, ARM-08, ARM-10, CAM-08, CAL-06,
and now the D455 rows CAM-02, CAM-03, CAM-10, CAM-12 and CAM-19 (camera-day step 5b measures the D455 depth noise at 1.2 m
against the model). After a signal changes, update its row here first (section 7).

---------------------------------------------------------------------------------------------------------------------------

## 9. Sources

Repository (read at 224a1c1 and the PR diffs): `cell/arm.py`, `cell/arm_real.py`, `cell/arm_viam.py`, `cell/arm_sim.py`,
`cell/arm_fake.py`, `cell/arm_mirror.py`, `cell/arm_mirror_viam.py`, `cell/motion_outcome.py`, `cell/guarded.py`,
`cell/link_watch.py`, `cell/capacity.py`, `cell/sorting.py`, `cell/perception*.py`, `cell/loop_detector.py`,
`cell/detector_worker.py`, `cell/brand.py`, `cell/topness.py`, `cell/calibration.py`, `cell/run_audit.py`,
`cell/audit_sim.py`, `cell/scenarios.py`, `scenario-v1.py`, `real-v1.py`, `capture-v1.py`, `camera-check-v1.py`,
`viam/*.json`, `viam/sim_camera/sim_camera.py`, `viam/sim_vision/vision_yolo.py`, `review/review-server-v1.py`,
docs/sdk-vs-viam.md, docs/arm-day.md, docs/camera-day.md, docs/force-sensor-2026-12-19.md, docs/cell-decisions.md,
results/control-stack.md, results/area-4-grip-release.md, results/area-4-refusal-policy.md,
results/area-5-first-motion-guard.md, results/area-6-hardware.md, results/area-8-tools.md; installed xarm-python-sdk 1.18.16
(`xarm/x3/code.py`, `xarm/x3/base.py` `wait_move`, `xarm/x3/xarm.py` `emergency_stop`, `xarm/wrapper/xarm_api.py`).

External:
- xArm Python SDK API: https://github.com/xArm-Developer/xArm-Python-SDK/blob/master/doc/api/xarm_api.md
- xArm Python SDK return, error and warning codes: https://github.com/xArm-Developer/xArm-Python-SDK/blob/master/doc/api/xarm_api_code.md
- UFACTORY 850 technical specifications (payload, joint ranges, Cartesian range, I/O, vacuum gripper): https://docs.850.ufactory.cc/8.technical_specifications.html
- UFACTORY 850 controller electrical interface (CI/DI/CO/DO, safety inputs): https://docs.850.ufactory.cc/3.controller_electrical_interface.html
- UFACTORY 850 tool electrical interface (tool I/O, RS-485, 24 V): https://docs.850.ufactory.cc/4.robotic_electrical_interface.html
- UFACTORY 850 safety: https://docs.850.ufactory.cc/1.safety.html
- UFACTORY report ports 30000 to 30003: https://docs.supportarticle.ufactory.cc/support_articles/developer/firmware/data-description-of-tcp-port.html
- xArm Vacuum Gripper specifications: https://docs.accessories.ufactory.cc/xArm_Vacuum_Gripper/4.Technical_Specifications.html
- xArm Vacuum Gripper control (Modbus registers, feedback): https://docs.accessories.ufactory.cc/xArm_Vacuum_Gripper/3.Control.html
- UFACTORY six-axis F/T sensor specifications: https://docs.accessories.ufactory.cc/6_Axis_Force_Torque_Sensor/5.Technical_Specifications.html
- F/T sensor introduction (overload): https://docs.accessories.ufactory.cc/6_Axis_Force_Torque_Sensor/1.Introduction.html
- F/T sensor installation (850 pogo pins): https://docs.accessories.ufactory.cc/6_Axis_Force_Torque_Sensor/2.Installation.html
- F/T sensor control (zero, load identification, modes): https://docs.accessories.ufactory.cc/6_Axis_Force_Torque_Sensor/3.Control.html
- RealSense D400 series datasheet, rev 023, March 2026 (stream tables, min-Z, depth quality): https://www.realsenseai.com/wp-content/uploads/2026/03/RealSense-D400-Series-Datasheet-Mar-2026.pdf
- RealSense D435 product page: https://realsenseai.com/stereo-depth-cameras/stereo-depth-camera-d435/
- RealSense D405 product page: https://realsenseai.com/stereo-depth-cameras/stereo-depth-camera-d405/
- librealsense frame metadata (timestamps): https://github.com/IntelRealSense/librealsense/blob/master/doc/frame_metadata.md
- Viam arm API: https://docs.viam.com/dev/reference/apis/components/arm/
- Viam motion service API: https://docs.viam.com/dev/reference/apis/services/motion/
- Viam camera API (`captured_at`, intrinsics): https://docs.viam.com/dev/reference/apis/components/camera/
- Viam vision service API: https://docs.viam.com/dev/reference/apis/services/vision/
- Viam frame system (mm, orientation types): https://docs.viam.com/motion-planning/frame-system/overview/

Added in v2 (2026-12-21):
- docs/frame-build-v4-2026-12-21.md (columns, ring and pipe heights, lens 1.20 m, underside, clearances, the ±1050 mm boundary).
- PLAN.md: "The cell, as the sim will build it" table and the "Overhead layout (2026-12-21)" decision row.
- Issues (guycaprioli/isaac-tests): #162 (frame v4, D455 at 1.2 m, geometry constants, the sim numbers), #157 (ceiling kept at
  1.12 m, refused transit stops), #161 and #114 (tall piles, heights from the pile top), #112 (cables, powered phones), #142
  (fiducials), #163 (this revision). The owner's decision comments of 2026-12-21 on each.
- `cell/geometry.py` (`OVERHEAD_CAMERA_HEIGHTS`, `D455_HFOV_DEG`) and `cell/depth_noise.py` (`PROFILES["D455"]`, b = 0.004 × 50 / 95),
  `results/area-3-d455-cell.md`, all on PR #156 (branch `issue-152-d455-cell`, tip e4c227f); `cell/depth_noise.py` and
  `results/area-3-view-fusion-v2.md` ("D455 profile") are also in the tree via PR #151.
- docs/fmea-review-2026-12-20.md (rows B21, D8, G4; decision 7), docs/camera-day.md and docs/cell-decisions.md (updated with this file).
- D455 figures (87 × 58° depth, 90 × 65° colour, 1280 × 720 depth up to 90 fps, 1280 × 800 colour global shutter, 95 mm baseline,
  0.52 m minimum depth) are as stated in the owner's decision of 2026-12-20 and the issues; the D400 datasheet above covers the
  family but was not re-read for this revision.
