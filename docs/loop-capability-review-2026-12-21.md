# Loop capability review against a mature pick-and-place cell, 2026-12-21

Written on `claude/issue-167-grippers-v3-fda386` (from `fix/wrist-cam-tilt` at 3912247), at the owner's request after
the second gap found outside the map (owner, 2026-12-21: "Review the loop process and make sure it contains all the
covered items; this is the second item I have found that was not mapped out"). The item that prompted it: grasp
planning. Issue #68 (filed 2026-12-19 on the owner's word) asks for a grasp-pose planner, but the failure-mode map
(docs/fmea-review-2026-12-20.md) has no row for it, the loop has none, and the #167 brief and my work under it did not
connect to it.

## Why the map missed it

The map of 2026-12-20 is organised by **what can go wrong in the stages the loop already has** (start-up, capture,
ranking, hover, descent, grip, carry, station, destination, set-down, clean-up, envelope, sensors, operator, recovery,
sim gap), cross-referenced against the tree. A capability the loop does not have at all leaves no stage to hang a
failure mode on: there is no "grasp choice" stage, so there is no "wrong grasp chosen" row, and nothing pointed at #68.
The same holds for motion planning with a collision model, pile singulation, regrasp and the others below. The fix is
a second axis: a **capability checklist** of what a mature cell of this class does, each capability marked present,
partial or absent in this tree, with a map row for each one that is not present. This document is that checklist; the
rows it adds are section R of the map.

How to read the table: **Mature cell** is the general practice for vision-guided picking of flat objects from a pile
(bin picking) with a cobot; **This tree** names the file and function or says absent; **Map** is the failure-mode row
(or "none"); **Issue** is the open issue that carries it (or "none").

## The checklist

| # | Capability | Mature cell | This tree (fix/wrist-cam-tilt + #167) | Map | Issue | State |
|---|---|---|---|---|---|---|
| 1 | Camera calibration (intrinsics, hand-eye, table frame) and drift checks | Calibrated per camera, checked against fiducials at start and after a stop | cell/calibration.py (board fit, table frame); no loader for the real files; fiducial checks in progress | A7, D7, M3 | #136, #106, #142 | partial |
| 2 | Tool and controller configuration (TCP, payload, collision sensitivity) from one record | Tool record pushed to and read back from the controller; refuse on mismatch | cell/tools.py specs; no set or read-back of the TCP load in cell/ (no `set_tcp_load` anywhere) | A2, A8 | #103, #133, #107 | absent on the real path |
| 3 | Frame contract (timestamps, camera id, freshness) | Every frame carries a sensor time; stale frames rejected | sim frames on demand | B14, M2, M9 | #110, #135 | absent on the real path |
| 4 | Detection and instance segmentation | Learned detector + instance masks | YOLO boxes on the overhead, the wrist cloud split | B3-B5 | #31, #32 | partial |
| 5 | Target pose estimation (face plane, yaw, tilt) | 6-DoF pose per instance | wrist plane fit (WristDepthRefiner), overhead face fit | D1-D4, C6 | | present |
| 6 | One scene model shared by perception, grasp and motion | A fused point cloud or occupancy grid of the pile, the stacks and the fixtures, updated after every pick, read by every planner | each consumer reads its own view: the overhead per round, the wrist at the hover, the pre-scan (off by default), Viam's obstacles on the Viam path only | Q5 (obstacles only) | none | **unmapped (R1), #172** |
| 7 | Pick order and pickability | Rank by exposure and reachability | topness ranking, covered check, tilt deferral | C1, C2, C6 | | present |
| 8 | **Grasp planning**: candidates, collision with the real gripper geometry, grip quality, reachability, choice, refusal with a reason | Sampled or learned candidates scored per pick, for every tool | cup: face centre, tilted to the normal (#21), seam shift; jaws: one fixed grasp (centred, across the width, vertical) with a yes/no clearance check (#167, cell/jaw_check.py); no candidates, no grip-quality score, no choice | none | **#68** (grasp-pose planner), #116 (cup grip point), #117 (descent corridor) | **unmapped (R2)** |
| 9 | Reachability before committing | IK check of each candidate before the move | hover yaw candidates through the controller's IK; tilt plan IK steps | C3, D5 | #57 | partial |
| 10 | Collision-checked motion planning (transit, approach, retreat) on the deployable path | Planner with the cell model, the arm, the tool and the held part | SDK path: joint-space transits and straight lines, a ceiling check in the sim (link_watch); Viam path: the motion service with declared and live obstacles | G4, G6, L1, L2, Q5 (pieces) | #66, #121, #114 | **partial, capability unmapped (R3)** |
| 11 | The tool and the held part in the collision model (and tool against camera) | Gripper geometry and the carried part attached to the arm in the planner | Viam path: the cup is a 200 x 30 mm capsule on the gripper frame (viam/cell-local.json); the held phone, the jaw tools, the F/T sensor and the wrist camera are in no collision model; SDK path: no tool geometry at all; the jaw body shading the wrist camera found under #167 | E11, E12 (jaw only) | #168 (vendor CAD) | **unmapped as a capability (R4), #173** |
| 12 | Approach and retreat strategy (standoff, axis, speeds) | Per grasp: standoff along the approach axis, slow final approach, retreat along the axis | hover 150 mm, straight descent at 80 mm/s, tilted line along the normal (#21), guarded contact (off until the F/T sensor) | E1, E2, E7 | #146, #114 | present |
| 13 | Grasp execution and verification | Contact detection, grip check before lifting | guarded descent, three-state grip read (#73), vacuum bit, jaw width | E1, F1, F2, F5 | #130 | present (sim) |
| 14 | Post-grasp checks (one part, the right part, its pose in the gripper) | Single-pick and identity check, in-hand pose | unit check, the sim identity, the held hang to the set-down | F3, F4, F6, F9 | #89, #49 | partial |
| 15 | **Regrasp** when the grip is poor (corner grip, steep hang, wrong face) | Put down in a free spot and pick again | none: a steep hang changes the set-down height only; the station reads the back, nothing turns the phone | F9 (detect only) | none | **unmapped (R5), #174** |
| 16 | Placement planning (pose, stacking, capacity) | Place pose per stack height and part pose | pads, stack records, place yaw, capacity, reject area | I1-I7, J1-J11 | #120, #108 | present |
| 17 | **Pile singulation** when nothing is pickable (all covered, touching or tilted) | A push, spread or shake to make picks possible; then re-image | a nudge for the last phone standing on edge only; covered phones are held and tried later; jaw refusals and touching pairs wait; the run ends with phones left | C1, C2 (choice only) | none | **unmapped (R6), #175** |
| 18 | Recovery (drops, faults, stops, restart) | Defined recovery per fault; restart from a known state | clean-up pass, drop locator, refusal policy (#71), stop with a reason | K1-K6, O1-O6 | #104, #122, #125 | partial |
| 19 | **Throughput structure**: perception and planning overlapped with motion | Next pick planned during the current carry | serial: the arm parks clear of the overhead, then the next frame, the ranking and the plan; the station detour is costed (H7) | H7 (detour only) | #101 (cycle-time budget, on hold) | **unmapped (R7)** |
| 20 | **Lot recipe**: per-lot tool, finger mounting, thresholds, pad layout | A recipe per product family, loaded and checked at start | cell/tools.py specs and SortSettings per script; the BIO finger mount per lot exists as a function (#167, `bio_mount_for_lot`) with nothing that loads or checks it | I4 (capacity only) | #79 (capacity) | **unmapped (R8), #176** |
| 21 | **Fallback tool selection and tool change** | Tool changer or a second arm; a rule per part for which tool | decision 14 names the G2 as the fallback for cases and cracked backs; the cell has no tool changer and the loop no rule to set a phone aside for the other tool | F1 ("alternate tool or manual") | none | **unmapped (R9), #177** |
| 22 | Safety (zones, speeds near people, e-stop, risk assessment) | Risk assessment, monitored zones, collaborative limits | L rows; risk assessment on hold | L1-L12 | #101 (on hold), #122 | partial |
| 23 | Monitoring, run records, audit, operator lists | Per-pick records, alarms, operator HMI | RESULT lines, run audit (AUDIT=1), operator list, accounting | N1-N7, Q7 | #140, #81 | partial |
| 24 | Learning from outcomes | Grasp success fed back into the grasp score | none | none | none | absent (R10, deliberately later) |
| 25 | Sim-to-real validation | Measured gaps per model, bench days | P rows, bench days A to E | P1-P11 | #12-#16, #33 | partial |

## What this adds to the map

Section R of docs/fmea-review-2026-12-20.md gets one row per unmapped capability (R1 to R10), each with the failure it
leads to today, what a mature cell does, what this cell needs, the tree's handling and the issue. Two of them already
had issues (#68 for R2; #66, #121 and #114 for parts of R3); the others were filed on 2026-12-21 at the
owner's word: #172 (R1), #173 (R4), #174 (R5), #175 (R6), #176 (R8), #177 (R9); R7 waits on #101, R10 on R2. Grasp planning (R2) is the one
that blocks the jaw tools: #167's runs show the single fixed grasp refused on 38 % of high40 tries and the wrist look
shaded by the gripper body. A planner on a shared scene model (R1) answers both.

## Proposed addition to the working rule

The rule of 2026-12-20 (no new loop behaviour without its map row) checks failure modes of stages that exist. Add: **a
new capability, or a change of tool or sensor, is checked against this checklist first, and each capability it touches
that is partial or absent gets its map row before the code**. The checklist is reviewed at every owner decision that
changes the cell (a tool, a camera, a fixture).
