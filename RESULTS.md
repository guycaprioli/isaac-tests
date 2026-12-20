# Results

Machine, environments and known issues are in CLAUDE.md. Scripts print
`RESULT ...` lines; full logs are in `logs/name.log` and screenshots in `figures/` (a bare
`name.log` or `name.png` in these files means that folder; `scripts/tidy-root.sh`
keeps the root clear).

Results live under `results/`, one file per area, so that parallel sessions
do not collide on one file. The files below hold everything written up to
2026-12-18, moved from this file unchanged (PLAN-v2.md area 10 step 2). From
here on each parallel session writes its own `results/area-N-topic.md`,
named after its branch (`area-N-topic`, see PLAN-v2.md "Area 10" and
"Parallel sessions"), and adds one line for it to the list below.

- `results/phase-1-cell.md`: lite6_smoke, camera_load, two_cams v1 to v4,
  cell-v1 to v3 (tables, frame, cameras, the 850 in the cell), tool-v1,
  light-v1 to v3, clearance-v1, reach-v2 (the reach map from the
  controller's IK).
- `results/phase-2-sorting.md`: the arm interface (cell/arm.py, RealArm,
  FakeArm), SimArm, MirrorArm through the xArm SDK (mirror-v1), the latency
  probe, drive tuning, sort-v3, sort-bench-v1 and the speed run.
- `results/perception.md`: the ground-truth perception stub, camera-geometry
  perception (cell/perception_vision.py, vision-v1), sort-v4 on camera
  perception.
- `results/calibration.md`: cell/calibration.py and calib-v1 to v4
  (synthetic proof, in-simulator overhead and wrist hand-eye solves).
- `results/phase-3-data.md`: phones-v1 and v2 (the stand-ins), dataset-v1
  (the training-image writer), detector-v1 (the nano YOLO smoke test).
- `results/area-3-perception.md`: Area 3 steps 1 and 2, DetectorPerception
  (detector boxes plus depth: the depth split, planar sets, the covered test
  without truth), detect-boxes-v1, detector-v2 (the one-class detector
  retrained), perception-detector-v1 on dataset-val20 and dataset-val with
  exact and RealSense-like depth; step 3, sort-v5 (the loop on the detector
  with the wrist's seen/moved/covered handlers, the detector as a worker
  process, D435/D405 noise on the live depth) and sort-bench-v1
  PERCEPTION=detector; step 5, perception_cloud (point-cloud clustering for
  touching phones, the fallback for oversize faces in DetectorPerception) and
  perception-cloud-v1 on the touching cases of both image sets.
- `results/area-3-view-fusion.md`: view-fusion-v1 on six 40-phone `high` mounds (seeds 11 to 16): five camera sets scored for topness against the truth; three oblique D435s (NE, NW, north rail) lift the first pick from free 0.60 to 0.92 and keep coverage with the arm over the pile, two are not reliably better than down only, the south pipe adds nothing; the wrist D405 pre-scan reaches P@5 0.95. The pre-scan as a loop feature (`SortSettings.prescan`, scenario `heap_prescan`): 7.5 s a round, heap_covered covered skips 8 -> 5, high40 placed 37 -> 39 and covered skips 30 -> 19; figures `figures/view-fusion-v1.png`, `figures/view-fusion-v1-cameras.png`, `figures/view-fusion-v1-seeds.png`.
- `results/area-3-view-fusion-v2.md`: view-fusion-v2 on the same six mounds, one Isaac session: lowering one D435 from 1.64 to 1.2 / 1.0 m lifts P@5 0.62 -> 0.85 -> 0.93; a quad of D435s at 1.2 m covers 0.999 of the table, merges with 0.0 mm exact-depth spread, P@5 0.85; a quad at 1.64 m adds no detail; four OAK-D Pros (modelled) first pick 0.98; 87 vs 69.4 deg buys footprint, not detail; figure `figures/view-fusion-v2.png`.
- `results/area-3-pad-height.md`: pad-height-v1 measures each drop pad's stack top from the pad camera (matched-filter top phone plus plane fit, `cell/pad_height.py`): top error p99 8.2 mm at 1.64 m, 4.1 mm at 1.2 m, against 15.8 mm worst for count x 8 mm; a 10 mm release gap over the measured top never met the stack early in 3600 cases (count x thickness: 1.67 %); recommends 15 mm at 1.64 m, 10 mm at 1.2 m, only at confidence >= 0.5; not yet wired into the loop (waits for the stack_top_fn hook on area-4-force-setdown).
- `results/area-3-prescan-adaptive.md`: triggered wrist pre-scan (scan once, pick from the plan, rescan on a trigger; `PRESCAN=triggered`) against every-round and off, heap_covered and high40, seeds 100 to 102 (15 of 18 runs): triggered places 20.0 / 16.0 good picks against every-round 12.7 / 13.0 with 4.4 / 5.6 s of pre-scan arm per good pick against 21.3 / 17.0; against off equal on the heap, 36 % fewer hovers per good pick on high40; recommend merge with the default off.
- `results/viam.md`: everything under "Control stack: Viam": viam-server and
  the ufactory module, ViamArm, the sorting loop through Viam (mirror-v2),
  cameras and the vision service through Viam, the motion service, the tool
  and the cell in Viam's planner.
- `results/control-stack.md`: arm-docker-v1, the xArm SDK against UFACTORY's
  Docker controller simulator (the control-stack material that is not Viam).
- `results/area-1-brands.md`: the 20-model brand catalogue (catalogue-v1), then the brand zones, classifier and fusion as they land.
- `results/area-10-hygiene.md`: script inventory and attic, the results split, 70 new tests, the parallel-work protocol and check script.
- `results/area-10-review-page.md`: the Tailscale-only review page (`review/`, port 8787: recordings, pick blocks, feedback to GitHub issues labelled owner-feedback) and the console's recordings list.
- `results/area-10-vlm-review.md`: vision-LLM review pilot (issue #56): `review-vlm-v1.py` (frames at grip, lift and set-down, fixed questions, strict JSON, six backends), Qwen2.5-VL 32B/7B Q8_0 on the AMD iGPU (Vulkan) and CPU, calibration on five recordings (32B: precision 0.24, recall 0.91, clean-pick FP 0.96, 14.8 s/frame), the review page's VLM notes column; recommendation: shelve for sim, revisit with real video.
- `results/area-10-run-audit.md`: post-run auditor (issue #52, `AUDIT=1`): penetration, displacement, topples, per-phase force, pick press, grip load, release impact, ceiling, controller faults; `RESULT audit:` block, `logs/<run>.audit.json`, one deduplicated `run-audit` issue per flagged run.
- `results/area-2-data.md`: depth noise in the writer (RealSense-like D435 and D405 profiles), later the data-at-scale and sim-to-real work.
- `results/area-5-viam.md`: the RealSense module built from source and load-tested, the sim camera as its drop-in with the depth framing verified against viam-server. Steps 6 and 7 (2026-12-18): live obstacles for the planner from cam1's point cloud (`cell/obstacles.py`, 47 to 50 ms a refresh; an undeclared box cleared; planned sorting 8 of 8 at 40 deg/s, 4 of 9 at 60 where C60 trips), the station camera as a Viam component, and the finding that `ViamArm` had no motion client before `fc2b7fc`.
- `results/area-5-first-motion-guard.md` (issue #70, review finding 1): `real-v1.py`'s first motion checks every SDK status; 0 motion requests in 27 failed-prerequisite mock cases, no automatic return in 11 post-move fault cases, nominal path exactly 2 joint commands; offline only.
- `results/area-5-adapter-contract.md` (issue #74, review finding 5): relative moves on `RealArm`, `ViamArm` and the Viam mirror shim treat omitted fields as zero (the Viam pair added the current pose twice: z=-5 gave [800, 40, 95, 360, 0, 20]), refuse non-finite input before any read or send, validate the resolved target before dispatch, and report the motion service's explicit False as an error; reviewer cases 18 failed/8 passed to 15/11, 28 new offline cases; offline only.
- `results/area-8-tools.md`: MuJoCo second opinion on the pile physics and the suction cup against the Isaac figures; later the three-effector measurement.
- `results/area-4-motion.md`: the set-down fault (setdown-v1, the loop's diagnostics, the per-pad set-down yaw and the wrist-family rule for straight lines) and the Viam transit cap (viam-speed-v1: C60 is the servo-mode Cartesian limit near 1000 mm/s, 60 deg/s clean, direct mode-0 moves clean at 120; mirror cycle times).
- `results/area-9-machine.md`: libxml2 fixed in user space for the asset converter (opt-in `scripts/isaac-env.sh`, proof `importer-v1.py`); the PCIe Gen2 link explained as the owner's deliberate cap with the full link chain measured; governor and Isaac 6.3 upgrade notes; `check.sh --env`.
- `results/area-9-gpu-leak.md`: the GPU memory leak of long runs (about 30 MiB net per paused-camera capture, 0.5 to 1 GB a minute, out-of-memory at 13 min on high40), the diagnosis and `cell.memwatch`, and the workaround: CameraRig mode auto (pause until half the card, then render products running, flat); high40 seed 100 finished 40 of 42 in 28.2 min, 8790 MiB flat after the switch.
- `results/area-4-drop-recovery.md`: drops injected in the sim, the carry check, and the clean-up pass (wrist scan plus overhead, placements subtracted, strays re-sorted, operator items); one 6-phone run at DROP_RATE 0.5.
- `results/area-7-layout.md`: the layout of 2026-12-18: pile under cam1, six pads and the station under cam2 (`pad_layout()`), the footprint overlap, `figures/layout-v1.png`, the benchmark on it (8 of 8 at 11.9 s).
- `results/area-6-hardware.md`: the scripts for camera day and arm day built before the hardware: the error-recovery policy switch (`SortSettings.auto_recover`, backend flags), `viam/cell-local-cameras-real.json` live-tested with the first real D435 (serial, firmware, intrinsics, frames over USB 2), `real-v1.py` against the Docker controller, `calib-table-v1.py` (table-frame calibration without an arm) verified in the sim.
- `docs/review-guide.md`: where to look, what is sim-only, the numbers and how each was obtained, assumptions to challenge, open defects.
- `docs/`: the hardware-day protocols and the decisions record, written before any hardware exists (PLAN-v2 Areas 6 and 7): `docs/camera-day.md` (mounting, cabling, udev, serials, first images, intrinsics, the table-frame calibration without an arm, the presorted-lot photos and their COCO, acceptance numbers), `docs/arm-day.md` (the 850 bring-up checklist through the acceptance tests and the workaround tick list), `docs/cell-decisions.md` (every decision with its evidence and reversal cost; recommendations for the open items). Measured results from those days go in `results/area-6-cameras.md` and `results/area-6-arm.md`.
- `results/hardware-log.md`: what real hardware was observed on agent1, newest last (first D435 on 2026-12-18).
- `results/area-4-drives.md`: the "tune_drives skipped" warning is the constructor-time connect (no articulation yet); the explicit connect tunes. Fixed quietly; tuned vs asset drives: 8 of 8 vs 2 of 12 picks (2026-12-19).
- `results/area-4-tilt-pick.md`: tilt at the pick: carried picks at 10 deg+ (21 % of carried, high piles) fail or drop 37.5 % vs 13.7 % (tilt-stats-v1); a stiff-cup seal model (full seal under 4.8 deg, none from 10.4, assumed, to measure); the face-normal pose generator `cell/tilt_pick.py`; reach map (tilt-pick-v1): the 850 with the 95 mm tool reaches every pile pose at 0 to 40 deg tilt, 225 of 225 in Isaac, +0.4 s per tilted pick; the loop spec (tilted approach above 4.8 deg, tool cap 20 deg for the gripper body, defer over 8.5 deg residual) waits for area-4-force-setdown (2026-12-19).
- `results/area-4-tilt-pick-loop.md`: surface-aligned pick on by default (issue #21): tool turned to the face normal at the hover (cap 20 deg, IK-chosen yaw), line along the tool axis, level carry, defer past 28.5 deg, last-item nudge; stiff-cup seal in the sim (A 4.8 / B 10.4 deg). Stiff seal in both arms, high30 seed 100: vertical 3 placed vs aligned 19 (cut short), pre-merge tree 4 vs 29 of 30; on_edge 6 vs 10 of 12; high40 5 vs 24 (cut short); carried picks at 10 deg+ lost 0 of 11, 0 of 8 and 0 of 19 at the pad or in transit; about +1 s per tilted pick (2026-12-20).
- `results/area-4-refusal-policy.md`: one classification (ok / soft / refused / fault, cell/motion_outcome.py) for every arm command result (issue #71, review finding 2). Every hover candidate refused: the pick is abandoned before any descent or vacuum. No descent without a verified hover. A fault (e-stop, disconnect, controller error with recovery off, unknown code) in a pick, park, clean-up or pre-scan ends the run with `SortResults.stop_reason`, with no release. 37 fake-arm cases; suite 940 passed; reviewer cases 15 failed / 11 passed down to 9 / 17 (2026-12-20).
- `results/area-4-guarded-arrival.md`: the guarded descent returns a terminal outcome (issue #72, review finding 3): ARRIVED only on a live position read within tolerance, CONTACT only with a valid baseline, fresh samples and a verified stop; TIMEOUT, LOST_FEEDBACK, STALLED, INTERRUPTED, STOP_FAILED, NO_BASELINE never release or grip and stop the run (a timed-out pick abandons it); guards on with no F/T sensor refuse before any motion. 31 fake-arm cases; suite 942 passed; reviewer cases 9 failed / 17 passed down to 2 / 24 (the 2 are #73's); GPU check not run (2026-12-20).
- `results/area-4-grip-release.md`: three-state grip and a verified release (issue #73, review finding 4). The grip reads holding, empty or unknown; unknown is re-read and never a drop, and after the lift or a carry it stops the run with the phone held. No vacuum-off without a verified set-down (unguarded too). The release is read back before the retreat, pad record, "released" and placed count. If it still holds, the arm lifts 20 mm and stops. If the read-back is unknown, the pad is marked and planned one phone higher until the camera measures it, plus an operator item. A wrist that loses the phone at the re-hover abandons the pick with no vacuum call. 32 fake-arm cases; suite 974 passed; reviewer cases 2 failed / 24 passed down to 0 / 26; GPU check not run (2026-12-20).
- `results/area-3-quad-ceiling.md`: the arm-height ceiling check for the 1.2 m quad (`cell/link_watch.py`, `SortSettings.ceiling_z_m`, `CEILING_Z_M` in scenario-v1): on heap_covered seed 100 the highest planned point of any link is 0.889 m (elbow, station detour), 281 mm under the 1.17 m camera underside, 0 of 83 joint transits cross it; the 1.2 m decision holds for the routine loop, a planner ceiling stays as a guard; high40 seed 100 peaks at 0.903 m (267 mm margin), 0 of 179 transits cross.
- `results/area-4-force-setdown.md`: the UFACTORY F/T sensor in the arm interface and the sim, and the force backstop on set-down and pick (off by default). high40 set-down peak 81.8 N old vs 9.8 N guarded, 3 of 32 phones pressed vs 0 of 34; the big forces come from steeply gripped phones hanging 25 to 56 mm below the carry estimate (4 of 78 set-downs) (2026-12-19).
- `results/area-11-edge-cases.md`: the edge-case campaign (scenario-v1 through `scripts/scenarios.sh`, started 2026-12-18): the 21 scenarios at seed 100 from the tree before any fix as the baseline, 12 fixes and the reruns, the limits still open (stack stability at cap 12, the unreachable yaw, the unit check in a mound, clutter) and the questions for the owner; per-run records in `results/scenarios/<scenario>-<seed>.json` with the overhead frame before and after, the baseline run's logs and JSON in `results/baseline/`.
- `results/area-cloud-lane.md`: the first real run of the Hyperstack lane (VM isaac-lane-1, RTX A6000 48 GB): bootstrap in 12 min, 653 tests and `check.sh --smoke` passing there, heap_covered seed 100 with the pre-scan at 0.80 simulated s per wall s against 0.90 locally (a second queue slot, not a faster run; about $0.12 a scenario), and the detector-worker stdout bug the first run found (fixed in b0c61aa).
- `results/audit-2026-12-18.md`: read-only audit of the 2026-12-18 claims that rest on a switch or a fallback: 71 rows, 50 VERIFIED, 12 UNVERIFIED, 9 WRONG; the Viam planner never ran in the mirror-v2 passes before fc2b7fc; the silent fallbacks to make loud and what a rerun on the fixed code should measure first.
- `results/demo-batch-2026-12-18.md`: the overnight demo batch, six recordings (heap20, scatter20, high40, high30, dump40, drops20) with placed, unknown, wrong pad, drops, cycle time, video length and size per run; dump40's first run crashed on the negative mgrid and was rerun after the fix.

Folders under `results/` hold the run records the write-ups cite: `results/scenarios/` (one JSON and
two overhead frames per scenario run), `results/baseline/` (the same for the area-11 baseline run, plus
its logs), `results/view-fusion/` and `results/view-fusion-v2/` (per-seed scores, seeds 11 to 16),
`results/logs/` (the two sort-bench drop-run logs of area-4-drop-recovery) and
`results/area-6-hardware/` (the first real D435's colour, depth and intrinsics).
