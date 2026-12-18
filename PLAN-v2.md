# PLAN-v2: the remaining work, area by area (2026-12-18)

This is the second plan. PLAN.md holds the original phases and the record
of what was decided and done; RESULTS.md holds every number. This file is
written so that several sessions can each take one area and work it in
parallel, each orchestrating its own subagents, with the owner answering
questions between runs. Every area says what it needs exclusively on
agent1, so the sessions can be scheduled side by side.

## Where things stand

Phase 1 (the cell model, cameras, 850 swap, tool study, lighting, reach) is
done. The sorting loop works in three modes against the same code: sim-only
with the Docker controller as an IK oracle (sort-bench: 23 of 24 at 6.9 s
per cycle with doubled speeds, about 520 phones/hour), the Isaac mirror
following the controller through the xArm SDK (8 of 8 at 12.7 s), and the
same mirror through Viam (8 of 8 at 13.2 s with motion-service lines, 14.1 s
with every move planned round the declared cell). Perception from masks and
depth locates uncovered phones within 1 mm and 0.2 deg; the wrist refiner
gives height to a millimetre and tilt exactly. Both hand-eye calibrations
solve to 0.3 to 0.4 mm on rendered images. The training-image writer makes
3300 images/hour; a nano YOLO on 600 images reaches mAP50 0.80 and finds 100
of 102 uncovered phones overhead but names the model right only about three
times in four. Viam serves the sim's cameras and runs that detector as a
vision service. No hardware exists yet: no 850, no RealSense cameras, no
tables, no frame.

Shared resources on agent1, one of each: the GPU (Isaac Sim and any training
run must not overlap; two Isaac processes halve each other's rate and the
mirror's timings become meaningless), the Docker 850 controller
(`uf_software`, one client moving the arm at a time), viam-server (one
instance on port 8080, one config at a time), the Isaac venv
(`~/env_isaacsim`; installs into it affect every Isaac session). CPU-only
work (writing, tests, analysis, documentation, the Viam module code, the
calibration maths) can run anywhere at any time.

Convention for sessions: each works in its own worktree branch, commits
per step, records numbers in RESULTS.md under its own heading (the merge
hot spot, see area 10), and claims a shared resource by writing a note in
the shared notes folder before a GPU or controller run and removing it
after.

## Area 1: phone model identity, a classifier worth the name

Goal: name the model of a phone from the overhead and wrist images reliably
enough to route it to the right zone. The detector finds phones well; it
names them right about 75 percent of the time on held-out sim images and 2
of 7 on the last Viam run. A wrong zone is the one failure the sorting loop
cannot detect itself.

What exists: `detector-v1.py` (nano YOLO, 8 classes, mAP50 0.80, per-model
AP50 0.63 to 0.93), `cell/phones.py` (eight stand-ins with textures,
seeds 0 to 2), `dataset-v1.py` (COCO with masks, truth and depth),
`cell/perception_vision.py` (takes the model label from the semantic
segmentation for now), `viam/sim_vision` (the detector behind Viam).

Steps:
1. `classify-v1.py`: a two-stage path. The detector gives the box; a crop
   classifier (a small ImageNet-pretrained backbone from torchvision or an
   ultralytics classify model at 224 px) names the model from the crop, with
   a separate head for face-up versus face-down. Train on crops cut from
   dataset-train with the truth labels, evaluate on dataset-val crops. Done:
   top-1 on held-out crops above 0.95 for uncovered phones, with a confusion
   matrix in RESULTS.md.
2. `dataset-v2.py`: the writer gains close views (the hand camera at 0.18 to
   0.40 m already; add 0.12 to 0.18 m), face-down backs with the camera bump
   visible, and per-model texture variation beyond three seeds (more seeds,
   logo scale, case colours, screen on and off). Done: 3000 layouts written,
   crops per model above 2000, classifier retrained, top-1 reported again.
3. Both-sides fusion in `cell/perception_vision.py`: the overhead crop and the
   wrist crop at the hover each give a class distribution; combine them
   (product of probabilities), and when the two disagree or the top
   probability is below a threshold, mark the phone "unsure" so the loop can
   pick it last or put it in a holding zone. Done: the loop's
   `Detection.confidence` carries the fused probability, and sort-v4 reports
   how many phones went to a holding zone.
4. Real photos, when the first phones and a camera exist: `label-tool-v1.py`
   writes a folder layout (one folder per model, front and back) that the
   owner fills by photographing each phone under the cell's lighting;
   `classify-v2.py` fine-tunes on real crops with the sim crops as
   pretraining. Done: top-1 on a held-out real set per model, in RESULTS.md.

Needs from the owner: the list of phone models or brands to sort (decision 2
in PLAN.md) before step 2, since textures and zones follow from it; later,
one or two real phones per model for step 4. Risks: the eight stand-ins
look alike by construction, so sim numbers can flatter; fall back to a
nearest-neighbour matcher on a per-model reference image set if a trained
classifier does not transfer. Effort: steps 1 to 3 about three sessions;
step 4 waits for hardware.

Shared resources: the GPU for training and for `dataset-v2.py` (Isaac);
nothing from the controller or viam-server.

## Area 2: synthetic data at scale and sim-to-real

Goal: enough varied images that a detector and classifier trained on them
work on the real cameras, and a way to measure the gap once real photos
exist.

What exists: `dataset-v1.py` (random piles, dome and bar lighting, table
finish, overhead jitter, a free hand camera; 3300 images/hour), the 600 and
80 image sets, `detector-v1.py` with its held-out evaluation, the lighting
results in RESULTS.md (light-v1 to v3: bar streaks, saturation of glossy
phones, the lit white cover).

Steps:
1. `dataset-v2.py` (shared with area 1): wrist views from the arm itself with
   the stalk and cup in frame (drive `SimArm` to hovers over the pile
   between captures, kinematic teleport is enough), the lit-cover lighting
   as one of the draws, phones touching and stacked more often, and a
   `--split` option that writes train, val and test sets with disjoint
   seeds. Done: 3000 train layouts, 300 val, 300 test, written headless in
   under two hours, the throughput recorded.
2. `detector-v2.py`: retrain on the larger set, add the wrist view as its own
   evaluation line, and report the box-centre error overhead (3.7 px today)
   and the count of extra boxes on the wrist view (5 of 11 today). Done:
   wrist recall on uncovered phones above 0.95 with extra boxes below one
   per image.
3. `realism-v1.py`: a checklist of rendering choices that change the look
   without touching the pipeline: RTX path tracing versus the real-time
   renderer, lens distortion and sensor noise applied after rendering,
   motion blur off, the D435's actual colour response. Done: one table in
   RESULTS.md with image examples and the detector's score under each.
4. `photos-v1.md` and `label-v1.py`, when a camera exists: a protocol for
   photographing the real table from the real camera positions (the
   calibration gives the poses), a labelling path (the detector proposes
   boxes, the owner corrects them in a simple tool such as LabelMe or CVAT
   running locally, no account), and a COCO export matching the writer's.
   Done: 200 labelled real images, the sim-trained detector scored on them,
   the gap stated as mAP50 sim versus real.
5. Fine-tuning on real: `detector-v3.py` mixes sim and real; report what
   fraction of real images closes the gap.

Needs from the owner: decision 7 (lighting: bars on the lower ring versus
the lit cover) before step 1 so the data draws the right lighting; decision
5 (table finish); the D435 resolution and frame rate (decision 4) so the
writer renders at the real size. Risks: path tracing is slower by an order
of magnitude on the Gen2 x4 link; measure before committing. Effort: steps
1 to 3 two or three sessions; 4 and 5 after hardware.

Shared resources: the GPU for Isaac rendering and training, in long runs;
schedule as the GPU's main tenant and let areas 1 and 3 queue behind it.

## Area 3: perception in the loop

Goal: run the sorting loop on the detector instead of the simulator's
instance masks, keep the depth geometry that gives the millimetre numbers,
and make the loop honest about what it cannot see.

What exists: `cell/perception_vision.py` (SegmentationPerception from masks
plus depth: uncovered phones within 1 mm, 0.2 deg, 0.3 mm height; covered
right 9 of 10; WristDepthRefiner within a millimetre and half a degree),
`sort-v4.py` (the loop on camera perception, 10 of 10 at 12.3 s), the
detector in `runs/detector-v1`, `viam/sim_vision` (object point clouds from
boxes, coarse: centroids 18 mm off, heights 12 mm high).

Steps:
1. `cell/perception_detector.py`: a Perception that takes boxes from the
   detector (either in-process through ultralytics or through the Viam
   vision service) and turns each box into a mask by depth: inside the box,
   the pixels that stand above the box's own border depth, then the same
   plane fit, centre, yaw and height code as the mask path. Done: on the
   vision-v1 layout, centre within 3 mm and yaw within 3 deg of truth for
   uncovered phones, against 1 mm and 0.2 deg from the true masks.
2. Covered-phone logic without truth: "something lies on it" from the depth
   step inside the box (a region higher than the fitted face by more than
   3 mm covering more than 3 percent of the box), and the pick order's
   fallback when every phone looks covered (pick the highest). Done: covered
   right on at least 8 of 10 on the vision-v1 layout.
3. `sort-v5.py`: the loop on the detector perception with the wrist refiner,
   and three failure handlers: no detection at the hover (re-image once, then
   skip the phone), a phone that moved between the overhead image and the
   hover (the wrist centre disagrees by more than 15 mm: trust the wrist),
   and a grip on the wrong phone (already handled, keep). Done: 10 of 10 on
   the sort-v4 layout and 28 of 30 on the benchmark layouts, the cycle time
   within 1 s of sort-v4's 12.3 s.
4. A segmentation head instead of boxes: train a YOLO-seg model on the
   writer's polygons (`detector-seg-v1.py`) and feed its masks to the
   existing SegmentationPerception unchanged. Done: the same accuracy table
   as the mask path, within 1 mm, if the masks are good enough; otherwise
   step 1 remains the path.

Needs from the owner: nothing to start; decision 3 (where the pickup area
is) sets the pile camera and the detector's expected scale. Risks: boxes
on touching phones merge; the depth split in step 1 is the mitigation, and
the segmentation head is the fallback. Effort: three sessions.

Shared resources: the GPU for Isaac runs (sort-v5, vision tests) and the
detector's inference; the Docker controller when sort-v5 runs with the IK
oracle attached (it does not move the arm, but it holds a client
connection). Not viam-server.

## Area 4: throughput and motion

Goal: approach the 850's own limits safely and settle the SDK-versus-Viam
question on numbers.

What exists: sort-bench at doubled speeds (23 of 24 at 6.9 s, transit
500 mm/s, approach 150 mm/s, joint transit 120 deg/s, 1100 deg/s squared;
1200 refused by the SDK), the SDK mirror at 12.7 s, the Viam mirror at
13.2 s (lines through the motion service) and 14.1 s (everything planned),
the 40 deg/s Viam transit cap (error C60 above it: the ufactory module
streams servo targets at the asked joint speed and the controller's
Cartesian limit in servo mode trips), the drive tuning history in
RESULTS.md, `cell/sorting.py` SortSettings.

Steps:
1. `speed-v1.py`: a sweep of the SDK path (SimArm with the oracle, then the
   SDK mirror) over transit speed and acceleration up to the SDK caps,
   reporting success rate, cycle time, and the worst set-down offset. Done:
   a table of cycle time against speed with the first setting that costs a
   failure marked; a recommended setting written into SortSettings.
2. Trajectory shape: the loop's picks spend about half the cycle in
   approach, descend and retreat at 80 to 150 mm/s. Try a blended
   approach (one move from hover to 2 mm above the face with the slow
   segment only for the last 20 mm; the xArm SDK's `radius` blending for
   consecutive lines), and a higher retreat speed once the suction holds.
   Done: cycle time per phase before and after, in RESULTS.md.
3. The Viam cap: test the ufactory module's trajectory options (its
   `speed_degs_per_sec` and acceleration attributes, the `direct` mode that
   uses point-to-point joint moves instead of servo streaming, and the
   motion service's own velocity options if any) for the transit, and
   measure which lets a 60 deg/s transit pass without C60. Done: either the
   cap raised with the setting named, or the cap confirmed as the module's
   limit with the module issue written up for its maintainers.
4. Decision memo `sdk-vs-viam.md` (in the repo): the criteria (cycle time,
   failure modes, straight-line accuracy, obstacle handling, what each adds
   when the real cameras and a second machine arrive, operational burden,
   what breaks when the network is down), the numbers from the three modes,
   and a recommendation for the first real-hardware weeks. Done when the
   owner has read it and chosen.

Needs from the owner: the choice in step 4; the 850's payload and tool mass
once the tool is chosen (area 8), since acceleration limits follow from it.
Risks: the simulator accepts speeds the real controller will refuse on a
loaded arm; every number here is re-checked in area 6 step 5. Effort: two
or three sessions.

Shared resources: the GPU for the Isaac runs, and the Docker controller and
viam-server exclusively while the sweeps run (they move the arm). This area
cannot run at the same time as area 5's live tests or area 3's sort-v5
with the oracle attached.

## Area 5: the Viam stack

Goal: a Viam machine that is ready for the real hardware, with the
simulation path kept for development, and a clear line between what runs
locally and what needs the cloud.

What exists (all under `viam/` and documented in `viam/README.md`):
viam-server 1.0.0 from a local config with no account; the ufactory module
built from source with the simulator patch; ViamArm and ViamMirrorArm;
the motion service for lines and planning with the cup geometry and the
tables and frame declared; the sim camera module; the detector as a vision
service; probes viam-v1, viam-v2, viam-cam-v1, viam-vision-v1,
viam-motion-v1 and v2.

Steps:
1. A Viam account and the CLI (owner does the login): `viam login`, create
   the organisation, location and machine; `viam module download` for
   `viam:ufactory` and `viam:camera:realsense` at their current versions to
   compare with the source build; a machine API key stored outside the repo.
   Done: `viam-cloud-v1.py` connects through the cloud address with the key
   and reads the arm; the local config keeps working without it.
2. The RealSense module ahead of the cameras: fetch the prebuilt module
   through the CLI once logged in, or build it from source in its Docker
   build image (`viam-camera-realsense`, C++, Conan; the build image is the
   toolchain of record). Done: the module binary runs under viam-server with
   no camera attached and logs the expected "no device" message; a config
   stanza for `cam1`, `cam2` and `wrist` with serial numbers left blank is
   committed.
3. Data capture and sync: configure the data manager to capture the overhead
   image and joint positions at a low rate during sorting runs, locally
   first (capture directory under `~/viam/data`), cloud sync off until the
   owner says. Done: a run of mirror-v2 leaves captured images and joint
   logs on disk; their sizes per hour recorded.
4. The sim camera module as a RealSense stand-in: match the realsense
   module's names and mime types (color and depth source names, the raw
   depth framing verified against a Viam consumer, the point-cloud units),
   so that swapping the module in the config is the only change on
   hardware day. Done: `viam-cam-v1.py` passes unchanged against both
   modules' schemas, and the depth framing is confirmed by Viam's own
   `transform` camera or the app's camera view, not only by our probe.
5. Hardening: the ufactory module's simulator patch kept as a documented
   diff against each new module version; a `viam/run.sh` that starts the
   right config and checks the container, the exchange and the ports; and
   the sorting loop started as a Viam process or a systemd user unit
   without sudo. Done: a cold start of the whole stack by one command in
   under a minute, documented.

Needs from the owner: the Viam account and login (step 1, their credential);
whether cloud sync of images is acceptable (step 3); which parts should be
registry modules versus local once the account exists. Risks: registry
module versions move; pin them. The module patch may be unnecessary against
a real controller and should be off by default there. Effort: one session
per step, five in all, two of them short.

Shared resources: viam-server and the Docker controller exclusively for the
live tests; no GPU except when the sim camera publisher runs.

## Area 6: real-hardware bring-up

Goal: go from boxes to a sorting run on the real arm without surprises,
with the simulation as the reference at each step.

What exists: `cell/arm_real.py` (RealArm over XArmAPI, dry run mode,
untested on a real 850), `cell/arm.py` (the contract with the SDK's codes
and limits), `arm-docker-v1.py` (the controller probe), `calib-v1.py` to
v4 (board, planned poses, both solves), the reach map from the controller's
IK (reach-v2), `mirror-v1.py`, the latency probe.

Steps, in arrival order:
1. `bringup-checklist.md`: unboxing, the control box and power, the e-stop
   loop, the network (the controller's IP, the machine on the same subnet,
   no DHCP surprises), firmware version against the Docker simulator's
   v2.4.0 and the ufactory module's needs (2.1.0 or later for telemetry),
   UFACTORY Studio reachable, joint limits and the home pose, the tool
   flange bolt pattern and the TCP offset. Written now, checked on the day.
2. `real-v1.py`: the first contact through the SDK with no motion:
   `get_version`, `get_servo_angle`, `get_position`, error and warning codes,
   the report rate; then `motion_enable`, a 5 deg joint move at 10 deg/s
   with the arm clear of everything, and back. Done: the numbers match the
   simulator's where they should (zero pose, limits) and the differences
   are written down.
3. Safety: collision sensitivity set, the reduced-mode speed and the
   workspace boundary in the controller (the tables and the frame as the
   cell knows them), a tested e-stop and a software stop in every script
   (`emergency_stop` on any exception). Done: the boundary stops a
   deliberate slow move toward the table edge.
4. The real calibration: print `calib-v1-board.png` at 100 percent, mount it
   on the flange as calib-v2 did in the sim, run the calib-v3 procedure
   with poses planned through the real controller's IK (the planner is
   already in the script), then the wrist solve with the board on the
   table (calib-v4). Done: residuals comparable to the sim's 0.3 to 0.4 mm;
   if far worse, the camera intrinsics (step 5) are the first suspect.
5. Cameras: intrinsics from the RealSense SDK (`camera_matrix_from_realsense`
   exists in `cell/calibration.py`), depth accuracy against the table plane
   at the mounting height, exposure and gain for the chosen lighting.
   Done: the table plane fit within 2 mm from the D435 at 1.64 m and
   within 0.5 mm from the D405 at 0.25 m.
6. Mirror mode against the real arm: `mirror-v1.py` with the real IP, slow
   speeds, the Isaac model following; this is the check that the model and
   the arm agree before any pick. Done: joints within 0.5 deg and the TCP
   within 3 mm over the mirror-check poses.
7. First picks: the loop in sim-only mode with the real overhead image as
   the perception input (area 3), then the real arm with the suction tool
   at the slow settings, one phone, then a pile. Acceptance: 20 of 20 picks
   on uncovered phones at the slow settings before any speed is raised,
   then the area 4 sweep repeated on the real arm.

Needs from the owner: the hardware, obviously; a decision on who stands at
the e-stop during the first runs; the tool (area 8) before step 7. Risks:
the real controller's error behaviour differs from the simulator (the
simulator never answers the servo-enable register, for one); every script
already recovers through `recover()`, but the first hour is for watching.
Effort: steps 1 and 3 can be written now (one session); the rest is
hardware days.

Shared resources: none until the hardware comes; then the real controller
is the exclusive resource and the Docker simulator steps aside.

## Area 7: the physical cell

Goal: build the frame and tables so that the cameras, lighting and zones
match what the simulation has verified, and close the open decisions with
the evidence already collected.

What exists: `cell/geometry.py` (every dimension from the build
instructions v3, braced), `cell/build.py`, cell-v1 to v3 and clearance-v1
(nothing within the arm's reach but the tables), light-v1 to v3 (the bar
streaks at 0.68 to 0.86 m, the saturated glossy phones at 4 to 10 percent,
the lit white cover fixing both), the coverage numbers (one camera sees all
of the 0.85 m disc, both see 27 percent), the drop-zone arc at 0.68 m.

Decisions with a recommendation and its evidence:
1. Lighting (decision 7): bars aimed up at a white cover (flat is enough;
   the pitched roof changes nothing optically), because the lower-ring bars
   put their own mirror images under both cameras and saturate glossy
   screens, and the lit cover removed both in light-v3. If the bars stay
   down, the sim can model it, but the detector will be trained on worse
   images.
2. Table finish (decision 5): a matte, mid-grey finish or paper, because the
   maple grain and gloss add streaks and the grey gives the detector the
   most contrast against both dark backs and bright screens; the writer
   already draws grey finishes in a quarter of layouts.
3. Pickup area and zones (decision 3): the pile under cam1 at (0.52, 0.15)
   with the zones on the western 0.68 m arc, as the sim runs it; the whole
   arrangement fits the 0.85 m reach with 100 percent coverage by at least
   one camera; cam2 covers the western half if the zones need inspection.
4. D435 settings (decision 4): 1280 by 720 at 15 or 30 frames per second
   with depth aligned to colour; the sim renders that size, and snapshots,
   not streams, are what the loop uses.
5. Camera height: keep 1.64 m; a phone is 86 by 42 px there and the
   detector finds nearly all of them; lower gives bigger phones but less
   coverage.
6. Seam gap (decision 6): measure after assembly and set it in
   `cell/geometry.py`; the sim treats it as a line today.

Steps:
1. `cell-v4.py`: the frame with the lit cover and bars-up lighting as the
   default build, zones drawn on the table, the seam gap as a parameter.
   Done: the images from light-v3 reproduced from the default build.
2. `mounting-v1.md`: camera positions and orientations from
   `cell/geometry.py` in the frame's own terms (which pipe, how far from
   which column, the clamp orientation), the D405 bracket on the flange
   with the 60 mm offset the wrist calibration assumes, and cable routing
   clear of the arm.
3. After assembly: the real dimensions measured and entered, the cell
   rebuilt in the sim, the coverage and reach rerun (cell-v2 and reach-v2
   logic), and a photograph from each camera compared with the sim's view
   from the same pose.

Needs from the owner: the decisions above (choose or confirm), the build
itself, and the measurements after. Effort: one session now, one after
assembly.

Shared resources: the GPU for the Isaac rebuild runs, briefly; nothing
else.

## Area 8: the suction tool and gripper

Goal: a tool decision backed by the study, and a sim model that matches
whatever is bought.

What exists: tool-v1 (a 30 mm cup lands on 97 percent of phones per pass,
fingers on 62 percent), the surface-gripper model in `cell/arm_sim.py`
(cup radius, coaxial and shear limits, grip retry), the clearance study,
the xArm gripper and vacuum gripper figures in RESULTS.md (84 mm stroke;
five cups, 610 g), `cell/arm.py`'s vacuum and finger gripper calls,
Viam's `vacuum_gripper` and `gripper` models in the ufactory module.

Recommendation (decision 1): a single-cup vacuum tool on a short stalk,
with a vacuum generator and a vacuum switch so the "holding" state is a
real signal; the finger gripper only if phones in cases turn out to defeat
suction. The xArm vacuum gripper with one cup fitted is the easiest path
because the controller and the Viam module already drive it.

Steps:
1. `tool-v2.py`: the chosen tool's real dimensions (stalk length, cup
   diameter, bellows travel, mass) in the sim, the TCP offset updated
   everywhere (`SimArm.tool_length`, the Viam cup frame, the controller's
   `set_tcp_offset` and `set_tcp_load`), and the pick height margins
   rechecked (approach guard 5 mm, land tolerance 40 mm). Done: sort-v4
   and mirror-v2 rerun at the old numbers.
2. Seal physics: the surface gripper's grip condition tuned to the cup
   (coaxial 40 N and shear 20 N today are placeholders): a table of what
   the sim lets go against the vacuum level and cup area, so the real
   vacuum spec can be chosen. Done: the table in RESULTS.md.
3. If fingers: the xArm Gripper G2 model and a finger pick path in the loop
   (approach from the phone's long side, close, lift), behind the same
   contract. Done: the tool study rerun with fingers against the pile.

Needs from the owner: the tool choice, and the part when it arrives.
Effort: one session, two if fingers.

Shared resources: the GPU for the Isaac reruns; the Docker controller for
the TCP offset check.

## Area 9: machine and environment

Goal: remove the known machine limits that cost time, without changing
system settings behind the owner's back.

What exists: Isaac Sim 6.2.0-rc.14 on an unsupported Ubuntu 26.04;
`libxml2.so.2` missing so the asset converter and importer extensions do
not load (URDF, CAD and mesh import; the error appears at every start);
the eGPU on a PCIe Gen2 x4 link (1.41 GB/s); the CPU governor on
powersave; the test suite at 130 passed and 1 skipped in the Isaac venv;
three venvs (`~/env_isaacsim`, `~/env_gputest` with torch and ultralytics,
`~/env_viam`).

Steps:
1. libxml2 without system packages: build libxml2 from source into
   `~/.local/lib` (or take the wheel-bundled copy from a PyPI package such
   as `lxml`'s), put it on `LD_LIBRARY_PATH` only for the Isaac launch, and
   check that `omni.kit.asset_converter` loads. Done: a URDF of a simple
   tool imports, written up as `importer-v1.py`. Fallback: a USD built by
   hand from meshes, which is what `cell/phones.py` already does.
2. The PCIe question: an evidence file (`pcie-v1.md`) with lspci link
   status, the dock's capabilities, kernel messages, and the owner's dock
   notes; the experiments that need sudo (retraining the link, kernel
   parameters) listed for the owner to run, not run by a session. Measured
   consequences stated: camera_load's 43 frames per second for one camera
   and the host-to-GPU copy rate; what Gen3 or Gen4 would change.
3. CPU governor: the one-line change and a before-and-after measurement
   of the sim's real-time factor, proposed to the owner, not applied.
4. Isaac upgrades: a `check-isaac-v1.py` that runs the smoke scripts
   (lite6_smoke, two_cams-v4, sort-v4 headless) after any Isaac or driver
   update and compares the RESULT lines with the recorded ones. Done: the
   script and a first baseline.
5. Tests: keep `python -m pytest tests -q` green in the Isaac venv and add
   a `tests/README.md` saying which tests need which venv; add the Viam
   conversion test to `~/env_viam`'s run.

Needs from the owner: sudo for anything in steps 2 and 3; the dock notes.
Effort: one session for 1, 4 and 5; 2 and 3 are short write-ups.

Shared resources: none for the write-ups; the GPU briefly for step 4.

## Area 10: software hygiene and how sessions work together

Goal: keep the repository readable as several sessions add to it, retire
what is superseded, and make hand-offs cheap.

What exists: the `cell/` package (geometry, build, ik, arm contract and
four backends, perception and perception_vision, sorting, phones,
calibration), 44 versioned scripts at the top level, `tests/` (67 tests),
RESULTS.md (long, chronological), PLAN.md, `viam/` with its README.

Steps:
1. `scripts/README.md`: one line per top-level script saying what it
   showed and whether it is current, superseded (two_cams v1 to v3,
   sort-v1 to v3, reach-v1, calib-v2, cell-v1 and v2, light-v1 and v2,
   phones-v1, mirror-v1 once mirror-v2 covers it) or a probe to keep;
   superseded scripts move to `attic/` in one commit, nothing deleted.
2. RESULTS.md split by area into `results/<area>.md` with RESULTS.md as the
   index, because every session appends to it and merges collide there;
   each session owns its file.
3. Tests to add: `tests/test_geometry.py` (zones inside reach, cameras over
   the tables, frame parts out of reach), `tests/test_arm_mirror.py` (the
   replay buffer logic with a fake clock), `tests/test_perception_vision.py`
   (pixel-to-world round trips on synthetic depth).
4. Session protocol, written into CLAUDE.md: one worktree branch per
   session named `area-N-topic`; commit per step; claim the GPU or the
   controller through the shared notes folder; rebase onto main daily;
   merge order by area number with the results files per area so merges
   are mechanical; a one-paragraph hand-over note per session end.
5. A `make check` or `scripts/check.sh` that runs the tests in the right
   venvs and the headless smoke scripts, for use before a merge.

Needs from the owner: nothing. Effort: two short sessions, the first one
before the parallel sessions start.

Shared resources: none.

## Parallel sessions: what can run together

The GPU is the constraint, then the controller.

- Group A, GPU-heavy, one at a time: area 2 (rendering and training) and
  area 1 (training and the writer). Run area 1 step 1 first (training only,
  under an hour), then area 2 steps 1 and 2 as the long tenant, then area 1
  steps 2 and 3.
- Group B, controller and viam-server, one at a time: area 4 (sweeps) and
  area 5 steps 3 to 5 (live tests). Area 4 steps 1 and 2 use the GPU too
  (Isaac mirror), so they queue behind group A or run when A pauses; area
  4 step 3 needs only the controller and viam-server.
- Group C, CPU only, any time and in parallel with everything: area 5
  steps 1 and 2 (account, module download or build), area 6 steps 1 and 3
  (checklists, safety), area 7 steps 1 and 2 (after the first GPU run of
  cell-v4), area 8 step 1's writing, area 9 steps 1, 2, 3 and 5, area 10
  entirely.
- Area 3 needs the GPU for its runs but develops against saved frames
  (dataset-val, vision-v1's captures) most of the time; it can run its
  tests when group A pauses.

A reasonable first launch is five sessions: area 10 (short, first, so the
others inherit the protocol), area 1, area 3, area 5 and area 9, with area
1 holding the GPU, area 3 developing against saved frames, and areas 5 and
9 on CPU. Area 2 starts when area 1's first training is done and takes the
GPU for its long runs; area 4 takes the controller after area 5's live
tests.

## Four weeks, hardware not yet here

Week 1: area 10 steps 1, 2 and 4; area 1 step 1; area 3 steps 1 and 2;
area 5 steps 1 and 2 (the owner logs in); area 9 steps 1 and 5; area 7
step 1 and the decisions.

Week 2: area 2 steps 1 and 2 (the GPU's main tenant); area 1 steps 2 and
3 as the GPU allows; area 3 step 3 (sort-v5); area 5 steps 3 and 4; area 6
steps 1 and 3; area 8 step 1 once the tool is chosen.

Week 3: area 4 steps 1 to 3; area 2 step 3; area 3 step 4; area 5 step 5;
area 9 steps 2 to 4; area 7 step 2.

Week 4: area 4 step 4 (the decision memo); the remaining steps that
slipped; a full rerun of the benchmark, the mirror sorts in both modes and
the detector evaluation on the final data, recorded as the pre-hardware
baseline; the bring-up checklist rehearsed against the Docker controller.

When the hardware arrives, area 6 takes over in its own order, and areas 1,
2 and 7 get their "after hardware" steps.

## Questions for the owner, in the order they unblock work

1. Which phone models or brands, and how many (area 1 step 2, area 7 zones).
2. Lighting: bars up at a lit cover, or bars down as drawn (area 2 step 1,
   area 7).
3. The tool: single-cup vacuum as recommended, or fingers (area 8, area 4's
   payload).
4. Table finish and the D435 resolution and frame rate (area 2, area 7).
5. A Viam account: will you create one and log in on agent1, and may run
   data sync to it (area 5).
6. Sudo items you are willing to run yourself: the governor, the PCIe
   experiments (area 9).
7. Who is at the e-stop for the first real runs, and when the hardware is
   expected (area 6).
