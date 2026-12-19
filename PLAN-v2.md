# PLAN-v2: the remaining work, area by area (2026-12-18)

This is the second plan. PLAN.md holds the original phases and the record
of what was decided and done; RESULTS.md holds every number. This file is
written so that several sessions can each take one area and work it in
parallel, each orchestrating its own subagents, with the owner answering
questions between runs. Every area says what it needs exclusively on
agent1, so the sessions can be scheduled side by side.

## Decisions the owner made on 2026-12-18

These shape everything below (they are also in PLAN.md's "Decisions added
2026-12-18" table):

1. The phones are a recycling stream of any brand and type. The catalogue
   starts with 20 different historic models as stand-ins.
2. Hardware order: the RealSense cameras and the frame come first, the 850
   arm months later. Real photos, the overhead cameras on the frame and the
   detector on real images therefore come before any arm bring-up.
3. The sort key is the brand plus an unknown bin: one zone per major brand
   (Apple, Samsung, Google, Motorola, other) and one for unknown. The
   classifier is brand recognition behind a confidence threshold, not model
   identity. The model zones in `cell/geometry.py` become brand zones.
4. Tool: a suction cup. Fingers only as a fallback study.
5. Viam stays local with no account. Registry modules such as RealSense are
   compiled from source, as the arm module was.
6. Lighting: the bars aimed up at a white diffusing cover, as the sim's
   canopy light models.
7. Parallelism: three to four sessions at once, one GPU-heavy, one on the
   arm or Viam, one or two on code and planning.

## Where things stand

Phase 1 (the cell model, cameras, 850 swap, tool study, lighting, reach) is
done. The sorting loop works in three modes against the same code: sim-only
with the Docker controller as an IK oracle (sort-bench: 23 of 24 at 6.9 s
per cycle with doubled speeds, about 520 phones/hour), the Isaac mirror
following the controller through the xArm SDK (8 of 8 at 12.7 s), and the
same mirror through Viam (8 of 8 at 13.2 s; the audit of 2026-12-18 found those runs used the module's own moves, not the motion service, so "13.2 s with motion-service lines, 14.1 s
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

## Status 2026-12-18, end of day, and the first steps for the next session

### Evening addendum (20:15), the stopping point for the owner's review

Merged since the status below was written (487 tests, `scripts/check.sh --smoke`
run with a log, `logs/check-smoke.log`): the audit (`results/audit-2026-12-18.md`,
71 claims, 9 wrong ones corrected in place, 11 of 13 silent fallbacks made
loud); the Viam SDK client-registration fix, after which the first genuinely
planned sorting loop ran: 8 of 8 at 40 deg/s with live obstacles, 4 of 9 at
60 deg/s on the controller's Cartesian limit (Area 5 steps 6 and 7, station
camera through Viam, undeclared box found within 1 mm and routed over);
Area 4 steps 1, 2 and 4 (SDK speed sweep clean across its caps, blended
approach 12.1 to 10.1 s, `docs/sdk-vs-viam.md` for the owner's decision);
Area 3 step 5 at the wrist (touching phones parted at the hover, 10 of 10
with 0 wrong-phone grips); the demo console and recording (`docs/demo.md`,
`demo/phone-sort-full.mp4`, desktop launcher). The review starts at
`docs/review-guide.md`. The next session's steps below stand.

Done today, all merged on `fix/wrist-cam-tilt` (433 tests, scripts/check.sh green):
Area 10 (hygiene, results split, protocol); Area 1 steps 1 to 4 and 6 plus
classify-v2 and the 5 x 10 benchmark (48 of 50 picks, 4 percent unknown, 0
wrong pads with the station); Area 2's depth noise, station renders,
labelling tool, capture tool and photo-texture pipeline; Area 3 steps 1, 2,
3 and 5 (the loop on detector perception at RealSense noise, touching-phone
clustering); Area 4 (the set-down fault found and fixed: tilted phones' low
corner, not the wrist singularity; the Viam cap measured and raised to 60
deg/s); Area 5 steps 1, 3, 4, 5 (RealSense module from source, drop-in sim
camera verified, cold start, data capture); Area 8 steps 4 and 5 (MuJoCo
agrees; all three effectors measured, single-cup vacuum gripper the
default); Area 9 (libxml2 fixed in user space, PCIe and governor
explained); docs/camera-day.md, docs/arm-day.md, docs/cell-decisions.md,
docs/photo-protocol.md, docs/labelling.md. Area 6's scripts are in too (results/area-6-hardware.md): calib-table-v1 with file, LIVE and
SIM modes (sim check 1.0 to 1.5 mm against truth, a second detector pass for the 17 px markers, a
SCALE=2 poster print recommended), viam/cell-local-cameras-real.json live-tested on both D435s at
1280 x 720 and 30 fps through Viam (16 ms a frame, point cloud 82 ms), real-v1 against the Docker
controller (every read matches; the controller carries a 200 mm TCP offset), and the stop-on-error
switch that is forced off on any real arm.

Hardware on agent1 (results/hardware-log.md): two D435s (serials
244222072115 and 243322071016) and one D405 (261122272404), all on USB 3,
on a boom stand over a floor patch in the office; the D435s at 1.13 and
1.49 m, one of them tilted; the D405 at 0.46 m; a phone lying in view.

Next session, in order (the owner wants the live calibration done with him
present):
1. Clear the floor patch under the boom (cables, the two amps, the pedal
   board sit in the cameras' overlap) and level both D435s to within two
   degrees, checking with `~/env_viam/bin/python camera-check-v1.py` after
   each adjustment; bring the lower one up toward the other's height.
2. Print calib-a4-board.png at 100 percent, measure a square (40 mm), tape
   it to something stiff.
3. Run the table-frame calibration live (`LIVE=1 CAMERAS=244222072115,243322071016 RES=1280x720 FPS=15 BOARD=a4 ~/env_viam/bin/python calib-table-v1.py`; a SCALE=2 poster print if the first pass reads under half the corners) at four or five placements across the
   overlap; acceptance in docs/camera-day.md (2 mm and 0.2 deg between
   cameras, 0.5 px reprojection).
4. Textures: one phone at a time under the D405 at 0.35 to 0.50 m, display
   off, per docs/photo-protocol.md, both faces (`capture-v1.py --texture`,
   then `phones-v3.py`), and render the real-texture stand-ins
   (`PHONE_SET=real dataset-v1.py`, `phones-v3.py --score`).
5. First real pile frames from both D435s into the lot layout
   (`capture-v1.py --lot`), through `label-v1.py` and the detector
   perception, and the first real-crop scoring of classify-v2.

## Area 1: brand recognition with an unknown bin

Goal: name the brand of a phone (Apple, Samsung, Google, Motorola, other)
from the overhead and wrist images with a confidence that is honest enough
to send doubtful phones to the unknown bin instead of a wrong zone. A
recycling stream has any model from any year, so the classifier must learn
brand cues (logos, camera layouts, proportions, button placement) rather
than memorise models.

What exists: `detector-v1.py` (nano YOLO over 8 model classes, mAP50 0.80;
model identity right about three times in four), `cell/phones.py` (eight
stand-ins, three texture seeds each), `dataset-v1.py` (COCO with masks,
truth and depth), `cell/perception_vision.py` (model label from the
simulator's semantic segmentation for now), `cell/geometry.py` (eight
model zones on the 0.68 m arc), `viam/sim_vision` (the detector behind
Viam).

Steps:
1. The catalogue: `cell/catalogue.py` with 20 historic models, each with
   brand, dimensions, screen and back description, logo kind and camera
   layout, drawn from public spec sheets, and `cell/phones.py` extended to
   build stand-ins from it (the texture generator already parameterises
   logo, lenses and sizes). Done: 20 stand-in assets under `assets/phones`,
   previewed in one contact sheet, each labelled with brand and model.
2. Brand zones: `cell/geometry.py` gains `BRANDS` and `brand_zones()` (six
   zones: five brands and unknown) on the same arc, `cell/sorting.py` sorts
   by brand, and the unknown bin receives anything below the threshold.
   Done: sort-v4 and sort-bench rerun on the 20-model pile with the brand
   zones, 10 of 10 and the benchmark within one failure of today's.
3. `classify-v1.py`: the detector finds the phone (one class, "phone",
   retrained over the 20 models) and a crop classifier names the brand
   with a calibrated probability (temperature scaling on the validation
   set); the threshold is chosen so that fewer than 2 percent of confident
   answers are wrong, and the rest go to unknown. Done: on held-out sim
   crops, confident accuracy above 0.98 and the unknown rate reported per
   brand.
4. Done 2026-12-18 (cell/brand.py, WristBrandRefiner, view weights: overhead and wrist share one vote). Both-sides fusion in `cell/perception_vision.py`: overhead and wrist
   crops each give a brand distribution; combine them, and let the loop
   route by the fused answer. Done: sort-v5 reports phones per zone and the
   unknown count on a 20-model pile.
5. Real photos first, before any arm: as soon as the cameras and the frame
   stand, photograph real phones on the real table (area 2 step 4), label
   brand per image, and fine-tune the brand classifier on real crops with
   the sim crops as pretraining (`classify-v2.py`). Done: confident accuracy
   above 0.95 on a held-out real set and the unknown rate per brand; this
   is the number that decides whether the sim data earned its keep.

6. Done in the sim 2026-12-18 (sort-brand-v2: unknown bin 0 of 9 with the station against 4 of 9 without, 0 wrong pads, 1.6 s per sorted phone; station at azimuth 210 deg, 0.33 m, the only sector the carries do not sweep). The under-view station (owner's idea, 2026-12-18): a small box on the
   table within reach, open at the top, matte dark inside, with a camera
   looking up and its own light. When the brand confidence from the
   overhead and wrist crops is below the threshold, the loop carries the
   picked phone over the box at about 150 mm, takes one frame of the
   underside (the back when the phone was picked face up, the screen
   otherwise), classifies that crop, fuses it with the other two, and only
   then chooses the pad. Half the phones lie face up, and for those the
   overhead and wrist views show only the screen, so this is the view that
   carries the brand. `cell/sorting.py` gains the detour (hover over the
   station, pause, frame, continue) behind a flag and a confidence
   threshold; `cell/perception_vision.py` fuses three views; `sort-v5`
   reports how often the detour fires, its cost per pick (about 2 s) and
   the unknown rate with and without it. Done in the sim first (a third
   camera looking up from inside a box in `cell/build.py`, the catalogue
   phones rendered from below while held): unknown rate per brand with the
   detour on against off, at the same 2 percent wrong-among-confident
   rule, and the extra seconds per sorted phone.

   Status 2026-12-18, classify-v2 (results/area-1-brands.md): the brand
   classifier has a sixth class "screen", trained on overhead, hand and
   station crops; on held-out sim crops backs are 100 percent confident at
   1.000 on every view and brand and 0 of 140 screen crops get a confident
   brand (v1: 45 of 140); `fuse` maps screen to unknown; sort-brand-v2 with
   it: 0 unknown, 0 wrong, 3 detours (the face-up phones only), 12.2 s cycle.
   Step 5 (real photos) still waits for the cameras.

Needs from the owner: the first real phones to photograph (a few per brand,
including odd and old ones) when the cameras are up; a view on how large
the unknown bin may be before it is a problem. Risks: brand cues are small
(a logo of a few pixels overhead); the wrist crop at the hover carries the
decision, so the fused answer and the unknown bin matter more than the
overhead classifier alone. Effort: steps 1 to 4 about four sessions; step
5 as soon as hardware allows.

Shared resources: the GPU for training and for writing the 20-model data
(Isaac); nothing from the controller or viam-server.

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
1. `dataset-v2.py` (shared with area 1): the 20-model catalogue, wrist views
   from the arm itself with the stalk and cup in frame (drive `SimArm` to
   hovers over the pile between captures, kinematic teleport is enough),
   the lit-cover lighting as the default draw with the bare bars kept as a
   minority case, phones touching and stacked more often, and a `--split`
   option that writes train, val and test sets with disjoint seeds. Done: 3000 train layouts, 300 val, 300 test, written headless in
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
4. `photos-v1.md` and `label-v1.py`, as soon as the cameras and the frame
   stand (months before the arm): a protocol for photographing the real
   table from the mounted cameras (phones scattered by hand, the lit cover
   on and off), a labelling path (the detector proposes boxes, the owner
   corrects them in a local tool such as LabelMe or CVAT, no account) with
   brand per box, and a COCO export matching the writer's. Done: 300
   labelled real images across the brands, the sim-trained detector and
   brand classifier scored on them, the gap stated as mAP50 and confident
   accuracy, sim versus real.

   Status 2026-12-18 (results/area-2-data.md step 4): the tool part is
   done before any camera exists. `label-v1.py` (with `cell/labelling.py`)
   proposes boxes with the lot's brand, masks by plane fit on depth or by
   colour, writes the writer-format COCO with `truth.lot_brand` and
   `screen_visible` null, review flags and contact sheets, exports to and
   imports from LabelMe, fills the face from classify-v2 and scores itself
   against a truth file; on dataset-val20 regrouped as five fake lots:
   every uncovered phone found, polygon IoU 0.85 mean / 0.95 median on the
   overhead view with exact depth (colour or box masks at D435 noise), face
   filled on 87 percent of boxes at 0.90 agreement. The photo protocol is
   docs/camera-day.md section 9, the person's workflow docs/labelling.md.
   The 300 labelled real images wait for camera day.
5. Fine-tuning on real: `detector-v3.py` mixes sim and real; report what
   fraction of real images closes the gap.

5. Under-view images for the station (added 2026-12-18): the writer
   renders the catalogue phones from below as the station camera will see
   them, held under the cup at 150 mm with the station's light and box
   interior, both faces, so the brand classifier has training crops for
   that view before the box is built; later real under-view photos come
   from the presorted lots the same way as the other views.

   Status 2026-12-18 (results/area-2-data.md step 5): done in the sim.
   `dataset-v1.py STATION_VIEWS=1` holds each catalogue phone under a
   stand-in tool at the station hover and captures the up-looking camera;
   3 x 1000 views in 10 min each, 2000 clean ones train classify-v2.

Needs from the owner: the table finish and the D435 resolution and frame
rate (open decisions 4 and 5 in PLAN.md) so the writer renders the right
look and size; the lighting is decided (bars up at the cover). Risks: path tracing is slower by an order
of magnitude on the Gen2 x4 link; measure before committing. Effort: steps
1 to 3 two or three sessions; 4 and 5 as soon as the cameras are mounted.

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
1. Done 2026-12-18 (results/area-3-perception.md: 3.1 mm, 1.2 deg on exact depth; at D435 noise the overhead gives centre and a height rank only). `cell/perception_detector.py`: a Perception that takes boxes from the
   detector (either in-process through ultralytics or through the Viam
   vision service) and turns each box into a mask by depth: inside the box,
   the pixels that stand above the box's own border depth, then the same
   plane fit, centre, yaw and height code as the mask path. Done: on the
   vision-v1 layout, centre within 3 mm and yaw within 3 deg of truth for
   uncovered phones, against 1 mm and 0.2 deg from the true masks.
2. Done 2026-12-18 (covered right 0.88, 0.93 on clearly covered). Covered-phone logic without truth: "something lies on it" from the depth
   step inside the box (a region higher than the fitted face by more than
   3 mm covering more than 3 percent of the box), and the pick order's
   fallback when every phone looks covered (pick the highest). Done: covered
   right on at least 8 of 10 on the vision-v1 layout.
3. Done 2026-12-18 (results/area-3-perception.md: 10 of 10 at RealSense noise and 23 of 24 on three benchmark layouts, 12.1 to 12.9 s per pick without the station detour; the one exact-depth failure is a set-down motion fault, Area 4). `sort-v5.py`: the loop on the detector perception with the wrist refiner,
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

5. Done 2026-12-18 (results/area-3-perception.md step 5: `cell/perception_cloud.py`, plain numpy, cv2 and scipy; on the touching cases of dataset-val20 and dataset-val with exact depth the cluster count is right on 10 of 10 and 13 of 13 pairs, centre 3.0 and 3.9 mm mean against 4.5 and 4.4 mm for the truth mask's own centroid, 20 to 52 ms per pair region; wired into DetectorPerception for oversize faces on clean depth, 9 to 16 ms per frame; at D435 noise the cloud split is not usable (4 of 10 right) and the fallback stays off. At the wrist, 2026-12-18, results/area-3-perception.md "step 5 at the wrist": WristDepthRefiner split=True parts the face under the cup from a coplanar touching neighbour on the D405 depth at the hover and re-centres the pick, behind SortSettings.wrist_split, on by default with the detector perception; dataset-val20 hand frames at D405 noise 15 of 16 aimed trials and 8 of 9 pairs right, kept piece 2.5 mm mean from the visible face's midpoint against the plain refiner's 14.8 mm; sort-v5 at RealSense noise 10 of 10 on a touching layout (seed 9) with 0 moved re-hovers and 0 wrong-phone grips against 6 and 2 without the split, 10 of 10 unchanged on the sort-v4 layout; about 60 ms per hover). Point-cloud clustering as the fallback for touching phones (added
   2026-12-18): when boxes merge or the depth split inside a box fails,
   take the overhead point cloud (depth plus intrinsics, as
   `viam/sim_camera` and `cell/perception_vision.py` already build it),
   drop the table plane, and cluster the remaining points by height and
   surface normal (Open3D or a plain DBSCAN in `cell/perception_cloud.py`);
   each cluster becomes a candidate phone fed to the same plane fit.
   Done: on dataset-val layouts where two phones touch, the cluster count
   matches the truth on at least 9 of 10 cases, and the centre error stays
   within 3 mm; the run time per frame is reported.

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
13.2 s and 14.1 s (reported as planned runs; the audit of 2026-12-18 found the motion client was not attached in them, so they are module-move runs and the planned loop is unmeasured),
the 40 deg/s Viam transit cap (error C60 above it: the ufactory module
streams servo targets at the asked joint speed and the controller's
Cartesian limit in servo mode trips), the drive tuning history in
RESULTS.md, `cell/sorting.py` SortSettings.

Steps:
1. Done 2026-12-18 (results/area-4-motion.md, steps 1, 2 and 4): `speed-v1.py` through the SDK
   mirror, 7 settings x 16 picks on the same two piles: 112 of 112 placed with no controller
   error, set-down fault, drop or fling anywhere inside the SDK's caps (transits 60 to 150 deg/s,
   lines 150 to 400 mm/s, approach 80 to 150 mm/s); the controller's own motion 11.8 s a pick
   at the defaults, 9.0 s at 150 deg/s, 6.9 s with the approach at 150 mm/s (519 phones/hour);
   the setting is `SortSettings.swept()`, not the default. The first break lies beyond the grid
   and is the real arm's to find (area 6 step 5). Original: `speed-v1.py`: a sweep of the SDK
   path (SimArm with the oracle, then the SDK mirror) over transit speed and acceleration up to
   the SDK caps, reporting success rate, cycle time, and the worst set-down offset.
2. Done 2026-12-18 (results/area-4-motion.md step 2): `SortSettings.blended_approach` sends
   the descend as the SDK's `radius` line (fast to 20 mm above the face) into the slow last
   stretch; the controller runs it without a stop (descend 1.95 to 0.93 s, `blend-probe-v1.py`),
   the sim the same under one speed profile (1.86 to 0.92 s); the cycle 12.1 to 11.2 s and 10.1 s
   with `lift_fast` (1.84 to 0.73 s), 8 of 8 with the same landings and seals. Both off by
   default until the detector bench at RealSense noise has run with them (the hand-over's first
   step). Original: Trajectory shape: the loop's picks spend about half the cycle in approach,
   descend and retreat at 80 to 150 mm/s. Try a blended approach (one move from hover to 2 mm
   above the face with the slow segment only for the last 20 mm; the xArm SDK's `radius`
   blending for consecutive lines), and a higher retreat speed once the suction holds.
3. Done 2026-12-18 (results/area-4-motion.md): C60 is the controller's servo-mode Cartesian
   limit, in the 1000 to 1200 mm/s band of flange speed as sampled; the loop's transits run 11 to
   13 mm/s per deg/s, 60 deg/s never tripped in 72 legs, 70 once, 80 and up as a rule; planned
   paths trip no less than the module's own interpolation; the module's `direct` (mode 0) moves
   never trip and ran 120 deg/s at 1.67 s a transit. Cap raised to 60 (`ViamArm.MAX_SERVO_DEG_S`,
   `ViamMirrorArm.MAX_TRANSIT_DEG_S`): the Viam mirror sort at 11.9 s a cycle against 13.2 s (both module-move runs).
   Direct transits need an IK (the SDK oracle) and cost a mode switch per transit, which on the
   simulator is a 5 s servo-enable timeout each (30 s cycles); to be re-measured on the real
   controller (area 6) before they are used. The Viam cap: test the ufactory module's trajectory
   options (its `speed_degs_per_sec` and acceleration attributes, the `direct` mode that uses
   point-to-point joint moves instead of servo streaming, and the motion service's own velocity
   options if any) for the transit, and measure which lets a 60 deg/s transit pass without C60.
   Done: either the cap raised with the setting named, or the cap confirmed as the module's
   limit with the module issue written up for its maintainers.
3b. Done 2026-12-18 (results/area-4-motion.md): the set-down fault ("near the wrist
   singularity", code 100 and the TCP 18 to 50 mm short) was a tilted carried phone meeting the
   stack before the arm reached the set-down height (a cup grip keeps the pile tilt; the carry
   height assumed a level phone), reproduced bit for bit on sort-bench layout 0 and gone with the
   tilt-aware carry height and the arrived-on-timeout rule: 32 of 32 on the ground-truth bench
   that failed 2 of 32 before. The wrist is never nearer than 33 deg to its singularity at the
   pads; the per-pad set-down yaw choice and the one-wrist-family rule for straight lines are in
   as prevention (sort-v5 0.4 s a cycle faster from the shorter wrist turn).
4. Written 2026-12-18: `docs/sdk-vs-viam.md` (the SDK path for the first real runs, Viam on
   the cameras, vision and data; production after two arm-day measurements). Done when the owner
   has read it and chosen. Original: Decision memo `sdk-vs-viam.md` (in the repo): the criteria (cycle time,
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
1. Done 2026-12-18 (results/area-5-viam.md: built in the toolchain container in 2.5 min, runs on the host, loads with "number of devices found: 0"; udev rules need one sudo on hardware day). The RealSense module from source, ahead of the cameras: the module is
   C++ with Conan and CMake and its toolchain of record is the Docker image
   `ghcr.io/viamrobotics/cpp-sdk-conan-ubuntu:jammy`; build it in that
   container (Docker is on the machine, no sudo beyond what the owner has
   already allowed for the controller container), keep the binary under
   `~/viam/modules/realsense/`, and declare it as a local module. Done: the
   module runs under viam-server with no camera attached and logs the
   expected "no device" message; config stanzas for `cam1`, `cam2` and
   `wrist` with serial numbers left blank are committed in
   `viam/cell-local-real.json`. Fallback: the module's own release tarball
   if a reachable download exists for a given version; otherwise the
   RealSense SDK directly from Python behind our own camera module, which
   already exists for the sim.
2. Cameras before the arm: when the D435s are mounted, run them through the
   RealSense module on viam-server with no arm in the config, and point the
   detector vision service (`viam/sim_vision`) at them. Done: live
   detections from the real overhead camera through Viam, and the
   publisher-based sim module swapped out by a config change only.
3. Done 2026-12-18 (colour at 0.2 Hz plus joints at 1 Hz: 16 MB/h; with depth 1.3 GB/h; viam/data-README.md). Data capture, local: the data manager capturing the overhead image and,
   later, joint positions at a low rate during runs into `~/viam/data`,
   sync off. Done: a run leaves captured images on disk; sizes per hour
   recorded; a `viam/data-README.md` says how to prune.
4. Done 2026-12-18 (depth framing and point-cloud units verified against viam-server's transform camera, zero difference). The sim camera module as a RealSense stand-in: match the real module's
   source names and mime types (color and depth, the raw depth framing
   verified against a Viam consumer such as the `transform` camera, the
   point-cloud units), so swapping modules is the only change on hardware
   day. Done: `viam-cam-v1.py` passes unchanged against both modules.
5. Done 2026-12-18 (viam/run.sh cold start in 6 to 7 s, stop.sh, status.py, VERSIONS.md, the simulator flag off in the real config, a systemd user unit template). Hardening, all local: the ufactory module's simulator patch kept as a
   documented diff against each new module version and off by default
   against a real controller; a `viam/run.sh` that starts the chosen config
   and checks the container, the exchange and the ports; the sorting loop
   started as a Viam process or a systemd user unit without sudo; module
   versions pinned by git tag. Done: a cold start of the whole stack by one
   command in under a minute, documented in `viam/README.md`.

6. Live obstacles for the planner from the overhead point cloud (added
   2026-12-18): before each transit, take the overhead camera's point cloud
   through Viam, remove the table plane and the pile region, cluster what
   is left (bins, a stray phone, a hand) into boxes, and pass them in the
   WorldState alongside the tables and frame that `ViamArm.world_state()`
   declares from the drawing. Done: a box placed on the table in the sim
   is picked up by the cloud and the planner routes the cup over it, as
   viam-motion-v2 showed for a declared block; the cost per transit is
   under 0.3 s; a mirror-v2 run keeps 8 of 8 with the live obstacles on.
   Shared resources for this step: the GPU for the publisher, the
   controller and viam-server for the live run.

7. The station camera as a fourth camera component (added 2026-12-18):
   `station` in the configs next to cam1, cam2 and wrist, served by the
   RealSense module if it is a D405 or by a USB camera module otherwise,
   and in the sim by the sim camera module from a fourth published view.

Needs from the owner: nothing beyond the hardware; no account, by
decision 5. Risks: the RealSense module's build may need system libraries
inside the container only, which is fine, but the binary links against the
container's glibc; check it runs on 26.04 (the arm module, a Go binary,
had no such issue). Effort: one session per step, five in all.

Shared resources: viam-server and the Docker controller exclusively for
the live tests; no GPU except when the sim camera publisher runs.

## Area 6: real-hardware bring-up, cameras first, arm later

Goal: get the cameras and the frame producing real images and a real
calibration months before the arm, then bring the arm up against a cell
that already sees, with the simulation as the reference at each step.

Written (2026-12-18, no hardware): `docs/camera-day.md` (stage 1 steps 1 to
4 as a protocol, plus the presorted-lot photos and the photo protocol of
area 2 step 4) and `docs/arm-day.md` (stage 2 steps 5 to 10 as the
checklist the plan calls `bringup-checklist.md`, with the workaround list
below as a tick list). Measured results from those days go in
`results/area-6-cameras.md` and `results/area-6-arm.md`.

What exists: `cell/calibration.py` (board, detector, both hand-eye solves,
`camera_matrix_from_realsense`), `calib-v1.py` to v4, `cell/arm_real.py`
(RealArm over XArmAPI, dry run mode, untested on a real 850),
`arm-docker-v1.py`, the reach map (reach-v2), `mirror-v1.py`, the latency
probe.

Stage 1, cameras and frame (first delivery):
1. `cameras-v1.py`: each D435 and the D405 read through the RealSense SDK
   or the Viam module: intrinsics, depth accuracy against the table plane
   at the mounting height, exposure and gain under the lit cover. Done: the
   table plane fit within 2 mm from the D435 at 1.64 m and within 0.5 mm
   from the D405 at 0.25 m; intrinsics saved under `calib/`.
2. Overhead cameras to the table frame without the arm: the ChArUco board
   laid flat at marked places on the table (the arm's future base position
   marked physically) gives each camera's pose in a table frame
   (`calib-table-v1.py`, the detector and PnP already in
   `cell/calibration.py`, the board's corner positions measured with a
   tape). Done: both cameras located within 2 mm and 0.2 deg of each other's
   view of the same board, and the pile area's pixel footprint matching
   `cell/geometry.py`'s prediction (86 by 42 px per phone).
3. Real photos and labelling (area 2 step 4) and the brand classifier on
   real crops (area 1 step 5) start here.
4. The frame as built: dimensions measured and entered into
   `cell/geometry.py`, the sim rebuilt, a photograph from each camera
   compared with the sim's view from the same pose (area 7 step 3).

Stage 2, the arm (months later):
5. `bringup-checklist.md`, written now: unboxing, control box and power,
   the e-stop loop, network (the controller's IP, the machine on the same
   subnet), firmware against the simulator's v2.4.0 and the ufactory
   module's needs (2.1.0 or later for telemetry), UFACTORY Studio
   reachable, joint limits and home pose, the tool flange pattern and the
   TCP offset.
6. `real-v1.py`: first contact through the SDK with no motion
   (`get_version`, angles, pose, error codes, report rate); then
   `motion_enable`, a 5 deg joint move at 10 deg/s clear of everything, and
   back. Done: the numbers match the simulator's where they should and the
   differences are written down.
7. Safety: collision sensitivity, reduced-mode speed, the workspace boundary
   in the controller (the tables and the frame as the cell knows them), a
   tested e-stop and a software stop in every script. Done: the boundary
   stops a deliberate slow move toward the table edge.
8. Hand-eye on the real arm: the board on the flange for the overhead
   cameras (calib-v3's procedure with poses planned through the real
   controller's IK), the board on the table for the wrist (calib-v4).
   Done: residuals comparable to the sim's 0.3 to 0.4 mm; the stage 1
   camera poses and these must agree within 2 mm.
9. Mirror mode against the real arm: `mirror-v1.py` with the real IP at
   slow speeds. Done: joints within 0.5 deg and the TCP within 3 mm over
   the mirror-check poses.
10. First picks: one phone at the slow settings with the suction tool, then
    a pile. Acceptance: 20 of 20 on uncovered phones before any speed is
    raised, then the area 4 sweep repeated on the real arm.

Development-time workarounds to retire on hardware day (listed
2026-12-18; each is a checklist line for stage 1 or 2):

- Perfect depth. The sim's depth images are exact, so the overhead camera
  gave face height to 0.3 mm and tilt to a degree. A D435 at 1.64 m has
  a depth error of the order of 1 percent of range, 10 to 20 mm per
  pixel, so the overhead will give centre and a coarse height only; the
  wrist D405 at 0.25 m (about 1 mm) keeps height and tilt. Add depth
  noise to the sim writer and the perception tests now so the loop is
  tuned for it before the cameras arrive.
- Ideal cameras. No lens distortion, no exposure, no rolling shutter, no
  frame latency; the calibration code accepts distortion but was only
  run at zero. Real intrinsics from the RealSense (`camera_matrix_from_realsense`)
  and a real hand-eye solve replace the stage truth.
- Ground truth in the loop. The simulator's instance masks (detector
  stand-in), semantic labels (model and brand), face-up flag, covered
  flag, the hang measurement after the lift and the "holding the wrong
  phone" check all read the stage. The detector, brand classifier and
  depth geometry replace the first three; hang and wrong-phone need the
  wrist or station camera, or are dropped.
- Suction as a surface-gripper joint with coaxial and shear tolerances.
  The real vacuum gripper reports held or not through the controller;
  seal physics (cracked glass, cases, curved backs, dust) exists only on
  hardware. Area 8's MuJoCo check and the three-tool measurement are the
  bridge.
- The simulator patch in the Viam ufactory module (servo-enable timeout
  tolerated) must be off against a real controller, and the module's
  recovery behaviour re-tested there.
- The Docker controller's quirks: it never answers servo enable, keeps
  the 200 mm TCP offset across sessions, and its C60 speed limit in servo
  mode set the Viam transit cap (40, raised to 60 once the C60 threshold was measured); the real controller's limits
  are to be measured again, as is the joint-6 wrap that the planner
  refused at 360 deg.
- SimArm's closed-loop Jacobian finish, which covered the 2 to 3 mm
  controller-against-asset kinematic mismatch using Isaac's own truth.
  On hardware the controller is the truth and repeatability is 0.02 mm;
  accuracy comes from calibration instead.
- Drive tuning of the Isaac asset (friction zeroed, damping 0.02,
  effort caps 1000). Irrelevant on hardware, but it means the sim-only
  cycle times (6.9 s at doubled speeds) are not validated; the mirror
  timings (12 to 14 s) came from the controller and are closer, with the
  simulator's idealised execution.
- Automatic error recovery. The loop clears controller errors and
  re-enables motion by itself; against a real arm a collision error
  (C16) or a speed fault must stop the cell and wait for a person. Add
  a policy switch before the first real run, and the e-stop chain.
- Phones as rigid boxes on a flat, level table under idealised light.
  Real tables sag and have a seam; real phones have cables, cases and
  cracked glass; real light has glare and auto-exposure. The presorted
  lots are where these show up first.
- Local Viam with no auth over insecure gRPC on localhost. Fine on one
  machine; add API keys before the production PC is on a network.

Needs from the owner: the cameras and frame, then the arm; marking the arm's
base position on the table for stage 1 step 2; who stands at the e-stop for
the first arm runs. Risks: the real controller's error behaviour differs
from the simulator (the simulator never answers the servo-enable register,
for one); every script recovers through `recover()`, but the first hour is
for watching. Effort: stage 1 two sessions plus camera days; stage 2 is
arm days, with steps 5 and 7 written beforehand in one session.

Shared resources: none until the hardware comes; then the real cameras and
later the real controller are the exclusive resources, and the Docker
simulator steps aside.

## Area 7: the physical cell

Goal: build the frame and tables so that the cameras, lighting and zones
match what the simulation has verified, and close the open decisions with
the evidence already collected.

Written (2026-12-18): `docs/cell-decisions.md` (every decision from PLAN.md
with its evidence and reversal cost, and a recommendation for each open
item below and in the questions list); the mounting positions and
tolerances of step 2 are in `docs/camera-day.md` steps 1 to 3 and the
station box of step 4 in `docs/arm-day.md` section H.

What exists: `cell/geometry.py` (every dimension from the build
instructions v3, braced), `cell/build.py`, cell-v1 to v3 and clearance-v1
(nothing within the arm's reach but the tables), light-v1 to v3 (the bar
streaks at 0.68 to 0.86 m, the saturated glossy phones at 4 to 10 percent,
the lit white cover fixing both), the coverage numbers (one camera sees all
of the 0.85 m disc, both see 27 percent), the drop-zone arc at 0.68 m.

Decisions with a recommendation and its evidence:
1. Lighting: decided, bars aimed up at a white diffusing cover (flat is
   enough; the pitched roof changes nothing optically), on the evidence of
   light-v3: the lower-ring bars put their own mirror images under both
   cameras and saturate glossy screens, and the lit cover removed both.
   What remains is construction: the cover's height and material, and the
   bar brackets turned upward.
2. Table finish (decision 5): a matte, mid-grey finish or paper, because the
   maple grain and gloss add streaks and the grey gives the detector the
   most contrast against both dark backs and bright screens; the writer
   already draws grey finishes in a quarter of layouts.
3. Pickup area and zones (decision 3): the pile under cam1 at (0.52, 0.15)
   with six brand zones (Apple, Samsung, Google, Motorola, other, unknown)
   on the western 0.68 m arc, wider than today's eight model zones; the
   arrangement fits the 0.85 m reach with 100 percent coverage by at least
   one camera; cam2 covers the western half if the zones need inspection.
   Six zones leave room for bins or trays instead of marked rectangles.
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
   default build, the six brand zones drawn on the table, the seam gap as
   a parameter.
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

4. The under-view station (owner's idea, 2026-12-18; placed in the sim at azimuth 210 deg, 0.33 m from the base, between the motorola and other pads, because carries at the 0.15 m hover sweep every other sector and knocked a phone off the first placement): a box of about
   250 x 200 x 200 mm, open top, matte black inside, a camera at the bottom
   looking up (a RealSense D405 or a small global-shutter RGB camera; depth
   is not needed), a ring or strip light inside aimed up and shielded from
   the lens, placed on the table inside the arm's reach between the pile
   and the brand pads so the detour is short (about 0.45 m from the base
   on the pads' side; `cell/geometry.py` gets `STATION` with its position
   and camera height). The phone is held over the opening at 150 mm, so
   the field of view at that distance must cover 200 x 200 mm with the
   stalk out of frame. Needs a mount for the camera, a cable run, and the
   light switched with the bars. Done: the box exists and is in the sim at
   the same place; one frame of a held phone from the real camera reads
   the logo at a size the classifier was trained on.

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

Decided: suction. The recommendation within that: a single-cup vacuum tool
on a short stalk with a vacuum generator and a vacuum switch so the
"holding" state is a real signal; the xArm vacuum gripper with one cup
fitted is the easiest path because the controller and the Viam module
already drive it. Fingers remain a fallback study only (step 3), for the
case that phones in cases defeat suction.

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

4. Done 2026-12-18 (results/area-8-tools.md: landing rates agree within 1 to 4 points, SimArm's grip forces equal a 30 mm cup at 57 kPa, no lifts lost at the loop's accelerations, the flung phones needed the fast drive oscillation). MuJoCo second opinion on the cup and the pile: the
   numbers that depend most on the physics engine are the cup landing on
   97 percent of phones per pass (tool-v1), pile settling and stacking, and
   the drive ringing that flung phones. Rebuild just those in MuJoCo
   (`mujoco` in a CPU venv, no GPU, no lock): phone boxes with the
   catalogue's sizes and masses dropped into piles the way `random_pile`
   does, a cup as a capsule pressed onto the top face with a seal condition
   of the same coaxial and shear tolerances as `SimArm` (40 and 20 deg),
   thousands of drops and presses in minutes. `mujoco-pile-v1.py` reports
   the landing rate per pass, the stacked-phone fraction and tilt
   distribution, and the slip fraction under the lift acceleration,
   against the Isaac figures in results/phase-1-cell.md and
   results/phase-2-sorting.md. Done: the two engines agree within 5
   percentage points on the landing rate and within 10 percent on the
   stacked fraction, or the difference is explained and the plan's numbers
   are corrected. Effort: one to two sessions.

5. Done in the sim 2026-12-18 (results/area-8-tools.md step 5: cell/tools.py, SimArm(tool=), the jaw path in the loop, tool-v2.py; 3 x 8 catalogue phones: cup30 24/24 at 12.0 s, vacuum5 24/24 at 11.8 s but holding by its centre cup on every phone under 74 mm, the DP-15 fit 13/21, fingers 24/25 at 12.7 s, bio 24/24 at 13.1 s; recommendation: the vacuum gripper with one DP-30 cup and four plugs, fingers as the fallback for cases; the real-arm table waits for Area 6). All three UFACTORY end effectors, measured (owner has bought all
   three, 2026-12-18): the xArm Gripper (two-finger, 84 mm stroke), the
   xArm Vacuum Gripper (the five-cup pad) and the xArm Bio Gripper (soft
   adaptive fingers). Each gets a sim model from its published dimensions
   in `cell/tools.py` (the vacuum pad as five surface-gripper cups on the
   pad's real spacing, the two finger grippers as jaws on prismatic joints
   with the real stroke, force and finger pad size), a backend hook on the
   arm contract (`set_vacuum_gripper` and `set_gripper_position` already
   exist; the bio gripper uses the same gripper calls with its own range),
   and the Viam side through the ufactory module's `gripper` and
   `vacuum_gripper` models. `tool-v2.py` then runs the same benchmark
   layouts with each: pick success per pass, cycle time, and the failure
   modes that matter per tool (the five-cup pad overhanging a small or
   tilted phone and losing its seal, fingers fouling a neighbour in a
   pile, soft fingers slipping on a glossy back, the extra approach height
   fingers need), on flat, tilted and stacked phones from the catalogue.
   Done: one table, tool x condition -> success rate and cycle time, in
   results/area-8-tools.md, plus the recommendation for the default tool
   and when to switch; then the same table from the real arm on presorted
   lots when it arrives (Area 6). The sim's tool-v1 numbers (a single cup
   lands on 97 percent per pass, fingers 62) are the baseline to beat or
   explain.

Needs from the owner: nothing more for the three UFACTORY tools (purchased); for any other cup, the cup and generator part numbers, and
the part when it arrives. Effort: one session; the finger study one more.

Shared resources: the GPU for the Isaac reruns (the MuJoCo step needs none); the Docker controller for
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

Status 2026-12-18 (results/area-9-machine.md): libxml2 fixed in user space (the mesa snap's libxml2 2.9 copied to ~/opt, opt-in through scripts/isaac-env.sh; the asset converter and importer load and an OBJ converts; the URDF importer never needed it). PCIe Gen2 is deliberate: the owner's own egpu-cap service holds the dock bridge at Gen2 because Gen3 and Gen4 were unstable; the ceiling over this dock is about twice today's copy rate. The governor does not cap the clocks (5.15 GHz peaks seen under powersave). Isaac Sim 6.3.0 was released 2026-12-18; upgrade notes written, no upgrade done. check.sh --env added.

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
4. Session protocol, written into CLAUDE.md: three to four sessions at
   once, one GPU-heavy, one on the arm or Viam, one or two on code and
   planning; one worktree branch per session named `area-N-topic`; commit
   per step; claim the GPU or the controller through the shared notes
   folder; rebase onto main daily; merge order by area number with the
   results files per area so merges are mechanical; a one-paragraph
   hand-over note per session end.
5. A `make check` or `scripts/check.sh` that runs the tests in the right
   venvs and the headless smoke scripts, for use before a merge.

Needs from the owner: nothing. Effort: two short sessions, the first one
before the parallel sessions start.

Shared resources: none.

## Parallel sessions: three to four at once

The owner's rule is three to four sessions at a time: one GPU-heavy, one on
the arm or Viam, one or two on code and planning. The GPU is the hard
constraint, then the controller and viam-server.

- GPU seat (one session): area 1 step 1 first (the catalogue and the
  20-model data, then the detector and brand classifier), then area 2
  steps 1 and 2 as the long tenant, then area 1 steps 3 and 4, then area 3's
  runs. Area 4 steps 1 and 2 (the mirror sweeps) also need this seat.
- Arm and Viam seat (one session): area 5 step 1 (the RealSense module from
  source, CPU and Docker only) and steps 3 to 5, then area 4 step 3 (the
  transit cap, controller and viam-server only), then area 4 steps 1 and 2
  when the GPU seat is free.
- Code and planning seats (one or two sessions): area 8 step 4 (MuJoCo, CPU only) fits here; area 10 first (short, so
  the others inherit the protocol and the results split), then area 3
  steps 1 and 2 developing against saved frames (dataset-val, vision-v1's
  captures) and taking the GPU seat only for its runs, area 6 steps 5 and
  7 (checklists and safety), area 7 steps 1 and 2 after one GPU run of
  cell-v4, area 8 step 1's writing, area 9 steps 1, 2, 3 and 5.

First launch: area 10 (code seat, an hour), area 1 (GPU seat), area 5
(arm and Viam seat), area 3 (second code seat). When area 10 finishes, its
seat goes to area 9, then area 6 and 7's write-ups.

## Four weeks, cameras and frame before the arm

Week 1: area 10 steps 1, 2 and 4; area 1 steps 1 and 2 (catalogue, brand
zones); area 5 step 1 (RealSense module built); area 3 steps 1 and 2
against saved frames; area 9 steps 1 and 5; area 7 step 1 with the brand
zones and the lit cover.

Week 2: area 1 step 3 and area 2 steps 1 and 2 on the GPU; area 3 step 3
(sort-v5) when the GPU allows; area 5 steps 3 to 5; area 6 steps 5 and 7
written; area 8 step 1; area 7 step 2 (mounting instructions, needed before
the frame goes up).

Week 3: area 4 steps 1 to 3; area 1 step 4; area 2 step 3; area 3 step 4;
area 9 steps 2 to 4; the photo and labelling protocol (area 2 step 4)
ready to use the day the cameras arrive.

Week 4: area 4 step 4 (the decision memo); the steps that slipped; a full
rerun of the benchmark, both mirror sorts and the detector and classifier
evaluation on the final data, recorded as the pre-hardware baseline; the
bring-up checklist rehearsed against the Docker controller.

When the cameras and the frame arrive, area 6 stage 1 takes a seat: real
images, the table-frame calibration, real photos and the brand classifier
on them (areas 1 and 2's real steps). When the arm arrives months later,
area 6 stage 2 takes over in its own order.

## Real-data protocol: presorted lots (owner's idea, 2026-12-18)

Dump a presorted lot of phones, all one brand or type, on the table and
let the cell work it: every overhead image and every wrist image taken
during that lot inherits the lot's brand label with no hand labelling.
Repeat per brand or type. Then run a mixed lot as the honest test.

- Before the arm (cameras first): dump a lot, photograph it from both
  overhead cameras, shuffle by hand, photograph again, through a dozen
  arrangements per lot. The one-class phone detector finds each phone; each
  detection is a brand-labelled crop. This feeds Area 1 step 5 and Area 2
  step 4 directly.
- With the arm: each pick-and-place rearranges the pile and adds the wrist
  crop at the hover, so one lot yields hundreds of labelled crops from both
  cameras with no one touching the phones.
- Mixed lot: a lot with a written list of what is in it; the cell sorts it
  into brand zones and the unknown bin, and the count per zone against the
  list is the acceptance number. For per-phone truth, photograph the mixed
  lot laid out in a grid once before dumping it.
- Cautions: a lot label is only as clean as the presorting (one wrong phone
  in a lot of 40 is a 2.5 percent label error; hold the confidence threshold
  accordingly); vary face up and down, cases and no cases, cracked screens,
  and lighting across the arrangements; keep one mixed lot untouched as the
  held-out set that no training ever sees.

## Questions for the owner, in the order they unblock work

Answered on 2026-12-18: the phone stream and the 20-model start, the brand
sort key with an unknown bin, the tool, Viam without an account, the
lighting, the hardware order, and the number of parallel sessions. Still
open:

1. The 20 historic models to start the catalogue with, or leave the choice
   to the session (area 1 step 1 proposes a list across the five brands).
2. How large an unknown bin is acceptable (sets the confidence threshold,
   area 1 step 3).
3. Table finish, and the D435 resolution and frame rate you plan to run
   (areas 2 and 7).
4. Sudo items you are willing to run yourself: the governor, the PCIe
   experiments (area 9).
5. When the cameras and frame are expected, and whether the arm's base
   position can be marked on the table before the arm exists (area 6
   stage 1).
6. Who is at the e-stop for the first arm runs, when that day comes.
