# Cell decisions: what was decided, on what evidence, and what a reversal costs

Written 2026-12-18 from PLAN.md's two decision tables (2026-12-17 and
2026-12-18), its "Decisions needed" list and PLAN-v2's open questions. One
section per decision: the decision, the evidence with its results file, and
what changes if it is reversed. The open items at the end each carry a
recommendation and what the owner needs to say. Numbers come from the
simulation unless marked as vendor figures; hardware will revise them
(docs/camera-day.md, docs/arm-day.md).

Updated 2026-12-21 (issue #163), after the owner's decisions of 2026-12-20 and 21: decisions 4, 20 and 28 rewritten,
22 annotated, 31 (frame v4) and 32 (bench day and upstream preparation) added. The D455 figures below are the owner's
decisions as written, arithmetic (marked computed), sim results (marked sim) or a baseline-scaled model; no D455 has been
measured.

## Decided

### 1. Purpose, in order: frame check, sorting software, training images
Decision (2026-12-17). Evidence that the order held: Phase 1 closed the frame
questions (coverage, clearance, lighting; results/phase-1-cell.md), the
sorting loop then ran in three modes (results/phase-2-sorting.md), and the
writer and detector came last (results/phase-3-data.md). Reversal: none
needed; the order is history now.

### 2. One UFACTORY 850, base centred on the seam within 50 mm
Decision (2026-12-17). Evidence: reach-v2 (results/phase-1-cell.md) gives
tool-down picks from 0.15 to 0.80 m radius with a 0.20 m tool, 2.15 m2, the
pile and all pads inside; clearance-v1: the tool tip at the lower ring has
98 mm of margin centred, 48 mm at 50 mm off centre, which is where the 50 mm
rule comes from; sideways the tip reaches 1.118 m against columns at 1.559 m.
Reversal: a different arm changes `JOINT_LIMITS_850_DEG`, the controller IK
oracle (`get_inverse_kinematics`, which every reach and calibration pose
plan uses), the Viam module and the Isaac asset; moving the base off the
seam shrinks one camera's share of the reach disc and the overlap band
(y = -0.18 to +0.18 m) no longer sits over the base.

### 3. Timeline: frame and arm within a month, sim usable in two to three weeks
Decision (2026-12-17), superseded by 15: the arm comes months after the
cameras. Evidence: the sim was usable in two days (sort-v3 on 2026-12-18).
Reversal: none.

### 4. Two D455 overhead on the camera pipes at 1.2 m on frame v4, one D405 on the wrist
Decision (owner, 2026-12-21, issue #162; the frame is decision 31). The two overhead cameras are RealSense D455, one over
the pile (cam1, (0, +0.457)) and one over the pads (cam2, (0, -0.457)), lens straight down at 1.20 m; the pair was ordered
2026-12-21. The wrist camera is a D405. Evidence: at 1.2 m each D455 (depth stream 87 x 58 degrees) covers 2.28 x 1.33 m at
0.56 px/mm and the pair overlaps by about 0.4 m across the seam (PLAN.md; computed from the field of view). The sim,
which renders 87 x 56.2 degrees, gives 2.278 x 1.281 m, 0.562 px/mm, a 150 mm phone 84 px and an overlap of 0.367 m
(results/area-3-d455-cell.md on PR #156); two smoke runs of the `backs_up` scenario picked 6 of 6 (seed 100) and 6 of 8
(seed 101, not examined), two seeds and not a rate. Depth: the model gives 3.5 mm at 1.2 m against 6.2 mm at 1.64 m
(`cell/depth_noise.py`, b = 0.0021 /m, the D435's scaled by the 50 mm / 95 mm baselines): **a model, not a D455
measurement**, which camera-day step 5b checks. The D455's 0.52 m near limit leaves 0.9 m to the top of a 12 in pile
(issue #161). The D405 at 0.25 m: 2.70 px/mm, depth to 0.4 mm (`cell/depth_noise.py`), which is what gives height and tilt
at the hover (results/area-3-perception.md: the overhead locates and ranks, the wrist measures). Because the housings sit
within the tool's reach, the software ceiling stays 1.12 m (issue #157). Reversal: one overhead camera means a taller
frame or half the disc; no wrist camera means no millimetre height, no tilt, no covered check and no brand view at the
hover (the wrist view re-routed 5 of 9 phones from unknown in sort-brand-v2); a fixed close camera cannot see into a
pile. Going back to 1.64 m is the cost of decision 31, not a setting: the lens height is set by the clamp under a pipe
whose axis is 1.280 m, so a higher lens needs the v3 columns again (the code constants are `OVERHEAD_CAMERA_Z` and
`OVERHEAD_CAMERA_HEIGHTS`; `OVERHEAD_CAMERA_MODEL=D435` reproduces the old sim).

History, superseded layouts kept for the record:
- **2026-12-17, two D435 at 1.64 m** (the original decision). Evidence (cell-v2, results/phase-1-cell.md): each D435
  covered 2.27 x 1.28 m at 0.56 px/mm, a phone 86 x 42 px; together 100 percent of the 0.85 m disc, 27 percent by both; one
  camera alone would need 2.18 m of height.
- **2026-12-19, a quad of four D435 at 1.2 m**, at (+-0.55, +-0.457) (owner; results/area-3-view-fusion-v2.md: 0.999 of
  the table covered with the arm over the pile, top-5 precision 0.85 against 0.58 at 1.64 m). Superseded 2026-12-20: it
  kept a 1.17 m ceiling over the arm (the quad's underside).
- **2026-12-20, a pair of D455 at 1.64 m** (owner, issue #150; results/area-3-view-fusion-v2.md "D455 profile": the 95 mm
  baseline gives one camera at 1.64 m the parked ranking of a D435 at 1.2 m, top-5 precision 0.82 against 0.85; at the
  hover any single overhead camera is held to 0.72 by the arm and the pre-scan takes it to 0.94). Superseded 2026-12-21 by
  1.2 m on a lowered frame (issue #162): finer depth by the model (3.5 against 6.2 mm, a ratio of 1.8; PLAN.md says
  "about 2.1x" beside 3.5 and 6.1 mm, which does not match its own figures), the same two cameras covering their halves
  of the pick disc, and the near limit still clear of a 12 in pile. The D435s are no longer in the plan.

### 5. Control: xArm Python SDK on the real arm, the sim behind the same interface
Decision (2026-12-17). Evidence: `cell/arm.py` holds the SDK's own names,
units and codes; `RealArm`, `FakeArm`, `SimArm`, `MirrorArm` and `ViamArm`
all pass `tests/test_arm.py` (results/phase-2-sorting.md); the Docker
controller confirmed the codes -6, -7, -8 and the zero pose
(results/control-stack.md). Reversal: a ROS path is closed on this machine
(the bridge does not start on 26.04); Viam (18) sits on top of the same
contract, not instead of it.

### 6. The Docker controller is the motion authority in development; Isaac mirrors it
Decision (2026-12-17 evening). Evidence: the sim's own Jacobian IK failed
near the base where the controller reached (results/control-stack.md); the
mirror reproduces the controller's timing (8 of 8 at 12.7 s; results/
phase-2-sorting.md); the oracle arm is the daily driver, the mirror the
verification mode. Reversal: without the controller the reach map, the
calibration pose planner and the transit IK all fall back to `cell/ik.py`,
which under-reports reach and has no branch choice.

### 7. Phones arrive loose and mixed, face up or down, touching and overlapping
Decision (2026-12-17). Evidence: in the loop's 0.36 m pile about half the
phones lie on another (tool-v1 52 percent, MuJoCo 51 percent;
results/area-8-tools.md); the loop handles it by picking the uncovered,
highest phone first and re-imaging after every pick (sort-v5 10 of 10 at
RealSense noise, results/area-3-perception.md). Reversal: a singulated feed
would let the overhead do more and drop the covered logic, at the cost of
a feeder nobody has planned.

### 8. Destinations: pads on the tabletop, no containers
Decision (2026-12-17). Evidence: six pads of 0.22 x 0.13 m on the 0.65 m arc
from 200 to 340 degrees on the south half, 28 degrees apart and 70 mm clear of
each other (`pad_layout()`, re-laid 2026-12-18 under cam2, decision 22), all
inside reach; set-downs land 1 to 3 mm from the pad centre (the overhead sees 2 to
11 mm); the stacks grow by the measured hang. Reversal: bins or trays would
need a drop height (the drop itself is safe from 20 mm, MuJoCo) and stop the
overhead from checking placements; the arc has room for them.

### 9. Vision starts from stand-ins
Decision (2026-12-17). Evidence: eight stand-ins then the 20-model
catalogue (results/area-1-brands.md), a one-class detector at mAP50 0.92 on
sim frames, a brand classifier at 1.00 on the 64 percent it is confident
about (classify-v1 pass 3). Reversal: none; the real photos of camera day
are the next step either way, and the sim data earns its keep only if the
real-set accuracy clears 0.95 (Area 1 step 5).

### 10. Unattended rules: installs into the venv, NVIDIA downloads, long GPU jobs; no sudo, nothing on the dock or kernel
Decision (2026-12-17). Evidence: every Area 9 item was done without sudo
(results/area-9-machine.md: libxml2 fixed in user space, the Gen2 link
explained as the owner's own cap, the governor measured as powersave in
name only). Reversal: the three sudo items are listed under open item 7.

### 11. A recycling stream of any brand; the catalogue starts with 20 historic models
Decision (2026-12-18). Evidence: `cell/catalogue.py` holds 20 models, four per
brand, 2010 to 2020, from public spec sheets (115 to 161 mm long, 59 to
76 mm wide, 116 to 199 g); the loop picks them like the stand-ins (24 of 24
on sort-bench with brand zones). Reversal: a fixed model list would allow a
model classifier (identity was right about three times in four on eight
models) and model pads, which the brand decision (13) rejected.

### 12. Hardware order: cameras and frame first, the arm months later
Decision (2026-12-18). Evidence: everything that needs only cameras is
written for it (docs/camera-day.md: table-frame calibration without an
arm, the presorted-lot photos, the detector on real frames). Reversal: if
the arm came first the hand-eye solves would replace the table-frame
solve and the lots would be photographed by the loop itself.

### 13. Sort key: brand plus an unknown bin (Apple, Samsung, Google, Motorola, other, unknown)
Decision (2026-12-18). Evidence (results/area-1-brands.md): the classifier
at threshold 0.826 is right on 100 percent of its confident answers on sim
crops; face-down phones (back visible) read at 0.97 to 1.00 with 12 percent
unknown, face-up ones at 0.39 to 0.60 with 74 percent unknown, so the back
carries the brand; in the loop 0 phones went to a wrong pad in every run.
Reversal: model identity needs 20 pads (the arc fits six comfortably) and a
much better classifier; dropping the unknown bin forces a guess on the
third of phones the classifier is unsure about, against the under 2
percent wrong-among-confident rule.

### 14. Tool: suction; the xArm Vacuum Gripper with one DP-30 cup in the centre port and four plugs
Decision (2026-12-17 "suction", 2026-12-18 the gripper; all three UFACTORY
tools bought). Evidence (results/area-8-tools.md): a 30 mm cup lands on 97
percent of phones per pass (fingers 62); MuJoCo agrees within 3 points and
puts SimArm's 40 N / 20 N limits at a 30 mm cup at 57 kPa, close to the
gripper's rated -55 kPa; the loop's accelerations load the seal at 3.4 N
against 40; the five-cup pad as shipped is a one-cup tool on every phone
under 74 mm wide (21 of 24 picks lost the corner cups to overhang) and the
DP-15 cups lose phones in the lift (8 of 12 stacked or tilted); tool-v2:
cup30 24 of 24 at 12.0 s, vacuum5 24 of 24 at 11.8 s, fingers 24 of 25 at
12.7 s, bio 24 of 24 at 13.1 s. Reversal: the Gripper G2 (`fingers`) is the
fallback for cases and cracked backs, limited to phones under 78 mm wide
with free long edges; the BIO Gripper reversed for cracked screens; both
already run behind the same calls. The TCP offset (95 mm estimated against
the 200 mm stalk) is the one number to measure on arm day.

### 15. Lighting: four bars on the lower ring aimed up at a white diffusing cover
Decision (2026-12-17 "even light plus switchable bars", 2026-12-18 the lit
cover). Evidence (results/phase-1-cell.md, light-v1 to v3): bars shining
down put their mirror images on the table at x = +-0.68 and y = +-0.86 m
and saturate 4.2 to 10.4 percent of a dark glossy phone's pixels there; a
cover of the same total power spreads the light over 60 times the area and
saturates 0 percent at a tabletop mean of 183 with std 9; flat and pitched
covers are equal optically (flat 7 percent brighter). Reversal: bare bars
mean glare-handling in the vision (cross-polarisation, per-image exposure)
and training on both lightings; the writer already draws both.

### 16. Viam stays local with no account; registry modules compiled from source
Decision (2026-12-18). Evidence (results/area-5-viam.md, results/viam.md):
viam-server 1.0.0 runs from a hand-written config; the ufactory module
(one simulator patch, off in the real config) and the RealSense module
0.23.0 (built in Viam's jammy container, runs on 26.04 unchanged) work;
`viam/run.sh` cold-starts in 6 to 7 s; local data capture at 15.8 MB per
hour. Reversal: an account adds remote access, fleet config and cloud sync,
and the registry's prebuilt binaries where they exist (the RealSense release
had none); nothing in the loop depends on it. Area 4's `sdk-vs-viam.md`
decides whether the loop runs over Viam at all (SDK mirror 12.7 s, Viam
13.2 to 14.1 s per cycle with the module's own moves, the servo-mode cap now 60 deg/s; a loop run with the motion service attached is still to be measured, see results/audit-2026-12-18.md).

### 17. The under-view station
Decision (2026-12-18, owner's idea). Evidence (results/area-1-brands.md):
face-up phones are the unknowns (74 percent); one frame of the underside at
the station read 4 of 5 backs confidently; in the loop the unknown bin went
from 4 of 9 to 0 of 9 at 0 wrong pads, costing 1.6 s per sorted phone (the
detour 3.2 to 4.3 s, three quarters of it joint-1 transit at 60 deg/s; the
850 is rated 180). Placement (layout of 2026-12-18) at (0, -0.33), azimuth 270 degrees,
0.33 m, between the google and motorola pads, the sector the carries do
not sweep at small radius (before: azimuth 210 degrees; the first placement
at 80 degrees was knocked).
Reversal: without it the unknown bin holds about a third of the phones and
the operator sorts them by hand.

### 18. Three to four parallel sessions with locks and per-area results files
Decision (2026-12-18). Evidence: results/area-10-hygiene.md (the protocol,
`~/.cell-locks/gpu` and `controller`, `scripts/check.sh`); eight area files
were written in one day without a merge collision. Reversal: none needed.

## Still open: recommendation, evidence, what the owner needs to say

### 19. Table finish (PLAN decision 5)
Recommendation: a matte mid-grey covering (paper, vinyl or a painted
hardboard sheet) over the maple, with the seam taped. Evidence: light-v1's
glossy default table put streaks into every image that the matte maple of
light-v3 did not; the detector trained on tables of which a quarter are grey
finishes (`dataset-v1.py`); grey keeps contrast against both dark backs and
bright screens, and a sheet hides the seam line the detector never saw. If
reversed (bare maple): add maple grain and the seam to the writer's finishes
and expect glossy-table reflections of the cover near each camera's foot.
The owner says: the finish, its colour, and whether the seam is covered.
**Decided 2026-12-22 (owner, Phase 2 Q4):** flat mid-grey paint straight on the maple, seam taped (PLAN.md row "Table finish").

### 20. D455 resolution and frame rate (PLAN decision 4)
Decided: the overhead camera is the D455 (decision 4), and the sim renders 1280 x 720 per camera, so every pixel figure
(0.56 px/mm, a phone 84 x 42 px, the detector's 1280 px input) assumes that frame. The D455's own streams, as stated in the
owner's decision of 2026-12-20 (the datasheet was not re-read): depth 1280 x 720 up to 90 fps, colour 1280 x 800 with a
global shutter. Not decided: the mode the cell runs and how the 1280 x 800 colour frame reaches a detector built for
1280 x 720. Recommendation: 1280 x 720 depth aligned to colour at 15 fps; 30 only if each camera has its own USB 3
controller. Evidence: the loop takes snapshots, not streams (one overhead frame per pick, 25 to 47 ms of detector time), so
frame rate buys nothing but bandwidth; the D435-era figure was 220 MB/s per camera at 30 fps for 1280 x 720 colour plus
depth, and the D455's colour has 11 percent more pixels (1280 x 800 against 720, arithmetic); three USB 3 streams, two D455
and the D405, share one host (ICD CAM-11, CAM-19). `align_color_depth` true is what `cell/perception_vision.py` assumes. If
a lower mode were taken, the pixel size falls in proportion: at 848 x 480 it would be about 0.37 px/mm and a phone about
56 x 28 px (computed), the detector retrained and the classifier's overhead crops smaller. What the bench measures
(camera-day steps 3, 4 and 5b): achieved frame rate and dropped frames with all three streams at 15 and at 30 fps, the host
controller each camera lands on (`lsusb -t`), the real colour frame size and how the detector takes it (crop, letterbox or
a 1280 x 800 render in the sim), the aligned-depth quality, and the depth noise against the model at 1.2 m. The owner
says: the mode, how many USB controllers the PC has free, and how the 1280 x 800 frame is handled.

**Decided 2026-12-22 (owner, Phase 2 Q6):** 1280 x 720 aligned at 30 fps, each camera on its own USB 3 controller (checked on bench day); colour cropped to 1280 x 720 (PLAN.md row "D455 stream mode").

### 21. Seam gap (PLAN decision 6)
Recommendation: measure after the tables are set (camera-day step 1) and
enter it in `cell/geometry.py` `SEAM_GAP`; aim for under 2 mm and level tops
by shimming. Evidence: the sim treats the seam as a line; the jaw tools need
the table clear under a phone's long edges to 1 mm below its bottom
(results/area-8-tools.md), so a wide gap under a phone across the seam
defeats fingers, and a step between the tops tilts phones the cup must
follow. If the gap is large: a filler strip, or the pile and pads kept off
the seam (the pile at (0, 0.457) is 0.277 m clear of it; the pads' inner
corners are at y = -0.15 or lower, also clear). The owner says: the measured gap and step.

### 22. Pickup area and pad positions (PLAN decision 3)
Decision (owner, 2026-12-18; supersedes the earlier "keep the sim's layout"):
the original design. Two overhead D435s, cam1 centred over the pick area
and cam2 over the drop area, footprints overlapping a little in the middle
of the table. Pile: the 0.36 m patch directly under cam1 at (0, 0.457)
(near edge 0.277 m from the base, farthest corner 0.662 m, inside cam1's
1.28 m deep footprint); six brand pads at 0.65 m on the south arc from 200
to 340 degrees (apple at the west end, unknown at the east end), 70 mm
between neighbours, farthest corner 0.723 m, all inside cam2's footprint;
the station at (0, -0.33) under cam2. The footprints overlap for y = -0.182
to +0.182 m at table height (363 mm). Evidence: layout-v1.py and
layout-v1.png, results/area-7-layout.md (the sim benchmark on this layout),
tests/test_geometry.py (reach, footprints, spacing, columns, the carry
sweep). Reversal: mirror in y and swap the camera roles; the numbers live in
`cell/geometry.py` (`PILE_CENTRE`, `PAD_RADIUS`, `PAD_ARC_DEG`, `STATION`).
The owner says: how big a dump is (beyond 0.45 m the pile leaves cam1's
reach circle).
2026-12-21 note: the cameras are now D455 at 1.2 m (decision 4); the layout is unchanged, the footprints are 2.28 x 1.33 m
and overlap by about 0.4 m (0.367 m in the sim) instead of 363 mm, and the D435 figures above are the history.

### 23. Unknown-bin size (PLAN-v2 question 2)
Recommendation: accept up to 15 percent unknown with the station, hold the
threshold at the under 2 percent wrong-among-confident rule (0.826 on sim
crops). Evidence: without the station the sim's unknown rate was 4 of 9
(about a third, all face-up or faint backs); with it 0 of 9 on one pile and
3 of 24 (12 percent) on the benchmark; a lower threshold trades unknowns
for wrong pads, which cost a hand re-sort of a pad instead of a bin. If the
owner wants fewer unknowns: a lower threshold, more real training crops
(Area 1 step 5), or a second station frame. The owner says: the largest
unknown fraction acceptable, and whether a wrong pad or an unknown is the
worse outcome.

### 24. The 20-model list (PLAN-v2 question 1)
Recommendation: keep the session's list in `cell/catalogue.py` (iPhone 4, 6,
X, 11; Galaxy S II, S5, S8, S20; Nexus 5, Pixel, Pixel 3, Pixel 4a; Droid
RAZR, Moto G 2013, Moto G5 Plus, Moto G Power 2020; Lumia 920, HTC One M8,
LG G4, OnePlus 7T) until the real lots say which models actually turn up,
then replace the rarest with the commonest real ones. Evidence: the list
spans the size range the tools were measured on (59 to 76 mm wide, 7 to
12 mm thick) and four camera-layout eras per brand; the classifier learns
brand cues, not identity, so the exact models matter less than their
spread. If reversed: edit the catalogue, rerun `catalogue-v1.py` (3.5 s) and
the writer (3300 images per hour), retrain (7 min detector, 2 min
classifier). The owner says: approve, or name models to add or drop.

### 25. Sudo items (PLAN-v2 question 4)
Recommendation: run the udev rules install on camera day (one command,
docs/camera-day.md step 4); leave the governor and the PCIe link alone.
Evidence (results/area-9-machine.md): the governor reaches 5.15 GHz under
load, so performance mode would gain a few percent at most; Gen2 is the
owner's own stability cap after Gen3 gave Xid 32, and every result so far is
render-bound, not link-bound (1.5 GB/s copy, a sixth used by the camera
probe). The owner says: whether to try `TARGET_GEN=3` once with the new
driver and kernel, knowing the failure mode is a dead GPU until reboot.

### 26. Hardware dates and the base mark (PLAN-v2 question 5)
Recommendation: mark the base centre on camera day from the column
diagonals (docs/camera-day.md step 2); it costs nothing and lets the
table-frame calibration be checked against the hand-eye solve on arm day
(agreement within 2 mm expected). The owner says: the delivery dates for the
cameras, the frame and the arm, so the camera-day and arm-day protocols can
be rehearsed against the Docker controller the week before.

### 27. Who stands at the e-stop (PLAN-v2 question 6)
Recommendation: one named person, hand on the control-box button, doing
nothing else, for every run from the first SDK motion to the end of the
acceptance tests (docs/arm-day.md sections C to I). Evidence: the loop
clears controller errors by itself today; the policy switch in arm-day
section D turns that off for the real arm, and the first hour is for
watching (PLAN-v2 Area 6 risks). The owner says: the name.

### 28. Lighting construction (PLAN decision 7, decided optically, open mechanically)
The cover is decided (15). Updated 2026-12-21 for frame v4 (decision 31). The cover rests on the top ring and the camera
pipes at about 1.30 m (top ring axis 1.238 m, camera pipe axis 1.280 m; at 1.80 m on frame v3), above the cameras (lens
1.20 m, housing undersides at least 1.168 m), so the cameras look down from under it and it still blocks room light. The
four light bars sit on the lower ring at 0.67 m (1.109 m on v3), aimed up and slightly inward: the bar-to-cover spacing is
0.63 m against 0.69 m on v3, within 60 mm. The camera bodies hang 0.1 m under the cover and 0.5 m above the bars, so the bars'
light reaches the cover past them. Still open: its material and the bar brackets. Recommendation: a flat matte white sheet
(albedo about 0.9); brackets that point the bars up and slightly inward; no bar visible from the table. Evidence: light-v3
(flat at 1.80 m, table mean 183, std 9, no saturation) was run at the v3 heights; **the re-run of `light-v3.py` at the v4
heights is pending under issue #162 (GPU)**, so the uniformity and saturation at 1.30 m are unmeasured. Expect faint shadow
bands on the cover from the two camera pipes (frame v4 step 8); camera-day section 5 measures the real exposure. What to do
if the re-run or the real frames show saturation or banding is not decided. The owner says: sheet material and how it is
tensioned.

**Cover decided 2026-12-22 (owner, Phase 2 Q5):** rigid matte white panels (corrugated plastic or foam board) on the top ring and camera pipes, no tensioning (PLAN.md row "Frame cover"). Bar brackets still open.

### 29. Reject area (owner, 2026-12-19)
Decision: a seventh zone `reject`, a holding place for things that are not a
sortable phone: an object the loop gripped that is not a phone (the clutter
case: charger, box, case, coil) and a unit the after-lift check refuses as not
one phone (a stuck pair or stack). It is not the unknown pad, which stays for
phones whose brand could not be read, and nothing goes from reject to a brand
pad (the classifier and the six brands are untouched). Layout: azimuth 174 deg
at 0.65 m, 0.22 x 0.16 m, long side radial; 78 mm from the apple pad (the 60 mm
rule), 0.47 m from the station, corners at 0.76 m inside the 0.80 m tool-down
reach, wholly inside cam2's footprint (it straddles the 0 mm seam). Routing:
a refused unit goes there directly (one set-back first if the thickness
refusal is within 1 mm of the limit, which may be one thick phone read thick);
a gripped non-phone is lifted and carried there when the gripper reports a hold
and the after-lift check still sees it, else released and marked a stray, which
the clean-up tries once more before listing it for the operator; the clean-up
follows the same rules. Set-downs are flat at the zone centre on a growing 3 x 3
offset grid (9 objects, then the area is full and the rest is the operator's).
Accounting: placed + rejected + operator + unaccounted = N plus non-phone
objects. Evidence: results/area-11-edge-cases.md, "Reject area" (before and after
rows for clutter, stuck_pair, stuck_stack; recording scn-clutter-reject).
Reversal: remove the zone from `pad_layout()` (the loop falls back to release
in place and set-back then unknown pad); no other file depends on it.

### 30. Three pads per brand and the stack cap (owner, 2026-12-19)
Decision: three pads per brand, 18 brand pads plus the reject area, all under
cam2 and inside the 0.80 m tool-down reach; `SortSettings.max_stack` is 8 per
pad, so 24 per brand before the brand goes to the operator. Pads are named
`apple-1` to `apple-3` (`cell.geometry.brand_of_pad`); the loop fills a brand's
pads in order and moves on when the current one is at the cap; with all three
full the phone is listed for the operator ("pads full" caption and console
count). Layout: twelve pads on an outer arc at 0.70 m (two per brand), six on an
inner arc at 0.46 m (one per brand, the middle open for the station), 0.17 x
0.09 m, long side radial, at least 50 mm apart (61 mm measured), station
unchanged. The reject area moved to the west end of the outer arc. Evidence:
layout-v1.png and `RESULT pads` lines of layout-v1.py; results/area-11-edge-cases.md
"Reject area". Reversal: `pad_layout()` in cell/geometry.py is the only source;
`legacy_pad_layout()` keeps one pad per brand under the plain names. Cost of
three pads: the off-camera scenario's two spots moved to the middle (0.21, -0.21)
because the inner pads cover the old ones; the reject area is 55 mm, not 60 mm, from
its neighbour pad.

### 31. Frame v4: the whole frame lowered, columns 48-3/4 in (owner, 2026-12-21)
Decision: lower the whole camera pipe frame so that its top ring carries the camera pipes, chosen over adding camera rails
inside the v3 frame and over hanging the pipes from the top ring (docs/frame-build-v4-2026-12-21.md; issue #162). Columns
48-3/4 in (1.238 m; v3 66 in); top ring axis 1.238 m; camera pipes on the top ring, axis 1.280 m; D455 lens 1.20 m,
housing (124 x 26 x 29 mm) underside at least 46 in (1.168 m), design about 1.187 m; lower ring 24 in below the top ring at
0.627 m, the v3 braces unchanged; light bars 0.67 m; cover about 1.30 m; about 215 lb (v3 230 lb). The parts list is
unchanged; only the column cut changes (each 10 ft pipe leaves a 71-1/4 in offcut, three braces each). The owner revises the
v3 .docx from the frame doc. Evidence: the frame doc's cut list and clearance table, from the arm's link lengths (a sphere of
about 1.13 m about the shoulder, an upper bound that ignores joint limits; the sim's IK found 0.758 m at the v3 lower ring
where this gives 0.885 m). The readings: the lower ring at 0.627 m is at the edge of a tool-horizontal stretch (tip 1.10 m
against the rail's nearest surface 1.096 m), so the reduced-mode TCP boundary goes to +-1050 mm (ICD ARM-18) and the
loop never commands a tool-horizontal pose; the camera pipes (underside 1.259 m) and housings (1.187 m) are within reach of
tool-up poses, which the 1.12 m software ceiling refuses (-920, stop for the operator; issue #157); the top ring and
columns are clear. Not verified: `clearance-v1.py` and `light-v3.py` re-runs on the v4 geometry (GPU, issue #162); the
D455 clamp and the lens offset under the pipe (the 80 mm is the v3 D435 figure; camera day measures it); the sim geometry
(`COLUMN_HEIGHT`, `CAMERA_MIN_UNDERSIDE_Z`, `OVERHEAD_CAMERA_Z`) still has the v3 values on the tree until PR #156 or #162 lands.
Reversal: the columns are cut, so going back to a higher frame (the D455 at 1.64 m, or any camera height above the
clamp's reach) means new columns and new brace stock: the 71-1/4 in offcuts are the braces' stock (frame doc section 2),
so check before cutting. It would also give back what v4 trades away: the ceiling over the arm would again be a
belt-and-braces layer instead of a requirement, the lower ring would again be beyond a tool-horizontal stretch, so the ±1050 mm
tightening would no longer be forced by it, and the depth model would go from 3.5 mm to 6.2 mm. In software: the three geometry
constants, the tests that pin 1.64 m, 1.719 m or 0.56 px/mm, the cover height in `cell/build.py`, the Viam world-state
frame pipes, and a re-run of clearance-v1 and light-v3.

### 32. Bench day about 5 January 2027, and what the upstream process does (owner, 2026-12-21)
Decision: the bench day moves to about 5 January 2027, after the frame is built (it was half a day "next week" on
2026-12-19; PLAN.md's Bench day row still carries that wording and the D435 beside-the-D455 plan, to be updated). The
D455 pair was ordered 2026-12-21. The upstream process removes charger cables and powers phones off before a pile reaches
the cell (FMEA owner decision 7, issue #112), so the cell's handling is for stragglers only: a wrist-view cable check at
the hover that refuses the pick and lists the phone for the operator, and a lit-screen class in the brand training set.
No cabled scenario and no cased or cracked-screen stand-ins for now (cases and cracked glass stay with bench B, #13).
Evidence: frame v4 is a new cut list and build (decision 31), so the camera day cannot precede it; the owner's comment on
#112; docs/fmea-review-2026-12-20.md rows B9, B10, B19, which #112 says are to be marked with the decision first (not
started). Reversal: if the bench day runs before the D455 pair arrives, step 5b has no camera to measure and the
modelled depth noise stays a model (the D435s are out of the plan, so the old fallback of checking the range-squared half with
them no longer applies); if the upstream process does not strip cables or power phones off, the cell has no cable or
screen-on handling beyond the planned straggler checks, and cabled piles would have to become a scenario and a sorting
stage before the first run.
