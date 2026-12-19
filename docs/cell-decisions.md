# Cell decisions: what was decided, on what evidence, and what a reversal costs

Written 2026-12-18 from PLAN.md's two decision tables (2026-12-17 and
2026-12-18), its "Decisions needed" list and PLAN-v2's open questions. One
section per decision: the decision, the evidence with its results file, and
what changes if it is reversed. The open items at the end each carry a
recommendation and what the owner needs to say. Numbers come from the
simulation unless marked as vendor figures; hardware will revise them
(docs/camera-day.md, docs/arm-day.md).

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

### 4. Two D435 overhead on the camera pipes, one D405 on the wrist
Decision (2026-12-17). Evidence (cell-v2, results/phase-1-cell.md): at 1.64 m
each D435 covers 2.27 x 1.28 m at 0.56 px/mm, a phone 86 x 42 px; together
100 percent of the 0.85 m disc, 27 percent by both; one camera alone would
need 2.18 m of height. The D405 at 0.25 m: 2.70 px/mm, depth to 0.4 mm
(`cell/depth_noise.py`), which is what gives height and tilt at the hover
(results/area-3-perception.md: the overhead at 11 mm per pixel locates and
ranks only). Reversal: one overhead camera means a taller frame or half the
disc; no wrist camera means no millimetre height, no tilt, no covered check
and no brand view at the hover (the wrist view re-routed 5 of 9 phones from
unknown in sort-brand-v2); a fixed close camera cannot see into a pile.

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

### 20. D435 resolution and frame rate (PLAN decision 4)
Recommendation: 1280 x 720 colour and depth, depth aligned to colour, at
15 fps; 30 only if each camera has its own USB 3 controller. Evidence: the
sim renders 1280 x 720 and every pixel figure (86 x 42 px, 0.56 px/mm, the
detector's 1280 px input) assumes it; the loop takes snapshots, not streams
(one overhead frame per pick, 25 to 47 ms of detector time), so frame rate
buys nothing but bandwidth: 220 MB/s per camera at 30 fps. `align_color_depth`
true is what `cell/perception_vision.py` assumes. If reversed (848 x 480,
the D435's best depth mode): phones at 57 x 28 px, the detector retrained,
the classifier's overhead crops smaller still. The owner says: the mode, and
how many USB controllers the PC has free.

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
The cover is decided (15). Open: its height and material, and the bar
brackets. Recommendation: a flat matte white sheet (albedo about 0.9) on
the top ring at 1.80 m, above the cameras and the camera pipes (1.719 m), so
it also blocks room light; brackets that point the bars up and slightly
inward; no bar visible from the table. Evidence: light-v3 (flat at 1.80 m,
table mean 183, std 9, no saturation). The owner says: sheet material and
how it is tensioned.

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
three pads: the carries to an outer pad are 0.24 m longer than to the old 0.65 m
arc's pad at the inner arc's near end; the off-camera scenario's two spots moved
to the middle (0.21, -0.21) because the inner pads cover the old ones.
