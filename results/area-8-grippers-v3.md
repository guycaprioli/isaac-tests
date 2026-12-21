# Area 8: gripper evaluation v3: the jaw tools on the current loop and the dense scenes (issue #167)

Branch `issue-167-grippers-v3` (worktree `claude/issue-167-grippers-v3-fda386`), cut from `fix/wrist-cam-tilt` at 3912247.
Owner, 2026-12-21: start the gripper evaluation and the BIO gripper (with finger adjustment for phone widths), run tests
to get baselines. Everything here is simulation; the recommendation at the end is for the owner and changes no default.

## Step 1: what tool-v2 measured and what it could not (so v3 does not repeat it)

tool-v2.py (results/area-8-tools.md step 5, 2026-12-18) ran each tool on 3 loose `random_pile` layouts of 8 catalogue
phones (seeds 100 to 102), **ground-truth perception**, on the tree before #21 (surface-aligned pick), #71 (refusals), #72
(guarded arrival), #73 (three-state grip), #75 and #2 (capacity, reject area) and before the dense scenes. Measured:
cup30 24/24 at 12.0 s, vacuum5 24/24 at 11.8 s (a one-cup tool on 21 of 24 picks), vacuum5_dp15 13/21, fingers 24/25 at
12.7 s (one thick tilted phone off a stack lost in the carry), bio 24/24 at 13.1 s; 0 blocked descends and 0 closes on
nothing in 49 jaw picks; mean opening read 70.4 mm (fingers), 70.1 mm (bio).

What it said it could not show, and what v3 does about each:

| tool-v2 could not show | v3 |
|---|---|
| fingers fouling neighbours in dense piles | the six dense scenes; per pick the neighbours moved during the descent and after it, from the stage (PickWatch in scenario-v1.py) |
| the finger width logic on detected widths | detector perception (the scenario default): the overhead box and the wrist face, each logged against the truth width |
| where fingers cannot go | a pre-check from the wrist cloud (cell/jaw_check.py), refusals counted per scene |
| the gripper body against the wrist camera | not a collision model (still not modelled); the shading of the grasp region by the tool, by ray geometry (jaw-occlusion-v1.py) and in the runs (unseen pad slots) |
| soft fingers on glossy backs, real pad friction | still not: PhysX friction is not glass (FMEA F12, sim-only) |
| cases, cracked glass, curved edges | still not |

What v3 does not repeat: the loose 8-phone layouts and the five-cup pad study (settled in step 5).

## Step 2: FMEA rows first

docs/fmea-review-2026-12-20.md, committed alone before any loop code (53f3f9a): E10 finger descent fouls a neighbour,
E11 gripper body against the pile, E12 gripper body against the wrist camera or shading the pad slot, F10 opening too
narrow or too wide, F11 close on nothing or on two phones, F12 soft-finger slip (sim-only). Each with cause, effect,
detection and control in the map's columns; status `open #167`.

## Step 3: finger spacing per phone width (cell/tools.py)

### The opening per pick (xArm Gripper G2, and the BIO on its mount)

The jaws open to the pick width plus the side clearance each side. The pick width is the wrist face's width across its
long axis when the wrist saw the face and that width is a phone's (55 to 80 mm: the catalogue's 58.6 to 76.1 mm with
3.6 mm either side), else the overhead box's (`cell.tools.jaw_pick_width`; the source is logged per pick). The wrist
width is the 1st-to-99th percentile extent of the face points divided by 0.98 (those percentiles cover 98 % of a uniform
spread): a flat 70 mm phone read 68.5 mm raw and 69.9 mm corrected in the synthetic wrist scene, 58.6 / 75.0 / 76.1 mm
phones 58.5 / 74.9 / 76.1 mm (tests/test_perception_vision.py). Uncorrected, the 1.5 mm short read put the phone's own
edge inside the pad slot of the pre-check (found by the test, fixed before any run).

The side clearance stays 3 mm (`side_clearance_mm`, no default change). The error budget it has to cover, each term an
estimate (`cell.tools.CLEARANCE_TERMS_MM`):

| term (one sigma, mm) | value | where it comes from |
|---|---|---|
| half the wrist width error | 1.0 | D405 at about 0.25 m, the face sampled every 3 px (about 1.3 mm), one sample per edge |
| centre across the jaw axis | 1.5 | overhead within about 1 mm on an uncovered phone; the wrist a few mm under the tool's shadow |
| yaw error, 3 deg over a 10 to 15 mm pad half-width | 0.7 | |
| hand-eye calibration and TCP offset (real arm; sim 0) | 1.0 | UF850 repeatability is 0.02 mm; the calibration is the term |
| root-sum-square x 1.5 / linear sum | **3.27 / 4.2** | `clearance_budget_mm()` |

So 3 mm covers 1.4 sigma of the budget, not the worst case. The strokes decide the rest: the widest catalogue phone
(LG G4, 76.1 mm) leaves at most 3.95 mm a side in the G2's 84 mm and 3.45 mm in the BIO's 83 mm (reversed), so 4 mm a
side would not fit either (tests/test_tools.py). A real lot's width error: a skin or screen protector (+0.5 to 1 mm)
still fits with 0.9 mm (BIO) and 1.9 mm (G2) to spare on the widest model; a case (about +4 mm a side, 82 mm) does not
fit at all, as in tool-v2. What the runs measure against this: the wrist and overhead width errors against the truth
(table in step 5), and whether the 3 mm ever puts a pad on a face (the target pushed by the descent).

### The BIO Gripper G2 finger mount per lot

(The finger range arithmetic; the tool itself is not top-down capable in this cell as built: 5b'.)

A mounting serves a lot when it opens past the widest phone plus 2 x the clearance and closes past the narrowest by the
pads' compliance (4 mm: the squeeze that reaches the grip force). `cell.tools.bio_mount_for_lot`, `spec_with_mount`:

| lot | widths (mm) | mount | range (mm) | needs open / close (mm) | open margin | close margin | serves |
|---|---|---|---|---|---|---|---|
| the catalogue | 58.6 to 76.1 | reversed | 4 to 83 | 82.1 / 54.6 | **0.9** | 50.6 | yes (chosen) |
| the catalogue | 58.6 to 76.1 | default | 71 to 150 | 82.1 / 54.6 | 67.9 | **-16.4** | no |
| cased phones | 75 to 90 | default | 71 to 150 | 96.0 / 71.0 | 54.0 | 0.0 | yes |
| bare and cased mixed | 62 to 82 | either | | 88.0 / 58.0 | -5.0 (rev.) | -13.0 (def.) | no: split the lot at about 76 mm (reversed serves 8 to 77, default 75 to 144) |

The catalogue lot needs the fingers reversed; its 0.9 mm open margin is the tightest number in the tool set (a 76.1 mm
phone plus 3 mm a side in an 83 mm stroke). A lot of cased phones needs the default mounting. The xArm Gripper G2 has
one range (0 to 84 mm) and opens per pick; its fingers are replaceable but no offset finger is modelled.

## Step 4: where fingers cannot go (cell/jaw_check.py) and the body envelope

`jaw_access(cloud, centre, yaw, width, z_top, thickness, spec)`: each long edge needs a pad slot (along the edge the pad
width plus 5 mm either side of the grip, 30 mm for the G2 and 40 for the BIO; out from the edge from 1.5 mm to clearance +
pad thickness + 2 mm, 15 mm for the G2 and 13 for the BIO), empty above the grip bottom plus 2 mm (what the phone lies on
stays under the pad bottoms, which go to its bottom plus 1 mm). The gripper body (the sim's 70 x 45 mm palm, its lower
face the pad height plus 10 mm over the grip bottom; an estimate for both tools) must have nothing under it in its
footprint. Six points in a slot or the body refuse the jaw pick with the side, the gap and the height in the note;
fewer than 8 points in a slot at any height is "not seen", counted, and refused only with `SortSettings.jaw_unseen =
"refuse"` (default "allow"). A refusal skips the pick at the hover with no descent and holds the phone until the pile
changes, no miss (as a covered phone). The loop's hook is `DetectorLoop.jaw_access` on the wrist cloud of the hover look
(`WristDepthRefiner.last_cloud`: the sampled points from the table to 60 mm over the face; the tool hangs higher).
Tests: tests/test_jaw_check.py (12, synthetic clouds: lone phone, touching neighbour, neighbour clear of the slot, end to
end, stacked, leaning neighbour, standing phone under the body, the shaded slot, a width read 8 mm short, yaw, BIO's
narrower slot), tests/test_tools.py (the loop: a refusal skips before any jaw or descent move; precheck off or no cloud
goes ahead; the wrist width opens the jaws; an "extra" close is logged; the cup path never calls the hook).

### The tool shades the grasp region (FMEA E12): the geometry before the runs

jaw-occlusion-v1.py (logs/jaw-occlusion-v1.log), ray geometry at the 150 mm hover, the tool vertical, a 70 x 145 mm
face, the pads opened to 76 mm:

| tool | wrist camera on | face 10 mm up: face seen | across-axis span seen (mm) | pad slot seen, near / far | face 40 mm up: face seen | slots |
|---|---|---|---|---|---|---|
| fingers | tool x (the default, the jaw axis) | 33 % | -19 to 35 | 90 % / 0 % | 31 % | 70 % / 0 % |
| fingers | tool y (across the jaw axis) | 55 % | -35 to 35 | 82 % / 82 % | 51 % | 64 % / 64 % |
| bio | tool x | 28 % | -19 to 35 | 100 % / 0 % | 27 % | 100 % / 0 % |
| bio | tool y | 58 % | -35 to 35 | 91 % / 91 % | 52 % | 64 % / 64 % |

The default camera position (60 mm along the tool x) is on the jaw axis, and the loop turns the jaws across the phone:
the camera then looks down past the near pad and the palm, sees the face only from 19 mm short of the centre to the near
edge, and never sees the far pad slot. Predicted effect in the loop: the wrist width reads about 54 mm and falls back to
the overhead box, and the pre-check is blind on the far side (one unseen slot per pick). Across the jaw axis (tool y)
the whole width and both slots are in view. The runs below check the prediction (unseen slots and width sources per
pick). The real gripper bodies are not the sim's palm box; the CAD of the camera mount on each gripper decides it.

## Step 5: the runs

`scripts/grippers-v3.sh scene:seed:tool[:mount]`: scenario-v1.py with `TOOL=`, `HEADLESS=1`, `WALL_BUDGET_S=3300`, detector
perception (the scenario default), each run under the GPU lock and a 3500 s timeout, from a detached worktree at the
commit named per run so edits here never reach a queued run. Files `results/scenarios/<scene>@tool-<tool>[@camy]@v3-<seed>.json`,
logs `logs/scenario-<same>.log`, tables from `python grippers-v3-table.py`.

### 5a. high40 seed 100, first pass (snapshot 6c79943): the cup baseline and the jaw tools with the camera as built

| tool (camera) | placed / 40 | good picks / attempted | rejected | operator items | drops | cycle s | tilted | stacked | edge touching | wall min |
|---|---|---|---|---|---|---|---|---|---|---|
| cup30 (x) | 30 | 30 / 39 | 4 | 9 | 3 | 13.7 | 11/13 | 11/12 | 7/13 | 33.2 |
| fingers (x) | 1 | 0 / 2 | 0 | 40 | 2 | - | 0/0 | 0/0 | 0/2 | 6.2 |

(No phone in this mound scored flat: every try was stacked, tilted or touching a neighbour on a long edge.) cup30's 12
failed picks: 6 dropped in transit, 4 descent gate closed, 1 re-hover refused, 1 set back as not one phone (13.2 mm). The
earlier high40 seed 100 at a0b345c (an older tree) placed 36; the comparison here is between tools on one tree.

**The fingers run with the camera as built confirms FMEA E12.** Of 62 wrist looks, 54 read "phone moved" 16 to 54 mm
from the overhead's estimate (the wrist sees one half of the face, so its centre sits off the phone's), the loop re-hovered
over that wrong centre and the bounded second look (#75) abandoned the pick: 30 of 32 tries skipped at the hover, 2
descents. Every pre-check had one slot with 0 points (3 of 3 unseen), as the ray geometry said; the two wrist widths that
passed the 55-80 mm window were still 5.8 and 21.7 mm short (a shaded face can read phone-sized and wrong). The 2 descents
moved 7 neighbours over 5 mm, one close read "narrow" (42.8 mm against 69.9) and the phone fell in the carry, the other
closed on nothing first (13.8 mm), read ok on the lower retry and also fell. The run then stopped on a **sim bug**: after
the release opened the jaws, `SimArm.gripped_object()` still named the phone between the opened pads (the opening is over
the 20 mm hold threshold), so the #73 release check read HOLDING and stopped the run at the first set-down (clean-up pick
33). Fixed in 4016dbe (jaws hold only while their last command was a close); tool-v2 predates the #73 check. The bio run of
this pass was stopped in the queue before it started (same two problems).

### 5b. high40 seed 100, the camera across the jaw axis (snapshot 4016dbe)

| tool (camera) | placed / 40 | attempted (pile) | skipped at the hover | of them: second look abandoned / covered / jaw refused | wall min |
|---|---|---|---|---|---|
| fingers (y) | 0 | 0 | 55 | 29 / 14 / 12 | 9.6 |

With the D405 60 mm along the tool y (`WRIST_MOUNT=y`) the jaws turned across the phone put the camera over one *end* of
it, and the sim's palm box (70 x 45 mm from the flange to 10 mm over the pads: an estimate of a gripper body, drawn as a
solid block where a real gripper has two fingers with space between) hides the far end instead of the far edge: the
wrist centre still lands 16 to 49 mm off ("phone moved", "the split re-centred the pick") and the second look abandons.
jaw-occlusion-v1.py had said 51 to 55 % of the face in view for this mount; the runs agree with it, not with my reading
of it as a fix. The 12 pre-check refusals are real: on each, the same check on an ideal cloud from the stage (the truth
width, every phone's surface) also refuses, with the nearest blocker 1.5 to 1.8 mm off a long edge (a touching
neighbour): in this mound the pads have nowhere to go on those phones.

The bio run of this pass and the scenes were stopped in the queue (none had started): with this body model they would
measure the camera, not the gripper.

### 5b'. The shading against the real camera stand and the vendor gripper envelopes (jaw-occlusion-v2.py)

The sim's wrist camera (a point 60 mm along the tool x or y, at the flange) is not the real mount. The UFACTORY camera
stand (AD1100V1, docs/vendor/README.md on fix/wrist-cam-tilt, measured in #168) puts the D405's left imager 51.5 mm radial
from the flange axis, 9 mm lateral, about 26 mm below the stand plate, looking along the tool axis. The vendor STEP
envelopes: xArm Gripper G2 with fingers 130.9 x 181.3 x 75.0 mm, BIO Gripper G2 177.0 x 65.4 x 195.0 mm. Assumed (the
bounding boxes do not name their axes): the tool axis is the 181.3 and 195.0 mm side and the jaw axis the 130.9 and 177.0
mm side, so a camera 51.5 mm out fits only on the narrow side, 14.0 mm (G2) and 18.8 mm (BIO) outside the envelope face,
across the jaw axis: the real camera sits where the sim's `WRIST_MOUNT=y` does, but closer in and lower. #168 owns the
camera pose; nothing here changes it. Where the solid body ends inside the envelope (the fingers below it leave the space
between them open) is not in those figures, so each row is for the body solid to a given depth under its top face; the
full height is the upper bound. Ray geometry, tool vertical, 70 x 145 mm face, TCP at the 150 mm hover
(logs/jaw-occlusion-v2.log):

| tool | face height | body solid to (mm) | face seen | along the phone, mm (camera end +72) | centre seen | pad slots seen |
|---|---|---|---|---|---|---|
| G2 | 10 mm | 100 | 53 % | -3 to 72 | yes | 67 / 67 % |
| G2 | 10 mm | 120 | 44 % | 10 to 72 | no | 33 / 33 % |
| G2 | 10 mm | 140 | 39 % | 17 to 72 | no | 11 / 11 % |
| G2 | 10 mm | 181 (envelope) | 34 % | 25 to 72 | no | 0 / 0 % |
| G2 | 40 mm | 120 | 42 % | 12 to 72 | no | 22 / 22 % |
| G2 | 40 mm | 181 (envelope) | 31 % | 30 to 72 | no | 0 / 0 % |
| BIO | 10 mm | 100 | 68 % | -25 to 72 | yes | 100 / 100 % |
| BIO | 10 mm | 120 | 58 % | -10 to 72 | yes | 89 / 89 % |
| BIO | 10 mm | 140 | 49 % | 2 to 72 | no | 56 / 56 % |
| BIO | 10 mm | 195 (envelope) | 39 % | 17 to 72 | no | 0 / 0 % |
| BIO | 40 mm | 120 | 53 % | -3 to 72 | yes | 67 / 67 % |
| BIO | 40 mm | 195 (envelope) | 36 % | 22 to 72 | no | 0 / 0 % |

Against the sim's mount on the tool y (51 to 55 % of the face, the centre seen, slots 64 to 82 %, jaw-occlusion-v1.py),
which already failed in the loop (5b): **the G2 on the real stand is at least as badly shaded for any body ending 100 mm
or more under its top face** (31 to 53 % of the face, the centre hidden from 120 mm on, the pad slots 0 to 67 %). **The BIO
is better than the sim's mount if its solid body ends within about 120 mm** (58 to 68 % of the face, the centre and 67 to
100 % of the slots seen) and as bad or worse beyond about 140 mm. So the statement "the real camera sits closer in and
lower, so the shading is at least as bad" holds for the G2 on these figures and for the BIO only if its body runs deeper
than about 130 mm; the BIO's body profile from its STEP file settles it (not read here: no CAD reader on this machine's
venvs; `scripts/step-holes-v1.py` with cadquery could slice it). The hidden-body runs below are a stand-in for a camera the
body cannot shade, not a model of either real gripper.

**Update with the bodies measured from the vendor STEP files** (main session, 2026-12-21, renders in
`~/vendor-cad/ufactory/renders/`): the G2's tool axis is the file's y; its solid body is about 108 x 64 mm in section
(**64 mm across the jaw axis**, not the envelope's 75), flares to 131 mm along the jaw axis at its bottom, and **ends about
100 mm below the mounting face**; the fingers are 71 to 75 mm long, the fingertips 174 mm below the mounting face (the
spec's 172 mm TCP holds). With those (jaw-occlusion-v2.py, row "G2 measured body", logs/jaw-occlusion-v2.log):

| tool | face height | face seen | along the phone, mm (camera end +72) | centre seen | pad slots seen |
|---|---|---|---|---|---|
| G2 measured body, real stand | 10 mm | 66 % | -23 to 72 | yes | 100 / 100 % |
| G2 measured body, real stand | 40 mm | 61 % | -15 to 72 | yes | 100 / 100 % |

So the statement above ("the G2 at least as badly shaded as the sim's mount") is **wrong on the measured body**: the
narrower body puts the camera 19.5 mm outside its face, and the real stand sees more of the face (61 to 66 % against
51 to 55 %) and both pad slots (100 % against 64 to 82 %). It is still not the whole face: the far 50 to 57 mm of the
phone's length is hidden, so the wrist's centre (the midpoint of the visible extents) would land about 20 to 25 mm toward
the camera, over the 10 mm re-centre threshold: the same failure as 5b (re-hover over a wrong centre, then the second
look abandons) unless the refine stops re-centring on a face clipped at one end (a loop change; #172, the shared scene
model, is the place for it). The fingers below the body do not shade the slots (the rays reach the slot below the
fingertips). Not run in the sim with this geometry: the sim's palm box would have to be replaced by the measured body
(#168 owns the tool models in the sim).

**G2 envelope as verified by the #168 session** (issue #168 comment 7916587176; depths from the contact ring, 2 mm more
than the figures above): the solid body ends at 104 mm, the linkage and finger bases run 104 to 136 mm, the fingers alone
from 136 mm; the fingertip depth follows the manual's L = 121.606 + sqrt(55^2 - (0.5 d_open - 8.997)^2) mm: 170.1, 168.6 and
167.0 mm at 70, 75 and 80 mm openings. Two consequences for the sim and the loop, not changed in this issue's runs:
the sim's fixed 172 mm TCP is 2 to 5 mm long at phone openings, so on the real arm the pads would stop that much higher
than the loop intends (the loop needs the opening-dependent TCP from the formula before a real G2 pick); and at a phone
opening the linkage elbows swing out to about 150 to 170 mm along the jaw axis 36 to 68 mm above the fingertips, wider
than the pre-check's 70 mm palm box, so the G2 pre-check here under-counts body refusals beside tall neighbours.

**The BIO Gripper G2 is not the tool the sim models** (main session, from its STEP file and the manual's installation
figure, `crop-mount.png`; the CAD front view `bio-views.png` agrees): the arm mounts on the body's broad 177 x 90 mm face
through a 73 mm adapter plate, the body is about 65 mm thick along the tool axis, and the fingers leave the body's long
narrow edge and run **perpendicular to the tool axis**: the pads sit about 60 mm below the flange face and about 150 mm
sideways from the tool axis (the front view puts the pad centres about 143 mm from the adapter's centre), closing along
the body's 177 mm length. Two ways to pick top-down with it:

| approach | what happens | wrist camera (stand on the flange, looking along the tool axis) | pick from a pile? |
|---|---|---|---|
| tool axis vertical (as every pick in the loop) | the fingers are horizontal: the pads grip the phone's long sides (owner, 2026-12-21: it picks parallel to the table, the grips along the sides) and the body lies **beyond the phone's end**, its underside 15 mm above the pad bottoms, i.e. about 8 mm above an 8 mm phone's top | the stand fits only behind the body (the body fills the space toward the fingers), 195 mm from the grip | **yes, for a phone with nothing taller than itself beyond the end the body takes** (corrected; my first reading put the body beside the phone at table height) |
| wrist turned 90 deg (the last link horizontal over the pile) | the fingers point down, a top-down jaw grasp; the body's lower edge about 55 mm above the pad tops (more clearance than the G2's) | looks sideways along the horizontal tool axis: the hover look, the cover check, the jaw pre-check and the held-phone measurement are all gone unless a second camera looks down from the body | **only with a second, downward camera and a TCP off the flange axis** (about 150 mm sideways, rotated 90 deg), which the loop's coaxial tool model (`tool_length` along the axis) and the sim's IK oracle do not express |

**Corrected verdict (owner, 2026-12-21):** with the tool pointing down the BIO picks parallel to the table, pads along
the phone's long sides, and the body over the far side of one end, 8 mm above the phone's top: a top-down pick from a
pile is geometrically possible. My first verdict ("unsuitable") had the body beside the phone at table height; that was
wrong. Modelled as built in `cell.tools.BIO_L` (`bio_l`, from the #168 session's verified STEP numbers, results/area-3-tool-stack.md
section 7: TCP 135.5 mm off the tool axis and 59.5 mm under the adapter plate, pads 44 x 19 x 13 mm, finger bars from 9 mm
over the pad bottoms back to a 165 mm colliding body whose underside is 14 mm over them), with the pre-check placing the body and the
bars in the tool frame from the pick yaw. Its wrist camera: the stand fits only behind the body (which reaches 59 mm toward the fingers), 187 mm from the grip
(`WRIST_MOUNT=standback`); the stand-in is a camera on a bracket over the pads (`WRIST_MOUNT=pad`), where nothing of the
tool hangs over the phone. Runs queued after the cup and G2 scenes (step 5d). Still not modelled: which end the body
goes to is the first yaw candidate (a grasp planner, #68, would try the other end when one is blocked). Every BIO row in this file (5a, 5c, the tables of
steps 3 and 4, and the mount table) is **as modelled (coaxial jaws on the tool axis), not the real geometry**; the BIO
mount arithmetic (reversed 4 to 83 mm for the catalogue lot) still holds for the finger range, but not for the tool.
The remaining lock time goes to the cup against the G2 over the five scenes.

### Decision for the remaining runs (mine, written down here)

The jaw tools run as a **bound**: the camera across the jaw axis and the palm box hidden from the renderer
(`WRIST_MOUNT=y TOOL_BODY=hidden`; the pads stay visible and collide as before; the palm never collided). That stands for
a wrist camera mounted where the gripper body cannot shade the face (below the body, or on a bracket beside the fingers):
jaw-occlusion-v1.py gives 100 % of the face and both pad slots for it. The cup keeps the camera as built. Neither switch
is a default (`G.WRIST_CAMERA_OFFSET`, SimArm's palm and every default are unchanged); the files carry `@camy@bodyhidden`.
What the bound hides is itself a finding for the owner: with the D405 on the flange 60 mm off-axis, neither UFACTORY jaw
tool can use the wrist view the loop is built on (E12), whichever side of the jaw axis it sits.

### 5c. high40 seed 100, the jaw tools as the bound (camera across the axis, body hidden; snapshot 7e571b6)

(The bio row is as modelled, coaxial jaws on the tool axis: not the real BIO's geometry; see 5b'.)

| tool | placed / 40 | good picks / attempted (pile) | operator items | drops | cycle s | tilted | stacked | edge touching | wall min |
|---|---|---|---|---|---|---|---|---|---|
| cup30 (as built, 5a) | 30 | 30 / 39 | 9 | 3 | 13.7 | 11/13 | 11/12 | 7/13 | 33.2 |
| fingers (bound) | 1 | 0 / 5 | 36 | 3 | - | 0/3 | 0/1 | 0/1 | 21.5 |
| bio (bound) | 4 | 1 / 26 | 41 | 23 | 10.6 | 0/17 | 1/4 | 0/5 | 44.4 |

| tool | tries | pre-check refusals | covered skips | wrist width err (mm) | overhead width err (mm) | close reads | descents that moved a neighbour (phones) |
|---|---|---|---|---|---|---|---|
| fingers (bound) | 40 | 15 (38 %), all "edge" | 23 | -2.1 +- 5.6 (n 20) | +2.8 +- 2.3 (n 20) | 12 closes: 6 on nothing | 3 (11) |
| bio (bound) | 86 | 28 (33 %), all "edge" | 39 | -0.7 +- 1.9 (n 54) | +4.5 +- 4.5 (n 54) | 32 closes: 13 ok, 8 extra, 3 narrow, 5 on nothing | 4 (30) |

(The placed counts include clean-up picks of phones that fell; good picks / attempted counts the pile only.)

Reading:
- **With the view unshaded the jaw tools still do not work on a 40-phone mound.** A third of the tries are refused
  because a neighbour lies within 1.5 to 2 mm of a long edge (the truth check agrees on the ones compared in 5b), a
  third are covered, and most of what is attempted fails.
- **The BIO's grip lets go as it lifts a phone out of the mound:** 22 of its 23 drops are "after lift", 16 of them on
  tilted phones. Its 20 N (22 N friction capacity at the assumed pad friction) against a phone that neighbours rest on
  or wedge is the sim's version of F12; on the loose 8-phone piles of tool-v2 it held 24 of 24.
- **The close read predicts the drops:** all 8 "extra" reads (wider than the width opened for plus 8 mm: a second phone
  or a corner grip) and all 3 "narrow" reads ended in a drop. FMEA F11's proposed action (release and refuse on
  "extra") would have saved 8 carries; it stays logged-only until the owner decides.
- **The wrist width is the right source once the face is in view:** -0.7 +- 1.9 mm against the truth on 54 BIO picks
  (fingers -2.1 +- 5.6 on 20), the overhead box +4.5 +- 4.5 mm and +2.8 +- 2.3 mm. The 3 mm side clearance covers the
  wrist's spread; it would not cover the overhead's.
- One fingers pick ended with the phone still in the jaws after a confirmed release (FMEA J12).

### 5d. Cup against G2 over the five scenes, seed 100 (snapshot 7e571b6; the G2 as the bound: camera across the axis, body hidden)

`python grippers-v3-table.py` on results/scenarios/<scene>@tool-{cup30,fingers@camy@bodyhidden}@v3-100.json; logs
logs/scenario-<same>.log. Placed counts are by truth (pads at the end); good picks / attempted count the pile only.

| scene (phones) | cup30 placed | cup30 good / attempted | cup30 cycle s | G2 placed | G2 good / attempted | G2 refusals / tries | G2 closes on nothing / closes | G2 drops |
|---|---|---|---|---|---|---|---|---|
| high40 (40) | 30 | 30 / 39 | 13.7 | 1 | 0 / 5 | 15 / 40 (38 %) | 6 / 12 | 2 |
| heap_covered (20) | 18 | 18 / 21 | 14.2 | 3 | 2 / 6 | 20 / 41 (49 %) | 6 / 10 | 1 |
| tight_stack (12) | 8 | 8 / 8 | 13.4 | 1 | 0 / 9 | 6 / 29 (21 %) | 16 / 21 | 3 |
| stuck_pair (8, two welded pairs) | 4 (+2 pairs to reject) | 6 / 6 | 12.6 | 1 | 0 / 2 | 6 / 8 (75 %) | 2 / 4 | 1 |
| clutter (10 + 5 objects) | 8 | 8 / 9 | 13.4 | 3 | 1 / 9 | 5 / 26 (19 %) | 17 / 26 | 0 |
| on_edge (12) | 10 | 8 / 10 | 13.8 | 4 | 1 / 12 | 7 / 30 (23 %) | 17 / 28 | 5 |

Every G2 refusal is "edge" (a neighbour in a pad slot); 0 "body" and 0 "unseen" with the stand-in camera. The G2's width
read is right (wrist width against the truth -1.1 to +0.3 mm mean, sd 1.1 to 6.5 mm over 8 to 26 picks per scene; the
overhead box +2.1 to +6.1 mm), and its descents moved a neighbour on 0 to 3 picks per scene.

**New failure, not diagnosed: the G2 closes on nothing.** More than half of its closes in tight_stack (16 of 21), clutter
(17 of 26) and on_edge (17 of 28) shut to under 20 mm. By condition they are tilted targets (clutter 8 of 8, heap_covered
4 of 4, high40 4 of 5, tight_stack 4 of 5) and stacked ones (on_edge 9 of 10, tight_stack 10 of 12); flat targets on the
table close on something. Hypothesis from the geometry, not checked frame by frame: the jaw path comes down vertical (the
#21 tilt alignment is off for jaw tools) to the phone's bottom plus 1 mm measured at its centre, so on a phone tilted
across its width the low long edge sits under the pads (6 mm low at 10 deg on a 70 mm phone) and the pads close over it;
on a stack the first pad to touch pushes the top phone across the slippery phone under it before the second pad meets it.
Either way it is a jaw path problem (grip height per edge, tilt-aligned jaws, a slower close), not a gripper limit, and it
belongs to the grasp planner (#68) and a FMEA row (F11 covers the detection, not the cause).

Reading against decision 14: across the six scenes the cup placed 78 of 102 phones and the G2 stand-in 13; the G2 is not a
pile tool on the current loop. Its uses stay where decision 14 put it (a phone suction cannot hold, picked alone), and it
needs a grasp planner (#68: grip height per edge, tilt-aligned jaws, the other yaw), the opening-dependent TCP and a wrist
view its body does not shade before it is one.

### 5e. The BIO Gripper G2 as built (`bio_l`), seed 100 (snapshot 3dfdeb5)

The tool-frame check at the start of each run: TCP minus flange (32, -135, -50) mm at SDK yaw -0.2 with the arm in its
start pose; cell.jaw_check expects -135 along y, which agrees (the 148 mm length matches the spec's off-axis TCP; x and z
differ by the start pose's tool tilt).

| scene (phones) | camera | placed | pile picks attempted | pre-check refusals / tries | of the skips: refused / covered / second look / not seen | wall min |
|---|---|---|---|---|---|---|
| high40 (40) | over the pads | 1 | 0 | 13 / 28 (46 %) | 25 / 23 / 4 / 2 | 11.7 |
| high40 (40) | **the real stand, behind the body** | **0** | 0 | 0 / 27 | 0 / 0 / 0 / **58** | 16.4 |
| heap_covered (20) | over the pads | 1 | 0 | 9 / 12 (75 %) | 14 / 9 / 6 / 0 | 4.8 |
| tight_stack (12) | over the pads | 0 | 0 | 1 / 8 (12 %) | 2 / 14 / 5 / 0 | 3.4 |
| stuck_pair (8) | over the pads | 0 | 2 | 8 / 10 (80 %) | 15 / 0 / 0 / 0 | 2.9 |
| clutter (10) | over the pads | 1 | 0 | 5 / 10 (50 %) | 10 / 10 / 3 / 0 | 3.8 |
| on_edge (12) | over the pads | 1 | 0 | 5 / 10 (50 %) | 10 / 8 / 1 / 2 | 3.7 |

(A pick refused on both visits counts once per visit in the skip column, once per try in the refusal column.)

- **With the camera on the real stand the BIO sees nothing to pick:** on the real BIO the stand can only sit behind the
  body, 187 mm from the grip, and at the hover the phone it is to pick projects outside the D405's image (the first
  estimate at pixel row 1491); all 58 hovers end "no detection". The real BIO needs its own camera mount before the
  wrist view the loop depends on can work.
- **With a camera over the pads it is refused or covered almost every time:** every refusal is "edge" (a neighbour within
  the BIO's 18 mm pad slot: 13 mm pads plus 3 mm clearance plus 2 mm), never "body" (the body over the phone's end clears
  everything in these scenes, as the owner said it would). The four phones placed over the five scenes and high40 were
  all clean-up picks of phones lying loose after the pile was given up.
- The BIO's wrist width, with the camera over the pads, read -6.7 to +1.6 mm mean against the truth (the overhead box
  +1.5 to +6.9 mm); high40's -6.7 +- 9.8 mm comes from faces split from touching neighbours.

## Step 6: the tool x scene table, the counts, and the recommendation

### Tool x scene, seed 100, detector perception (placed by truth / phones)

| scene (phones) | cup30 (camera as built) | G2, stand-in view (camera across, body hidden) | BIO as built (camera over the pads) | BIO coaxial, as modelled before 5b' (stand-in view) |
|---|---|---|---|---|
| high40 (40) | 30 | 1 | 1 | 4 |
| heap_covered (20) | 18 | 3 | 1 | - |
| tight_stack (12) | 8 | 1 | 0 | - |
| stuck_pair (8) | 4 + both pairs to reject | 1 | 0 | - |
| clutter (10 + 5 objects) | 8 | 3 | 1 | - |
| on_edge (12) | 10 | 4 | 1 | - |
| **all (102)** | **78** | **13** | **4** | - |

Cycle of the cup's good picks 12.6 to 14.2 s per scene. One run per cell: #158 measured a spread of about 15 good picks
between repeats of one seed on identical code (results/area-11-regression-158.md), so differences of a few phones are not
findings; differences of 13 against 78 are.

### Refusal rates (the jaw pre-check, tries refused for a neighbour in a pad slot)

| scene | G2 | BIO as built |
|---|---|---|
| high40 | 38 % (15 / 40) | 46 % (13 / 28) |
| heap_covered | 49 % (20 / 41) | 75 % (9 / 12) |
| tight_stack | 21 % (6 / 29) | 12 % (1 / 8) |
| stuck_pair | 75 % (6 / 8) | 80 % (8 / 10) |
| clutter | 19 % (5 / 26) | 50 % (5 / 10) |
| on_edge | 23 % (7 / 30) | 50 % (5 / 10) |

All refusals are for a neighbour within the pad slot (1.5 to 2 mm off a long edge on the ones checked against an ideal
cloud from the stage, which agreed); none for the gripper body; none for an unseen slot once the view is unshaded.

### Carry losses and fouling

| | cup30 | G2 (stand-in) | BIO coaxial (5c) | BIO as built |
|---|---|---|---|---|
| drops in the carry, six scenes | 3 (high40), 2 (heap_covered), 2 (on_edge), 1 (clutter) | 2, 1, 3, 1, 0, 5 | 23 on high40 (22 on the lift) | 0 (nothing carried from the pile) |
| descents that moved a neighbour over 5 mm | 0 in every scene | 0 to 3 per scene (11 phones on high40) | 4 (30 phones) on high40 | 0 |
| closes on nothing | - | 6 / 12, 6 / 10, 16 / 21, 2 / 4, 17 / 26, 17 / 28 | 5 / 32 | 0 / 5 |

### The finger spacing (step 3, summarised)

Open to the wrist face width (inside 55 to 80 mm) plus 3 mm a side: the measured wrist width error with an unshaded view
was -2.6 to +1.6 mm mean (sd 1.0 to 6.5) over 4 to 54 picks per run (one exception: the BIO on high40, -6.7 +- 9.8 mm on
faces split from touching neighbours), the overhead box +1.5 to +6.9 mm; 3 mm covers the
wrist's spread and would not cover the overhead's. The BIO needs its reversed mounting (4 to 83 mm) for the catalogue lot
with 0.9 mm to spare on the widest phone; cased lots need the default mounting; mixed lots must be split.

### What the sim still cannot show

- Pad friction on glass and on rounded edges, soft-finger bending (F12): PhysX friction is not glass; the BIO's drops on
  the lift (coaxial model) are the sim's version, not a measurement.
- The real gripper bodies against the wrist camera and the stand (collision): the shading is ray geometry with the vendor
  envelopes and the measured G2 body; the real BIO's camera position needs a mount design.
- The G2's opening-dependent TCP (167 to 170 mm at phone widths, the sim's 172 fixed) and its linkage swinging to 150 to
  170 mm across: not in the sim's G2.
- Cases, cracked glass, curved edges; real lots' width spread beyond the catalogue.
- The closes on nothing (5d) are not diagnosed frame by frame.

### Recommendation against decision 14 (for the owner; nothing here changes a default)

**Keep decision 14: suction is the tool.** On six scenes the cup placed 78 of 102 phones; neither jaw tool is a pile tool
on this loop (G2 13 of 102 with an idealised view, the real BIO 4 of 102 with an idealised view and 0 of 40 with the real
camera stand).

**Change the fallback conditions in decision 14's reversal clause:**
1. The G2 fallback is for **a single phone the cup cannot hold, lying alone** (no neighbour within 15 mm of either long
   edge), not "cases and cracked backs under 78 mm with free long edges" in general: in piles a third to three quarters of
   jaw tries have a neighbour in a pad slot.
2. Before the G2 is that fallback on the real arm it needs: the opening-dependent TCP from the manual's formula; a grip
   height per long edge and tilt-aligned jaws, or a refusal on tilted and stacked targets (the closes on nothing); and a
   wrist view its body does not shade, or the loop not re-centring on a face clipped at one end (the real stand sees 61
   to 66 % of the face with the measured body, the far end hidden, about 20 to 25 mm of centre error).
3. **Drop the BIO Gripper G2 for cracked screens in this cell as built:** it is an L-shaped side tool whose pads need an
   18 mm slot each side, and on the UFACTORY stand its wrist camera cannot see the phone it is picking. If gentle
   gripping matters, revisit with a camera mounted on the BIO body over the pads and a lot of loose phones, not a pile.
4. Decide the fallback rule itself under #177 (a set-aside area for phones suction cannot take, or the operator); the
   grasp planner (#68) is the place for the jaw path's choices (the other yaw for the BIO's body, an off-centre grip
   point, the tilt).

## Hand-over

**Done**: FMEA rows E10 to E12, F10 to F12 and J12 before the loop code; finger spacing per phone width (`cell.tools`:
clearance budget, `jaw_pick_width` from the wrist face, `jaw_width_check`, `bio_mount_for_lot`, `spec_with_mount`); the
jaw pre-check from the wrist cloud (`cell/jaw_check.py`, the loop hook, refusal holds without a miss); the real BIO as
built (`BIO_L`: off-axis TCP, body and finger bars, on the tool stack); scenario-v1 `TOOL`, `WRIST_MOUNT`, `TOOL_BODY`
and the per-pick truth (condition, fouling, closes, width); the SimArm jaw hold read fixed (it read HOLDING after every
release); runs: high40 for the cup, the G2 (three camera variants) and the BIO (coaxial, as built with two cameras), and
the five dense scenes for the cup, the G2 stand-in and the BIO as built, seed 100 (37 runs, logs and JSON under
logs/ and results/scenarios/ with the @tool-<name>[@cam<m>][@bodyhidden]@v3 tags); the tables above.
**Numbers**: cup 78 of 102 placed over six scenes, G2 (idealised view) 13, BIO as built (idealised view) 4 and 0 of 40
with the real stand; jaw refusals 12 to 80 % per scene, all for a neighbour in a pad slot.
**Not done**: seeds 101 and 102 (one run per cell; the #158 spread of about 15 picks per repeat is larger than the small
differences); the closes on nothing not diagnosed; the G2's opening-dependent TCP and linkage width not in the sim; the
"extra" close read acts on nothing (logged only, owner decision).
**Next step starts in**: #68 (grasp planner: grip height per edge, tilt, the other yaw, off-centre grip points, on the
scene model #172), #177 (the fallback rule), and a BIO camera mount if the owner keeps the BIO in view. Rerun with
`RUN_FROM=<snapshot> scripts/grippers-v3.sh scene:seed:tool[:mount[:body]]`, tables with `python grippers-v3-table.py`.

