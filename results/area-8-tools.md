# Area 8: the suction tool and gripper

Results for PLAN-v2 Area 8. Step 4 (the MuJoCo second opinion) is below; steps 1, 2, 3 and 5
(the three UFACTORY end effectors) will be added here as they are done.

## Step 4: MuJoCo second opinion on the pile physics and the cup (mujoco-pile-v1.py, 2026-12-18)

CPU only, `~/env_mujoco` (MuJoCo 4.2.0), 90 s wall for the whole run, no Isaac Sim, no GPU lock.
Log: mujoco-pile-v1.log. Test: tests/test_mujoco_pile.py (one deterministic pile, the disc test,
one fast lift; skipped where mujoco does not import).

What was rebuilt: phone boxes with the 28 models' sizes and masses (116 to 228 g; the 20 catalogue
models and the eight stand-ins), dropped exactly as `cell.phones.random_pile` draws them (same
random calls in the same order: random xy over the patch, random yaw, face up or down, 3 cm up plus
12 mm per later phone), friction 0.5 (the PhysX default material the Isaac scenes use), settled
2 s at a 2 ms step with `noslip_iterations=3`. Three pile configurations: the loop's 0.36 m patch
with 6 to 12 phones (`cell.geometry.PILE_SIZE`, 300 piles), tool-v1's 0.60 m patch with 6 to 12
(300 piles) and phones-v2's 0.45 m patch with 16 phones (150 piles). The disc test is tool-v1's
counting unchanged (2 mm raster, erosion by the cup disc of the phone's exposed top face, "exposed"
= the top face minus the footprints of phones lying higher over it), so the landing rates are
comparable. The cup is a rigid 30 mm cylinder with the phone held by a weld whose constraint force
is read every step and compared with what a cup can hold; the seal condition at the press is
geometric (coaxial tilt under 40 deg, the disc on the face).

### Piles: MuJoCo against the Isaac-side figures

| Quantity | Isaac side (source) | MuJoCo, same configuration | Agree? |
|---|---|---|---|
| 20 mm cup lands, all phones | 99 % (tool-v1, 0.60 m, geometry only) | 100 % (0.60 m); 99 % (loop 0.36 m); 98 % (0.45 m x 16) | yes, within 1 pp |
| 30 mm cup lands, all phones | 97 % (tool-v1) | 98 % (0.60 m); 95 % (loop); 94 % (0.45 m x 16) | yes, 1 to 3 pp |
| 40 mm cup lands, all phones | 93 % (tool-v1) | 97 % (0.60 m); 91 % (loop); 88 % (0.45 m x 16) | yes at 0.60 m (4 pp) and on the loop's pile (2 pp); the dense 16-phone pile is 5 pp under |
| Any cup lands, phones with nothing on top | 100 % (tool-v1) | 100 % in every configuration and cup size, also restricted to the flat (< 10 deg) ones | yes |
| Lying over another phone (tool-v1's level > 0) | 52 % (tool-v1, 0.60 m) | 30 % at 0.60 m; 51 % on the loop's 0.36 m pile; 58 % at 0.45 m x 16 | no at 0.60 m, explained below; the loop's pile happens to match tool-v1's density |
| Resting on another phone (no table contact) | 6 of 16 = 38 % (phones-v2, one 0.45 m pile of 16) | 33 % (0.45 m x 16, 150 piles); 26 % on the loop's pile; 10 % at 0.60 m | yes: 4.5 pp apart against a one-pile sample of 16 (sampling error about 12 pp) |
| Tilt | up to 15 deg, median 4 (phones-v2) | median 3.4 deg, 90th pct 11.3, max 52 (0.45 m x 16); loop pile median 0.3, 90th pct 10.4, max 25 | yes on the median and the spread; the 52 deg maximum is one phone in 2400 standing against another, which one Isaac pile could not show |
| Flat enough for a vertical cup (< 10 deg) | not counted on the Isaac side | 89 % (loop), 98 % (0.60 m), 87 % (0.45 m x 16) | - |
| Centre heights | 4 to 28 mm (phones-v2) | 3 to 44 mm (0.45 m x 16); 3 to 43 mm (loop) | the maximum is a three-high stack, which 150 piles find and one did not |
| Settled after 2 s | "nothing flew or sank" (phones-v2) | 5 % of phones still creep more than 1 mm in the last half second on the two dense piles (0.4 % at 0.60 m); these are phones leaning on a neighbour sliding slowly on MuJoCo's soft friction, none flying or sinking | yes |

The one disagreement, the stacked fraction at 0.60 m (tool-v1 52 %, MuJoCo 30 %), is tool-v1's
model, not the physics: tool-v1 placed each phone one level up whenever its footprint overlapped an
earlier phone, so a phone that catches the edge of another counts as stacked and never slides off,
and it kept phone centres inside the patch less half a phone length (a 0.45 m square for the
centres, denser than random_pile's full 0.60 m). Under physics a phone landing on a neighbour's edge
slides down to the table and tilts, which is where the 10 deg tilts come from. The loop's 0.36 m
pile is dense enough that the overlap fraction (51 %) lands on tool-v1's 52 % anyway, so the
plan's "about half the phones lie on another phone" stands for the pile the sorter actually sees,
and tool-v1's landing rates are confirmed within 1 to 3 pp for the 20 and 30 mm cups. The
40 mm cup is the one whose rate depends on pile density (97 % loose, 88 % dense): the 30 mm cup
stays the recommendation.

### The cup capacity (step 2's table, first row)

| Cup | Vacuum | Pull-off | Shear (mu 0.5, unloaded) | Lip-peel torque | Off-centre reach before peel, 228 g phone |
|---|---|---|---|---|---|
| 30 mm (7.07 cm^2) | 60 kPa | 42.4 N (4.3 kg) | 21.2 N | 0.64 N.m | 284 mm (anywhere on the phone) |
| 30 mm | 80 kPa | 56.5 N (5.8 kg) | 28.3 N | 0.85 N.m | 379 mm |
| 20 mm (3.14 cm^2) | 60 kPa | 18.8 N | 9.4 N | 0.19 N.m | 84 mm |
| SimArm placeholders | - | 40 N | 20 N | - | - |

SimArm's 40 N coaxial and 20 N shear are what a 30 mm cup at about 57 kPa with a lip friction of 0.5
gives, so the placeholders are a real vacuum level, close to the xArm vacuum gripper's rated
-55 kPa (39 N per 30 mm cup). They stay as they are; the real figure to put in is the cup's actual
diameter once known.

### Lifts and transits at the loop's accelerations

336 lifts (28 models x up to 4 cup positions along the length, 0 to 65 mm off centre), each a
vertical lift to the 150 mm hover then a 0.5 m carry, both at the profile's speed and acceleration,
with the weld force checked every millisecond against the 60 kPa, 80 kPa and SimArm capacities.

| Profile | Peak pull | Peak shear | Lost (any capacity) |
|---|---|---|---|
| approach, 80 mm/s, 1000 mm/s^2 | 2.47 N | 0.23 N | 0 of 112 |
| transit, 250 mm/s, 2500 mm/s^2 | 2.81 N | 0.58 N | 0 of 112 |
| fast transit, 500 mm/s, 5000 mm/s^2 | 3.40 N | 1.16 N | 0 of 112 |

The commanded motions never come near the seal's limits (a 12x margin on pull, 17x on shear at
60 kPa). The cup's torque demand is nil with a rigid lip, since the weld carries the off-centre
moment, and the peel margin above says the lip can carry it anywhere on the phone.

How hard the cup has to shake to lose a phone (sinusoidal cup motion at 10 and 20 Hz, peak
acceleration swept): the heaviest phone (228 g) lets go at 100 m/s^2 laterally and 200 m/s^2
vertically with the 60 kPa or SimArm capacities (analytic 88 and 176), 150 / 300 at 80 kPa; the
lightest (116 g) at 200 laterally and 300 to 400 vertically. The Isaac ringing probe saw the cup
bounce by about 6 mm with the drives lagging 2.7 deg; a 6 mm bounce reaches 100 m/s^2 only at
20 Hz or above, so the flung phones in Isaac needed a drive oscillation that fast, which is what
underdamped PhysX drives with raised effort caps produce. The fix already in SimArm (damping at
0.02 of stiffness, settling a 60 deg step in 0.33 s) keeps commanded accelerations two orders of
magnitude below the seal's limit; on the real arm the shear limit of 20 N is the figure to compare
against the controller's actual jerk at the fastest settings.

### Hang (where sort-v3's "a few millimetres lower on the cup" comes from)

A rigid weld hangs nothing. With a compliant lip (bellows 1000 N/m axial, bending stiffness swept
because the real cup's is unknown) the phone sits 1.2 mm (116 g) to 2.3 mm (228 g) below the cup
tip on a centre pick, which is the few millimetres sort-v3 found and the hang-aware set-down now
measures. Off centre the far end sags with the lip's bending stiffness:

| Lip bending stiffness | 228 g phone, cup 33 mm off centre | 228 g, 65 mm off (as far as a 30 mm cup can go) | 116 g, 46 mm off |
|---|---|---|---|
| 0.5 N.m/rad | tilt 8.1 deg, far end 18.5 mm down | 15.8 deg, 42 mm | 5.9 deg, 12 mm |
| 1 N.m/rad | 4.1 deg, 10.5 mm | 8.2 deg, 23 mm | 3.0 deg, 6.7 mm |
| 2 N.m/rad | 2.1 deg, 6.4 mm | 4.2 deg, 13 mm | 1.5 deg, 4.0 mm |
| 5 N.m/rad | 0.8 deg, 3.9 mm | 1.7 deg, 6.6 mm | 0.6 deg, 2.3 mm |

The loop picks within a few millimetres of the face centre (perception centre error 2 to 3 mm), so
only the first column's first row matters there: a few millimetres of hang. The bending stiffness
is a one-minute measurement on the real cup when it arrives (hold a phone 50 mm off centre, read
the tilt) and goes into `SimArm` as the hang model.

### Set-down drops

The held phone released with its lowest point 4, 10 or 20 mm above the table (the loop's
clearance is 4 mm plus the measured hang), 28 phones each. Released level (centre pick) it lands
0.00 mm from the release point with no yaw change at every height. Released hanging at the tilt a
1 N.m/rad lip gives a far-off-centre pick (3 to 8 deg) it lands 0.9 mm away on average, 1.8 mm at
most, with 0.01 deg of yaw change. So the 1 to 3 mm set-down errors measured in sort-v3 and the
2 to 11 mm seen by the overhead camera are the arm's placement and the camera's locate error,
not the drop; a 4 mm clearance is safe for the drop itself.

### Verdict against the plan's tolerances

- Landing rate per cup size: the two engines agree within 5 percentage points (1 to 4 pp at
  tool-v1's own configuration; 20 and 30 mm cups within 3 pp on every pile). The plan's 97 % for
  the 30 mm cup stands (95 to 98 % by pile density).
- Stacked fraction: agrees within 10 percent where the Isaac number came from physics (phones-v2,
  38 % against 33 %) and on the loop's pile (51 % against tool-v1's 52 %); tool-v1's 52 % at its
  own 0.60 m patch is a geometric over-count (30 % under physics), explained above. The plan's
  "about half" is right for the pile the loop sorts.
- The drive ringing: a commanded 5000 mm/s^2 transit loads the seal at 3.4 N against a 40 N limit;
  only a shake of about 100 m/s^2 (a 6 mm oscillation at 20 Hz) breaks it, which is the ringing
  the damping fix removed. Nothing in the plan's speed numbers needs correcting.

Not modelled here, as in tool-v1: the seal on camera bumps, curved backs, cases and cracked glass;
how a pile changes as phones are removed; and the sorter's choice of pick point (the geometry
count asks only whether a landing spot exists).

## Step 5: the three UFACTORY end effectors in the sim (cell/tools.py, tool-v2.py, 2026-12-18)

The owner has bought all three (xArm Gripper G2, xArm Vacuum Gripper, BIO Gripper G2). Each has a
model in `cell/tools.py` built from the published figures, `SimArm` takes a `ToolSpec`, the sorting
loop grows a jaw path behind the spec, and `tool-v2.py` runs the sort-bench layouts with each.
Tests: tests/test_tools.py (20: the specs, the pad footprint and seal rule, the jaw width logic,
the jaw path on the fake arm); the suite is 328.

### The specs and where the figures come from

| Tool (`TOOLS` name) | Published (source) | Estimated here (not in the published text) | In the sim |
|---|---|---|---|
| `cup30` | SimArm's defaults: 30 mm cup on a 200 mm stalk, 40 N coaxial, 20 N shear (= 30 mm at 57 kPa, step 4) | the stalk and generator are a design, not a product | one surface gripper, as in every earlier run; unchanged |
| `vacuum5`: xArm Vacuum Gripper | 122.5 x 91.6 x 75 mm, 610 g (620 on the web page), max -55 kPa (the manual says 78 % vacuum), > 4 L/min, payload 5 kg, five cups, digital IO, low/normal pressure feedback; the kit ships DP-6, DP-15 and DP-30 cups (five each) and M5 plugs for unused ports (docs.accessories.ufactory.cc xArm_Vacuum_Gripper 4.Technical_Specifications, 1.Introduction; manual V1.6.1 sections 2.1.1 and 4) | cup layout: one in the middle, four at the corners of a 44 x 44 mm square (the drawings show the pattern, not the pitch; 44 mm is the smallest square whose corner cups clear a 30 mm centre cup); cup height 20 mm, so the TCP is 95 mm under the flange; the body a 92 x 92 x 75 mm box | five surface grippers at those offsets, each 38.9 N pull-off and 19.4 N shear (a 30 mm cup at 55 kPa, mu 0.5), a colliding pad body, and a seal rule: a cup holds only if its whole disc lies on the phone's top face |
| `vacuum5_dp15` (variant) | the same gripper with the kit's DP-15 cups | as above | 15 mm cups: 9.7 N pull-off, 4.9 N shear each |
| `fingers`: xArm Gripper G2 (AG1200) | stroke 84 +-1 mm, force 10 to 50 N, closing 15 to 225 mm/s, 820 g, payload 5 kg, replaceable fingers, position feedback, Modbus RTU; 0 to 840 pulses; length 175.9 mm closed, 165.2 mm at 85 mm open (docs.accessories.ufactory.cc xArm_Gripper_G2 6.Technical_Specifications, 1.Introduction) | fingertip pad 20 x 25 x 10 mm (drawings only); TCP 172 mm under the flange; pad friction 0.5 on glass; 3 mm side clearance when opening for a phone | two rigid pads on prismatic joints along the tool's x, drive stiffness 1e5 N/m capped at 50 N, 100 mm/s close; closes until the pads stall, reports the measured opening; holds by PhysX friction |
| `bio`: BIO Gripper G2 (AB1200) | stroke 80 mm, working range 71 to 150 mm with the default fingers, 4 to 83 mm with the fingers mounted reversed, max force 20 N (1 to 100 % programmable), 790 g with adapter, Modbus RTU; made for well plates and tubes, fingers described as flexible (docs.accessories.ufactory.cc Bio_Gripper_G2 6.technical_specifications, 1.introduction) | the reversed mounting (a phone is 59 to 76 mm wide; the default range cannot close on one); pads 30 x 40 x 8 mm, friction 0.6, compliance 4 mm (drive stiffness 5000 N/m: 20 N compresses it 4 mm), TCP 160 mm under the flange | the same jaw mechanism, 4 to 83 mm, capped at 20 N, 80 mm/s |

Two things the figures alone decide:

- Width against stroke. The catalogue runs 58.6 (iPhone 4) to 76.1 mm (LG G4). With a 5 mm
  clearance each side the three widest phones (LG G4 76.1, Moto G Power 75.8, iPhone 11 75.7) do
  not fit either jaw tool (84 and 83 mm strokes), so both specs open with 3 mm a side (the jaws
  centre the phone as they close). A cased phone (about 82 mm, tool-v1) does not fit at all.
- The five-cup pad on a phone (pure geometry, `cell.tools.cups_sealed_on_face` over the 20
  catalogue models, pad centred on the face): with DP-30 cups all five seal on 5 of 20 phones
  (the three widest plus two at 74 mm) and only the centre cup on the other 15, a mean of 2.0 cups;
  3 mm off centre no phone keeps all five (mean 2.6). With DP-15 cups all five seal on 19 of 20
  (mean 4.8; the iPhone 4 is 0.4 mm too narrow for its corner cups) and 3 mm off centre still 19
  of 20. The DP-30 corner cups reach 37 mm from the pad centre and a phone is at most 38 mm to its
  edge. So the pad as shipped is a one-cup tool on phones unless the DP-15 cups go on, which is
  why the variant is in the run.

### How the sim differs per tool (what the benchmark can and cannot show)

- Cups: the surface gripper attaches a cup to whatever lies within 20 mm along its axis (phone,
  neighbour or table), one joint per cup; `set_vacuum_gripper(True, wait=True)` returns once any
  cup holds, then the seal rule opens every cup whose disc is not wholly on the held phone's face
  (`seal_check`, on for the five-cup pads, off for `cup30` so its behaviour is the old one). A cup
  on the table or a neighbour is left to the loop, which already releases and retries lower.
  Lost cups show as fewer sealed at the release than at the grip. The pad body collides, so a
  neighbour standing higher than 20 mm above the target's face stops the descend.
- Jaws: the pads are rigid bodies on prismatic joints outside the articulation (the arm keeps six
  DOF and its Jacobian rows). The loop turns the jaws across the phone's width (the only yaw
  candidates), opens them to the width plus 3 mm a side, descends so the pads straddle the phone
  (TCP at the phone's bottom plus 1 mm, pads 25 and 40 mm tall against 7 to 12 mm phones), closes
  until the pads stall, and reads the width: above 20 mm something is held (a phone is 59 to 76
  mm, nothing is 0 or 4 mm, a phone edge-on would be 7 to 12 mm). The hold during the lift and the
  250 mm/s carry is PhysX friction at the capped drive force: 50 N and 22 N of capacity against a
  2 N phone (0.25 g more in the fast transit), so a slip in the sim would be a contact-solver
  artefact, not a friction margin; the margin itself is in `friction_capacity_n`. The BIO
  compliance is only the drive spring (4 mm at 20 N); the fingers do not bend sideways.
- What the sim cannot show for any of them: the seal on camera bumps, curved edges, cases and
  cracked glass; the real cup diameters' leak rate; the finger pads' real friction on glass; the
  gripper bodies' self-collision with the wrist camera (not modelled on either jaw tool).

### The benchmark (tool-v2.py, 3 layouts x 8 catalogue phones, seeds 100 to 102, HEADLESS=1)

sort-bench-v1's layouts: `random_pile` of 8 catalogue phones in the 0.36 m patch, ground-truth
perception and brand, the six brand pads, `SortSettings()` defaults (hover 150 mm, approach
80 mm/s, transit 250 mm/s and 60 deg/s in joint space through the controller's IK oracle), one
Isaac session per tool, 5 to 6 min wall each, all under the GPU lock. A pick counts as a success
when the loop's codes are all zero and perception finds the phone within 40 mm of the pad centre
afterwards. The condition is the target's state at the try: flat (on the table, tilt under 5 deg),
tilted (on the table, more), stacked (its lowest point more than 3 mm up: resting on another
phone). Logs tool-v2-<tool>.log, records tool-v2-<tool>.json, the table from `TOOL=table`.

| Tool | flat: ok / tried, cycle | tilted | stacked | all | what failed, and the tool's own numbers |
|---|---|---|---|---|---|
| cup30 (single 30 mm cup, 200 mm stalk) | 15 / 15 (100 %), 12.4 s | 2 / 2 (100 %), 11.8 s | 7 / 7 (100 %), 11.2 s | 24 / 24 (100 %), 12.0 s | nothing; 1 cup at the grip and at the release on every pick |
| vacuum5 (xArm Vacuum Gripper, DP-30 cups) | 15 / 15 (100 %), 12.2 s | 2 / 2 (100 %), 11.8 s | 7 / 7 (100 %), 10.9 s | 24 / 24 (100 %), 11.8 s | nothing failed, but 21 of 24 picks lost cups to overhang at the grip (78 cups opened by the seal rule): a mean of 1.8 cups sealed at the grip, 1.6 at the release; 2 picks lost one more cup in the carry and kept the phone. On phones under 74 mm wide this pad is its centre cup |
| vacuum5_dp15 (the same pad, DP-15 cups) | 9 / 9 (100 %), 12.6 s | 0 / 2 (0 %) | 4 / 10 (40 %), 10.5 s | 13 / 21 (62 %), 11.9 s | 8 picks (4 phones, each tried twice) came off during the lift from a stack or a tilt and landed 0.7 to 1.3 m away: all 5 cups sealed at the grip, 0 at the release; the per-cup limits (9.7 N pull-off, 4.9 N shear) are exceeded by the contact loads of lifting a phone out from under its neighbours, and once one cup lets go the rest cascade. 4.5 cups at the release on the picks that worked |
| fingers (xArm Gripper G2) | 15 / 15 (100 %), 13.0 s | 1 / 2 (50 %), 13.2 s | 8 / 8 (100 %), 12.1 s | 24 / 25 (96 %), 12.7 s | 1 phone (a face-down Lumia 920, 10.7 mm thick, tilted 6 deg on a stack) held at 70.7 mm and lost in the carry, landing 1.26 m away; 25 of 25 closes held a phone (mean opening 70.4 mm), no close on nothing, no blocked descend, no retry; the pads reach a TCP 5.5 mm over the table on average (the phone's bottom plus 1 mm) |
| bio (BIO Gripper G2, reversed fingers) | 15 / 15 (100 %), 13.5 s | 2 / 2 (100 %), 12.8 s | 7 / 7 (100 %), 12.2 s | 24 / 24 (100 %), 13.1 s | nothing; 24 of 24 closes held (mean 70.1 mm), no blocked descend, no retry; 80 mm/s close and the 4 mm spring cost 1.1 s a cycle over the cup |

Reading, against the failure modes the plan asked about:

- The pad overhanging a small or tilted phone and losing cups: measured, and it is the pad's
  everyday state, not a failure case. With the DP-30 cups 21 of 24 picks lost their four corner
  cups to overhang and the pad worked as a single centre cup (the same 100 % as cup30, because a
  30 mm cup at 39 N holds a 2 N phone with room to spare). With DP-15 cups all five seal, and
  then the pad fails where the single cup does not: 8 of 12 stacked-or-tilted picks let go in the
  lift. The DP-15 cups' limits (9.7 and 4.9 N) are a fifth of a DP-30's, and five redundant
  welds on one phone share the lift loads unevenly in PhysX, so the number is an upper bound on
  how bad small cups are, not a measured leak rate; on the real pad it says: do not fit the small
  cups for piles.
- Fingers fouling a neighbour: not seen on these piles (0 blocked descends in 49 jaw picks).
  tool-v1's 62 % counted phones whose sides were free of neighbours at the same level before any
  pick; the loop picks the uncovered, highest phone first, the pads are 10 mm thick with 3 mm of
  clearance, and a touching neighbour is pushed aside by the descend rather than blocking it (the
  tracker's error stays under the 5 mm guard). The real arm's collision detection would react to
  that push; the sim's arm does not. The physics also made every close find the phone (the jaws
  centre it), with no close shutting on nothing.
- Soft fingers slipping on a glossy back: not seen; the BIO's 22 N friction capacity against a
  2.5 N peak load (0.2 kg at 1.25 g) is what the sim holds, and PhysX friction does not model
  glass. The one jaw loss (the rigid fingers, a thick tilted phone off a stack) is the contact
  solver letting a pinched box go under the transit acceleration, a thing to retest on the arm,
  not a friction margin.
- The extra approach height fingers need: none upward, the other way: the pads go to the
  phone's bottom plus 1 mm (TCP 5.5 mm over the table on average, down to 1 mm on a flat phone)
  where the cup stops 2 mm above the top face; the jaw tools need the table clear under the
  phone's long edges and the 3 mm side clearance, which cases (82 mm) and the three widest phones
  (76 mm, 4 mm a side) squeeze.
- Cycle time: cup30 12.0 s, vacuum5 11.8 s (the 95 mm TCP shortens the wrist's travel a
  little), fingers 12.7 s, bio 13.1 s; the jaw tools pay for the close and open at 100 and 80 mm/s
  (0.7 and 1.1 s a cycle). sort-bench-v1 had 11.9 s with the cup on the same layouts.

### Recommendation

Default tool: a single 30 mm cup, and the cheapest way to have one is the xArm Vacuum Gripper
the owner has bought with one DP-30 cup in the centre port and the four M5 plugs in the others
(the kit ships both). That is `cup30`'s behaviour on a 95 mm TCP instead of the 200 mm stalk:
same 100 % on flat, tilted and stacked phones, the pump, the pressure feedback bit and the
IO control already driven by `set_vacuum_gripper` on the controller and the Viam module. The
five-cup fit adds nothing on phones (four cups overhang every model under 74 mm wide) and the
small cups lose phones in the lift. Keep the 92 mm body in mind in piles: it collided with
nothing in these runs, but it is 3 times the stalk's footprint.

When to switch: to the xArm Gripper G2 (`fingers`) when suction fails on the real lots, which
the sim cannot show: cased, curved or cracked backs. It matched the cup on these piles (24 of 25)
at 0.7 s more a cycle, with the conditions that the phone is under 78 mm wide (84 mm stroke less
3 mm a side, so no cases) and that its long edges are free of the table's seam or a neighbour's
body to 1 mm below its bottom. The BIO Gripper G2 (`bio`) only with the fingers mounted
reversed (its default 71 to 150 mm range cannot close on a phone); it matched the cup too and
is the gentlest (20 N), at 1.1 s more a cycle; a candidate for cracked screens where 50 N on the
edges is unwelcome. The cup is the tool for the loop; the fingers are the fallback the loop
already runs behind the same calls.

### Hand-over

Done: `cell/tools.py` (five specs with their sources and estimates, the pad seal rule, the jaw
width and height logic), `SimArm(tool=ToolSpec)` (one surface gripper per cup with the seal
check and a colliding pad body; jaws as rigid pads on prismatic joints outside the articulation,
close-until-stall, measured opening, `grip_events`), the jaw path in `cell/sorting.py` behind
`tool_of(arm)` (the cup path and every existing test unchanged), `tests/test_tools.py` (20; the
suite is 328), `tool-v2.py` with the table above (24/24, 24/24, 13/21, 24/25, 24/24 over 3 x 8
phones; cycles 12.0, 11.8, 11.9, 12.7, 13.1 s). Not done: the Viam side needs only a `tool`
attribute on `ViamArm` (its `set_gripper_position` and `get_gripper_position` already map to the
ufactory module's `move_gripper` and `get_gripper`, and the BIO gripper's own SDK calls,
`set_bio_gripper_*` in millimetres, are not in the `Arm` contract: on the real arm the pulse-to-mm
map in `ToolSpec.pulses_per_mm` is where that goes); the self-collision of the gripper bodies
with the wrist camera; and, as the plan says, the same table from the real arm on presorted lots
(Area 6), where the first things to measure are the real DP-30's leak on camera bumps and the
jaw tools on cased phones. Open in the sim: whether five redundant cup welds in PhysX overstate
the DP-15 losses (one phone, five joints), testable by welding once at the pad centre with the
summed limits; and the one flung finger pick, worth a run at the slow transit profile. The next
step starts in `tool-v2.py`: `TOOL=<name> HEADLESS=1 python tool-v2.py`, then `TOOL=table`.
