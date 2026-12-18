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
