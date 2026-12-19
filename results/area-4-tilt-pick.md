# Area 4: tilt-aware picking (branch area-4-tilt-pick, 2026-12-19)

Problem (PLAN.md row "Tilted phones at the pick"): the tool is always vertical (tool-down IK
only), the loop uses the measured tilt only to rank tilted phones last
(`Perception.FLAT_ENOUGH_DEG = 10`) and to lower the carry height (`held_sag_m`), and the
simulated cup seals at any tilt. In the high30 replay, pick 20 (iPhone 6 at 18 to 19.5 deg)
was taken straight down, carried tilted (low corner 22 mm under the centre) and landed 71 mm
off the pad. Owner, the same day: angle the tool toward the face for the grip, at least
partly; the 850's cup is small and stiff.

No file of area-4-force-setdown (cell/sorting.py, arm.py, arm_sim.py, arm_fake.py,
arm_real.py, tools.py, guarded.py, scenario-v1.py) is touched here. New: `cell/tilt_pick.py`,
`tests/test_tilt_pick.py`, `tilt-stats-v1.py`, `tilt-pick-v1.py`. The loop change is the
spec in step 4.

## Step 1: how much tilt matters in our scenes (tilt-stats-v1.py, tilt-stats-v1.log, no GPU)

Source: every `demo-record-*.log` and `scenario-*.log` in the repo root, under results/ and
under .claude/worktrees/*/: 502 files, 114 after dropping byte-identical copies. Only 14 carry
the per-try lines (`RESULT try N: ... tilt X deg`, `RESULT   wrist refine: ... tilt X deg`,
`RESULT   after lift: ... tilt X deg`): the demo-record logs and the one verbose scenario log.
The plain scenario logs print only the pick line and their JSON rows have no tilt, so they
cannot be binned. 391 tries, 230 carried (OK, failed at the pad, dropped).

Pick tilt = the wrist-refine tilt when the try refined at the hover, else the overhead tilt.
"Failed" = the loop's own `FAILED ... landed N mm off the zone centre` (the pad check);
"dropped" = `DROPPED in transit` (demo-record-drops20 injects drops, so its 4 drops are not
caused by tilt).

| Pick tilt | Tries | OK | Failed at pad | Dropped | Skipped | Other | Failed + dropped of carried | Off-centre mm (median / max) |
|---|---|---|---|---|---|---|---|---|
| 0-5 | 204 | 102 | 15 | 4 | 78 | 5 | 15.7 % (19/121) | 50 / 68 (16) |
| 5-10 | 90 | 55 | 6 | 0 | 29 | 0 | 9.8 % (6/61) | 60 / 71 (6) |
| 10-15 | 42 | 18 | 10 | 0 | 14 | 0 | 35.7 % (10/28) | 61 / 71 (9) |
| 15-20 | 16 | 6 | 2 | 2 | 6 | 0 | 40.0 % (4/10) | 71 / 89 (3) |
| 20-30 | 37 | 5 | 4 | 0 | 27 | 1 | 44.4 % (4/9) | 67 / 73 (4) |
| 30+ | 2 | 1 | 0 | 0 | 1 | 0 | 0/1 | - |

(Skipped tries never refined, so their tilt is the overhead's; the off-centre column also
counts OK picks that print "N mm off centre".) Binned by the simulator's held tilt after the
lift (truth of the phone on the cup), the picture is the same: 7.7 % failed + dropped at 5-10
deg, 28 % at 10-15, 44 % at 15-20, 40 % at 20-30.

Split by tilt (all logs): under 10 deg 25 of 182 carried picks failed or dropped (13.7 %), at
10 deg and over 18 of 48 (37.5 %); at 15 deg and over 8 of 20 (40 %). Picks at 10 deg and over
are 20.9 % of carried picks, at 15 and over 8.7 %. On the two high piles alone (high30 +
high40) the contrast is sharper: under 10 deg 4 of 34 failed (12 %), 10-15 deg 4 of 7 (57 %),
15 deg and over 6 of 13 (46 %). The scatter, heap, dump and edge-case scenes have no carried
pick at 15 deg or more; high30 has 7, high40 6, drops20 3, tight_stack 2, demo-v1 2.

So: tilt matters only on high piles, where one carried pick in five is at 10 deg or more and
those fail at the pad 3 to 4 times as often as flat ones (the 0-5 bin's 15.7 % is the base
rate of other causes: drops injected, the pad check on stacks). The failures are the
held-tilted kind (landed 61 to 89 mm off). And this is with a simulated cup that seals at
any tilt: on the real stiff cup the 10 deg+ picks would mostly not seal at all (step 2), so
today's loop would lose them at the grip instead of at the pad.

## Step 2: the real cup's tilt limit, and a seal-vs-tilt model

What we know about the cup: the tool is the xArm Vacuum Gripper with one DP-30 cup in the
centre port and four plugs (docs/cell-decisions.md section 14), -55 kPa rated, about 39 N
pull-off on a level face for a 30 mm cup (results/area-8-tools.md, step 4 table; SimArm's
40 N coaxial / 20 N shear placeholders equal a 30 mm cup at 57 kPa). The cup is 20 mm tall
(tools.VACUUM5 cup_height). The kit's documentation gives no tilt tolerance and does not say
whether DP cups are flat or bellows; the owner describes the 850's cup as small with little
flex. area-8's MuJoCo seal rule ("coaxial tilt under 40 deg") was a geometric placeholder, not
a cup property.

The one web source with a number: an engineering note on vacuum cup selection for angled
pickup gives "standard flat cups require parallel alignment within ±5°" and recommends
bellows (2.5 to 3.5 convolutions) or swivel fittings beyond that
(https://industrialmonitordirect.com/blogs/knowledgebase/vacuum-cup-selection-for-angled-robotic-part-pickup-in-molding;
a secondary source, not a cup datasheet).

Model (`cell/tilt_pick.py`, `seal_fraction`, `pull_off_n`, `seal_limit_deg`): a cup
approached at a residual angle r (between the cup axis and the face normal) has to close a
wedge gap of D tan r across its diameter D with lip travel alone.
- A (full seal): lip travel 2.5 mm on D = 30 mm gives A = atan(2.5/30) = **4.8 deg**
  (matches the ±5 deg rule for flat cups). Below A the cup seals as on a level face (40 N).
- B (no seal): lip travel 5.5 mm gives B = atan(5.5/30) = **10.4 deg**. At B and above no
  seal forms when the cup comes in at that angle.
- Between: pull-off F(r) = F0 cos^2(pi/2 (r - A)/(B - A)), F0 = 40 N: 35 N at 6 deg, 26 N at
  7, 20 N at 7.6, 15 N at 8, 6 N at 9, 0.5 N at 10. Smooth at both ends; the sealed share of
  the rim, not a fitted curve.
- Working limit: the carry loads the seal at 3.4 N (area-8, 5000 mm/s^2 transits); with a 3x
  margin (10 N) the residual must stay under **8.5 deg**; the phone's weight alone (2.2 N,
  228 g) is held up to 9.5 deg.

ASSUMED, to be measured on the real cup on arm day: both lip-travel figures (2.5 and 5.5 mm),
the cos^2 shape, and that the DP-30 is a flat single-lip cup. The measurement: press the cup
on a phone on a wedge at 0, 3, 6, 9, 12, 15 deg, read the gripper's vacuum feedback (it has
low/normal pressure IO) and pull with a spring scale; A is the last angle at full pull-off, B
the first with no seal. If the cup turns out to be a bellows, A and B move up (roughly 10 and
20 deg) and the same code takes the new numbers.

What it means: the loop's `FLAT_ENOUGH_DEG = 10` is past B for this cup: a phone at 6 to 10 deg
taken straight down is a weak or failed seal on the real arm. The loop's threshold for "tilt
the tool" should be A (5 deg), not 10.
