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

## Step 3: can the 850 put the cup along the face normal in the pile? (tilt-pick-v1.py, tilt-pick-v1.log, tilt-pick-v1.json; tilt-wrist-v1.py, tilt-wrist-v1.log)

`cell/tilt_pick.py` gives the pose: `tool_rpy_for_normal(tilt, tilt_dir, yaw)` is the vertical
tool (roll 180, pitch 0, yaw) tipped by the smallest rotation that takes straight down onto
the inward face normal, in the SDK roll/pitch/yaw that `arm.set_position` takes;
`tilted_pick(x, y, z_top, tilt, tilt_dir, yaw, standoff, max_tool_tilt_deg)` adds the contact
point (TCP on the face centre), the approach point `standoff` back along the tool axis, and
the partial case: the tool tipped min(tilt, cap), residual = tilt - tool tilt. 36 tests
(`tests/test_tilt_pick.py`): the tool axis lies along -normal to 1e-6 deg at 0 to 45 deg in
five directions, tilt 0 is the vertical pose, the approach point is 50 mm back along the axis
on the high side, the seal-model thresholds.

One GPU session, 11.7 min wall, 861 s sim, under the lock (owner `tilt-pick`), headless.

Phase A, the 850 controller's own IK (Docker), 7 x 7 grid at 60 mm over the 0.36 m pile
footprint, contact at 30 mm and the approach point 30 mm back, eight tilt directions:
- Real tool (vacuum gripper, TCP 95 mm): **every pose reachable at every tilt 0 to 40 deg in
  all eight directions** (49 of 49 each), IK code 0 and all joints 2 deg inside the 850's
  limits; the least joint margin falls from 25 deg (vertical) to 14 deg at 30 deg tilt and
  13 deg at 40.
- The sim's 200 mm stalk: all reachable to 25 deg (least margin 2.6 deg); at 30 deg 3 of 49
  fail in the 270 direction (normal leaning toward the base), at 40 deg 42 of 49 in the 90
  direction (leaning away from the base). The long stalk is the only case with a reach limit.

Phase B, Isaac (SimArm with the vacuum5 body, controller oracle attached): 9 pile positions
(centre, edge midpoints, corners at +-0.15 m), tool tilts 5 to 30 deg in four directions plus
vertical, hover (150 mm, vertical) -> approach (30 mm back along the axis) -> contact -> back
-> hover, at the loop's slow profile (80 mm/s, 1000 mm/s^2):
- **225 of 225 poses reached** (code 0, within 3 mm and 2 deg at approach and contact; errors
  0.1 to 0.6 mm and 0.01 to 0.08 deg). The partial-tilt rows are therefore trivial on this
  footprint: the residual after tipping the tool as far as reach allows is 0 deg on 36 of 36
  position-direction pairs at face tilts 10, 15, 20, 25 and 30 deg. A cap on the tool tilt is
  then a choice about the gripper body and the wrist, not about reach (below).
- Joint margins to the asset's limits: least 19 deg (30 deg tilt, normal toward the base),
  otherwise 23 to 46 deg.
- Clearance: the lowest point of link1 to link6 (tool and wrist camera excluded) is 125 mm
  above the table at a vertical pick on a 30 mm face, 116 mm at 10 deg, 104 at 20, 89 to 91 at
  30: still 19 mm or more over a 70 mm pile at every pose. The links are not the problem.
- The gripper body is: the 92 x 92 x 75 mm body ends 20 mm above the cup tips, so tipping the
  tool brings its low edge down toward the face plane's level. Its lowest corner relative to
  the cup tip: +20 mm vertical, +11.7 mm at 10 deg, +3.1 mm at 20, 0 at 23.5, -5.7 mm at 30
  (body edge toward the low side; with the body turned 45 deg to the tilt the corner leads:
  +8.4 at 10, -3.5 at 20, -15.2 at 30). On a phone lying on a pile that means the body
  sweeps into a neighbour that stands more than that above the face's centre within 46 to 65
  mm of it. Up to about 20 deg (edge-on body) the body stays above the cup tip; beyond that
  it is below it.
- Time: hover -> contact -> hover took 3.34 s vertical (1.67 + 1.67); the tilted approach
  added 0.36 s at 5 deg, 0.36 to 0.41 at 10, 0.39 to 0.41 at 15, 0.43 to 0.45 at 20, 0.47 to
  0.55 at 25, 0.51 to 0.64 at 30 (mean over the nine positions per direction; the largest
  extra is always with the normal toward the base). About +0.4 s per tilted pick at the
  tilts we see.
- Caveat on that time, and the one real risk: the vertical pick sits near the wrist
  singularity (joint 5 at -12 to +20 deg), so a few degrees of tilt turn joints 4 and 6 a
  long way. In the Isaac run (oracle knots on the nearest branch along the straight line)
  joints 4/6 moved a median 16 deg at 5 deg tilt, 45 at 15, 74 at 30, and up to 156 to 170
  deg at single poses. The controller's own fresh IK (tilt-wrist-v1, read only; the
  controller's TCP offset was left as found) gives a largest joint change from the vertical
  pick of median 10 / max 18 deg at 5 deg tilt, 20 / 37 at 10, 40 / 100 at 20, 54 / 94 at 30;
  letting the tool yaw float (a round cup does not care) cuts that to 8 / 13, 17 / 28, 34 /
  80, 47 / 72. SimArm times the move by the TCP path (orientation at up to 90 deg/s) and
  does not apply joint speed limits, so the +0.4 s is optimistic where the wrist turns far,
  and on the real controller a linear move that turns joint 4 by 150 deg may slow down or
  raise a speed error. Hence in the spec: reorient at the hover in joint space, choose the
  tool yaw that keeps the wrist nearest, and go linear only for the 30 mm along the axis.

## Step 4: recommendation and the loop spec

### Recommendation

- Seal limit: A = 4.8 deg (full seal), B = 10.4 deg (none), working residual limit 8.5 deg
  (10 N pull-off, 3x the 3.4 N carry load). Assumed; measure on arm day (step 2).
- Policy (the owner's direction): at a measured tilt up to A, the vertical descend as today. Above A, tilt the tool
  toward the face normal by min(tilt, the tool tilt cap, the largest tilt the IK check
  accepts at that pose) and come in along the tool axis from a stand-off point. Cap: 20 deg,
  set by the gripper body (step 3: up to about 20 deg its low edge stays above the cup tip;
  reach allows 40), so phones up to 20 deg get a full seal and up to 28.5 deg (20 + 8.5)
  still a working one (at 25 deg the residual 5 deg keeps 99 % of the pull-off). Reorient at
  the hover in joint space, with the tool yaw chosen to keep the wrist nearest (step 3's
  caveat), and go linear only along the tool axis; lift back
  along the axis, then level the tool at the hover before the transit, so the phone is
  carried level (its sag is the residual only). If the residual left would be over 8.5 deg,
  (over 28.5 deg with the 20 deg cap, or wherever the IK check refuses enough tilt) defer
  the phone (skip it this round; the pile changes as others come off) unless it is
  the last item on the table, where the PLAN.md "Phone on its edge" rule applies: tilt as
  far as reach allows and try; if the seal fails, nudge it flat with the guarded sideways
  push (after area-4-force-setdown merges) and re-read the overhead.
- Expected effect (step 1's numbers): on the high piles 20.9 % of carried picks are at 10 deg
  or more and fail or drop at 37.5 % against 13.7 % under 10 deg; carried level, those picks
  should fall to the flat-pick rate, i.e. about 18 - 0.137 x 48 = 11 of the 43 failed or
  dropped picks in the logs avoided (a quarter). With the stiff-cup seal in the sim, the
  vertical-only loop would instead lose every pick over about 9 deg at the grip (the 5-10 deg
  bin's upper part and everything above: the 48 carried picks at 10 deg and over plus some of the 61 at 5-10, of 230), so the tilted
  approach is what keeps those picks at all. Not measured yet: the loop change and the high30
  / high40 runs come after the force branch merges.

### The loop change (for after area-4-force-setdown merges; nothing of it is built here)

Settings, new `SortSettings` fields (cell/sorting.py):
- `tilt_approach: bool = True`: False keeps today's loop exactly (vertical only, the old ranking).
- `tilt_seal_full_deg: float = 4.8`: at or under this measured tilt, the vertical descend as
  today (A; from `cell.tilt_pick.SEAL_FULL_DEG`).
- `tilt_tool_max_deg: float = 20.0`: the cap on how far the tool tips (the gripper body).
- `tilt_residual_max_deg: float = 8.5`: the largest residual worth trying
  (`tilt_pick.seal_limit_deg(10.0)`); over it, defer.
- `tilt_standoff_mm: float = 30.0`: the approach point back along the tool axis.
- `tilt_step_deg: float = 5.0`: when the IK check refuses the tilt, try this much less, down to
  tilt - tilt_residual_max_deg.
- `tilt_free_yaw: bool = True`: pick the tool yaw (12 candidates, 30 deg apart) whose IK
  solution is nearest the current joints at the hover.
- `tilt_defer_last_item: str = "nudge"`: for the last phone on the table when deferral would
  apply: "nudge" (PLAN.md "Phone on its edge": the guarded sideways push from the force
  branch, then re-read the overhead), "try" (pick at the cap anyway), "leave" (operator).

Perception (cell/perception.py and the producers; not in the force branch's list, but changed
together with the loop):
- `Detection.tilt_dir_deg: Optional[float] = None`: the direction the outward face normal
  leans (`cell.tilt_pick.tilt_of_normal`). Producers: `GroundTruthPerception.find_phones` from
  the phone's z axis (flipped to z >= 0), `perception_detector` and `perception_cloud` from
  `face.normal`, the wrist refine from its plane fit. `None` means unknown: then the loop
  uses the vertical descend, as today.
- `Perception.pick_order`: replace the key `d.tilt_deg > self.FLAT_ENOUGH_DEG` by "deferred":
  `max(0, d.tilt_deg - tool_max) > residual_max` (with tilt_approach on; the old key with it
  off). `FLAT_ENOUGH_DEG` stays as the old switch's value; its comment ("a cup seals on a face
  this far from level when approached vertically") is wrong for this cup and becomes 4.8.

Arm interface (cell/arm.py base plus arm_fake, arm_sim, arm_real, arm_viam, arm_mirror):
- `move_to_pose_rpy_mm(x, y, z, roll, pitch, yaw, speed, mvacc, wait=True) -> int`: a straight
  TCP line to a full pose (`set_position` underneath on every backend; FakeArm records the rpy
  and checks it against its IK stub).
- `move_joint_space_to_pose_rpy_mm(x, y, z, roll, pitch, yaw, speed_deg_s, mvacc_deg_s2)`:
  joint-space move to a full pose (the oracle/controller IK then `set_servo_angle`), as
  `move_joint_space_to_pose_mm` but without tool_down.
- `inverse_kinematics(x, y, z, roll, pitch, yaw)` exists on SimArm already; the base gets it
  (FakeArm: a stub with a configurable refusal for tests).

cell/sorting.py:
- `_pick_and_place`, after the wrist refine and before `descend(...)`: if `s.tilt_approach`
  and `det.tilt_dir_deg is not None` and `det.tilt_deg > s.tilt_seal_full_deg`, build the
  plan with a new helper `plan_tilted_pick(arm, det, px, py, pick_yaw, s) -> Optional[TiltedPick]`:
  tool tilt from min(det.tilt_deg, s.tilt_tool_max_deg) down in `tilt_step_deg` steps until
  `arm.inverse_kinematics` accepts both the approach and the contact pose with every joint 2
  deg inside its limits (yaw candidates when `tilt_free_yaw`), contact = the face centre plus
  `s.approach_mm` along the normal (`tilt_pick.tilted_pick(px, py, det.z_top, det.tilt_deg,
  det.tilt_dir_deg, yaw, s.tilt_standoff_mm / 1000, tool_tilt)`). Return None if the residual
  stays over `tilt_residual_max_deg`.
- None: return a SKIPPED PickResult with the note "tilted {t:.0f} deg: the tool reaches {m:.0f}
  deg, residual {r:.0f} over {lim:.1f}: deferred" and `ledger.miss(det)` in `sort_pile.attempt`
  so the phone goes behind the others until the pile changes; if it is the only phone the
  perception finds, apply `tilt_defer_last_item`.
- A plan: replace `descend(px, py, grip_z_mm(det), pick_yaw)` by `descend_tilted(plan)`:
  joint-space move to the approach pose at `s.transit_deg_s`, then
  `move_to_pose_rpy_mm` to the contact at `s.slow`; the approach guard also checks 2 deg of
  orientation. The retry after a failed grip goes `s.retry_lower_mm` further along the tool
  axis, not straight down.
- The lift: `move_to_pose_rpy_mm` back to the approach point (along the axis, `s.slow`), then
  the existing `mv(px, py, s.hover_mm, pick_yaw, ...)` to the vertical hover, which levels the
  phone on the cup. `held_sag_m(d)` then takes the residual tilt (the phone's tilt relative to
  the cup), not `d.tilt_deg`: add `held_tilt_deg` to the record the after-lift log line
  prints, and a `RESULT   tilted pick: tilt T deg toward D, tool T' deg, residual R deg, yaw Y`
  line before the descend so tilt-stats can bin by residual later.
- `PickResult` / `summarize`: count tilted picks and deferrals (`tilted`, `deferred_tilt`).

Sim seal (cell/tools.py and cell/arm_sim.py):
- `ToolSpec.seal_full_deg: Optional[float] = None`, `seal_none_deg: Optional[float] = None`
  (None: no tilt limit, the old behaviour); set 4.8 / 10.4 on `CUP30`, `VACUUM5`,
  `VACUUM5_DP15` (sources: this file; estimates: "lip travel 2.5 / 5.5 mm, to be measured").
  `tools.seal_fraction(spec, residual_deg)` calls `cell.tilt_pick.seal_fraction`.
- `SimArm._check_cup_seals`: per attached cup on a phone, residual = angle between the cup
  axis (the link's z through `R6`) and the phone's face normal (its z axis, signed toward the
  cup). At or over `seal_none_deg`: open the cup (count `tilt_unsealed`), as the overhang rule
  does. Between: if the surface gripper's per-joint force limits can be changed at run time,
  scale the coaxial and shear limits by the fraction; if not, open the cup with probability
  1 - fraction from the seeded `_seal_rng` (the seal-failure injection's generator) and log it.
  Return the counts with a `tilt_unsealed` key; the after-grip log line prints the residual.

Tests:
- tests/test_sorting.py (FakeArm, no simulator): a 3 deg phone gets the vertical descend
  (rpy 180, 0, yaw); a 20 deg phone leaning +y gets a joint move to a pose whose tool axis is
  within 0.5 deg of -normal and 30 mm back, a straight line to the contact, a line back and
  the vertical hover before the transit; a 35 deg phone with the cap at 20 is deferred
  (SKIPPED, the note, a ledger miss) and picked after the others; the same phone alone on
  the table follows `tilt_defer_last_item`; a FakeArm IK that refuses over 10 deg gives a 10
  deg tool tilt; `tilt_approach=False` reproduces today's move list exactly; `tilt_dir_deg
  None` gives the vertical descend.
- tests/test_tools.py: the seal_fraction thresholds through `tools.seal_fraction` for each spec.
- tests/test_perception.py: `tilt_dir_deg` from GroundTruthPerception on a tilted prim stub;
  the new pick_order key.
- Isaac, before/after with the stiff seal on: `scenario-v1.py` high30 and high40 seeds 100
  and 101, and the high30 demo replay (`demo-record-v1.py`), with the tilt approach off and
  on; then `tilt-stats-v1.py` on the new logs. Pass: carried picks at 10 deg and over fail or
  drop at the flat rate (about 14 %) instead of 37.5 %, and no pick over 10.4 deg residual
  seals.

## Hand-over

Done: tilt statistics from 14 logs with per-try tilt lines (391 tries, 230 carried): carried
picks at 10 deg and over are 20.9 % of the total and fail or drop 37.5 % of the time against
13.7 % under 10 deg (high piles alone: 57 % at 10-15 deg, 46 % at 15+, 12 % under 10). A
stiff-cup seal model in `cell/tilt_pick.py` (A 4.8 deg full seal, B 10.4 deg none, cos^2 in
between, working limit 8.5 deg residual for a 10 N hold; assumed lip travel, one secondary
web source for the ±5 deg flat-cup figure). The face-normal pose generator with partial
tilt, tested. The reach map: with the real 95 mm tool the 850 reaches every pose over the
pile footprint at 0 to 40 deg tilt in eight directions (controller IK) and Isaac executed
225 of 225 tilted poses to under 0.6 mm and 0.1 deg with the links 19 mm or more over a 70 mm
pile; the tilted approach costs about +0.4 s (0.36 at 5 deg to 0.64 at 30). Not done: the loop
change (spec above; waits for area-4-force-setdown), the sim seal change, any run with
phones. Unverified: the cup's lip travel (A and B), the gripper body's clearance to real
neighbours (geometry only: the body's low edge is below the cup tip past about 20 deg, hence
the 20 deg cap), and the time on the real controller, where the wrist near its singularity
turns joints 4/6 by up to 100 deg (controller IK) to 170 deg (Isaac path) and SimArm does
not apply joint speed limits. Next step: measure A and B on the real cup on arm day (step 2
protocol, add it to docs/arm-day.md), then build the loop change from the spec and run
high30/high40 with the tilt approach off and on.
