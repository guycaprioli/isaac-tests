# Area 4: hover, carry and swing-back heights from the measured pile top (issues #114, #161)

Branch `claude/issue-114-pile-top-heights-be4d15`. FMEA row **G10** (docs/fmea-review-2026-12-20.md), written and committed
before any code (b55647f), with B21, D8 and G4 pointing at it.

## What was there
- Pick hover, wrist refine (at the hover), carry, pad hover and return transit (the swing back from the pads to the pile):
  all at an absolute **150 mm TCP** (`SortSettings.hover_mm`). The brief's "pile hover 0.30 m TCP" is not what the code does:
  every pile hover is `hover_mm` (`cell/sorting.py` `hover_move`).
- Pre-scan: the camera 0.35 m over the mound top, the top from the highest detected phone (`RankedPerception.last_top`), a
  0.10 m default before the overhead has detected any (`cell/topness.py` `PRESCAN_TOP_DEFAULT_M`).
- The overhead's filters treat anything above **0.10 m** as the arm: `cell/loop_detector.py` `in_pile` (z_top < 0.10),
  `DetectorPerception.max_height` 0.10, `CloudSettings.max_height` 0.10 (the cloud fallback and the wrist split), the pre-scan
  cloud's 0.25 m cut. On a pile taller than 0.10 m the upper phones were never offered.

## What changed
1. **Pile-top estimate** (`cell/pile_top.py`, `pile_top_from_depth`): the **99th percentile** of the world heights of the
   valid depth pixels inside a 0.25 m disc round the pile centre, from the cam1 overhead frame the perception just used (noise
   included). Holes (0, nan, inf) are left out before the percentile and still count in the patch, so a frame needs 20 % of its
   patch pixels and 200 points to be valid. Points above 0.45 m are not the pile (the arm). Why p99: the top phone's face is at
   least 0.011 m2 against the patch's 0.196 m2 (5.5 %), so p99 sits on that face while up to 1 % flying pixels cannot lift it;
   the maximum would follow one flying pixel. `PileTopSource` (one per `DetectorLoop`, fed by every overhead frame) keeps the
   last valid estimate and calls it stale past 120 s of sim time. Shared by the loop (`SortSettings.pile_top_fn`) and the
   pre-scan (its default path).
2. **Heights** (`cell/pile_top.py` `pile_heights`, used by `sort_pile` before every round and every pick):
   - top **unknown** (no frame, too few valid pixels, stale): the run stops before any move, code -916, reason in the
     RESULT line (the pile could be above the default).
   - top **at or below 0.10 m** (the top the fixed heights and the pre-scan default were set for): every height as today.
   - top **above 0.10 m**: pile hover, wrist refine, carry, pad hover and return transit at **top + 150 mm** (the pick runs
     with `hover_mm` replaced), every transit over the pile patch raised to that floor (straight up first if lower, across,
     straight down at the far end), the park across at the floor, a transit planned under it refused (code -918; the endpoint
     rule, the joint path's interior is not sampled). Past a 500 mm hover (top 0.35 m) the run stops (code -917). The ceiling
     check (1.12 m, `check_ceiling_*`) refuses anything over it as before.
   - the overhead's filters, the wrist split's cut and the pre-scan cloud's cut follow a top above 0.10 m (top + 0.05 m);
     at or below 0.10 m they stay where they were.
   - pre-scan: lowest TCP = the loop's hover; a pose out of reach tool-down (the arm's IK) is flown at that lowest TCP or,
     still out of reach, skipped and reported (`poses_lowered`, `poses_skipped_reach`, RESULT lines).
3. **Scenarios** `tall_pile20` (40 phones) and `tall_pile30` (60 phones): high40's draws (0.18 m patch, released every 25 mm)
   over a static 0.14 m square support block 0.16 m and 0.26 m tall (see "Why a support block"). `scenario-v1.py` prints the
   truth top at setup and measures the pile disturbance per pick (phones within 0.30 m of the pile centre that moved more than
   20 mm between a pick's try and pick lines, the picked phone left out; reads the stage only).

## The heights (TCP, m; the D405 sits on the flange, 0.20 m above the TCP with the cup30 tool)
| pile top | hover = wrist refine = carry = swing back | wrist camera over the top | pre-scan TCP (camera 0.35 m over the top) | highest arm point |
|---|---|---|---|---|
| up to 0.10 (every scenario so far) | 0.150 (unchanged) | 0.25 at a 0.10 top | 0.250 at a 0.10 top (unchanged) | 0.903 m (results/area-3-quad-ceiling.md) |
| 0.20 (8 in) | 0.350 (run: 0.317 to 0.355) | 0.35 | 0.350 | 0.909 m planned (tall_pile20 after, link3) |
| 0.305 (12 in) | 0.455 | 0.35 | 0.455 | RUN |

The pre-scan's range is the camera's, from the flange: its TCP is top + 0.35 - 0.20 = top + 0.15 m, the same as the hover.
Issue #161's table put the pre-scan TCP at top + 0.35 (0.655 m for 12 in, arm 0.98 m); the code flies it 0.20 m lower, so
that 0.98 m is a conservative figure and the far-edge pose question is about TCP 0.455 m, not 0.655 m.

## Runs (seed 100, headless, GPU lock, WALL_BUDGET_S=3300)
"Before" is tree b9a4ce6 (the branch's base) for high40 and b9a4ce6 plus only the scenario and measurement commits
(d3064e8, 6059115, cherry-picked as 50f8680 and bad8936 in a detached tree) for the tall piles; "after" is 4c965a1. The after
tall-pile runs set `CEILING_Z_M=1.12` (link_watch detection only, no motion change) to log the arm's highest planned point.
Logs: `logs/pile-heights-{before,after}-<scenario>-100.log`; rows in each tree's `results/scenarios/<scenario>-100.json`
(copied to `results/scenarios/pile-heights-{before,after}-<scenario>-100.json`).

| scenario | tree | truth top at setup | measured top (first) | hover mm | picks ok | on a pad (truth) | left in the pile | left above 0.10 m | drops (loop): carry / lift | strays | operator items | pile phones moved > 20 mm (picks) | mean cycle s | wall min |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| high40 | before | (not printed: older tree) | - | 150 | 33/41 | 34 | 4 | 0 | 4 / 2 | 2 | 9 | (not measured: older tree) | 13.3 | 36.1 |
| high40 | after | 0.129 m | 0.106 m | 256 for pick 1, then 150 | 35/42 | 34 | 4 | 0 | 5 / 0 | 2 | 12 | 48 (32 of 77) | 13.7 | 39.2 |
| tall_pile20 | before | 0.203 m | - | 150 | 22/33 | 22 | 12 | 4 (on the support, 0.164 to 0.184 m) | 6 / 1 | 2 | 30 | 24 (20 of 103) | 13.5 | 44.5 |
| tall_pile20 | after | 0.203 m | 0.204 m (0.194 to 0.205 per pick) | 317 to 355 | 24/36 | 22 | 18 | 0 | 0 / 4 | 0 | 23 | 29 (20 of 106) | 20.7 | 52.3 |
TALL30-ROWS

Notes on the columns. "left above 0.10 m": the scorer counts a phone off a pad above 0.10 m as "still in the cup"
(`cell/scenarios.py` HELD_Z_M); on a tall pile those are phones still lying on the support, checked from the row's final
positions. "drops (loop)": the loop's DROPPED lines by segment ("after pad transit" is the carry, "after lift" the straight
lift from the pick to the hover). "pile phones moved": scenario-v1's new per-pick measure (see "What changed").

What moved:
- **tall_pile20**: no drop in the carry (6 before, 0 after) and nothing left on the support (4 before, 0 after: the upper phones
  are now offered). Picks ok 22 to 24, phones on a pad 22 and 22. Four phones fell in the lift instead (1 before): the lift is
  now a 0.30 m straight line out of the pile instead of 0.10 m. 18 phones were left in the pile against 12 + 4 before (16 not
  picked against 18). The pile-disturbance count did not drop (24 to 29 over the same 20 picks): it counts the pile slumping
  when a phone is taken from the support's skirt as well as knocks, and one seed cannot separate them. The mean cycle rose from
  13.5 to 20.7 s (every hover and pad visit 0.20 m higher, straight lines down and up). Two picks closed the cup on the support
  block's top (`cup closed on /World/pile_support`, handled as a non-phone with no sound hold): the detector boxed the block's
  exposed top once the 0.10 m filter followed the pile; a scenario artefact, the real cell has no block. Three hover candidates
  sets failed: one at the first pick with wait timeouts (code 100, the 0.35 m hover from the start pose) and two with code 10 from
  the IK oracle (no solution; the row has no position, probably a phone out near the reach limit where 0.35 m is out of reach
  but 0.15 m was not).
- **high40**: the depth reads a top of 0.106 m at the start (truth 0.129 m: two phones reach above 0.10 m), so the first pick
  ran at a 256 mm hover; from the second pick on the top read at or below 0.10 m and every height was today's (1 of 85 picks at
  derived heights). Phones on a pad 34 and 34, picks ok 33/41 to 35/42, strays 2 and 2, left 4 and 4; operator items 9 to 12.
  The placed count is not worse. The old "high40 tops out at 0.095 m" came from the detected faces (the pre-scan's
  `last_top`), not from the pile's highest point.
- **Baselines at or below 0.10 m** (every other scenario): the heights, the filters and the pre-scan floor are byte-for-byte
  today's by construction (tests/test_pile_heights.py `test_a_low_pile_leaves_every_move_as_today` compares the move lists).
  One change does reach them: the pre-scan's first round, before the overhead has detected a phone, now takes the depth's top
  instead of the 0.10 m default (the brief's "replace its 0.10 m default path"), so a scenario with the pre-scan on flies its
  first round at the measured top (high40's first pre-scan would move from TCP 250 to about 256 mm). No such run was made here.
- **Highest arm point**: tall_pile20 after, 262 planned joint transits checked against 1.120 m, none crossing; highest planned
  point 0.909 m (link3, pick phase), 211 mm under the ceiling (`RESULT ceiling check` line). #161 computed 0.91 m for an 8 in
  pile's hover.

## The margin: 150 mm over the measured top
The TCP is the cup tip. What has to fit between the measured top and the TCP during a carry over the pile:
- the held phone below the cup: its thickness plus the hang of a steep grip, up to 56 mm (results/area-4-force-setdown.md: 4
  of 78 set-downs hung 25 to 56 mm low), about 64 mm with a 8 mm phone;
- the estimate's error: under 5 mm on clean synthetic frames, under 10 mm with 3 mm depth noise (tests/test_pile_top.py); a
  5 mm, 1 degree overhead pose error (the calib_off scenario) adds about 5 mm at the pile;
- the pile changing after the frame: a phone slumping into the hole a pick left, about a phone's thickness, 8 to 10 mm;
- the joint-space path between two tool-down poses at the same height, whose interior is not checked: about 60 mm of the
  margin are left for it.
64 + 10 + 5 + 10 = 89 mm, so 150 mm leaves 61 mm. It also keeps the wrist camera 0.35 m over the top (the D405 sees from 7 cm),
and over a 12 in pile it is the 0.455 m hover for which #161 computed the arm's highest point (0.93 m, 190 mm under the 1.12 m
ceiling). 150 mm is #161's suggested start; nothing was tuned to a run.

Why not the margin over every pile: today's piles (high40's top 0.095 to 0.10 m, from its pre-scan poses at TCP 245 to 248 mm
in earlier logs) would move to a 0.25 m hover, changing every baseline. The rule therefore leaves the validated envelope (top
up to 0.10 m, 50 mm TCP over the top at the hover) as it was and applies top + 150 mm only above it. The step at 0.10 m (150 mm
to 250 mm hover) is deliberate and in one place (`PILE_TOP_ASSUMED_M`); setting it to 0 makes the margin rule apply everywhere.

## Why a support block
A free heap of 40 or 60 phones settles to about 0.10 m whatever the patch. MuJoCo (CPU, `~/env_mujoco`, friction 0.5 as the
PhysX default, mujoco-pile-v1.py's phone boxes, 6 s settle, seeds 100 and 101; scratch probe, not committed):
| phones, patch, release step | highest point, seed 100 / 101 |
|---|---|
| 40, 0.18 m, 25 mm (high40) | 0.084 / 0.100 m |
| 40, 0.04 m, 10 mm | 0.075 / 0.086 m |
| 60, 0.03 m, 9 mm | 0.102 / 0.097 m |
| 40 over a 0.14 m block 0.16 m tall | 0.207 / 0.215 m (5 and 6 phones above the block) |
| 60 over a 0.14 m block 0.26 m tall | 0.317 / 0.301 m (7 and 5 phones above the block) |
A real 12 in pile is hundreds of phones or phones heaped on something; the block stands in for that. It is a collider without a
rigid body, not a phone and not clutter: it is not scored, the overhead and the wrist see it as part of the pile, and the
pile-top estimate and the heights must clear it.

HANDOVER-PENDING
