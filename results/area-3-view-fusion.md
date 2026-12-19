# Area 3: does fusing snapshot depth from several angles tell which phone of a mound is on top?

Branch: worktree of `fix/wrist-cam-tilt` with the overnight campaign branch merged (2026-12-19).
Code: `view-fusion-v1.py` (capture in Isaac, analysis without it), `cell/view_fusion.py` (truth,
fusion, segmentation, topness, scores, figures), `tests/test_view_fusion.py` (5 tests).
Figures: `view-fusion-v1.png` (the answer on one page), `view-fusion-v1-cameras.png` (each camera's
RGB with the truth outlines). Logs: `view-fusion-v1-capture.log` (Isaac), `view-fusion-v1.log`
(analysis, every number below), `view-fusion-v1-nooccl.log` (occlusion term off),
`view-fusion-v1-capture-park-sw.log` and `view-fusion-v1-park-sw.log` (a first capture with the arm
parked south-west). Raw renders: `runs/view-fusion-v1/seed11.npz` (untracked, 23 MB).

Run:

    scripts/with-gpu-lock.sh view-fusion-v1 timeout 1500 env HEADLESS=1 python view-fusion-v1.py 2>&1 | tee view-fusion-v1-capture.log
    ANALYSE=runs/view-fusion-v1/seed11.npz python view-fusion-v1.py 2>&1 | tee view-fusion-v1.log      # no GPU, 62 s

The capture held the GPU about 1 min (Isaac start to exit, 06:27:51 to 06:28:15 plus shutdown); the
wait for the lock behind the campaign loop was about 75 min over two tries.

## The scene

`PILE=high`, 40 catalogue phones, seed 11, released over a 0.18 m patch at G.PILE_CENTRE (0, 0.457),
6 s of physics. The mound top is 104 mm; 35 phones lie within 0.30 m of the pile centre, the rest slid
out to 0.53 m. The uf850 is parked first (TCP at (-0.60, 0, 0.12) m, due west along the seam), then
the pile is dropped, rendered once, then the arm goes over the pile centre at the hover (TCP z 184 mm:
SortSettings' 150 mm raised to 80 mm over the mound top) and the D435s render again. The pile moved
0.0 mm between the two sets of renders.

Truth (from the physics poses and each phone's box): 11 of 40 phones are free (vertical rays from a
24 x 12 grid on the top face; at most 10 percent of them hit another phone's body), 29 covered. Free
top heights 8, 9, 14, 15, 19, 21, 27, 42, 47, 48, 76 mm: most free phones are the ones that slid to the
edge of the mound, plus a few on its flanks. Every phone's covering neighbours are in the log
(`RESULT   truth phone_NN ...: under phone_MM 81%, ...`).

## Cameras

All 1280 x 720. D435s at 69.4 deg HFOV with the D435 noise profile, D405s at 87 deg with the D405
profile (`cell/depth_noise.py`, applied per pixel at each pixel's own depth).

| camera | position (m) | elevation to the pile | range | free faces it sees alone |
|---|---|---|---|---|
| cam1, straight down | (0, 0.457, 1.64) | 90 deg | 1.61 m | 0.99 |
| NE upright | (1.057, 1.082, 1.2), 7 cm inboard of the column axis | 44 deg | 1.70 m | 0.94 |
| NW upright | (-1.057, 1.082, 1.2) | 44 deg | 1.70 m | 0.99 |
| north top-rail middle | (0, 1.068, 1.4) | 66 deg | 1.50 m | 0.99 |
| south, on the south camera pipe at x = 0 | (0, -0.457, 1.3) | 54 deg | 1.56 m | 0.76 (the arm base) |
| wrist D405 pre-scan, three poses | 0.35 m over the mound top: (0, 0.387), (-0.07, 0.507), (0.07, 0.507) at z 0.454 | 79 to 81 deg | 0.35 to 0.45 m | 0.60, 0.92, 0.84 |

The north rail at 1.4 m gives 66 deg, not the 50 asked: it is where the rail is. The south camera:
on the pile's own pipe, between the pile and the base, the most oblique spot at 1.3 m is 70 deg, so it
hangs from the south camera pipe at x = 0, which gives 54 deg looking north over the arm base. Wherever
the arm parks, its base and shoulder are in that camera's line to the near side of the pile: parked
south-west (first capture) it hid 33 percent of the free faces in that view, parked due west 24 percent.

## Method (one paragraph)

Each depth image gets the noise model, is back-projected to the world with its camera matrix, and the
points over the pick side of the table (x -0.6 to 0.6 m, y 0.2 to 0.9 m: the strip at the arm base is
left out, where the arm's own links are) are fused into one cloud; at the hover, points above the tool
tip less 3 cm are dropped (the arm's self-filter). A 5 mm grid gets per cell the median height, then
the points beyond 3 sigma (their own noise) from it are dropped and the weighted median (1/sigma^2) of
the rest is the cell's top surface; holes up to 3 cells are filled, a 3 x 3 median gives the edge map
E, a 1-cell Gaussian on top gives the height map S. The table threshold is the table's own level plus
3 sigma of its scatter in S, worked out separately for cells a D405 covers and the rest. A cell is
"planar" when the largest second difference of E over 2 cells (zero on any plane, tilted or not; about
the step beside a height step) is under max(2.5 mm, 3.5 x the set's raw cell scatter); planar cells
off the table join their 4-neighbours whose heights differ by under max(3.5 mm, 1.8 x the scatter);
components of at least a quarter of the smallest phone are the candidate patches. A patch is judged
free when the share of its 3-cell border ring standing more than the step (4 mm, more on noisy sets)
above its own plane, plus half the share of its edge band on the far side of an occlusion edge in any
camera (a depth jump whose near point is within 2 cm horizontally and higher), is under 0.15 and it is
at least 0.6 of the smallest phone; or when its outline is a whole phone (extents plus the stripped edge
band reach the smallest catalogue phone, rectangularity 0.75) with under 0.35 of its ring stepping up
(a taller neighbour beside it, not over it). Candidates are ranked free first, then by height, highest
first. A candidate's truth is the phone whose top surface is at its pick point (its most interior cell).
The thresholds follow each set's own noise, so a noisy set finds only the steps its noise lets through.
Each set runs under 10 independent noise draws on the same renders; the table gives the means.

## Numbers

Mean of 10 noise draws on the one scene; arm parked, in brackets the arm over the pile at the hover.
"First pick free": the rank-1 candidate is a truly free phone. "'free' but covered": candidates the
method judged free that are truly covered (the owner's complaint). "Free-face coverage": share of the
free phones' top-face samples that at least one camera of the set sees (exact depth).

| set | candidates | first pick free | P@5 | P@10 | recall of free set | covered in top 10 | 'free' but covered | free-face coverage |
|---|---|---|---|---|---|---|---|---|
| (a) down only | 7.5 (7.1) | 0.40 (0.90) | 0.66 (0.70) | 0.63 (0.68) | 0.30 (0.32) | 2.7 (2.3) | 1.5 (1.2) | 0.993 (0.832) |
| (b) down + NE + NW | 6.7 (6.4) | 0.80 (0.90) | 0.78 (0.74) | 0.81 (0.75) | 0.23 (0.23) | 1.3 (1.6) | 0.6 (0.6) | 0.997 (0.996) |
| (c) down + NE + NW + N | 10.0 (8.9) | 0.90 (0.90) | 0.88 (0.80) | 0.84 (0.82) | 0.47 (0.40) | 1.5 (1.6) | 0.5 (0.8) | 0.997 (0.997) |
| (d) down + all four | 10.1 (10.0) | 0.90 (0.70) | 0.78 (0.84) | 0.82 (0.81) | 0.52 (0.51) | 1.8 (1.8) | 1.2 (0.9) | 0.997 (0.997) |
| (e) down + wrist pre-scan | 14.2 (14.2) | 1.00 (1.00) | 1.00 (1.00) | 0.90 (0.90) | 0.82 (0.82) | 1.0 (1.0) | 0.0 (0.0) | 0.995 (0.994) |

Spread over the noise draws (sd, arm parked): P@5 0.16 (a), 0.17 (b), 0.13 (c), 0.17 (d), 0.00 (e);
recall 0.09, 0.11, 0.15, 0.10, 0.00. (e) at the hover reuses the pre-scan taken before the arm came
over (it is a pre-scan) with cam1's hover frame, hence the same numbers.

Height map against the truth surface on phone cells (noise draw 0): median absolute error 3.6 mm (a),
2.3 (b), 2.1 (c), 2.0 (d), 0.4 (e); 90th percentile 9.7, 7.3, 6.8, 6.7, 5.8 mm. Raw cell scatter 4.3,
2.4, 2.0, 1.9, 0.7 mm, so the planarity threshold the noise allows is 14.9, 8.5, 7.0, 6.5 and 2.5 mm,
against a phone 7 to 10 mm thick.

Occlusion edges switched off (`OCCL_WEIGHT=0`, `view-fusion-v1-nooccl.log`): 'free' but covered goes
1.5/0.6/0.5/1.2/0.0 -> 1.5/0.6/0.8/1.3/0.0, P@5 0.88 -> 0.82 for (c), the rest within 0.02. With the arm
parked south-west (south view 33 percent blocked) set (d) gave P@5 0.76 and recall 0.46.

## What the oblique views add, and what they do not

- They do not add coverage with the arm parked: cam1 alone sees 99.3 percent of the free phones' top
  faces; the obliques bring it to 99.7. A free phone has nothing above it, so the camera above sees it.
- They do add coverage when the arm is over the pile: cam1 then sees 83 percent; any oblique set
  restores 99.6 to 99.7 percent.
- They lower the height noise by fusion, not by being closer: the D435s are 1.5 to 1.7 m away, so
  every view has about the same per-pixel noise; three views cut the cell error from 3.6 to 2.3 mm, five
  to 2.0 mm (roughly one over the square root of the views). That is still a fifth to a third of a
  phone's thickness, so phone-on-phone steps are only partly found: candidates are still merged
  patches, recall stays at 0.23 to 0.52, and 0.5 to 1.2 covered phones per ranking are still judged free.
- With that, the first pick improves: the rank-1 candidate is free in 4 of 10 draws for down only, 8 to 9
  of 10 with two or more obliques; P@5 0.66 -> 0.78 to 0.88. On one scene the differences between
  two, three and four obliques (b, c, d) are within one sd.
- Occlusion edges add next to nothing beyond the height steps: at D435 noise a depth jump must exceed
  about 50 mm (3 x sqrt 2 x 12 mm at 1.7 m) to be told from noise, and a step seen from the side looks the same whether the upper
  phone lies over the lower one or stands beside it.
- The south view is the worst: the arm base is always in its line to the pile, and it adds nothing over (c).
- The wrist D405 pre-scan is what resolves it: 0.4 mm cell error, every step found, 14 candidates,
  first pick and top five always free, 9 phones judged free and none of them covered, recall 0.82.

Recommendation from seed 11 alone (superseded by the six-scene one below): two oblique D435s on the NE and NW uprights (a third on the north rail if it is free to
add; not the south pipe, which sees the arm base) are worth having for coverage while the arm is over the
pile and for a better first guess, but they do not fix "which phone is on top".
The wrist pre-scan complements them rather than being replaced by them: it is what decides topness;
the obliques say where to pre-scan and watch the pile while the arm is in the way.

## Six scenes (seeds 11 to 16)

Same capture and analysis at seeds 12 to 16 (`SEED=N` capture under the GPU lock, about 1 min each;
`ANALYSE=runs/view-fusion-v1/seedN.npz`; logs `view-fusion-v1-capture-seedN.log`, `view-fusion-v1-seedN.log`;
per-scene scores `results/view-fusion/seedN.json`; per-scene figures under `runs/view-fusion-v1/`). The scenes:
mound tops 104, 95, 107, 113, 139, 113 mm; 11, 18, 8, 7, 9, 9 phones free of 40. `SUMMARY=1 python
view-fusion-v1.py` (`view-fusion-v1-seeds.log`) gives each metric as the mean over the six scenes of each
scene's 10-draw mean, plus or minus the scene-to-scene sd, with the range; figure `view-fusion-v1-seeds.png`.

Arm parked:

| set | first pick free | P@5 | P@10 | covered in top 10 | judged free but covered | recall | free-face coverage |
|---|---|---|---|---|---|---|---|
| (a) down only | 0.60 +- 0.28 [0.20, 1.00] | 0.58 +- 0.22 [0.37, 0.93] | 0.57 +- 0.21 | 2.1 +- 0.9 | 0.57 +- 0.58 | 0.17 +- 0.09 | 0.992 +- 0.004 |
| (b) + NE + NW | 0.77 +- 0.16 [0.50, 1.00] | 0.69 +- 0.14 [0.42, 0.88] | 0.63 +- 0.16 | 2.8 +- 1.4 | 0.42 +- 0.25 | 0.25 +- 0.06 | 0.998 +- 0.002 |
| (c) + N rail | 0.92 +- 0.07 [0.80, 1.00] | 0.77 +- 0.16 [0.48, 0.98] | 0.65 +- 0.19 | 3.3 +- 1.9 | 0.38 +- 0.25 | 0.36 +- 0.09 | 0.998 +- 0.002 |
| (d) + S pipe | 0.90 +- 0.10 [0.70, 1.00] | 0.76 +- 0.17 [0.44, 1.00] | 0.66 +- 0.19 | 3.2 +- 1.8 | 0.38 +- 0.39 | 0.36 +- 0.12 | 0.998 +- 0.002 |
| (e) down + wrist pre-scan | 1.00 +- 0.00 | 0.95 +- 0.07 [0.80, 1.00] | 0.73 +- 0.16 | 2.7 +- 1.6 | 0.23 +- 0.37 | 0.73 +- 0.16 | 0.995 +- 0.003 |

Arm over the pile at the hover:

| set | first pick free | P@5 | P@10 | covered in top 10 | judged free but covered | recall | free-face coverage |
|---|---|---|---|---|---|---|---|
| (a) down only | 0.85 +- 0.13 | 0.68 +- 0.18 | 0.66 +- 0.20 | 2.1 +- 1.3 | 0.40 +- 0.38 | 0.24 +- 0.10 | 0.75 +- 0.09 [0.63, 0.84] |
| (b) + NE + NW | 0.68 +- 0.17 | 0.58 +- 0.16 | 0.58 +- 0.19 | 2.8 +- 1.2 | 0.65 +- 0.31 | 0.20 +- 0.06 | 0.996 |
| (c) + N rail | 0.85 +- 0.10 | 0.74 +- 0.16 | 0.63 +- 0.18 | 3.3 +- 1.8 | 0.55 +- 0.28 | 0.32 +- 0.10 | 0.996 |
| (d) + S pipe | 0.80 +- 0.14 | 0.72 +- 0.18 | 0.63 +- 0.17 | 3.4 +- 1.7 | 0.65 +- 0.43 | 0.34 +- 0.14 | 0.996 |
| (e) down + wrist pre-scan | 0.93 +- 0.15 | 0.92 +- 0.09 | 0.73 +- 0.16 | 2.7 +- 1.6 | 0.38 +- 0.43 | 0.73 +- 0.16 | 0.981 +- 0.029 |

"Covered in top 10" grows with the obliques because they find more candidates (a covered phone the
method judged covered still fills a top-10 slot when fewer than ten are judged free); "judged free but
covered" is the count that matters for the first picks. With the arm over the pile, down only does
better on the first pick than parked (0.85 against 0.60) because the arm hides the merged central blob
that the parked ranking puts first; it then sees only 75 percent of the free faces.

What the spread says:
- The scene matters more than the noise: per-scene P@5 for one set spans 0.4 to 0.5 (0.37 to 0.93 for
  down only: 0.66, 0.93, 0.37, 0.40, 0.76, 0.37 for seeds 11 to 16), against a noise-draw sd of 0.10
  to 0.17 within a scene. Seed 16 is the hard scene for every D435 set (P@5 0.37 to 0.48).
- Obliques do help the first pick with the arm parked: free 0.60 -> 0.77 (two) -> 0.92 (three); P@5
  0.58 -> 0.69 -> 0.77. Two cameras are within one scene-sd of down only on P@5 and do not beat it with
  the arm over the pile (first pick 0.68 against 0.85); three are the first set clearly better parked
  (first pick 0.92 +- 0.07, never under 0.80).
- The fourth (south pipe) adds nothing over three on any metric, parked or at the hover.
- Coverage with the arm over the pile is the one gain that holds in every scene: 0.63 to 0.84 down only,
  0.99 to 1.00 with any oblique set.
- No D435 set gets "judged free but covered" to zero: 0.4 to 0.6 per ranking in the mean, up to 1.2.
  The pre-scan gets 0.23 parked (four scenes 0, one 0.4, one 1.0) and P@5 0.95; it is the only set with
  recall above 0.4 (0.73).

Recommendation with the spread in hand: if side cameras are bought, three D435s (NE and NW uprights at
1.2 m, north top-rail middle at 1.4 m), not two (two are not reliably better than down only) and not
four (the south pipe sees the arm base and adds nothing). They buy coverage while the arm is over the
pile and a better first pick with it parked. The wrist pre-scan complements them, and it is not
optional: it is the only set that comes close to resolving topness (P@5 0.95 +- 0.07, first pick
always free with the arm parked), so it goes into the loop whatever is decided about the side cameras
(`SortSettings.prescan`, below).

## Limits

Six scenes of one pile kind (`high`, 40 phones); the first analysis was one scene. The method's
constants (EDGE_K, JOIN_K, the table rule, the free rule) were set while looking at this scene and a
synthetic stack, then held fixed for every set; another mound may move the absolute numbers. Depth
only: no colour, no detector boxes (the loop's real perception uses both). Phones are boxes in the truth;
the rendered phones have rounded corners and camera bumps (the 90th-percentile error of the wrist map,
5.8 mm, is mostly edges and bumps). The wrist poses are free cameras where the wrist would be, not the
arm carrying them.

## Hand-over

Done: `view-fusion-v1.py` renders one 40-phone `high` mound from cam1, four oblique D435s and a
three-pose wrist D405 pre-scan, with the arm parked and at the hover, and scores five camera sets
against the physics truth (table above; figures `view-fusion-v1.png`, `view-fusion-v1-cameras.png`).
Fusing D435 views lifts the first pick from free 40 to 80 or 90 percent and P@5 from 0.66 to about 0.8,
and keeps coverage at 99.7 percent with the arm over the pile, but leaves 0.5 to 1.2 covered phones
judged free per ranking; the D405 pre-scan leaves none (P@5 1.00, recall 0.82). Not done: more seeds
(`SEED=...` runs the capture again, about 1 min of GPU each, then `ANALYSE=`), the pre-scan flown by the
real arm, colour or detector boxes in the fusion, and wiring the oblique cloud into the loop
(`cell/topness.py` RankedPerception already takes a cloud). Next step: run seeds 12 to 16 to get the
scene spread, then decide the oblique count from that table.
