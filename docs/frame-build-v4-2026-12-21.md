# Camera pipe frame build instructions v4: the whole frame lowered, cameras at 1.2 m (2026-12-21)

A delta to the owner's "Camera pipe frame build instructions v3 (braced)" of 2026-12-15 (the .docx is the master; this
file says what changes and why, so the .docx can be revised). Owner decisions behind it: two RealSense D455 overhead at
a **lens height of 1.2 m** (issue #162, 2026-12-21, superseding 1.64 m), and **lower the whole frame** so the top ring
carries the camera pipes (frame v4 choice, 2026-12-21, over adding camera rails inside the v3 frame or hanging the pipes
from the top ring). The software ceiling stays 1.12 m (`cell/arm.py`), so no part of the arm or tool goes above it.

Frame of reference as everywhere in the repo: tabletop z = 0, origin at the arm centre mark on the seam.

## 1. What changes, in one table

| Item | v3 | v4 | Why |
|---|---|---|---|
| Columns | 66 in (1676 mm) | **48-3/4 in (1238 mm)** | the top ring comes down to where the camera pipes must be |
| Top ring axis | 66 in (1.676 m) | **48-3/4 in (1.238 m)** | = column top, as in v3 |
| Camera pipes | on the top ring, axis about 67-2/3 in (1.719 m) | on the top ring, **axis 50-3/8 in (1.280 m)** | rail axis plus one pipe diameter (42 mm), as in v3 |
| Camera lens height | 1.64 m | **1.20 m** (47-1/4 in) | the clamp hangs the lens about 80 mm under the pipe axis, as in v3 (1.719 to 1.640) |
| Camera clearance (underside) | at least 59 in (1500 mm) | **at least 46 in (1168 mm)**; design about 46-3/4 in (1.187 m) | the 1.12 m software ceiling plus a 50 mm budget; the arm's own reach no longer sets it (see 3) |
| Lower ring | 24 in below the top ring, at 42 in (1.067 m) | 24 in below the top ring, **at 24-3/4 in (0.627 m)** | unchanged drop keeps the v3 brace geometry; see 3 for the reach consequence |
| Knee braces | eight, 22 in, sockets 15 and 19 in below the top rail | **unchanged** | the column still has 24 in between the top rail and the lower tee |
| Light bars | on the lower ring at 1.109 m, aimed up at a cover on the top ring at 1.80 m | on the lower ring at **0.67 m**, aimed up at a cover resting on the top ring and camera pipes at **about 1.36 m** (pipe axis plus pipe radius plus 60 mm, as `cell/build.py` places it; light-v3 ran at 1.36 m) | same bar-to-cover spacing within 60 mm (0.63 m against 0.69 m); the cover is now above the cameras by 0.1 m, which it must be (the cameras look down from under it) |
| Height off the floor | lower ring 77 in, top 104 in (2.64 m) | lower ring **59-3/4 in (1.52 m)**, top ring **84 in (2.13 m)**, camera pipes **86 in (2.19 m)**, cover about **89 in (2.25 m)** | tabletop at 35 in |
| Weight | about 230 lb | about **215 lb** | 69 in less column |
| Parts list | 14 pipes, 4 flanges, 4 side outlet elbows, 4 side outlet tees, 4 crossovers, 16 swivel sockets, ... | **unchanged** | only the cut list changes |

## 2. Cut list (every piece from a 10 ft pipe)

| Piece | Qty | v3 | v4 |
|---|---|---|---|
| Column | 4 | 66 in | **48-3/4 in (1238 mm)**, one per pipe; the four within 1/16 in |
| Top ring rail | 4 | 84 in | 84 in (2134 mm), unchanged, four pipes |
| Lower ring rail | 4 | about 84 in, measure in step 2 | unchanged |
| Camera pipe | 2 | 96 in | 96 in (2438 mm), unchanged |
| Brace | 8 | 22 in from the 54 in column offcuts | 22 in (559 mm); each column pipe now leaves a **71-1/4 in offcut, three braces each**: eight braces from three offcuts, one offcut spare |

## 3. Clearances, from the arm's kinematics (UF850 URDF, 0.20 m tool; the sim's clearance-v1 re-run is the check)

The tool tip lies on a sphere of about 1.13 m about the shoulder (0.364 m above the table): 0.39 m upper arm, 0.45 m
forearm, 0.09 m wrist to flange, 0.20 m tool. Its farthest horizontal reach at a height z is sqrt(1.13^2 - (z - 0.364)^2),
an upper bound that ignores joint limits (the sim's IK found 0.758 m at the v3 lower ring where this gives 0.885 m).

| part | height | tip's farthest reach at that height | part's nearest surface | reading |
|---|---|---|---|---|
| v4 lower ring rails (midpoints) | 0.627 m | 1.10 m (bound); **1.079 m by the sim's IK** (clearance-v1 on v4, PR #164) | 1.096 m from the centre | **reachable in practice**: 18 mm clear with the arm centred, 32 mm past the rail with the arm 50 mm off centre (the allowed base tolerance). v3's "beyond reach" guarantee is gone for the lower ring; the TCP boundary below is required, not optional |
| light bars (tops) | 0.67 m | 1.09 m (bound) | 1.096 m | as above |
| v4 top ring rails | 1.238 m | 0.72 m | 1.096 m | clear by 0.38 m |
| camera pipes (undersides) | 1.259 m | 0.66 m tool-up; tip reaches 1.25 to 1.30 m straight up | over the pile and the pads | **within reach of a tool-up pose; the 1.12 m ceiling refuses those** (code -920, stop for the operator) |
| camera undersides | 1.187 m | as above | over the pile and the pads | 67 mm above the 1.12 m ceiling |
| columns | 0 to 1.238 m | 1.07 m at the table | 1.56 m (corners) | clear |

Controls that make the lower ring safe: (a) the controller's reduced-mode TCP boundary planned for arm day (ARM-18 in the
ICD, docs/arm-day.md D) tightened from x, y within +-1100 mm to **+-1050 mm**, which keeps the tool tip 46 mm inside the
rail surface at every height; (b) the sorting loop never commands a tool-horizontal pose, its outermost targets are the
pads and the reject area at 0.70 m; (c) `clearance-v1.py` re-run on the v4 geometry (done, PR #164, results/area-7-frame-v4.md: 1.079 m at the ring height,
1.119 m at 0.25 m below it; the tool-up searches did not converge, as in v3, so the camera-pipe figures stay bounds). A new FMEA line under A3 (fixtures within reach): "lower ring within a tool-horizontal stretch at 0.63 m".

## 4. Build steps that change (numbering as in v3)

- Before you start, "Check overhead": the finished frame now stands about 87 in (2.2 m) off the floor; confirm nothing
  overhead is lower than 8 ft (2.45 m). Ladders are still needed for the top ring (2.13 m) but a step stool does.
- Step 1, fitting order on each column: unchanged (elbow, two swivel sockets, side outlet tee, flange).
- Step 2: slide each side outlet tee to 24 in below the top rail centre, unchanged. The column is 48-3/4 in, so the tee's
  rail socket centre lands 24-3/4 in above the tabletop; the flange sits in the remaining 24-3/4 in minus the tee.
  Braces: upper socket 15 in below the top rail, unchanged.
- Step 5: long-rail brace sockets at 19 in below the top rail, unchanged; they sit between the first brace socket and the
  tee as before.
- Step 6, camera pipes: unchanged (18 in each side of the arm centre, crossovers about 26 in from the column line).
- New step 7, cameras: hang each D455 (124 x 26 x 29 mm, 1/4-20 mount) from its clamp under the pipe, long side along
  the pipe, lens in line with the arm centre mark (plumb line to the seam mark), lens straight down. Check the body's
  underside is at least 46 in (1168 mm) above the tabletop and that the lens is 47 to 47-1/2 in (1195 to 1205 mm):
  shim the clamp if not. Tolerance +-10 mm in x and y.
- New step 8, cover and bars: the diffusing cover rests on the top ring and camera pipes (about 1.36 m); the four bars on
  the lower ring aim up and slightly inward as before. The camera bodies hang 0.1 m under the cover and 0.5 m above the
  bars, so the bars' light reaches the cover past them; expect faint shadow bands from the two camera pipes on the cover,
  to be measured on camera day and checked beforehand with `light-v3.py` on the v4 heights (GPU).

## 5. What this changes elsewhere (not done here)

- `cell/geometry.py`: `COLUMN_HEIGHT = inches(48.75)`, `CAMERA_MIN_UNDERSIDE_Z = inches(46)`, `OVERHEAD_CAMERA_Z = 1.2`
  (`TOP_RING_Z`, `LOWER_RING_Z`, `CAMERA_PIPE_Z`, `LIGHT_BAR_Z` follow); the cover height in `cell/build.py`
  (`CAMERA_PIPE_Z + PIPE_R + 0.08` already follows); tests that pin 1.64 m, 1.719 m or 0.56 px/mm. Carried by PR #156
  or issue #162.
- `clearance-v1.py` and `light-v3.py` re-run on the v4 geometry (GPU, issue #162).
- PLAN.md "The cell, as the sim will build it" table: updated with this file.
- docs/camera-day.md sections 1.3, 1.4, 3.1 and docs/cell-decisions.md decisions 4 and 28, and the ICD rows: after the
  owner's review of the v1 documents (decision 2026-12-21: review as written), as v2.
- The v3 .docx: the owner revises it from sections 1, 2 and 4 above; nothing in the parts list changes.

## 6. Open

- Lower ring: decided twice. Morning 2026-12-21, kept at 0.627 m with the TCP boundary as the guard. Evening
  2026-12-21, after the tool stack was measured (PR #169: F/T sensor 61.6 mm plus the 3 mm stand plate; the Phase 2
  review, PR #180, put the ring 48 mm inside a tool-horizontal stretch by the kinematic bound), the owner kept it at
  0.627 m again: the +-1050 mm boundary guards it only while the controller holds the full per-tool TCP offset (cup
  on the stand 264.6 mm, vacuum gripper 191.1 mm), so the configuration read-back (#103, #107) must refuse a wrong
  offset before the arm runs in this frame. The 17 in drop (0.81 m, 54 mm clear) is rejected. Columns can be cut.
- The lighting at the lower cover height: measured by light-v3 on v4 (PR #164): table mean 204, std 6, no saturation,
  no pipe bands.
- The D455's clamp and the exact lens offset under the pipe: measured on camera day; the 80 mm is the v3 D435 figure.
