# area-7: frame v4 clearance and lighting re-runs (#162)

Frame v4 (docs/frame-build-v4-2026-12-21.md): scripts `clearance-v1.py` and `light-v3.py`, unchanged, run on the
lowered geometry. Logs `logs/clearance-v1-frame-v4.log`, `logs/light-v3-frame-v4.log`; images
`figures/light-v3-<cover>-<camera>-frame-v4.png`. GPU lock held as `issue-162-v4`; clearance-v1 took 11.8 min
from queueing to exit (wait included, the lock was free soon after the start), light-v3 14.6 min.

## Heights used (cell/geometry.py at run time)
Columns 48.75 in = 1.238 m (top ring axis 1.238 m); camera pipe axis 1.280 m (underside 1.259 m); camera lens 1.20 m
(underside 1.188 m); lower ring axis 0.627 m (rail underside 0.608 m, rails 1.097 m from centre); minimum camera
underside 46 in = 1.168 m. light-v3 puts the flat cover at pipe axis + pipe radius + 0.06 m = **1.36 m** (the frame doc
says about 1.30 m; 60 mm higher than the doc), bars on the lower ring.

## clearance-v1 (arm: uf850, 0.20 m tool), v4 against v3 (results/phase-1-cell.md)
| RESULT | v3 frame | v4 frame |
|---|---|---|
| tool tip farthest, horizontal, 0.30 m height | 1.118 m | 1.118 m (same, no frame part nearer than columns at 1.559 m) |
| tool tip farthest at the lower ring height | 0.758 m (ring at 1.067 m) | **1.079 m** at z 0.627 m (arm body to 0.747 m up) |
| tool tip farthest 0.25 m below the ring | 0.998 m | **1.119 m** at z 0.376 m |
| rail inner surface from centre | 1.097 m | 1.097 m |
| margin to rail, ring height, arm centred | +0.098 m (0.048 m at 50 mm off) | **+0.018 m** (see below) |
| tool up under a camera pipe / over the arm | not run: IK could not reach (datasheet tip 1.414 m) | "not even the first value reached" (both), IK again could not turn the tool up |
| camera pipe underside / camera underside | 1.627 m / n.a. | 1.259 m / 1.188 m |

The script's own verdict line says "at ring height the tool tip gets out to 1.119 m ... leaves -0.022 m"; it uses the
0.25 m-below figure (1.119 m) for the ring, not the ring-height figure. The ring-height figure is 1.079 m, so the
margin to the rail's inner surface (1.097 m) at z = 0.627 m is +0.018 m centred, and -0.032 m with the arm 50 mm off
centre. Both are far inside the document's 2 in rule; the tip at 0.376 m is below the ring (rails at 0.608 to 0.646 m)
and does not meet it.

Reading:
- The tool tip reaches the lower ring height out to 1.079 m: 18 mm short of the rail inner surface with the arm
  centred. The frame doc's upper bound was 1.10 m; the IK finds 1.079 m, lower by 21 mm (so it confirms the "most
  likely clears" reading but only barely, not the 0.1 m margin the doc guessed). With the arm 50 mm off centre the
  tip would pass the rail surface. The ARM-18 +-1050 mm TCP boundary keeps the tip 47 mm inside it.
- Camera pipes (undersides 1.259 m) and camera undersides (1.188 m): not tested by IK (tool-up search failed to
  start in both runs, same limitation as v3). Kinematic bound from the doc: tip straight up reaches 1.25 to 1.30 m,
  so a tool-up pose could touch them; the 1.12 m software ceiling (cell/arm.py) refuses those poses. Not confirmed
  by this run.
- The frame is built without collision in this script, so nothing "collided"; only these distances are evidence.

## light-v3 (path traced 32 spp x 24 frames, bars pointing up), v4 against v3
| cover | table mean / std v3 | table mean / std v4 cam1 | v4 cam2 | saturation (any phone) |
|---|---|---|---|---|
| none | 37 / n.a. | 49 / 4 | 53 / 3 | 0.0 % |
| flat | 183 / 9 | 204 / 6 | 205 / 6 | 0.0 % (brightest 229 mean on the white phone, max 231) |
| pitched | 171 / 9 | 194 / 7 | 194 / 6 | 0.0 % (brightest phone mean 217, max 223) |

Dark glossy phones (flat cover, cam1): means 93, 51, 38, 45, 131 against 20 to 45 mostly in v3; the two phones nearest
a camera foot mirror the lit cover (131, 93).

Bands from the camera pipes: none visible. The table image under cam1 (figures/light-v3-flat-cam1-frame-v4.png) is
smooth with the vignette falling off toward the corners; table std is 6 (v3: 9), so the evenness is better, not worse.
The pipes sit between the cover and the bars' line to the table, but the cover diffuses and the bars are 0.69 m under
it. Side view `figures/light-v3-flat-side-frame-v4.png` shows the cover resting just above the pipes. Not measured
on a real cover, as the frame doc says.

## Test changes (cell/geometry.py, tests)
None in this PR after the rebase of 2026-12-21: the frame v4 constants (`COLUMN_HEIGHT` 48.75 in, `CAMERA_MIN_UNDERSIDE_Z`
46 in, lens 1.2 m) and the D455 optics (87 deg) landed with PR #156, and the four tests that failed on this branch's first
commit (which had the v4 heights with the D435's 69.4 deg: a 1.66 x 0.935 m footprint) pass with the D455's 2.28 x 1.28 m
footprint at 1.2 m. On the rebased branch: 1063 passed, 25 skipped (`~/env_mujoco/bin/python -m pytest -q tests`).
The clearance and lighting runs below were made on the first commit's geometry; the frame heights are the same as on the
merged base, and neither run depends on the camera optics (clearance-v1 moves the arm against the pipes; light-v3 reads
the table under the cover with the scene cameras), so the rows stand.

## Hand-over
Done: both re-runs on the v4 heights, numbers above. The tool tip reaches the lower ring height out to 1.079 m,
18 mm inside the rail surface (1.097 m) with the arm centred; 1.119 m is reached 0.25 m below the ring. The lighting
is even (table mean 204, std 6, flat cover; 194, std 6 to 7 pitched; no saturation) and no pipe bands show. Not done:
the tool-up search still cannot start, so the camera pipe and camera clearance is a kinematic bound only; the four
failing tests above; the cover height in light-v3 is 1.36 m, not the doc's 1.30 m. Next step starts at deciding
whether the 18 mm lower-ring margin needs a lower-ring change (raise it, narrow the rails, or tighten the TCP boundary
as the frame doc proposes) and at the calibration pose counts for the 1.2 m camera.
