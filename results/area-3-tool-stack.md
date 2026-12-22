# Area 3: the tool stack and the wrist D405 on the UFACTORY camera stand (issue #168, 2026-12-21)

> **Corrected 2026-12-22, see results/area-3-plate-correction.md.** Wrong here: the D405 pose (51.5, -9, 83.9) mm and its
> "slot pair" (section 1), the plate sliding 4 mm on "8 mm slots", the gripper as one box, "hides 82 to 97 % of the refine
> patch" (sections 3, 4) and "overlaps by 5 to 7 mm" (section 7). The tool lengths (126.5, 176.3 mm), the sensor's 61.6 mm
> and the plate's 3 mm stand.

Branch `issue-168-tool-stack`. Code: `cell/tools.py` (ToolStack, `STACK`), `cell/geometry.py` (the D405 pose),
`cell/arm_sim.py` (stand geometry, camera prim), `cell/calibration.py` (`nominal_wrist_camera`). Tests
`tests/test_tool_stack.py`. GPU runs `wrist-view-v1.py`, `clearance-v2.py`, `scenario-v1.py` through
`scripts/tool-stack-runs-v1.sh` (run from a detached snapshot of commit 56df469).

## Why
Owner question 2026-12-21: does the sim use the exact UFACTORY bracket geometry for the D405, and are the F/T sensor
and the effectors modelled correctly? They were not: the wrist camera was a point 60 mm along flange x in the flange
plane, the F/T sensor height `None` and in no tool, the tools boxes with catalogue lengths.

## 1. What the stand CAD says (measured)
`scripts/step-holes-v1.py docs/vendor/ufactory-camera-stand-AD1100V1-20250717.STEP` (cadquery 2.x venv), re-run here.
CAD frame: plate in the x-z plane, y the thickness.

| feature | CAD reading | in the flange frame |
|---|---|---|
| plate | bbox x -61.94..13.06, z -298.21..-185.21, y 127.43..130.43 | 75.0 x 113.0 x 3.0 mm, flat on the flange face |
| ISO 9409-1-50-4-M6 slots | counterbores r 6.3 at x -42.12 / -6.76, slot ends z -244.40/-236.37 and -209.04/-201.02 | 35.36 mm square (50 mm PCD), slots 8 mm long: the plate shifts +-4 mm along its length; flange axis at CAD (x -24.44, z -222.71) |
| plate extent from the flange axis | z -298.21 / -185.21 | 75.5 mm on the camera tab side, 37.5 mm on the other, 37.5 mm each side across |
| D405 M3 pair (the one used) | r 1.6 slots at x -34.46..-32.42 and -16.46..-14.42, z -274.19 | 18.0 mm apart across the tab, **51.48 mm** from the flange axis, each slot +-1.02 mm across |
| D435 M3 pair | r 1.6 slot arcs at x -46.94 / -1.94, z -291.23 and -289.19 | 45.0 mm apart across the tab, slot from 66.5 to 68.5 mm radial (centre 67.5); UFACTORY's own demo measured the D435 colour centre at 67.1 mm radial, -31.1 mm lateral, 21.6 mm axial, yaw 91.1 deg (`EULER_EEF_TO_COLOR_OPT`) |
| a second 18 mm M3 pair | r 1.6 / 1.5 round holes at x -33.44 / -15.44, z -291.23 | 18.0 mm apart at **68.52 mm** radial. Not named in the CAD. A 42 mm D405 centred there would overhang the 75.5 mm tab by 14 mm, so it is taken as not the D405's; the datasheet (M3 pitch and place on the body) settles it |

The D405's back M3 pair is 20.0 mm apart (RealSense D400 datasheet, March 2026, figure 10-14), centred on the body:
it fits the 18 mm slot pair at 51.48 mm at the slots' outer ends (the slots span 16.0 to 20.04 mm), and does not fit
the round 18 mm pair at 68.52 mm. So the 51.48 mm pair is the D405's.

The pose used, `cell/geometry.py` `WRIST_CAMERA_OFFSET` (flange frame, z along the tool out of the flange face, to the
D405 depth origin, from the face the stand sits on; `ToolStack.camera_offset` adds the F/T sensor's 61.6 mm):

| quantity | value | source |
|---|---|---|
| radial (flange +x, the stand's long tab) | 51.5 mm | stand CAD (51.48), slot pair centre; the plate's 8 mm ISO slots let it shift +-4 mm |
| lateral (flange y) | **-9 mm** | datasheet table 4-22: left imager (depth origin and colour) 9 mm from the 1/4-20 centreline, which is the body centreline (bottom view, figure 10-14); the sign follows from the yaw below |
| axial from the stand face | **22.3 mm** | 3 mm plate + 23 mm body (table 3-54) - 3.7 mm: the D405's depth start point is 3.7 mm behind the front glass (table 4-17) |
| axial from the flange face | **83.9 mm** | + the F/T sensor's 61.6 mm |
| yaw | 90 deg: image x along flange +y, image y along flange -x (toward the flange axis), optical axis along flange +z | ASSUMED: UFACTORY's D435 demo on the same stand measured 91.1 deg. The camera turned 180 deg (cable the other way) puts the imager at +9 mm and flips the image; the plate can also be bolted in four quarter turns (tab along flange +x assumed). Hand-eye on bench day settles both |
| distance off the tool axis | 52.3 mm (legacy 60.0 mm) | |

Legacy, every run before this branch: (60, 0, 0) mm, yaw 0 (image x along flange x), in the flange plane.

## 2. The stack in code
`cell/tools.py`: flange -> F/T sensor (`FT_SENSOR_HEIGHT_M` = 61.6 mm, from the vendor STEP, to confirm on the real
sensor; section 7) -> stand plate (`STAND_PLATE_M` 3 mm) -> tool.
`ToolStack.mount_m` (F/T + plate) is added to every tool_length by `on_stack(spec)`; `camera_offset` adds the F/T
height to the camera's axial offset; `plate_box()` and `camera_body_box()` sit on top of the F/T sensor. One constant:
setting `FT_SENSOR_HEIGHT_M` moves every tool_length, the TCP (SimArm's cup joints and the mirror's controller TCP
offset), the wrist camera and the stand geometry on the "stand" stack (`test_one_constant_moves_the_whole_stack`).

The switch: `STACK=legacy` (default) or `STACK=stand`. SimArm reads it at construction (or takes `stack=`), and so do
`nominal_wrist_camera()` and `clearance-v2.py`. Legacy is bit for bit today's geometry: `on_stack` returns the very
same spec, the camera prim's matrix is the old one (rows x, -y, -z of the identity), no new prims.

On "stand" SimArm builds `link6/tool/stand/ft_sensor` (a 77.6 mm cylinder, 61.6 mm long), `link6/tool/stand/plate`
(113 x 75 x 3 mm, centred 19 mm toward the tab) and `link6/tool/stand/d405` (42 x 42 x 23 mm, its back on the plate's
tool face, centred at 51.5 mm), all with a CollisionAPI as the vacuum pad's body has. On "stand" `on_stack` also swaps
the catalogue estimates for the vendor-CAD values where the STEP gave them (`CAD_TOOLS`: the vacuum gripper's length,
body and cup layout, the Gripper G2's length; section 7); legacy keeps the estimates. Under `link6/tool` they are part of the ceiling check's hull
(`SimArm.link_fk`, the "tool" part). The tool's own geometry starts at the plate's tool face. The camera prim sits at
the depth origin, 3.7 mm behind the body's front face, inside the prim's 10 mm near clip, so the body and the plate
never show in its own image (`test_stand_geometry_does_not_hide_the_camera`; the render below checks it).

Callers of `cell.build.level_local` (cell-v3.py, phones-v2.py, the attic) are pinned to `WRIST_CAMERA_OFFSET_LEGACY`:
that helper places a levelled camera with a world offset, which the stand pose (z along the tool) does not fit.

## 3. What the stack changes, numbers only (no default changed)
H = 61.6 mm (F/T sensor, vendor STEP), mount = H + 3 mm = 64.6 mm.

| quantity | where | legacy | stand |
|---|---|---|---|
| TOOL_LENGTH_MAX (the 0.20 m cup) | cell/geometry.py | 0.200 m | 0.2646 m |
| tool_length cup30 / vacuum5 / fingers / bio | cell/tools.py | 200 / 95 / 172 / 160 mm | 264.6 / 191.1 / 240.9 / 224.6 mm (vacuum5 and fingers from their STEPs, 126.5 and 176.3 mm own length; cup30 a design; bio the old estimate, and the wrong shape: its fingers are perpendicular to the tool axis, section 7, re-modelled by #167) |
| TCP offset on the controller (MirrorArm, IK oracle, the real arm), cup | `set_tcp_offset` | 200 mm | 264.6 mm |
| flange height at a tool-down TCP pose, cup | everywhere | TCP + 200 mm | TCP + 264.6 mm |
| wrist camera height at the loop hover (TCP 150 mm), cup | SortSettings.hover_mm | 350 mm | **330.7 mm** (TCP + 200 + 3 + H - H - 22.3: independent of H) |
| camera range to a 0.10 m pile top at the hover | | 250 mm | 230.7 mm |
| pre-scan TCP z for a mound top t (cell/topness.py prescan_poses: z = max(0.15, t + 0.35 - tool_length)) | | max(0.15, t + 0.150) | max(0.15, t + 0.085) |
| pre-scan camera range with that formula, t = 0.05 / 0.10 / 0.30 m | | 0.350 m | **0.281 / 0.266 / 0.266 m** (the flange still lands at t + 0.35 m; the D405 sits 83.9 mm toward the TCP) |
| pre-scan TCP z that keeps the 0.35 m camera range | | t + 0.150 m | t + 0.169 m (flange t + 0.434 m, 84 mm higher than today) |
| tip sphere about the shoulder (frame-build-v4 section 3) | docs | 1.130 m | 1.195 m |
| bound reach at the v4 lower ring (0.627 m) / light bars (0.67 m) / top ring (1.238 m) / table | docs | 1.099 / 1.088 / 0.716 / 1.070 m | 1.165 / 1.155 / 0.814 / 1.138 m |
| sim IK reach, tool horizontal, at the lower ring height / 0.25 m below it | docs, clearance-v1 on v4 | 1.079 / 1.119 m | 1.144 / 1.184 m (flange reach + 64.6 mm; clearance-v2 below) |
| lower ring rail (1.096 m from the centre): arm centred / 50 mm off centre | docs | 17 mm clear / 33 mm past | **48 mm past / 98 mm past** |
| tip inside the rail at the +-1050 mm TCP boundary (ICD ARM-18) | | 46 mm | 46 mm if the controller's TCP offset carries the 64.6 mm; **18.6 mm past the rail** if it is left at the bare tool |
| highest point of a routine sort | results/area-3-quad-ceiling.md | 0.903 m (link3) | link3 is upstream of the flange: unchanged; the tool's own top (flange + sensor) rises 64.6 mm at every TCP pose (GPU runs below) |

Vacuum gripper (vacuum5), the biggest tool change in the stack: the STEP's 126.5 mm against the 95 mm estimate,
**+31.5 mm** of its own, on top of the stack's 64.6 mm, so **+96.1 mm** in all. The three columns separate the two: legacy
(today's estimate, no stack), the real tool without the stack, the real tool on the stand. Arithmetic as in the rows
above; the wrist-view numbers are measured (section 4).

| quantity (vacuum5) | legacy (95 estimate) | real tool, no stack (126.5) | stand (126.5 + 64.6 = 191.1) |
|---|---|---|---|
| TCP offset on the controller / `tool_length_mm` | 95 mm | 126.5 mm | **191.1 mm** |
| flange at the loop hover (TCP 150 mm) / at a bare-pad set-down (TCP 16 mm) | 245 / 111 mm | 276.5 / 142.5 mm | 341.1 / 207.1 mm |
| wrist camera at the hover: height, range to a 0.10 m pile top | 245 mm, 145 mm (camera at the flange) | 276.5 mm, 176.5 mm | 257.2 mm, 157.2 mm (D405 83.9 mm toward the TCP; measured 256 mm) |
| arm and tool in the wrist image at the hover: whole image / refiner's 120 px patch (wrist-view-v1, 5 views) | 40.2 % / 96.7 % | not run | 31.6 % / 81.7 % |
| pre-scan TCP z for a mound top t (`prescan_poses`) | max(0.15, t + 0.255) | max(0.15, t + 0.2235) | max(0.15, t + 0.1589) |
| pre-scan camera range with that formula | 0.350 m | 0.350 m | 0.266 m (the flange still lands at t + 0.35 m) |
| pre-scan TCP z that keeps 0.35 m range | t + 0.255 m | t + 0.2235 m | t + 0.2428 m (flange t + 0.434 m) |
| tip reach, tool horizontal, at the lower ring height / 0.25 m below (v4 frame, sim IK flange reach 0.879 / 0.919 m from the clearance-v1 row above) | 0.974 / 1.014 m | 1.006 / 1.046 m | 1.070 / 1.110 m |
| lower ring rail (1.096 m): arm centred / 50 mm off centre | 122 / 72 mm clear | 90 / 40 mm clear | **26 mm clear / 24 mm past** |
| tip past the +-1050 mm TCP boundary (ICD ARM-18) if the controller keeps the 95 mm estimate | 0 (46 mm inside the rail) | tip 31.5 mm beyond the TCP: 14.5 mm inside the rail | tip 96.1 mm beyond the TCP: **50.1 mm past the rail** |
| real-arm ceiling check (`pose_heights_mm`) with `tool_length_mm` left at 95 | exact | flange computed 31.5 mm low | flange computed **96.1 mm low**: every flange-limited margin overstated by 96.1 mm |
| worst case for TOOL_LENGTH_MAX and the docs' reach rows | the cup (0.200) | the cup (0.200) | the cup (0.2646): the vacuum gripper stays shorter, so the bound rows above still hold |

So with the vacuum gripper, the two numbers that must be right on the controller are the same as for the cup, but the
error if they are left at today's value is larger: the TCP offset (191.1, not 95) and `tool_length_mm`. Left at 95,
the tip ends 50 mm past the lower ring rail at the reduced-mode boundary, and the ceiling check reads the flange 96 mm
low. The vacuum gripper's body also hides most of the refiner's patch at the hover on both stacks (82 to 97 %): the
wrist view through a vacuum5 is close to useless for the refine step. That is for #167 and the owner, not a change here.

The pre-scan rows, carefully: `prescan_poses` puts the camera on the flange (TCP + tool_length). With tool_length on the
stack the flange still lands at t + 0.35 m (so the pose's flange, and its ceiling margin, are unchanged), but the D405
sits H + 22.3 mm = 83.9 mm toward the TCP from the flange, so its range is 0.266 m, and at low mounds the 0.15 m TCP
floor takes over (0.281 m at t = 0.05). To keep the 0.35 m range the formula would subtract the camera's axial offset
from tool_length (0.1807 m for the cup): TCP at t + 0.169 m, flange at t + 0.434 m. For #161's 12 in pile (t = 0.30 m)
the pre-scan flange goes from 0.650 m to 0.734 m. That is a loop-path change: not made (section 5). The D405's
working range (about 7 to 50 cm) covers both.

The lower-ring rows: the frame-build-v4 controls stand as written (the loop never commands a tool-horizontal pose; its
outermost targets are 0.70 m out), but the "18 mm clear with the arm centred" reading becomes 48 mm past with the
sensor and plate, so the reduced-mode TCP boundary is now the only thing keeping a jogged or mis-planned tool off the
lower ring, and it does so only with the full 264.6 mm (cup) TCP offset in the controller. For the owner (ICD ARM-18).

### The 1.12 m ceiling (cell/arm.py DEFAULT_CEILING_Z_M, not changed)
The derivation (quad underside 1.17 m less 50 mm: 20 mm as-built, 20 mm hose and cable dress, 10 mm model error) is a
world bound and does not depend on the tool, so it stays 1.12 m. What the stack changes is what the checks see:
- Sim backend (`SimArm.link_fk`): on "stand" the sensor, the plate and the D405 body are in the tool's hull.
- Real-arm and Viam backends (`cell.arm.pose_heights_mm`): only the TCP and the flange, the flange found from
  `tool_length_mm`. (a) A `tool_length_mm` left at 200 puts the computed flange **64.6 mm low**: every flange-limited
  margin overstated by 64.6 mm. With the right 264.6 mm it is exact. (b) Parts above the flange centre in a tilted
  pose: the stand's tab now sits 61.6 mm down the tool axis, so it stays below the flange centre up to 36 deg of tilt
  (29 mm below at the loop's 20 deg tool-tilt limit); the sensor's rim (38.8 mm radius, starting at the flange face)
  rises 13.3 mm at 20 deg, about what the flange's own rim already rises, slightly over the 10 mm model allowance.
  Tilted poses happen only at the pile (TCP near 0.15 m). So the ceiling would stay 1.12 m on every backend, provided
  `tool_length_mm` carries the 64.6 mm.
- The 20 mm hose and cable dress allowance now also covers the D405's USB cable and the sensor's cable over the stand.

## 4. GPU runs, legacy against stand
All HEADLESS=1 under `scripts/with-gpu-lock.sh` (`scripts/tool-stack-runs-v1.sh`), from commit 916e8b2. Logs in
`logs/`, figures in `figures/`, scenario rows in `results/scenarios/` (`@legacy` and `@stand`; the untagged baseline
rows were left alone).

**Wrist view at the pile hover** (`wrist-view-v1.py`, clutter seed 100, TCP 150 mm over the four highest phones and
the pile centre; share of the 1280 x 720 image, and of the refiner's 120 px patch around the target, that is arm or
tool; `logs/wrist-view-v1-<stack>-<tool>.log`, `figures/wrist-view-v1-<stack>-<tool>-<i>.png`):

| tool | stack | camera height at the hover | image covered | patch covered | targets in the image |
|---|---|---|---|---|---|
| cup30 | legacy | 349 mm | 8.6 % | 13.8 % | 5/5 |
| cup30 | stand | 330 mm | **3.0 %** | 16.7 % | 5/5 |
| vacuum5 | legacy (95 mm) | 244 mm | 40.2 % | 96.7 % | 5/5 |
| vacuum5 | stand (191.1 mm) | 256 mm | 31.6 % | 81.7 % | 5/5 |

The D405 on the stand sees less of the tool overall (it hangs 83.9 mm down the tool, beside it, rather than at the
flange 60 mm out), but slightly more of the patch with the cup, because the target now lands at pixel (656, 472)
rather than the centre (515, 357): the camera is 52 mm off the tool axis and turned 90 deg, so the TCP's point is
off centre in its image. The stand's own plate and body never show (the camera sits inside its body, inside the near
clip; checked in `tests/test_tool_stack.py`).

**Clearance** (`clearance-v2.py`, the clearance-v1 searches with the tool tip at 0.20 m + the mount;
`logs/clearance-v2-<stack>.log`): the arm's own poses are the same (the flange reaches the same points); the tip goes
65 mm farther. Tool horizontal at the lower ring height: tip 0.758 to 0.823 m from the centre; 0.25 m below the ring:
0.998 to **1.063 m, 34 mm inside the 1.097 m rails with the arm centred and 16 mm past them 50 mm off centre**
(legacy: 98 and 48 mm inside). The stand plate and D405 corners reach z 1.138 m at the ring-height search (the
flange's own 1.121 m is the arm's top there): 18 mm above the 1.12 m ceiling in a pose the loop never commands
(tool horizontal, flange at the ring), so a manual or jogged move there would trip the sim's ceiling check through the
D405, not through the arm. At table height the tip reaches 1.183 m (legacy 1.118), the columns at 1.559 m keep 0.376 m.

**Scenarios** (`scenario-v1.py`, seed 100; high40 runs are both cut short by the 1380 s wall budget, so their counts
are per the same wall time, not per pile):

| scenario | stack | picks ok | skipped at the hover | operator items | wrist `not_seen` events | -920 refusals | other |
|---|---|---|---|---|---|---|---|
| clutter | legacy | 12/12 | 20 (18 covered) | 2 | 0 | 0 | 9 of 10 phones on a pad; no fault |
| clutter | stand | 6/12 | 9 (7 covered) | 3 | 0 | 0 | **stopped at pick 21 on a -913 set-down fault**; 2 drops in transit, 3 descent-gate closes; 8 of 10 on a pad |
| high40 | legacy | 24/26 | 32 (23 covered) | 20 | 0 | 0 | 2 seals timed out; 24 of 40 on a pad, 2 on unknown |
| high40 | stand | 14/14 | 41 (26 covered) | 24 | 0 | 0 | 1 on a wrong pad (lumia_920 on google-1); 17 of 40 on a pad |

What changes with the stand, read with care (one seed each):
- No -920 (ceiling) refusals and no wrist `not_seen` events on either stack: the stack's taller tool does not reach
  the ceiling in a routine sort, as section 3 expected.
- Skips at the hover rise on high40 (41 against 32, 13 against 8 of them "the second look at the re-hover"): the
  D405's view is off the tool axis on the stand, and the re-hover check was built for a camera at the flange, so this
  is most likely a perception effect of the camera pose rather than of the tool length (not tested); on clutter the
  stand skipped fewer (9 against 20).
- The clutter stand run stopped on a -913 set-down fault; the next paragraph traces it to trajectory
  nondeterminism, not to the stack's mass, contact, camera pose or set-down height.

**The -913 set-down fault on the first clutter stand run, and its cause.** At pick 21 (a droid_razr to pad
motorola-1, commanded TCP z 16.2 mm, the same target legacy reached at that pad: stopped 16.3) the arm ended
5.5 mm low and 6.6 mm aside; the joints had run past the oracle's last knot (J2 -26.2 against -25.6 deg, J3 -46.2
against -46.4) and the 3 s settle timed out with 11.5 mm still to go, so the set-down check refused to release and the
loop stopped, as it should (`logs/scenario-v1-clutter-100-stand.log`). What it is not, from that log:
- not the camera pose moving the pick point: the commanded TCP was right and the held phone sat centred on the cup
  (2.2 mm above the pad, tilt 0); a perception offset would put the target, not the arm, in the wrong place;
- not the extra tool length moving the set-down height: the target was the same 16.2 mm on both stacks (the set-down
  is a TCP target; the controller's offset carried the 264.6 mm).
That left the stand adding load (its colliders carry PhysX's density mass, about 0.36 kg, at the wrist) or contact (the
D405 body or plate touching something). A test switch (`STAND_PHYSICS`, default unchanged) and four more clutter seed
100 runs (`scripts/tool-stack-runs-v1.sh diag`, `logs/scenario-v1-clutter-100-{legacy-r2,stand-collide,stand-massless,stand-visual}.log`):

| run | picks ok | -913 fault | drops in transit | descent-gate closes | same trajectory as |
|---|---|---|---|---|---|
| legacy, first | 12/12 | no | 0 | 0 | - |
| legacy, repeat | 11/13 | no | 2 | 0 | differs from the first legacy run |
| stand, first (colliders, density mass) | 6/12 | **yes**, pick 21 | 2 | 3 | stand massless, line for line |
| stand, repeat (the same settings) | 10/14 | no | 3 | 1 | stand visual, line for line |
| stand, massless colliders (1 g each) | 6/12 | **yes**, identical: TCP (267.0, -366.6, 10.7) | 2 | 3 | stand first |
| stand, no colliders | 10/14 | no | 3 | 1 | stand repeat |

So the stand's mass and contact do not decide it: the massless run reproduced the fault exactly, and a plain repeat
with the full colliders did not have it. The runs fall into one of two trajectories, A or B. They split before pick 11
(different detector boxes picked), whatever the stand physics; legacy shows the same run-to-run spread (its repeat
differs from its first run). In trajectory B the stand sets down at motorola-1 twice without a fault (stopped 15.2 for
15.1, 22.9 for 24.1). The fault is an intermittent failure of the sim arm to settle at one particular set-down (the
descent ends at J5 -20.8 deg, that run's closest approach to the wrist singularity at J5 = 0, with a phone on the
cup), caught by the -913 check as designed. Whether the stand makes it more likely (the longer TCP puts the wrist
nearer that singularity for the same TCP target: J5 is roughly J3 - J2 for a tool-down pose, not computed per pad
here) needs a rate over several seeds, not one seed run four times: 0 of 2 legacy runs and 2 of 4 stand runs, all in one
trajectory. Transit drops happen on both stacks (2 on the legacy repeat), so they are not a stack effect either.

## 5. Default (an owner decision; FMEA row drafted, not applied)
The default stays `legacy`. Flipping it to `stand` would change loop paths: the pre-scan pose's TCP height (the formula
uses tool_length: 64.6 mm lower for the same flange, the camera range 0.266 m instead of 0.35 m), the flange's height
against the ceiling at every pose (+64.6 mm), and on the vacuum and jaw tools the TCP itself (the CAD lengths).
Draft row for docs/fmea-review-2026-12-20.md section L (next to P11), for the owner:

| ID | Failure mode | Cause | Effect | Sev | Mature cell | This cell needs | Handling | Test | Measured | Status |
|---|---|---|---|---|---|---|---|---|---|---|
| P11b | Tool stack not in the TCP offset or the geometry | F/T sensor (61.6 mm, vendor STEP) and camera stand plate (3 mm) between flange and tool; D405 on the stand's tab, 83.9 mm down the tool axis and 52 mm off it; vacuum gripper 126.5 mm, not the 95 mm estimate | TCP off by 64.6 mm (more on the vacuum gripper) along the tool if the controller's offset is the bare tool: picks and set-downs at the wrong height, the real-arm ceiling check's flange 64.6 mm low, the +-1050 mm TCP boundary letting the tip 18.6 mm past the lower ring; pre-scan range 84 mm short | B | Tool data from the vendor CAD in the controller's TCP and payload, verified by a touch-off | the controller TCP offset = tool + 64.6 mm, verified by a touch-off on bench day; `RealArm(tool_length_mm=...)` the same; `STACK=stand` as the sim default; pre-scan formula from the camera's axial offset | cell.tools.ToolStack (one constant, FT_SENSOR_HEIGHT_M; CAD_TOOLS) | tests/test_tool_stack.py | results/area-3-tool-stack.md section 4 | sim-only; default legacy until the owner flips it |

## 6. ICD and bench
docs/icd-cell-v2.md (PR #166 merged before this PR) carries the change as change-log entry 12: CAM-09 (design pose),
ARM-15 (TCP offset = own length + 64.6 mm), ARM-16 (stand plate about 40 g, D405 58 g), ARM-18 (the lower ring is 48 mm
within a tool-horizontal stretch; the ±1050 mm boundary holds only with the full TCP offset), FT-11 (stack order and
61.6 mm). No Exists letter changed, so section 1's counts stand.
- docs/arm-day.md E still says "60 mm off the tool axis along the flange's x (`WRIST_CAMERA_OFFSET`)": now 51.5 mm
  out on the stand's tab, 9 mm across, 83.9 mm down the tool axis. Not edited here (a held pre-hardware document).
- Real-arm scripts that call `nominal_wrist_camera()` without `stack=` get the legacy pose unless `STACK=stand` is set.
- Bench day: a caliper on the F/T sensor (61.6 mm), a touch-off for the TCP, the D405's fit beside the tool (section 7).

## 7. Vendor files (read 2026-12-21; `~/vendor-cad/ufactory/`, index docs/vendor/README.md)
Read with cadquery (python -I, readers in this session's scratchpad: an overall survey, ISO pilot and bolt-circle
finder, small-hole lister), the manuals with pdftotext -layout and pdftoppm.

| item | reading | used |
|---|---|---|
| F/T sensor AI1500 STEP | one fused solid with its adapter, 77.6 mm across, 63.6 mm overall; robot mounting face z 62.7 (a 2 mm Ø30.5 pilot boss below it to z 60.7), tool face z 124.3 (raised disc, Ø31.5 pilot hole, chamfer to Ø33.5): **61.6 mm flange to flange** | `FT_SENSOR_HEIGHT_M = 0.0616`, to confirm on the real sensor |
| F/T sensor manual v2.7.0 | no dimensioned drawing; 600 g including the adapter | mass already in `FT_SENSOR_MASS_KG` |
| D400 datasheet (March 2026) | D405 42 x 42 x 23 mm, 58 g (table 3-54); depth start 3.7 mm behind the front glass (table 4-17); left imager 9 mm from the 1/4-20 centreline (table 4-22); back M3 pair 20.0 mm apart, centred (figure 10-14) | camera pose, section 1 |
| Vacuum Gripper AS1200 STEP | 75.0 x 131.5 x 91.6 mm with a 5 mm Ø31.5 pilot boss; mounting face (74.4 x 71 mm) to the cup lips **126.5 mm** (estimate 95); body 106 mm long; five cups, 31 mm lips, centre on the mounting axis, corners at (+-18.0, +-26.45) mm (estimate +-22, +-22); M6 slots at +-31.5 mm on one axis | `CAD_TOOLS["vacuum5"]` on "stand" |
| Gripper G2 AG1200 STEP (with fingers) | 130.9 x 181.3 x 75.0 mm; tool axis STEP +y, jaw axis STEP x; mounting face the Ø74.4 ring at y -41.5 (the Ø31.5 recess bottom at -39.5 is 2 mm deeper; a Ø30.5 spigot to -46.5); the body shell ends **104 mm** below the face, fingers alone from 136.3; mounting face to the pad ends **176.3 mm** at the modelled 29.2 mm opening; the manual's L = 121.606 + sqrt(55^2 - (0.5 d - 8.997)^2) gives the same, so L = 168.6 / 167.0 mm at a 75 / 80 mm opening; pads 32 x 40 mm; body section up to 109.6 (jaw axis) x 64.9 mm, linkage out to 131 mm; cross-sections below | `CAD_TOOLS["fingers"]` tool_length on "stand"; pads and finger pose left to #167 |
| BIO Gripper G2 STEP | part **AB1100** (our docs say AB1200), 177.0 x 65.4 x 195.0 mm; mounting face the adapter plate at y 39.76 (Ø73 ring, 4 x M6 on the 50 mm PCD, flange axis at x -9.2, z 255.0); the fingers are **perpendicular to the tool axis**, as the BIO manual's installation figure (v2.8.0, 2.2) shows: body 5.5 to 45.5 mm below the face, pads 40.5 to 59.5 mm below it and 113.5 to 157.5 mm off the axis; the sim's BIO, a 160 mm jaw pointing down, is the wrong shape. (A first reading of mine took a wrong circle for the axis and called it a side-mount variant; withdrawn after Main-issac's check.) | not used here: the #167 session re-models the BIO and owns its constants |
| UF850 STEP, 850-Mounting-Tool STEP | not read: no number here depends on them (the flange face is the reference throughout) | - |

### Gripper cross-sections (vendor STEPs; posted on #168)
Depth is along the tool axis from the robot-side mounting face; widths are full widths about the flange axis; the
depths are the slices actually cut (cadquery, scratch scripts slice_mount.py, slice_g2.py and slice_g2_at.py).

Gripper G2 at the modelled 29.2 mm opening (along the jaw axis x across z):

| d (mm) | 0-10 | 10.5 | 22.5 | 42.5 | 57.5 | 82.5 | 92.5 | 103.5 | 106.5 | 122.5 | 132.5 | 137.5-167.5 | 172.5 | 176.3 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| width (mm) | Ø75 plate | 98.4 x 62.0 | 102 x 63 | 107.9 x 64.9 | 109.6 x 64.2 | 107.2 x 59.5 | 118.0 x 56.8 | 129.8 x 49.4 (last of the shell) | 130.8 x 27.0 (linkage, finger bases) | 83.8 x 24.4 | 63.8 x 24.4 | 57.2 x 32.0 (fingers) | 43.2 x 32.0 | tip |

The linkage swings out as the jaws open. The manual's drawing at 85 mm gives 170.8 across the linkage elbows and 113
across the finger outsides, so at a phone-width opening the 104-136 mm band is wider than the STEP's pose shows.

Vacuum Gripper AS1200 (x across the M6 slots, z):

| d (mm) | 0-10 | 12.5-77.5 | 82.5 | 87.5-102.5 | 107.5-122.5 | 126.5 |
|---|---|---|---|---|---|---|
| width (mm) | 75 x 75 adapter | 46 x 73 neck | 58 x 86 | 63.6 x 91.6 body | 55.8 x 72.7, five cups | Ø31 lips, about 67 x 84 |

BIO Gripper G2: see the table row above and the #168 comment; the #167 session owns its geometry.

Fit of the D405 next to the tools (from the readings, not simulated as a collision): the D405 body's inner edge is 30.5
mm from the flange axis and spans the first 23 mm below the plate. The vacuum gripper's mounting end is 74.4 x 71 mm
(+-35.5 to 37 mm from the axis) and the Gripper G2's body 75 mm deep (+-37.5 mm): either overlaps the D405 by about 5
to 7 mm in that 23 mm, whichever way the tool is turned (more along the G2's 108.9 mm side). Sliding the plate 4 mm
out on its slots leaves 1 to 3 mm. So the stand as drawn cannot take the D405 flush beside these tools; on the bench
the D405 may need a spacer, a turned tool, or the plate slid out. In the sim the bodies share one rigid link and
overlap silently. For the owner.

## Hand-over
Done (PR #169, branch issue-168-tool-stack): the tool stack is one switch, `STACK=legacy|stand` (default legacy,
bit for bit today's geometry), driven by one constant, `FT_SENSOR_HEIGHT_M = 0.0616` (the vendor STEP; confirm on the
real sensor). The stand adds the 61.6 mm sensor and the 3 mm plate (64.6 mm) to every tool_length, the TCP offset and
the D405 pose (51.5, -9.0, 83.9) mm from the flange, yaw 90 deg; the plate, the D405 body and the sensor collide in
the sim and the camera does not see its own body. The vacuum gripper (126.5 mm, not 95) and the Gripper G2 (176.3 mm at
29.2 mm, L(d) from the manual) take their STEP lengths on the stand; the BIO's STEP shows the fingers perpendicular to
the tool axis, so the sim's BIO is the wrong shape (the #167 session re-models it). Numbers: section 3 for the cup and
the vacuum gripper (with the stand, the TCP offset must be 264.6 mm for the cup and 191.1 mm for the vacuum gripper:
left at today's values the tip goes 18.6 or 50.1 mm past the lower ring at the reduced-mode boundary and the real-arm
ceiling check reads the flange 64.6 or 96.1 mm low); GPU runs in section 4: no -920 refusals and no wrist `not_seen`
on either stack; the D405 on the stand sees 3.0 % arm and tool (legacy 8.6 %); the vacuum gripper hides 82 to 97 % of
the refiner's patch on either stack; clearance 34 mm inside the lower ring rails with the tool horizontal, 16 mm past
50 mm off centre; the one -913 fault is trajectory nondeterminism (massless colliders reproduce it, a plain repeat does
not). Not done: no default changed (FMEA row P11b drafted for the owner, section 5); the F/T height to confirm with a
caliper; the D405 overlaps the vacuum and G2 bodies by 5 to 7 mm on the stand as drawn (section 7, for the owner); the
pre-scan formula still assumes the camera at the flange. Where the next step starts: a seed sweep (clutter and
high40, seeds 100 to 104, both stacks) for the rate of -913 faults and re-hover skips before anyone flips the default;
then the owner's call on P11b; on bench day the TCP offset by touch-off.
