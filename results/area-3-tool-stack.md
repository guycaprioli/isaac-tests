# Area 3: the tool stack and the wrist D405 on the UFACTORY camera stand (issue #168, 2026-12-21)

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

The pose used, `cell/geometry.py` `WRIST_CAMERA_OFFSET` (flange frame, z along the tool out of the flange face, to the
D405 depth origin, before the F/T sensor's height):

| quantity | value | source |
|---|---|---|
| radial (flange +x, the stand's long tab) | 51.5 mm | stand CAD (51.48) |
| lateral (flange y) | **-9 mm** | stand CAD + D405 body size, datasheet pending: the left imager is 9 mm (half the 18 mm baseline) from the body centre |
| axial (along the tool) | **26 mm** | stand CAD + D405 body size, datasheet pending: 3 mm plate + 23 mm body, depth origin taken at the front glass |
| yaw | 90 deg: image x along flange +y, image y along flange -x (toward the flange axis), optical axis along flange +z | the stand puts the 18 mm pair across the tab; UFACTORY's D435 demo on the same stand measured 91.1 deg. With image x along +y the left imager (depth origin, colour) is on the -y side, the same side as the demo's -31.1 mm |
| distance off the tool axis | 52.3 mm (legacy 60.0 mm) | |

Legacy, every run before this branch: (60, 0, 0) mm, yaw 0 (image x along flange x), in the flange plane.

## 2. The stack in code
`cell/tools.py`: flange -> F/T sensor (`FT_SENSOR_HEIGHT_M`, None) -> stand plate (`STAND_PLATE_M` 3 mm) -> tool.
`ToolStack.mount_m` (F/T + plate) is added to every tool_length by `on_stack(spec)`; `camera_offset` adds the F/T
height to the camera's axial offset; `plate_box()` and `camera_body_box()` sit on top of the F/T sensor. One constant:
setting `FT_SENSOR_HEIGHT_M` moves every tool_length, the TCP (SimArm's cup joints and the mirror's controller TCP
offset), the wrist camera and the stand geometry on the "stand" stack (`test_one_constant_moves_the_whole_stack`).

The switch: `STACK=legacy` (default) or `STACK=stand`. SimArm reads it at construction (or takes `stack=`), and so do
`nominal_wrist_camera()` and `clearance-v2.py`. Legacy is bit for bit today's geometry: `on_stack` returns the very
same spec, the camera prim's matrix is the old one (rows x, -y, -z of the identity), no new prims.

On "stand" SimArm builds `link6/tool/stand/plate` (113 x 75 x 3 mm, centred 19 mm toward the tab) and
`link6/tool/stand/d405` (42 x 42 x 23 mm, its back on the plate's tool face, centred at 51.5 mm), both with a
CollisionAPI as the vacuum pad's body has. Under `link6/tool` they are part of the ceiling check's hull
(`SimArm.link_fk`, the "tool" part). The tool's own geometry starts at the plate's tool face. The camera prim sits on
the body's front face looking away from it, so the body and the plate never show in its own image
(`test_stand_geometry_does_not_hide_the_camera`; the render below confirms it).

Callers of `cell.build.level_local` (cell-v3.py, phones-v2.py, the attic) are pinned to `WRIST_CAMERA_OFFSET_LEGACY`:
that helper places a levelled camera with a world offset, which the stand pose (z along the tool) does not fit.

## 3. What the stack changes, numbers only (no default changed)
F/T height H unknown: every "stand" figure below is with H = 0 and moves by the amount shown when H is known.

| quantity | where | legacy | stand (H = 0) | with H |
|---|---|---|---|---|
| TOOL_LENGTH_MAX (the 0.20 m cup) | cell/geometry.py | 0.200 m | 0.203 m | 0.203 + H |
| tool_length cup30 / vacuum5 / fingers / bio | cell/tools.py | 200 / 95 / 172 / 160 mm | 203 / 98 / 175 / 163 mm | + H |
| TCP offset on the controller (MirrorArm, IK oracle, the real arm) | `set_tcp_offset` | 200 mm | 203 mm | 203 + H |
| flange height at a tool-down TCP pose | everywhere | TCP + 200 mm | TCP + 203 mm | TCP + 203 + H |
| wrist camera height at the loop hover (TCP 150 mm) | SortSettings.hover_mm | 350 mm | **327 mm** | 327 mm (the camera rides on the F/T sensor too: independent of H) |
| camera range to a 0.10 m pile top at the hover | | 250 mm | 227 mm | 227 mm |
| pre-scan TCP z for a mound top t (cell/topness.py prescan_poses, range 0.35 m from the flange) | | t + 0.150 m | t + 0.147 m | t + 0.147 - H |
| pre-scan camera range with that formula | | 0.350 m | **0.324 m** | 0.324 - H |
| pre-scan TCP z that keeps the 0.35 m camera range | | t + 0.150 m | t + 0.173 m | t + 0.173 m |
| tip sphere about the shoulder (frame-build-v4 section 3) | docs | 1.130 m | 1.133 m | 1.133 + H |
| bound reach at the v4 lower ring (0.627 m) / light bars (0.67 m) / top ring (1.238 m) / table | docs | 1.099 / 1.088 / 0.716 / 1.070 m | 1.102 / 1.091 / 0.721 / 1.073 m | + about H |
| sim IK reach, tool horizontal at the lower ring height | docs, clearance-v1 on v4 | 1.079 m | 1.082 m (clearance-v2, below) | + H |
| lower ring margin, arm centred / 50 mm off centre | docs | 17-18 mm clear / 32 mm past | 14-15 mm clear / 35 mm past | - H / + H |
| tip inside the rail at the +-1050 mm TCP boundary | ICD ARM-18 | 46 mm | 46 mm if the controller TCP offset carries the stack; 43 mm if it is left at 200 | 46, or 43 - H |
| highest point of a routine sort | results/area-3-quad-ceiling.md | 0.903 m (link3) | 0.903 m: link3 is upstream of the flange, unchanged | unchanged |

The pre-scan row, carefully: `prescan_poses` puts the camera on the flange (TCP + tool_length). With tool_length on the
stack the flange still lands at t + 0.35 m (so the pose's flange, and its ceiling margin, are unchanged), but the D405
sits H + 26 mm toward the TCP from the flange, so its range is 0.35 - 0.026 - H. With H = 0: 0.324 m. To keep the
0.35 m range the formula would subtract the camera's axial offset (tool_length - H - 0.026 = 0.177 m for the cup):
TCP at t + 0.173 m, flange at t + 0.376 + H. For #161's 12 in pile (t = 0.30 m) the pre-scan flange goes from 0.650 m
to 0.676 m + H. That is a loop-path change: not made (section 5).

### The 1.12 m ceiling (cell/arm.py DEFAULT_CEILING_Z_M, not changed)
The derivation (quad underside 1.17 m less 50 mm: 20 mm as-built, 20 mm hose and cable dress, 10 mm model error) is a
world bound and does not depend on the tool. What the stand changes is what the checks see:
- Sim backend (`SimArm.link_fk`): on "stand" the plate and the D405 body are in the tool's hull, so the check sees
  them. The ceiling stays 1.12 m.
- Real-arm and Viam backends (`cell.arm.pose_heights_mm`): only the TCP and the flange, with the flange found from
  `tool_length_mm`. Two gaps: (a) a `tool_length_mm` left at 200 puts the computed flange 3 + H mm low, so every
  flange-limited margin is overstated by 3 + H mm; (b) the stand's tab corner (84.3 mm from the axis: 75.5 out, 37.5
  across) rises above the flange centre by 84.3 sin(tilt): 7.3 mm at 5 deg, 14.6 mm at 10 deg, **28.8 mm at the
  loop's 20 deg tool-tilt limit** (cell/tilt_pick.py tool_max_deg), more than the 10 mm model allowance. In a
  tool-down pose it never rises above the flange. So the ceiling would become 1.12 - 0.029 = 1.091 m for tilted poses
  on those backends if nothing else changes; adding the stand's eight corners to `pose_heights_mm` keeps it at 1.12 m.
  Tilted poses happen only at the pile (TCP near 0.15 m), so no routine pose is near either figure.
- The 20 mm hose and cable dress allowance now also covers the D405's USB cable over the stand.

## 4. GPU runs, legacy against stand
(filled in below when the runs finish)

## 5. Default (an owner decision; FMEA row drafted, not applied)
The default stays `legacy`. Flipping it to `stand` would change two loop paths: the pre-scan pose's TCP height (the
formula uses tool_length) and the flange's height against the ceiling at every pose (+3 mm + H). Draft row for
docs/fmea-review-2026-12-20.md section L (next to P11), for the owner:

| ID | Failure mode | Cause | Effect | Sev | Mature cell | This cell needs | Handling | Test | Measured | Status |
|---|---|---|---|---|---|---|---|---|---|---|
| P11b | Tool stack not in the TCP offset or the geometry | Camera stand plate (3 mm) and F/T sensor (H, unmeasured) between flange and tool; D405 on the stand's tab, 26 mm + H toward the tool and 52 mm off the axis | TCP off by 3 + H mm along the tool (set-down and pick heights, pre-scan range 26 mm + H short); ceiling check misses the tab (up to 29 mm over the flange at 20 deg tilt) | C | Tool data from the vendor CAD in the controller's TCP and payload, verified by a touch-off | `STACK=stand` as the default once H is known; controller TCP offset = tool + 3 mm + H; tab corners in the real-arm ceiling check; pre-scan formula from the camera's axial offset | cell.tools.ToolStack (one constant, FT_SENSOR_HEIGHT_M) | tests/test_tool_stack.py | section 4 of results/area-3-tool-stack.md | sim-only; default legacy until the owner flips it |

## 6. For the ICD and the bench (PR #166 not merged when this was written, so docs/icd-cell-v2.md is not edited)
- CAM-09 design value: `T_flange_cam` = (51.5, -9, 26 + H) mm, yaw 90 deg (image x along flange +y), from the stand
  CAD + the D405 body size, datasheet pending; was (60, 0, 0) mm. `nominal_wrist_camera(stack="stand")` gives it.
  Hand-eye (CAM-09) still measures the real pose on bench day.
- ARM: the controller's TCP offset is the tool's own length + 3 mm (plate) + H; `RealArm(tool_length_mm=...)` the
  same, or the ceiling check's flange is 3 + H mm low.
- docs/arm-day.md E still says "60 mm off the tool axis along the flange's x (`WRIST_CAMERA_OFFSET`)": now 51.5 mm
  out on the stand's tab, 9 mm across, 26 mm down the tool axis. Not edited here (a held pre-hardware document).
- Real-arm scripts that call `nominal_wrist_camera()` without `stack=` get the legacy pose unless `STACK=stand` is set.

## 7. Vendor files still pending (TODO rows)

| item | needed for | status |
|---|---|---|
| F/T sensor height flange to flange, mass, body envelope | FT_SENSOR_HEIGHT_M; every stand figure's H | TODO: vendor 3D file / manual not yet supplied |
| D400 datasheet (D405 drawing): M3 pitch and place on the body, depth origin behind the front glass | the -9 mm lateral, the 26 mm axial, which 18 mm pair | TODO |
| UF850 STEP | flange face, flange OD, link6 envelope vs the stand | TODO |
| xArm Vacuum Gripper CAD | body envelope near the flange: the sim's 92 x 92 mm box overlaps the D405 body by 15.5 mm radially (box to 46 mm, D405 from 30.5 mm), so the real body must be narrower there or the D405 sits elsewhere | TODO |
| xArm Gripper G2 / BIO Gripper G2 CAD | body envelopes (with #167) | TODO |

## Hand-over
(at the end, when the runs are in)
