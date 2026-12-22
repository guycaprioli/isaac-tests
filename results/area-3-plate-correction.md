# Area 3: the camera plate and the gripper, read again (issue #168, 2026-12-22)

Independent review recommendation 8, accepted by the owner. Branch `issue-168-plate-correction`. Corrects
`results/area-3-tool-stack.md` sections 1, 3, 4 and 7.

## What was wrong
`scripts/step-holes-v1.py` used `Edge.Center()`. A hole's edge is often two half circles in a STEP file, and `Center()` of a
half circle is the middle of the arc. One round hole was printed as two points and read as a slot. Fixed: `arcCenter()`.

| | was | is (plate STEP AD1100V1, true centres) |
|---|---|---|
| mounting holes | 8 mm slots, the plate slides 4 mm | four round 6.6 mm holes on the 50 mm circle: it does not slide |
| D435 holes | 45 mm apart, "slot 66.5 to 68.5 mm" | 3.2 mm round, 45.0 mm apart, **67.5 mm** from the flange axis |
| D405 holes | "18 mm slot pair at 51.48 mm" | none. Two 3.2 mm slots 18 mm apart run from 52.5 to 67.5 mm; the D405's screws are 20 mm apart |

UFACTORY's own calibration of a D435 on this plate has the colour lens at (67.1, -31.1, 21.6) mm. The new pose puts it at
(67.5, -32.5, 23.8) mm: 2.6 mm apart, inside what a hand-eye calibration will correct.

The vacuum gripper (AS1200 STEP, slices along its axis) was one 75 x 91.6 x 106 mm box:

| from the mounting face | shape |
|---|---|
| 0 to 8 mm | disc, 75 mm across |
| 8 to 80 mm | neck, 46 x 73 mm |
| 80 to 86 mm | widens to 63.6 x 91.6 mm |
| 86 to 106 mm | head, 63.6 x 91.6 mm |

## Changed
- `cell/geometry.py`: `WRIST_CAMERA_OFFSET` (0.0675, -0.0175, 0.0238) m, `D435_BODY_M`. `cell/tools.py`: the camera's place and
  body, `ToolSpec.body_parts` (three sections for `vacuum5`; the 80 to 86 mm slope is taken at full width from 82).
  `cell/arm_sim.py` builds the sections.
- **Only the `stand` stack changes.** The default stack, `legacy`, is bit for bit what it was, so no earlier run is affected.
- `profiles/`: the wrist camera is a D435 at 848 x 480 with a placeholder serial.
- `docs/arm-day.md`, `docs/icd-cell-v2.md` CAM-09, `docs/vendor/README.md`, `PLAN.md`; notes at the top of the dated reviews.

## What the camera sees past the gripper
Rays from each lens to the phone's top face against the gripper's own drawing. A point counts for depth only if both infrared
lenses see it. 44 mm square around the pick point; "150 mm" is cup tip to face.

| cup height | five cups: colour / depth | one centre cup: colour / depth |
|---|---|---|
| 60 mm | 34 / 36 % | 38 / 54 % |
| 100 mm | 64 / 60 % | 77 / 92 % |
| 150 mm | 92 / 91 % | 100 / 100 % |
| 200 mm | 100 / 100 % | 100 / 100 % |

The old "82 to 97 % hidden" was for a camera in a place it cannot be mounted, and in the legacy case in the flange plane.
The old "overlap of 5 to 7 mm" does not arise: the D435's body starts 55.0 mm out, the gripper's disc ends at 37.5 mm.

## Not done, and not checked
- **No simulator run on the corrected stack.** The rays above are geometry, not a rendered image. `STACK=stand` should get one
  smoke run before anyone uses it.
- The simulator's wrist camera still has one 87 degree view for colour and depth; a real D435's colour view is 69 degrees and
  its lens sits 15 mm beside the depth origin.
- `jaw-occlusion-v2.py` and the `standback` mount in `scenario-v1.py` still use 51.5 mm: finished studies of other grippers,
  left as they ran. Their conclusions about the wrist view rest on that position.
- The drawing is not the part: check the plate with a caliper when it is in hand.

## Hand-over
Done: the drawing reader, the camera pose, the gripper's shape, the documents, tests. Next: one `STACK=stand` smoke run if the
simulator is used again, and the hand-eye calibration on arm day, which replaces the drawn pose.
