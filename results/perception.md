# Perception: the ground-truth stub, camera-geometry perception and sort-v4

Moved from RESULTS.md on 2026-12-18 (PLAN-v2 area 10 step 2); text unchanged. The perception stub was logged under "Phase 2 steps 2 to 4" (see results/phase-2-sorting.md).

### cell/perception.py (ground truth for now)
- `Detection` records (centre, face-centre height `z_top`, yaw, face up,
  tilt, size, covered, model) and `Perception.pick_order()`: uncovered phones
  only, flat enough for a vertical cup (tilt under 10 deg) before tilted
  ones, highest first. `GroundTruthPerception` reads the stage; a vision
  implementation fills the same records later. 4 unit tests on plain USD.
- Drop zones: eight, one per model, on a 0.68 m arc to the west of the arm
  (`cell.geometry.drop_zones()`), long side tangential, inside reach.


## Perception from images: the geometry half (cell/perception_vision.py, vision-v1.py)

- Overhead camera, with the simulator's instance masks standing in for a
  detector and the real depth image and intrinsics: on a 10-phone pile all
  10 found; uncovered phones located within 0.6 to 1.2 mm and 0 to 0.2 deg of
  yaw, face height (a plane through the mask evaluated at the footprint
  centre) within 0.3 mm on average, tilt right to a degree, "covered" right
  on 9 of 10 (another phone's pixels higher than the face inside the box).
  Partly hidden phones come out with the centroid and yaw of their visible
  part (up to 43 mm and 51 deg off), which is fine because they are picked
  last and re-seen after the phone on them has gone. Model labels come from
  the simulator's semantic segmentation until a classifier exists.
- Wrist camera at the 250 mm hover: a plane through the face near the
  projected centre gives height to a millimetre and tilt to half a degree
  once two traps are handled: the 200 mm stalk runs through the view and
  ends at the cup over the phone, so only points within 2 cm of the overhead
  height estimate are used, and the cup hides the middle of the face, so the
  centre is the midpoint of the face's extents rather than the mean (the
  mean was 12 to 14 mm off). Rerun with both pending.
- What a real detector and classifier must supply: the mask (or box) per
  phone and the model name; everything else is geometry that works.
- Rerun with both traps handled: wrist height 25.3 / 14.9 / 15.3 mm against
  truth 24.7 / 15.1 / 15.3, tilt 8.6 / 4.9 / 0.0 deg exactly right, centre
  3.5 to 7.3 mm off (the cup still hides the middle). The loop therefore
  takes height and tilt from the wrist and keeps the overhead centre unless
  the wrist disagrees by more than 10 mm or the phone was partly hidden.


### sort-v4.py (the loop on camera perception instead of ground truth)
- Overhead masks + depth locate, wrist depth refines height and tilt at the
  hover, SimArm with the controller as IK oracle, cameras rendered only for
  the two snapshots per pick: 10 of 10 phones sorted, 12.3 s per cycle
  (10.7 to 13.4), 292 phones/hour, pile emptied. Placement checks that the
  overhead camera could see landed 2 to 11 mm from the zone centres (one at
  35 mm); zones outside the pile camera's footprint are not checked by it.
- The only synthetic inputs left in the loop are the per-phone mask and the
  model label, both from the simulator's segmentation.

