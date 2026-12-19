# Area 3: pad stack height from the drop camera (2026-12-19)

Branch `area-3-pad-height`. Module `cell/pad_height.py` (pure numpy), tests `tests/test_pad_height.py` (17),
capture and analysis `pad-height-v1.py`, logs `logs/pad-height-v1-capture.log` (seeds 1 to 6),
`logs/pad-height-v1-capture2.log` (seeds 7 to 30), `logs/pad-height-v1-analyse.log` (all numbers below). Clouds:
`runs/pad-height-v1/seed<N>.npz` (exact depth, camera matrices, RGB, truth poses, the drop plan) and
`runs/pad-height-v1/analysis.json` (every per-pad measurement). `REPORT=1 python pad-height-v1.py` prints the
tables again; `ANALYSE=1 python pad-height-v1.py` reruns the noise draws and the estimator.

## Why
The sorting loop plans each set-down from `stacks[pad] x det.thickness` (cell/sorting.py, around line 810) and
never measures the stack. The owner saw phones smashed on stacked drops in the pick-55 replay and wants the
cameras to measure each pad before a placement, with the 850's force sensor as a backstop (other branch,
`area-4-force-setdown`).

## Method (cell/pad_height.py)
`PadHeightEstimator(cameras, pads)`: `update({camera: depth})`, then `measure(pad) -> PadHeight(top_m,
n_points, tilt_deg, confidence, method, top_max_m, ...)`, `measure_all()`, `measure_points(pad, cloud)` for a
fused cloud, and `stack_top_fn(estimator, ...)`, the adapter for the loop's hook.
1. The pad footprint from `geometry.pad_layout()`: centre, yaw, DROP_ZONE_SIZE + 30 mm on every side. Only the
   image rows and columns that see it from 0 to 0.16 m above the table are back-projected (~16 500 pixels a pad).
2. Points above 0.16 m whose ray lands in the footprint count as occluders (the arm, a carried phone).
3. An 8 mm height grid, median per cell. At 1.64 m one cell's noise is about 6 mm under the D435 model (its
   smooth ripple, half the 11 mm per-pixel sigma, does not average down inside a cell), more than half a
   phone's thickness. So layers are not split cell by cell. The top phone is found as a region:
4. Matched filter: a 105 x 50 mm rectangle (fits inside the smallest phone, 115 x 59) is slid over the grid at
   yaws -20 to +20 deg about the pad axis. The placement with the highest mean (less 2 mm per 100 mm off the
   pad centre) is the top phone. A mean under 3.5 mm (half the thinnest phone) means an empty pad.
5. Plane: start flat at the window's median, then least squares over the cells of a 160 x 76 mm footprint round
   the window that lie within (-1.5, +3) sigma of the plane, four rounds. `top_m` is the plane at the pad centre
   (clamped to the plane's range over that footprint). `top_max_m` is the plane's highest point over the
   footprint: what a set-down must clear. `tilt_deg` is the plane's tilt.
6. Confidence is the product of four factors: points seen against points expected, unoccluded share, top area
   against a phone's, and fit residual against the model. Over 50 % of the footprint hidden: top None, method
   "occluded". Over 20 % hidden: a height, confidence capped at 0.4. Optional `expected_top_m` (the
   dead-reckoned top): more than 40 mm off gives "implausible", confidence 0.25.

Tried and dropped (scratch variants on the captured frames, 4 draws, 30 seeds): capping the lower rejection
at 3.5 or 5 mm, no growth past the window at 1.64 m, lo_k 1.0. All of them removed the small exact-depth bias
at 1.64 m (below). Each made the noisy result worse: p99 |err| at c164 rose from 8.2 mm to 10.5 to 16.0 mm and
pushed the median 1 to 4 mm high. The knobs stay in `PadHeightSettings` (`lo_cap_m`, `grow_max_sigma_m`), off.

## Capture (pad-height-v1.py)
30 seeds (the brief said 3; a seed renders in 0.1 to 0.2 min, so 30 cost 4.5 min of GPU hold in two runs).
Each seed:
- A fresh stage with the cell and no arm.
- Stacks of 0, 1, 2, 3, 5 and 8 random catalogue phones (6.9 to 11.6 mm thick) on the six brand pads; the
  counts are shuffled over the pads per seed.
- Phones are dropped one per pad per round, 15 to 40 mm above the current top. Each has its own offset (sigma
  6 mm, clipped at 20), yaw (pad yaw + sigma 5 deg, face up or down) and a start tilt up to 6 deg on both axes,
  then settles 1 s.
- One disorder case per seed. Seed % 3 == 1: the 3-stack's top phone lands 45 mm along the pad ("hang").
  Seed % 3 == 2: the 2-stack's phones lie side by side, 40 mm either side of the centre ("side").
- Exact depth (distance_to_image_plane) from three straight-down cameras at cam2's x, y:
  - c164: 1.64 m, 69.4 deg, the current cam2 with depth aligned to colour
  - c164w: 1.64 m, 87 deg, the native depth stream
  - c120: 1.2 m, 87 deg, one camera of the planned quad
- Again with occluders: a carried-phone box 0.30 m over one pad and a 0.09 x 0.40 x 0.09 m forearm block
  0.45 m over another.

All 570 phones ended on their pads. Nothing moved during the renders (0.0 mm).

Analysis: 20 noise draws per frame with `cell.depth_noise.realsense_like` (D435 profile, the same function
view-fusion uses), plus the exact frame. That gives 3600 pad measurements per camera, plus 150 occluded frames
per camera and occluder. Truth comes from the prims:
- `truth_centre`: the top phone's top-face plane at the pad centre, kept in its face's z range, the same
  definition as `top_m`.
- `truth_max`: the highest corner of any phone on the pad.

Dead reckoning is `count x 8 mm`, the loop's rule with a nominal phone.

## Numbers (pad-height-v1-analyse.log)

Error of the camera estimate against the truth, all pads, 20 noise draws each (mm):

| camera | top_m - truth_centre: median | abs p50 | abs p90 | abs p99 | worst | exact depth worst |
|---|---|---|---|---|---|---|
| c164 (1.64 m, 69 deg) | +0.0 | 1.5 | 4.3 | 8.2 | 17.6 | 5.2 |
| c164w (1.64 m, 87 deg) | +0.0 | 2.0 | 5.1 | 9.6 | 21.2 | 5.8 |
| c120 (1.2 m, 87 deg) | +0.0 | 0.7 | 2.2 | 4.1 | 12.0 | 0.9 |
| dead reckoning (count x 8 mm - truth_max) | -0.7 | | 7.0 | | 15.8 under, 9.3 over | |

The safety-relevant direction: how far the true highest point sits above the number the loop would plan from.
Only measurements with confidence >= 0.5 count here: 99.7 % (c164), 99.6 % (c164w) and 100.0 % (c120) of
frames.

| camera | truth_max - top_max_m: p99 | p99.9 | max | truth_max - top_m: p99 | max | top_max_m over truth, median |
|---|---|---|---|---|---|---|
| c164 | 3.1 | 7.1 | 9.3 | 6.5 | 10.4 | 4.5 |
| c164w | 3.9 | 8.5 | 9.6 | 8.1 | 14.4 | 5.2 |
| c120 | 1.5 | 3.5 | 6.9 | 4.2 | 7.2 | 2.4 |

The phone's lowest point meets the stack before release (share of 3600 measurements), by release gap above:

| gap | camera top_max_m: c164 | c164w | c120 | dead reckoning count x 8 mm |
|---|---|---|---|---|
| 5 mm | 0.28 % | 0.61 % | 0.06 % | 12.78 % |
| 10 mm | 0 | 0 | 0 | 1.67 % |
| 15 mm | 0 | 0 | 0 | 0.56 % |

Mean real drop with a 10 mm gap: 15.0 mm (c164), 15.7 (c164w), 12.7 (c120). top_max_m runs high by its median
overestimate. Dead reckoning gives 8.5 mm.

Per stack size (c164 / c120), |top_m err| median and worst, and dead-reckoned worst:

| placed | c164 | c120 | dead reckoning worst |
|---|---|---|---|
| 0 | 0.9 / 17.6 (265 of 600 "empty") | 0.0 / 12.0 (560 of 600 "empty") | 0 |
| 1 | 1.5 / 12.6 | 1.0 / 6.9 | 1.8 |
| 2 | 1.8 / 10.6 | 1.0 / 7.4 | 7.9 (side by side: half the count) |
| 3 | 1.7 / 14.6 | 1.0 / 7.5 | 8.1 |
| 5 | 1.5 / 8.0 | 0.8 / 4.0 | 11.3 |
| 8 | 1.5 / 8.2 | 0.8 / 4.1 | 15.8 |

The dead-reckoning error grows with the stack (thicknesses 6.9 to 11.6 mm against the nominal 8). Counting
with each stack's real mean thickness would err by at most 1.2 mm: in this sim the error is the thickness, not
the disorder. The camera error does not grow with the stack.

- Disorder cases (c164 / c120). "hang": |err| median 2.2 / 1.3, worst 14.6 / 7.5 mm; highest point at most
  6.9 / 2.3 mm above top_max. "side": median 2.1 / 1.3, worst 10.6 / 7.4; at most 7.3 / 5.1 above.
- Points per pad: c164 about 16 500, c164w about 8 800 (87 deg: coarser pixels at the same height), c120 about
  16 600.
- Run time of `measure_all` over six pads: median 25 ms, max 30 ms (c164, c120); 18 ms (c164w). One CPU core,
  numpy.
- Occluders (5 draws x 30 seeds):
  - c120: the carried phone over a pad left 99 of 150 frames at confidence >= 0.5, |err| max 6.0 mm. The
    forearm refused 50 ("occluded") and left 100 confident, |err| max 4.3 mm.
  - c164: both occluders sit at confidence 0.40 (more than 20 % hidden) in most frames. 66 and 4 frames reached
    0.5, |err| max 16.3 and 8.5 mm.
  - The highest point was at most 2.4 / 8.5 mm (c164) and 1.3 / 1.0 mm (c120) above top_max in those frames;
    the big errors were overestimates.

## Failure cases
- Empty pads at 1.64 m: the matched filter finds a phone-sized ripple bump of the noise and reads up to 17.6 mm
  (c164) or 21.2 mm (c164w) on bare table. 335 of 600 empty-pad measurements were not called "empty" at c164,
  40 of 600 at c120 (worst 12.0 mm). That is an overestimate: the phone is released higher and drops further.
  With the loop's count of 0 it can be overruled (below).
- A 1-phone pad read as empty: 4 of 600 (c164), 12 (c164w), 1 (c120). That underestimates by up to one phone,
  6.9 to 9.6 mm. It is the source of every "max" in the under-direction tables. A 10 mm gap still cleared all
  of them.
- A small bias at 1.64 m even on exact depth: worst 5.2 mm, median -0.7. The plane takes cells of the layer just
  below, because the rejection band (1.5 sigma_cell, about 10 mm under the noise model) is wider than one layer.
  Under noise this cancels against the matched filter's upward selection. Narrower bands were worse overall
  (above). At 1.2 m the band is 5 mm and the exact-depth worst is 0.9 mm.
- A partly hidden top phone: a narrow visible strip gives a poorly constrained, tilted plane. It is reported
  with confidence <= 0.4, and the loop should not use it.
- The tilt read at 1.64 m is noisy: 2 to 6 deg on stacks whose top lies within 1 deg. top_max_m carries that
  tilt over the phone's length, which is why it runs 4.5 mm high at the median.

## Caveats
- **Noise model.** `cell.depth_noise` draws independent per-pixel noise plus one smooth field per frame. Real
  D435 noise is more correlated: the stereo matcher's errors cover whole patches, and part of the pattern is
  fixed per unit and does not average over frames. These numbers are a lower bound on the real error,
  especially the p99 and worst values, which depend on the averaging over ~16 000 pixels. Dark glossy screens,
  holes on glass, and a multi-path halo round a stack edge are not modelled at all. Measure on the real
  camera before trusting the 10 mm gap at 1.64 m.
- **Mild disorder.** Simulated phones settle almost flat: the top phone's true tilt was under 1 deg on all but
  two pads (3.9 and 5.8 deg). results/area-4-motion.md saw tilts in the pile, not on pads. A real stack that
  leans on a phone stuck on its edge is not covered here.
- **No arm in the frames.** The occluders are boxes.
- **Truth model.** The truth is the box model of the phone. The camera bump is not in the collision box (a
  `boundingCube` collider).

## Recommendation for the release drop
- Plan the release so that the held phone's lowest corner (TCP height - hang - the tilt sag that
  `held_sag_m` already adds) is **10 mm above `top_max_m`**, when the measurement's confidence is >= 0.5.
  - At 1.2 m that cleared all 3600 cases, with the worst case 6.9 mm and p99.9 at 3.5 mm. A 2x worse real
    noise still leaves margin. The phone drops about 13 mm on average.
  - At 1.64 m 10 mm also cleared everything, but the worst case was 9.3 mm (c164) and 9.6 mm (c164w): no
    margin for real noise being worse. Use **15 mm at 1.64 m** until the real camera has been measured, or
    move to the 1.2 m quad.
- When the estimator refuses (None or confidence < 0.5), fall back to `max(dead reckoning with the real
  thicknesses, last good measurement + one thickness)` and add 15 mm, with the force sensor as the backstop.
- If the loop's count is 0 and the camera reads under 1.5 x the thinnest phone (10 mm), use the table height.
  That removes most of the empty-pad overestimates at 1.64 m. It is not in the estimator, which stays a
  measurement.
- When the drop pads move under the quad at 1.2 m, use the camera over them. c120 halves every error.

## Hand-over
**Done.** `cell/pad_height.py` measures each pad's stack top from a depth frame (or a fused cloud) in 25 ms for
all six pads; 17 unit tests on synthetic depth.

**Numbers** (30 Isaac seeds x 20 D435 noise draws per camera, stacks of 0 to 8 disordered catalogue phones;
dead reckoning is count x 8 mm):

| | 1.64 m (c164) | 1.2 m (c120) | dead reckoning |
|---|---|---|---|
| \|top_m err\| median / p90 / p99 | 1.5 / 4.3 / 8.2 mm | 0.7 / 2.2 / 4.1 mm | p90 7.0, worst 15.8 mm under |
| true highest point above top_max_m (confidence >= 0.5): p99.9 / worst | 7.1 / 9.3 mm | 3.5 / 6.9 mm | |
| 10 mm release gap, phone meets the stack early | 0 of 3588 | 0 of 3599 | 1.67 % |

**How the loop should call it.** The area-4-force-setdown branch adds `stack_top_fn(pad_name) -> Optional[float]`
on `sort_pile`. Pass:
```
PH.stack_top_fn(PadHeightEstimator({"cam2": PadCamera(M_cam2, hfov, "D435")}),
                frames_fn=lambda: {"cam2": latest_cam2_depth()},
                expected_fn=lambda pad: stacks[pad] * det_thickness)
```
- It returns `top_max_m` above the table, or None when the measurement is refused or below confidence 0.5.
  `use="top"` returns the centre value instead.
- Take the frame while the arm is out of cam2's view of that pad: just after the pick, during the lift and
  carry over the pile. The estimator can tell an object above 0.16 m from a stack, but not a carried phone
  hanging lower than that over the pad.
- Plan the set-down as `top + clearance (10 mm at 1.2 m, 15 mm at 1.64 m) + held phone thickness + hang + sag`.
  On None, use the fallback above.

**Not done:**
- Wiring into cell/sorting.py (the other branch owns it).
- A run of the full loop with the hook.
- cam1's view of the pads in the fused case: only unit-tested, not captured.
- The real D435 noise or real phones.
- Multi-frame averaging: `update` takes a list of frames, not measured here.
- A real arm as the occluder.
- A figure.

**Where the next step starts.** After both branches merge: pass `stack_top_fn` into `sort_pile` in
scenario-v1 / sort-bench and compare set-down contacts and the force backstop's trips against dead reckoning on
`pads_full` and `sixty_cap8`. Then, once the D435 is mounted, capture real stacks with `capture-v1.py` and
rerun the analysis on them.
