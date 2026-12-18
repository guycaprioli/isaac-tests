# Review guide (state at the end of 2026-12-18)

Where to look, what to trust, and what to challenge. Everything is on the
branch `fix/wrist-cam-tilt` (the name is historical; `main` is stale).
`scripts/check.sh` runs both test suites; `scripts/check.sh --env` prints
versions, locks and GPU state.

## 1. Read in this order

1. `PLAN.md`: the decisions tables (what was decided, by whom, when).
2. `PLAN-v2.md`: the ten areas, their status lines, the end-of-day status
   and the next session's steps.
3. `results/audit-2026-12-18.md`: an independent pass over 71 claims:
   50 verified, 12 unverified, 9 wrong. The wrong ones are corrected in
   the files that stated them; the unverified ones name the command that
   would settle each.
4. `RESULTS.md` as the index, then the `results/` file for each area.
5. `docs/cell-decisions.md`, `docs/camera-day.md`, `docs/arm-day.md`: what
   the hardware days will do and the open decisions with recommendations.
6. `docs/sdk-vs-viam.md`: the one decision the owner has to make about the
   arm's control path, with the measured table and the flip conditions.

## 2. What is simulation-only, and what has touched real hardware

Real hardware so far: two D435s and one D405 on a boom in the office, on
USB 3; first frames, intrinsics and link speeds (`results/hardware-log.md`);
the RealSense Viam module live on both D435s at 1280 x 720 and 30 fps
(`results/area-6-hardware.md`). Nothing else. Every sorting, perception,
calibration, tool and motion number was produced in Isaac Sim and against
UFACTORY's Docker controller simulator, which carries the real controller's
firmware but an idealised motion model and several quirks
(`PLAN-v2.md`, "Development-time workarounds to retire on hardware day").

## 3. Numbers that matter and how each was obtained

| Claim | Number | Produced by | Trust |
|---|---|---|---|
| Sorting on ground truth, sim only | 32 of 32, 11.7 s per cycle after the set-down fix | sort-bench-v1 (results/area-4-motion.md) | Verified in the audit |
| Full pipeline at RealSense noise: detector, wrist refiner, classifier v2, station | 48 of 50 picks, 2 unknown, 0 wrong pads, 13.7 s | sort-bench-v1 5 x 10 (results/area-1-brands.md) | Verified; truth used only for scoring |
| Brand classifier on held-out sim crops | backs 1.000 at full coverage; screens read as a brand 0 of 140 | classify-v2 (results/area-1-brands.md) | Verified; closed 20-model set, synthetic textures |
| Overhead geometry at exact depth | 3.1 mm, 1.2 deg; at D435 noise centre only | results/area-3-perception.md | Verified |
| Touching-phone split at the wrist (D405 noise) | 15 of 16 aimed trials, 8 of 9 pairs; kept piece 2.5 mm from the visible face against 14.8 mm for the plain refiner; sort-v5 touching layout 10 of 10 with 0 wrong-phone grips (2 without the split) | wrist-split-v1, sort-v5 seeds 5, 9, 16 (results/area-3-perception.md) | Verified in sim; like phones with no seam cue remain the weak case |
| Hand-eye calibration on rendered images | 0.40 mm / 0.03 deg overhead, 0.27 mm / 0.03 deg wrist | calib-v3, calib-v4 (results/calibration.md) | Verified on renders; distortion zero |
| Table-frame calibration without an arm | 1.3 and 1.0 mm on a SCALE=2 render; plain A3 average missed 2 mm | calib-table-v1 (results/area-6-hardware.md) | Partly: the A3 and A4 re-solve logs are missing (audit, unverified) |
| Viam motion service: straight lines, obstacle avoidance, tool geometry | 0.4 mm on the line; cup lifted over a block | viam-motion-v1, v2 | Code path right; logs not committed (audit, unverified: rerun with tee) |
| Viam sorting loop with planning and live obstacles | 8 of 8 at 15.4 s a cycle at 40 deg/s; 4 of 9 at 60 deg/s (planner paths trip the controller's 1000 mm/s servo limit, C60) | mirror-v2 LIVE_OBSTACLES=1, logs mirror-v2-live40.log and mirror-v2-live.log (results/area-5-viam.md) | Verified, first run with the motion client attached; the earlier passes reported as planned were module moves (audit) |
| Live obstacles from the overhead cloud | undeclared 180 mm box found within 1 mm; planner cleared it by 187 mm up, 127 mm sideways; refresh 47 ms median | viam-motion-v3.log (results/area-5-viam.md) | Verified; cam1 covers only the north half of the table |
| Viam servo-mode speed cap | C60 at about 1000 to 1200 mm/s; cap 60 deg/s | viam-speed-v1 (results/area-4-motion.md) | Verified |
| SDK speed sweep on the controller simulator | 112 of 112 placed at every setting; controller motion per pick 11.8 s at 60 deg/s down to 6.9 s with slow lines at 150 mm/s (519 phones/hour) | speed-v1 (results/area-4-motion.md, speed-v1.log) | Verified on the simulator; the first break is beyond the SDK's caps and belongs to the real arm |
| Blended approach and fast lift | cycle 12.1 to 10.1 s, 8 of 8, identical placements | blend-probe-v1, sort-bench-step2-*.log (results/area-4-motion.md) | Verified on ground truth; off by default, the detector-noise bench with it on was not run |
| MuJoCo second opinion | landing rates within 1 to 4 points of Isaac | mujoco-pile-v1 (results/area-8-tools.md) | Verified; cup capacities are arithmetic, not simulated |
| Three effectors | single cup and vacuum pad 24 of 24, fingers 24 of 25, bio 24 of 24 | tool-v2 (results/area-8-tools.md) | Verified in sim; PhysX friction is not glass |
| Detector on real frames | confident boxes on furniture, none on the phone at 1.1 to 1.5 m | results/hardware-log.md | Observed; expected before real training data |

## 4. Assumptions to challenge first

- The synthetic phones. Twenty drawn stand-ins with brand glyphs; every
  classifier number is on them. The under-view station's value (unknown
  rate 48 to 4 percent) rests on backs carrying a readable logo. Real
  backs with cases, scratches and no logo will move these numbers.
- Perfect simulation depth until the noise model was added late in the
  day; the overhead's early sub-millimetre heights were artefacts. The
  noise model itself (sigma = a + b z^2, holes at edges) is a guess at the
  D435 from Intel's figures, not measured on these cameras yet.
- Suction as a joint with coaxial and shear tolerances; the real cup, the
  real pump and real surfaces are unmeasured. MuJoCo agrees with Isaac,
  which says the two engines agree, not that either matches a cup.
- The Docker controller's motion model: trajectories at commanded speed
  with no dynamics, a servo-enable register that never answers, a 5 s
  timeout per mode switch. Cycle times through it are optimistic.
- Automatic error recovery in every sim run. The stop-on-error switch is
  built and tested on the fake arm, never provoked on the controller.
- The arm's placement accuracy comes from the simulator; on hardware it
  is calibration plus the controller's repeatability, not yet measured.

## 5. Known defects and open items at the stopping point

- Viam loop with planning: works at 40 deg/s (8 of 8, 15.4 s), fails at
  60 deg/s on the controller's Cartesian speed limit; the planner also
  rejects some subgoals for self-collision between the declared cup
  capsule and the arm's own links (a 5 mm shorter capsule is suggested,
  untested).
- Logs missing for viam-motion-v1 and v2, viam-v1 and v2, viam-vision-v1,
  the calib-table-v1 A3 and A4 re-solves, and `scripts/check.sh --smoke`
  has never been run: all are reruns, listed in the audit.
- Cup-on-table after a covered-phone skip (two cases in 52 picks): a
  detector false positive the wrist refiner did not catch.
- The Nexus 5 stand-in's plain back reads as a screen (a texture, not a
  phone, problem).
- Real overhead masks at D435 noise are colour or box quality only; no
  segmentation head should be trained on them.
- The touching-phone split works on exact depth and on the wrist at D405
  noise (on by default in the loop), not on the noisy overhead.
- Of the thirteen silent-fallback patterns in the audit, eleven are now
  loud or counted (A to K); the vacuum `wait` flag in the Viam mirror (E,
  second half) and the committed-log rule (M) remain.

## 6. Reproducing a number

Every script prints `RESULT` lines; the run pattern is
`python name.py 2>&1 | tee name.log | grep -E "RESULT|Error|Traceback"`,
in the Isaac venv for simulation, `~/env_gputest` for training and
detection, `~/env_viam` for anything that talks to the cameras or Viam.
GPU runs go through `scripts/with-gpu-lock.sh <owner> <cmd>`; arm or
viam-server runs take `~/.cell-locks/controller`. `viam/run.sh <config>`
starts viam-server. The benchmark that produced the headline pipeline
numbers:

```bash
scripts/with-gpu-lock.sh review "HEADLESS=1 ZONES=brand PHONE_SET=catalogue PERCEPTION=detector STATION=1 DEPTH_NOISE=realsense CLASSIFIER=runs/classify-v2 LAYOUTS=5 N_PHONES=10 SEED0=300 ~/env_isaacsim/bin/python sort-bench-v1.py 2>&1 | tee sort-bench-review.log | grep -E 'RESULT (layout|overall)'"
```
