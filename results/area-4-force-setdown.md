# Area 4: force set-down (F/T sensor backstop), 2026-12-19

Branch `area-4-force-setdown`. The owner saw phones pressed into stacked pads at set-down (high40 replay,
pick 55) and into the pile on some picks. The physical UF850 has the UFACTORY six-axis F/T sensor option
(docs/force-sensor-2026-12-19.md). This piece puts the sensor into the arm interface and the sim, and uses
it as a safety backstop on the set-down and the pick descent.

## Cause (read from cell/sorting.py before the change)

The set-down target was `count x thickness + place_clearance_m (4 mm) + carry`. The carried phone's tilt
sag was already in the carry, but the stack was never measured: phones on a pad lie at their own tilts and
offsets, so the real top is higher than count x thickness, and the arm pushed the new phone into the stack
with its joint drives until the position wait gave up (a timeout within `setdown_arrived_mm` 5 mm counted
as arrived). The pick descent has the same exposure: its end is `z_top + approach_mm` from the depth
estimate, which can be low by several millimetres (a raised or tilted phone, D435 noise at 1.64 m).

## Policy (the owner's corrections during the work)

* The force reading is a **backstop, not the release trigger**. "its ok to drop the phone from a short
  height... we dont need to force sensor to trigger a release.. its more of a safety backstop".
* Set-down: the release height is planned `release_drop_mm` (chosen: **10 mm**, was 4 mm clearance) above
  the pad's planned top plus the carry; the phone drops the rest. During the slow last stretch the sensor
  stops the arm early if the tool-axis force rises by more than `contact_force_n` (3 N) over the carried
  load; the phone is released there and the trip is logged as an early contact with how early.
* Pick: the grip height stays the computed one; a trip stops the descent early and the tool grips there
  (cup: after a compliant press of up to `guarded_press_mm` 2 mm while the force stays under
  `guarded_press_max_n` 10 N, so a first contact on one rim of the cup on a tilted phone does not defeat the
  seal; jaws: no press). No contact: grip at the computed height, as before.
* The stack height per pad is meant to come from the pad camera (cam2, `cell/pad_height.py`, being built on
  `area-3-pad-height`); the force only corrects it when it trips. See the interface below.

## What was built

* `cell/arm.py`: `set_ft_sensor_enable(on_off)`, `set_ft_sensor_zero()`, `get_ft_sensor_data(is_raw=False)
  -> (code, [Fx, Fy, Fz, Tx, Ty, Tz])` (sensor frame, N and N.m, zero subtracted), `get_joints_torque()`,
  the brief's spellings `ft_sensor_enable(on)` / `ft_sensor_set_zero()` as aliases, and `has_ft_sensor()`.
  Not abstract: a backend without a sensor answers `CODE_NOT_READY` (-2). The installed SDK (1.18) spells the
  calls `set_ft_sensor_enable` / `set_ft_sensor_zero`; the brief's `ft_sensor_enable` / `ft_sensor_set_zero`
  do not exist in it, so the interface follows the SDK and keeps the brief's names as aliases.
* `cell/arm_real.py`: plain pass-through of the four calls to `XArmAPI`.
* `cell/arm_fake.py`: the stub, `ft_fn(arm) -> raw 6-vector` or a fixed `ft_reading`; both None means no
  sensor (so every earlier fake-arm test runs unchanged).
* `cell/arm_sim.py`: the sensor model (below); an asynchronous straight line (`set_position(wait=False)` with
  no radius returns at once and each physics step advances it, `get_state` says moving, `set_state(4)` stops
  it where it is; any blocking move first finishes it); `step_once()`; `ft_peak_begin/ft_peak_end` (a sim-only
  instrument: the largest |dFz| every physics step, also inside blocking moves the program cannot poll); and
  `cup_contact=True`, a compliant collider on the cup (3 N/mm, damping 30 N.s/m, ESTIMATED bellows), without
  which the cup passes through phones as in every earlier run and a pick could never be felt.
* `cell/tools.py`: `FT_SENSOR_HEIGHT_M = None` (measured on arrival and added to every tool length and the
  controller's TCP offset) and `FT_SENSOR_MASS_KG = 0.6` (not added to any tool mass yet).
* `cell/guarded.py`: `guarded_descent(arm, x, y, z_end, yaw, speed=25, acc=500, threshold_n=3, press_mm,
  press_max_n)` against the Arm interface only: zero, 0.1 s settle, baseline Fz, non-blocking line, poll every
  5 ms (one physics step in the sim), stop with `set_state(4)` + `set_state(0)`.
* `cell/sorting.py`: `SortSettings.guarded_setdown`, `guarded_pick` (siblings, both switched together by the
  scenario script's `GUARDED=1`), `guarded_speed_mm_s` 25, `guarded_acc_mm_s2` 500, `guarded_approach_mm` 20
  (fast to 20 mm above the planned end, then slow), `contact_force_n` 3, `release_drop_mm` 10,
  `guarded_press_mm` 2, `guarded_press_max_n` 10, `stack_top_fn`, `guard_hook` (instrument). The unit check's
  set-back-down in the pile uses the same set-down (planned top: the table). Without a sensor on the backend
  both flags do nothing. `SortResults.stack_top_m` is the per-pad record.
* `guarded_overshoot_mm` from the brief was dropped: under the backstop policy the slow descent ends at the
  planned release (or grip) height, which is above the estimated top, so there is no "past the estimate"
  stretch to bound.

## The stack-top interface (for `cell/pad_height.py`)

```python
SortSettings.stack_top_fn: Optional[Callable[[str], Optional[float]]] = None
# pad name -> the measured top of that pad's stack in metres (base frame, tabletop z = 0), or None
```

Consulted before each placement (on the guarded path, and on the old path whenever it is set). Order:
1. `stack_top_fn(pad)` when it returns a number: the planned top. The release goes `release_drop_mm` above it
   plus the carry (guarded), or `place_clearance_m` above it (old path).
2. else the pad's record `SortResults.stack_top_m[pad]`: after every set-down, the contact surface plus the
   placed phone's thickness when the backstop tripped, else the planned top plus the thickness.
3. else `count x thickness` (the old estimate).

A trip always overrides the record, and the `RESULT   set-down at pad ...` line gives the contact surface and
its difference to the estimate in use (`source` camera, record or count). The camera estimator plugs in with
one line in the script that builds the settings: `settings.stack_top_fn = estimator.top_of`.

## The sensor model (assumptions)

* Reading: Isaac's incoming-joint force and torque of the flange link (`link6`): everything that loads the
  flange (the link's own weight, the tool, a held phone through the surface-gripper joint, contacts on the
  cup collider). Experimental Articulation: `get_link_incoming_joint_force(link_indices=[row])`; the
  deprecated `get_measured_joint_forces` row joint_index + 1 is the fallback.
* Frame: from joint 6's child frame (its `localRot1` on link6) into the tool frame; the tool frame is the
  flange frame here (the TCP correction C is identity on the uf850 asset). Torques are about the joint-6
  origin, not the unknown sensor origin.
* Zeroing: `set_ft_sensor_zero` stores the present raw vector and subtracts it (the tool's weight, and the
  held phone's when zeroed while holding). No gravity compensation by orientation (the tool always points
  down in this loop, so the weight stays on the tool axis). The guarded descent zeroes at the start of each
  slow stretch and compares |Fz - baseline|, so neither the sign convention nor the carried load matters.
* Quantised to 0.4 N and 0.01 N.m, sampled and held at 200 Hz of sim time (the physics runs at 60 Hz, so
  every step gives a fresh sample). No noise, crosstalk, hysteresis or filter beyond quantisation.
* The sensor's height is unknown and not in the tool; its 600 g is not in the tool mass.
* Stop latency: one physics step (1/60 s: 0.42 mm at 25 mm/s). The real controller's latency on a
  `set_state(4)` is unmeasured and is what sets the press depth on the real arm.

## Numbers so far

Sensor check, `force-sensor-v1.py` (log `force-sensor-v1-confirm1.log`, trip on one sample; the position hold
after a stop is in, `force-sensor-v1-nohold.log` is the run before it):

| check | result |
|---|---|
| zeroed reading at rest, 1 s | 0.00 N max |
| static load: phone alpha 172 g (1.69 N) gripped and lifted | change -1.60 N, 0.09 N off m g (within the 0.4 N resolution) |
| bare cup onto a static block (top 50.0 mm), 25 mm/s | stop 49.72 mm (-0.28 mm), peak 5.6 N; held 0.5 s after: 4.8 N, TCP unmoved (without the hold: 12.8 N, 0.8 mm sag) |
| held phone onto the block | phone bottom at contact 50.02 mm (+0.02 mm), peak 4.8 N, phone still held |
| free descent to 40 mm | reached 39.83 mm, no trip, peak 0.4 N |

First guarded scenario run, tight_stack seed 100 (`results/area-4-force-setdown/scenario-tight_stack@ft_guard-100-v0.log`,
before the fixes in commit "trip needs 2 consecutive samples"): 12/13 picks OK; 12 set-downs, 1 backstop trip;
the 11 untripped set-downs released 9.2 to 9.9 mm above the true top (no press); picks: 6 of 13 tripped,
contact a median 3.5 mm above the estimated top (the depth estimate low), peak 7.4 N max with the 2 mm press.
Two defects found in that run: (1) one set-down tripped 15.6 mm early over an empty pad with a 561 N reading,
cause not found (a one-sample spike is suspected; trips now need two consecutive samples and the records carry
the trace); (2) the truth frames used a transform twice, so pick truth and the post-drop offset/tilt were wrong
in v0 (fixed: untransformed bound).

## tight_stack seed 100, old path vs guarded (both FT=1 CUP_CONTACT=1)

Logs (in `logs/`) `scenario-tight_stack@ft_old-100.log`, `scenario-tight_stack@ft_guard-100.log`; tables from
`python force-setdown-report-v1.py old=... guard=...`. Depth = true top of the pad minus the held phone's lowest point
at the stop, with the loop's own carry estimate (negative: above the stack). Peak = largest |dFz| over the set-down
(sim instrument, every physics step, from the pad hover to the release; about 2 to 3 N of it is the arm's own
deceleration with no contact).

| path | set-downs | trips | depth median / max mm | peak median / max N | offset after release median mm |
|---|---|---|---|---|---|
| old (4 mm clearance) | 12 | - | -5.0 / -2.7 | 2.8 / 930.9 | 3.6 (unknown pad: 46 and 357) |
| guarded (10 mm drop + backstop) | 12 | 2 | -9.9 / -7.2 | 2.8 / 628.8 | 2.8 (unknown pad: 37 median) |

Per pad, the 10 non-unknown set-downs: old median peak 1.9 to 11.1 N (one motorola set-down 20.4 N), guarded 2.0 to
2.8 N, never above 3.0 N. Stack estimate (count x thickness) against the true top: median 0.0 mm, worst 2.7 mm: on this
12-phone scene the stacks are at most 3 high and flat, so the stack itself is not where the force came from.

### The two trips explained: the held phone hangs 40 to 56 mm lower than the loop thinks

Both trips (and both large forces on the old path) are the unknown-pad set-downs of the same two phones, phone_10
and phone_07. The script's truth for the held phone's lowest point under the TCP (`true_carry_mm`, added for this) on
the old run: **51.2 and 67.2 mm, against the loop's carry estimate of 10.6 and 10.9 mm**. The phones were gripped
steeply tilted in the deep pile and hang by the cup at that tilt; the loop's tilt sag (held_sag_m) uses the tilt the
detector reported at the hover, which was near 0 for these two. So:

* old path: the planned TCP put the phone's low corner **36.6 and 52.8 mm into the pad** (`true_depth_mm`); the drives
  pressed it until the wait gave up: 503 N and 931 N, and the phones ended 46 and 357 mm off the pad (the second
  flung off it).
* guarded path: the backstop stopped the descent at first contact, 18.2 and 9.2 mm above the planned release height
  (626 N for one physics step at the first: the corner of a rigid phone on a rigid surface, the solver throwing the
  tool up 9.7 mm in that step; 10.5 N at the second). The phones ended a median 37 mm off the pad centre, on it.
* Not a carried second phone: the unit check had nothing to say (no unit trip, the scene's finals put only these two
  phones on the unknown pad). Not the cup's collider against the held phone: phone_07 had no press at its pick (no
  pick trip), and two other pressed picks set down with no trip.
* The first guarded trip wrote its contact into the pad's record (36 mm against a true 8 mm), which made the next
  set-down plan 28 mm high. Fixed since: a trip whose contact is more than `implausible_trip_mm` (10 mm) above the
  planned release surface (the planned top plus the 10 mm drop; a genuine trip is always at least the drop above the
  planned top, so the limit counts from there, not from the top, else every genuine trip would be rejected), or whose
  reading is above `ft_capacity_n` (400 N), is logged as an "implausible trip" with its trace and keeps the record.
  Both trips here are implausible by that rule (28.1 and 9.2 + 28 = 47 mm above).

So the backstop did its job (it stopped two phones being driven 37 to 53 mm into the pad and one being flung), but
the real defect is the carry estimate on steeply gripped phones, and that is a perception job: measure the held
phone's tilt or lowest point after the lift (the wrist camera sees the underside edge, or the station frame does),
not the force sensor's.

### Pick truth: failed the hand check, no pick depth is reported

`true_top_at` (the top plane of the phone under the cup, from the stage) agrees with the detector's estimate to
0.2 mm on flat phones (phone_08, phone_09, phone_11) but disagrees by 7 to 20 mm on tilted ones, and on phone_10 it
puts the face 15.4 mm above the height at which the cup's collider actually met it (contact 52.26 mm, "truth" 67.68
mm), which cannot be. So the pick-depth columns of the report are wrong for tilted phones and are not used. What
is measured: guarded picks tripped 4 of 13, contact a median 3.1 mm above the estimated top (the depth estimate
low), peak 7.8 N at most with the 2 mm press; the old path's pick peak median 3.9 N, max 9.2 N. The tilt after the
release reads 0.0 deg for every phone, which is also suspect (the same frame code); offsets are plausible.

## high40 seed 100, old path vs guarded (both FT=1 CUP_CONTACT=1)

Logs (in `logs/`) `scenario-high40@ft_old-100.log` (complete: 32/33 picks OK, 15.2 min) and `scenario-high40@ft_guard-100.log`
(cut short: Isaac aborted on GPU out-of-memory, "Failed to initialize Spatial Hash Grid Resources", after 77 pick
attempts and 34 set-downs in 18 min; the guard records up to then are complete; the batch shared the card with other
sessions' runs). Both runs have the held phone's true lowest point (`true_carry_mm`).

| | old (4 mm clearance, no sensing) | guarded (10 mm drop + backstop) |
|---|---|---|
| set-downs | 32 | 34 |
| backstop trips | - | 2 (both plausible, see below) |
| set-down peak tool-axis force, median / max | 2.2 / **81.8 N** | 2.3 / **9.8 N** |
| set-downs above 10 N | 2 (motorola 37.2 N, other 81.8 N) | 0 |
| phone pressed below the stack top (carry estimate) | 3 of 32, up to 5.8 mm | 0 of 34 |
| stack estimate (count x thickness) - true top, median / worst | -0.6 / 10.7 mm | -0.6 / 16.7 mm |
| held phone hangs lower than the carry estimate by >10 mm | 0 of 32 | 2 of 34 (25.1 mm worst) |
| phone offset from the pad centre after release, median | 5.2 mm | 5.8 mm |
| pick peak force, median / max | 5.5 / 17.6 N | 0.8 / 9.3 N |
| pick backstop trips; contact - estimated top, median | - | 9 of 40; +4.0 mm |

Per pad (guarded): peak never above 3.1 N on apple, samsung, unknown and motorola; the two trips (google 9.8 N,
other 9.3 N) are the only set-downs above 3.1 N. Per pad (old): the "other" pad, whose stack ran 10.7 mm above count x
thickness, took 9.0 N median and 81.8 N max, and 3 of its 7 phones were pressed into the stack.

The two guarded trips, both correct contacts:
* google: planned top 8.0 mm, true 8.6 mm; the held phone hung 35.8 mm under the TCP against an estimated ~10.6
  (25 mm lower, a steeply gripped phone); its low corner met the stack 7.2 mm above the planned release height.
* other: planned top 40.0 mm (count x thickness), true top 50.5 mm; contact surface 51.4 mm, 1.4 mm above the planned
  release surface: the owner's case (a messy stack higher than count x thickness). The record took the contact and the
  next placement on that pad planned from it.

"Depth" from the true pad top in the guarded run reaches +8.5 mm on 3 set-downs with no trip and peaks under 3.1 N:
the true top is the highest point of any phone on the pad (a tilted or offset phone), not the point under the held
phone, so those are not presses. The old run's 81.8 N set-down is a press (the force says so).

## What the hang means for the carry model and the 10 mm drop

Across the four runs the held phone's true lowest point is within about 4 mm of the loop's carry estimate
(`carry_live = hang_m + thickness + held_sag_m`) on 74 of 78 set-downs (old high40: median -2.8 mm, worst +3.9; guarded
high40: median +0.3). On 4 of 78 (2 in tight_stack, 2 in high40) it hangs **25 to 56 mm lower**. Those are phones
gripped steeply tilted in the pile: the seal holds them at that tilt, and `held_sag_m` uses the tilt the detector
reported at the hover (`max(d1.tilt_deg, picked.tilt_deg)`), which was near 0 for them (the wrist's held-phone
measurement has no tilt, as the code says). So:
* the carry model's form is right; its input, the held tilt, is wrong for steep grips. The fix is a measurement after
  the lift: the wrist D405 (it sees the face and can fit its plane) or the station frame (it sees the lowest corner),
  then `held_sag_m` from that tilt. That is perception work, not force work; a hang more than ~15 mm past the estimate
  could also send the phone back to the pile for a flatter regrip.
* the 10 mm drop covers estimate errors up to 10 mm (stack higher than count x thickness, as on the "other" pad, 10.5 to
  10.7 mm), and costs 0.6 mm more offset after the drop (5.8 vs 5.2 mm median, high40). It cannot cover a 25 to 56 mm
  hang; the backstop does (stopped at 9.8, 10.5 N and one 626 N single-step spike against 503, 931 N and a phone flung
  357 mm on the old path).
* the backstop trips were correct contacts in every case examined (4 of 4: two hanging phones in tight_stack, one in
  high40, one high stack in high40). The "implausible" rule (contact more than 10 mm above the planned release surface,
  or over 400 N) would have kept the pad record unchanged for the three hanging-phone trips, which is right: the stack
  was not higher, the phone was lower.

## Pick depth: unverified

The pick-depth columns (old median 10.4 mm, max 39.1; guarded 4.5, max 27.5) come from `true_top_at`, which failed the
hand check on tilted phones (it put phone_10's face 15.4 mm above the height the cup's collider met it). They are not
evidence. The measured pick numbers are the forces (old max 17.6 N, guarded max 9.3 N) and the guarded contacts (9 of
40 high40 picks and 4 of 13 tight_stack picks met the phone a median 3.1 to 4.0 mm above the estimated top: the depth
estimate is low by that much on tilted, stacked phones). The tilt-after-release column reads 0.0 for every phone and
is also unverified (same frame code).

## Not done

* `guarded_setdown` and `guarded_pick` stay False by default. The backstop worked in every run (peak 9.8 N max against
  81.8 N, no phone pressed, no phone flung), but the high40 guarded run was cut short by the GPU running out of memory,
  each scenario ran once at one seed, and the carry estimate for steep grips needs fixing first. Turn them on once a
  second seed agrees.
* Pick truth (`true_top_at` in scenario-v1.py) is wrong for tilted phones; the pick-depth numbers are unverified.
* No sensor noise model; the real controller's stop latency on set_state(4) is unknown; the sensor height and mass are
  not in the tool; the jaws path is untested in the sim; the cup's 3 N/mm bellows stiffness is an estimate.
* The two-sample trip costs one physics step: 28.4 N instead of 4.8 N on a held phone against a rigid block
  (`force-sensor-v1.log` against `force-sensor-v1-confirm1.log`). In the scenarios the guarded peaks stayed under
  10 N except the single-step 626 N spike, so it stays; the real sensor's 5 ms sample makes it cheaper there.

## Hand-over

Done: the F/T sensor is in the arm interface (SDK names plus aliases), a pass-through on RealArm, a stub on FakeArm, a
model on SimArm (link6 incoming joint force, 0.4 N / 0.01 Nm, 200 Hz hold, zeroing; static load 0.09 N off m g, block
stop within 0.7 mm), an asynchronous line and a closed-loop hold in the sim, and the backstop on the set-down (release
10 mm above the planned top, early-contact stop, implausible trips keep the pad record), the pick (stop and grip, 2 mm
press) and the unit check's set-back; per-pad stack records and `stack_top_fn` for the pad camera. Numbers: high40
set-down peak 81.8 N old against 9.8 N guarded, 3 of 32 phones pressed old against 0 of 34; tight_stack 931 N and a
phone flung 357 mm old against a stop at first contact guarded. Not done: defaults stay off, a second seed, pick
truth, and the real cause of the big forces, the carry estimate for steeply gripped phones (25 to 56 mm hang on 4 of
78 set-downs), which is the next step and belongs to perception (held-phone tilt after the lift).

## Second seed on the A6000 (2026-12-20)

Runs: Hyperstack VM `isaac-lane-1` (RTX A6000 48 GB), tree e32ccc4 (contains aa6f962: reject area, 18 pads with cap 8,
fill-in-order pad choice), `scripts/scenarios.sh` through `cloud/hs-lane/run-queue.sh` with `FT=1 CUP_CONTACT=1`,
`GUARDED=1` (tag `@ft_guard`) against `GUARDED=0` (tag `@ft_old`), tight_stack and high40, seeds 100, 101, 102,
`TIMEOUT=3300`; 12 runs started 01:27 UTC, finished 05:09 UTC, none cut short, none crashed. Logs
`logs/scenario-<scenario>@ft_<variant>@hs-canada-1-<seed>.log`, rows in `results/area-11-edge-cases.md` (tags
`@ft_guard@hs-canada-1`, `@ft_old@hs-canada-1`). Tables from `force-setdown-report-v1.py guard=<log> old=<log>` (its
"all" row and the picks row; depth = true top minus the held phone's lowest point at the stop, positive is pressed
into the stack). The earlier force-sensor runs and this A/B are on different trees from the #36 edge-case rerun
(6ff0b5a); the A/B pairs are on one tree and one host, so they compare with each other.

| scenario | seed | variant | set-downs | trips | depth median mm | depth max mm | pressed >1 mm | peak max N | picks | pick trips | pick peak max N |
|---|---|---|---|---|---|---|---|---|---|---|---|
| tight_stack | 100 | guard | 11 | 2 | -9.4 | 5.5 | 1/11 | 540.8 | 13 | 5 | 6.1 |
| tight_stack | 100 | old | 12 | 0 | -4.1 | 5.0 | 1/12 | 785.4 | 12 | 0 | 7.7 |
| tight_stack | 101 | guard | 12 | 0 | -9.8 | -0.5 | 0/12 | 2.4 | 12 | 2 | 8.8 |
| tight_stack | 101 | old | 11 | 0 | -4.1 | 148.1 | 1/11 | 47.7 | 13 | 0 | 13.8 |
| tight_stack | 102 | guard | 12 | 0 | -9.8 | -2.8 | 0/12 | 2.2 | 13 | 2 | 3.9 |
| tight_stack | 102 | old | 12 | 0 | -4.0 | 3.0 | 2/12 | 73.0 | 13 | 0 | 6.1 |
| high40 | 100 | guard | 34 | 7 | -9.5 | 13.0 | 4/34 | 269.8 | 41 | 13 | 8.1 |
| high40 | 100 | old | 34 | 0 | -2.8 | 28.5 | 13/34 | 1468.5 | 40 | 0 | 11.0 |
| high40 | 101 | guard | 40 | 4 | -8.7 | 15.7 | 4/40 | 44.0 | 41 | 3 | 6.8 |
| high40 | 101 | old | 38 | 0 | -3.3 | 150.1 | 12/38 | 263.1 | 43 | 0 | 200.0 |
| high40 | 102 | guard | 44 | 10 | -8.4 | 156.3 | 14/44 | 153.9 | 50 | 6 | 6.9 |
| high40 | 102 | old | 40 | 0 | 2.1 | 34.7 | 21/40 | 616.1 | 46 | 0 | 14.1 |

Per seed, pressed more than 1 mm (set-downs): high40 old 13/34, 12/38, 21/40 (46 of 112, 41 percent) against guarded
4/34, 4/40, 14/44 (22 of 118, 19 percent); tight_stack old 1/12, 1/11, 2/12 against guarded 1/11, 0/12, 0/12.
Fewer contacts on all three high40 seeds, which is the condition issue #3 set for turning the defaults on. Peak
set-down force (max over the run): high40 old 1468.5, 263.1, 616.1 N against guarded 269.8, 44.0, 153.9 N; tight_stack
old 785.4, 47.7, 73.0 N against guarded 540.8, 2.4, 2.2 N. The guard does not remove the single-step spikes
(guarded tight_stack seed 100 peaks at 540.8 N, high40 seed 100 at 269.8 N). Picks: guarded runs trip 2 to 13 times per
run and keep the peak tool force at 3.9 to 8.8 N; old runs reach 6.1 to 14.1 N and 200.0 N once (high40 seed 101).
Completion is not worse: picks ok high40 guarded 34/41, 40/41, 42/50 against old 33/40, 38/43, 40/46. Not changed:
`guarded_setdown` and `guarded_pick` stay False by default; whether to turn them on is for the owner. Same caveats as
above (pick truth wrong for tilted phones, tilt column reads 0.0).
