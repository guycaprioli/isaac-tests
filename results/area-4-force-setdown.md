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
