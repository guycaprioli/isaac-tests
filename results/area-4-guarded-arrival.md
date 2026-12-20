# Area 4: guarded descent terminal outcomes (issue #72)

External review finding 3 (docs/review-2026-12-19/). Branch `issue-72-guarded-arrival`, cut from
`fix/wrist-cam-tilt` at ecc1c26. CPU only; no GPU run was made on this branch.

## What was wrong

At ecc1c26 `cell/guarded.py` decided arrival from one thing: whether `get_state` said MOVING.

- A failed state read (-1, 4), a pause (0, 3) or a stop (0, 4) each counted as arrival: a descent to 80 mm
  reported `reached` at 99.9 mm.
- A missing force baseline became 0.0. Losing every force sample while moving let the descent run to its end.
- A stalled descent (state MOVING, TCP not moving) timed out with code 0. The sorter released the phone at
  38 mm instead of 18 mm.
- The return codes of `set_state(4)` and `set_state(0)` were never checked. The compliant press ran after a
  stop that had failed.

## What changed

`cell/guarded.py`: `guarded_descent` returns a `GuardResult` with one terminal `outcome`
(`cell.guarded.Outcome`), decided from live reads. A move call that returns 0 only means the command was
accepted, never that the arm arrived.

| outcome | when | sorter route |
|---|---|---|
| ARRIVED | state not moving (sleeping or ready) and a live position read within `arrive_tol_mm` (3D) of the commanded point | set-down: release; pick: grip |
| CONTACT | \|Fz - baseline\| over the threshold on `confirm` fresh samples, valid baseline, stop verified | set-down: release if not below planned - tol; pick: press (only after the verified stop), grip |
| TIMEOUT | 2 x nominal time + 3 s elapsed | set-down: fault stop, phone held; pick: soft, back to the hover, abandon the pick (no vacuum) |
| LOST_FEEDBACK | state or position read failed, or no finite force sample for `stale_s` (0.05 s) while the line runs | fault stop |
| STALLED | state MOVING but the TCP moved under 0.2 mm in 0.3 s while away from the goal | fault stop |
| INTERRUPTED | paused or stopped state before arrival; or not moving, short of the goal, after a 0.3 s start-up grace | fault stop |
| STOP_FAILED | `set_state(4)` or `(0)` non-zero; or not at rest within 0.5 s (state not moving and two reads one poll apart within 0.1 mm); or the TCP more than 3 mm from where the stop was sent | fault stop, no back-up move, no press |
| NO_BASELINE | the sensor zero non-zero, or no finite sample before the descent | refused before any motion; fault stop |
| REJECTED | the move call returned non-zero | the existing #71 classification of the code (fault raises, refusal: yaw retry or abandon) |

The result also carries `xyz_stop_mm` (the last live position), `last_fz_n`, `baseline_n` and `stop_ok`. It
keeps `tripped` (a contact was seen) and `reached` (now a property: `outcome == ARRIVED`), so
`force-sensor-v1.py` and the hooks still read it. Failed outcomes carry negative non-SDK codes
(`GUARD_CODES`, -901 to -906; -907 `CODE_GUARD_UNAVAILABLE`). Because they are negative,
`cell.motion_outcome` never treats them as positive controller codes that auto-recovery would clear.

`cell/sorting.py`:
- **Hardware profile.** With `guarded_setdown` or `guarded_pick` on and no F/T sensor answering, the pick
  raises `ControllerError(kind "guard unavailable")` before any motion. The run stops with a stop reason.
  Before this change the guard switched itself off without a word. Both settings stay off by default.
- **Set-down** (`put_down`, also used for the unit check's set-back in the pile): the phone is released only on
  ARRIVED, or on CONTACT with the TCP not below the planned release height minus `guard_arrive_tol_mm`.
  On any other outcome:
  - the vacuum stays on;
  - `guard_failed` backs the arm up to the hover if it still answers (state readable and not moving or paused,
    position readable), but never after STOP_FAILED;
  - the run then stops with `SortResults.stop_reason`, for example `fault: guarded descent lost feedback
    (code -902, ...) on guarded set-down at pad bravo with the phone on the cup to (...): lost feedback (no force
    sample for 0.055 s while moving); left where it stopped`.

  The code has nowhere else to send a held phone it cannot set down. The #71 policy already stops the run
  with the phone on the cup when the set-down is refused at both yaws, so this follows it.
- **Other-yaw retry** after a refused set-down now runs guarded too when the guard is on. Before, it was an
  unguarded line. A contact there is logged but does not update the pad's record.
- **Guarded pick:** the grip happens only after ARRIVED or CONTACT. The press runs inside the guard and only
  after a verified stop. A timeout backs up to the hover and abandons the pick (no vacuum, the run goes on).
  Every other failed outcome stops the run.
- New setting `guard_arrive_tol_mm = 5.0`, the same as `setdown_arrived_mm`. The sim's asynchronous line can end
  1 to 2 mm short after its settle timeout; 5 mm accepts that and still rejects the reviewer's 20 mm short stall.

## Numbers

Reviewer cases, `~/env_mujoco/bin/python -m pytest -q docs/review-2026-12-19/verification/cases --tb=short -p no:cacheprovider`:

| case | ecc1c26 | this branch |
|---|---|---|
| test_guarded_descent_v1::test_non_arrival_state[reading0] (-1, 4) | fail | pass (LOST_FEEDBACK) |
| test_guarded_descent_v1::test_non_arrival_state[reading1] (0, 3) | fail | pass (INTERRUPTED) |
| test_guarded_descent_v1::test_non_arrival_state[reading2] (0, 4) | fail | pass (INTERRUPTED) |
| test_guarded_descent_v1::test_sensor_loss_in_motion | fail | pass (LOST_FEEDBACK, stops near 98.6 mm) |
| test_guarded_descent_v1::test_guarded_setdown_no_release_on_fault[stall] | fail | pass (STALLED, no release, stop) |
| test_guarded_descent_v1::test_guarded_setdown_no_release_on_fault[rejected] | pass | pass |
| test_guarded_descent_v1::test_guarded_setdown_no_release_on_fault[state_read] | fail | pass (LOST_FEEDBACK, no release, stop) |
| test_guarded_descent_v1::test_stop_failure_prevents_press | fail | pass (STOP_FAILED, moves == [20]) |
| test_grip_routing_v1::test_unknown_vacuum_state | fail | fail (issue #73, not touched) |
| test_grip_routing_v1::test_wrist_lost_after_rehover | fail | fail (issue #73, not touched) |
| total | 9 failed / 17 passed | 2 failed / 24 passed |

No reviewer case looked wrong for the design, and none was edited.

CPU suite, `~/env_mujoco/bin/python -m pytest -q -x tests`: 911 passed, 23 skipped at ecc1c26; **942 passed,
23 skipped** on this branch. The 31 new cases in `tests/test_guarded_outcomes.py`:
- guard level: each outcome, including an accepted move that never runs, a failed position read, NaN samples,
  a dropout shorter than the staleness window (still ARRIVED), a timeout whose stop fails, a stop the arm
  ignores, and three ways to get no baseline;
- sorter level: guards on with no sensor (no motion at all), guards off with no sensor (unchanged), set-down
  TIMEOUT / LOST_FEEDBACK / INTERRUPTED (never released, stop reason, back-up only when the arm answers), a
  `sort_pile` run ending with `stop_reason`, pick timeout (abandon, no vacuum, run goes on), pick stall (stop),
  pick stop failure (no press, no vacuum), and the good path still releasing.

## Not done

- The two `test_grip_routing_v1` cases (unknown vacuum state, wrist lost after re-hover) are issue #73.
- **GPU no-regression check, for the coordinator to run under the GPU lock** (not run here):
  `scripts/with-gpu-lock.sh env SCENARIO=tight_stack SEED=100 HEADLESS=1 GUARDED=1 FT=1 CUP_CONTACT=1 python scenario-v1.py`
  and the same with `GUARDED=0`. What to watch on the GUARDED=1 run:
  - any new `STOP_FAILED` or `INTERRUPTED` RESULT lines. The sim's stop settles within a physics step or two,
    and stop verification allows 0.5 s and 3 mm; a false STOP_FAILED there means the tolerances need widening
    for the sim;
  - placed counts against the area-4-force-setdown numbers.
- Staleness is checked by sample presence only. A sensor that keeps returning the same old value with code 0
  is not caught. The real UFACTORY sensor's sample counter could close this on bench day.

## GPU check (coordinator, 2026-12-20 06:00 to 06:23 UTC, local RTX 5060 Ti)

`SCENARIO=tight_stack SEED=100 HEADLESS=1 FT=1 CUP_CONTACT=1` with GUARDED=1 then GUARDED=0 on this branch
(`logs/scenario-tight_stack@guardarrive1-100.log`, `logs/scenario-tight_stack@guardarrive0-100.log`).

| run | picks ok | skipped | drops | strays | operator items | cycle s | wall min | stop reason | guard outcomes other than arrived/contact |
|---|---|---|---|---|---|---|---|---|---|
| guarded on | 12/13 | 13 | 0 | 0 | 2 | 13.4 | 5.2 | none | 0 (26 guarded descents, no early contact) |
| guarded off | 11/13 | 7 | 2 | 2 | 3 | 13.5 | 4.9 | none | n/a (unguarded path, unchanged by this issue) |

No STOP_FAILED, INTERRUPTED, STALLED or LOST_FEEDBACK outcome in the sim at the default tolerances (arrive 5 mm,
stop verified within 0.5 s, 0.1 mm between polls, 3 mm drift), so the tolerances are not too tight for the sim.
The guarded run matches the A6000 row for this seed in area-4-force-setdown.md (13 picks, 11 set-downs on e32ccc4).
The two drops in the unguarded run are on the path this issue did not touch (tilted picks on the tight stack, #21);
the same seed gave 12 picks and 0 drops on e32ccc4 before #21, so that is a #21 question, not a #72 one.

## Hand-over

Done: `cell/guarded.py` returns a terminal outcome (ARRIVED, CONTACT, TIMEOUT, LOST_FEEDBACK, STALLED,
INTERRUPTED, STOP_FAILED, NO_BASELINE, REJECTED). Arrival is verified by a live position read, a valid
baseline and fresh samples are required, and the press runs only after a verified stop. `cell/sorting.py`
releases and grips only on ARRIVED or CONTACT. Every other outcome keeps the vacuum, backs up when the arm
answers, and stops the run with a stop reason; a timed-out pick abandons that pick. Guards on with no
sensor refuse the pick before any motion. Reviewer cases went from 9 failed / 17 passed to 2 / 24 (the 2 are
#73's), and the suite from 911 to 942 passed. Not done: the GPU no-regression pair above, and #73. The next
step starts with the coordinator's GPU run. If the sim shows false STOP_FAILED or INTERRUPTED, tune
`stop_verified` (settle_s, still_mm, drift_mm) or the start-up grace in `_run`. Then, on bench day, measure
the real 850's stop latency and the sensor's sample freshness before the guards go on.
