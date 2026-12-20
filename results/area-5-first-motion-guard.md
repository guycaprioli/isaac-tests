# Area 5: first-motion guard in real-v1.py (issue #70)

External review finding 1 (docs/external-review-2026-12-19.md; handoff work package B1):
`real-v1.py`'s first motion could proceed on stale controller data. Offline change only;
nothing was run on a controller.

## What changed

`real-v1.py` `do_move(arm, q_seen)` (call signature kept; optional keyword arguments
`settle_s`, `clock`, `sleep`, `tag` for tests and the dry run):

- Every SDK status is checked before its value is used: `get_state`, `get_err_warn_code`,
  `get_servo_angle` (the SDK returns cached values with a non-zero status), `get_position`
  (the TCP is printed as `?` on a non-zero code).
- Prerequisites, each named in the refusal line, zero motion requests on any failure: six
  finite starting angles from the read pass; fresh state read; fresh error read; error 0 and
  warn 0; state 2 (idle); fresh six finite joint angles; within 1 deg of the starting pose;
  `motion_enable(True)`, `set_mode(0)`, `set_state(0)` each returning 0, stopping at the first
  failure; then state, codes, angles and pose again after the bring-up.
- After each move: a non-zero move code stops. Otherwise joint 1 must converge (two
  consecutive fresh reads within 0.05 deg of the target and 0.001 deg of each other, joints
  2-6 within 0.5 deg of the start) before a 5 s wall-clock deadline, and fresh reads must then
  show idle, error 0, warn 0. Any failure after the outward move: no automatic return, nothing
  else sent, the arm is left where it is for the operator.
- Every call goes through a tracing wrapper; the command trace (call, arguments, result,
  repeated polls collapsed) is printed at the end and returned in a report dict
  (`outcome` done/refused/stopped, `reason`, `motion_requests`, `trace`).
- The dry run now also calls `dry_run_first_motion`, which drives `do_move` against a scripted
  `MockSDK` (virtual clock) for nine cases and exits non-zero before the live pass if any case
  sends a different number of motion requests than expected.

Before the change (14ce60e) the reviewer's six cases gave 1 pass, 5 fail (both joint commands
sent in each fault case). After: 6 pass, in `docs/review-2026-12-19/test_review_v1.py -k
first_motion` and in `verification/cases/test_first_motion_v1.py`, both unchanged.

## Test matrix

`tests/test_real_v1_first_motion.py`, 44 cases, mock SDK only (real-v1.py loaded by path,
`main()` never runs, no xarm import):

| Case | Fault | Motion requests | Outcome |
|---|---|---|---|
| reviewer (x6) | none / error read -1 / angle read -1 / enable 1 / mode 1 / state 1 | 2 / 0 / 0 / 0 / 0 / 0 | done / refused |
| nominal | none; checks angles 15 then 10 deg, servo 1, wait, bring-up order | 2 | done |
| trace | none; trace equals the mock's call list, each with a result | 2 | done |
| prerequisite (x12) | stale angles (unchanged values, status -1), 5 angles, NaN, inf, None, state read -1, state 4, state 1, error 22, warn 11, error read -1 with cached zeros, motion_enable returns None | 0 | refused, reason names the prerequisite |
| starting pose (x5) | q_seen empty, None, 5 values, NaN, inf | 0 (no SDK call at all) | refused |
| arm moved | joint 3 at 2 deg vs read 0 | 0 | refused |
| bring-up (x3) | motion_enable / set_mode / set_state return 9; later steps not sent | 0 | refused |
| bring-up raises fault | set_state(0) returns 0 then error 1 | 0 | refused |
| missed deadline | joint stops 3 deg short | 1 | stopped |
| never still | joint 1 wobbles +-0.01 deg | 1 | stopped |
| late arrival | joint arrives 20 polls after wait returns, inside 5 s | 2 | done |
| between requests (x8) | stale angles, NaN, error 31, warn 2, error read -1, state read -1, state 4, joint 3 drifts 3 deg | 1, nothing else sent | stopped |
| move code | set_servo_angle returns 1 | 1 | stopped |
| after return | error after the return move | 2 | stopped (no third request) |
| dry run | the nine `DRY_RUN_CASES` | 2 / 0 x6 / 1 x2 | all ok |

Full suite: `~/env_isaacsim/bin/python -m pytest -q -x tests -p no:cacheprovider`: 811 passed,
2 skipped. `python real-v1.py` (dry run only): nine first-motion cases ok.

## Not verified

Nothing ran on the real UF850 controller or on the Docker simulator. The thresholds (1 deg
start, 0.05 deg arrival, 0.001 deg stillness, 0.5 deg hold, 5 s deadline, 0.3 s pause after
`set_state(0)`) are the script's earlier values or new guesses; the real controller's settling
noise may need the stillness threshold widened. State 2 is still required before the bring-up,
as before, so a controller that powers up in state 4 is refused until enabled by hand.
Freshness is judged from the SDK status code only; the SDK's report timestamps are not checked.

## Hand-over

Done: real-v1.py's first motion now refuses on any failed or stale read, any non-idle or
faulted controller and any failed bring-up command (0 motion requests in 27 prerequisite
cases), and never returns automatically after invalid feedback, a new fault or a missed
settling deadline (1 request in 11 cases); the nominal path sends exactly two joint commands;
the dry run exercises the same logic. Not done: a run against the Docker simulator
(`LIVE=1 SIMULATOR=1`, controller lock) to confirm the nominal path still converges there,
then the real arm on arm day (docs/arm-day.md section C). The next step starts with that
simulator run.
