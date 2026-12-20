# Area 4: the refusal and fault policy (issue #71)

External review finding 2, work package B3 (docs/external-review-2026-12-19.md,
docs/external-review-2026-12-19-handoff.md section 10). Branch `issue-71-refused-hover`, cut from
`fix/wrist-cam-tilt` at 290c4cd.

## What was wrong

At 290c4cd the move helper in cell/sorting.py treated only positive codes as controller faults
(`if c > 0 and c not in CODES_SOFT`). So:

- the hover loop tried each yaw candidate and, when every one was refused (-7 joint limit, -9 e-stop),
  went on anyway with the first candidate's yaw: it descended and switched suction on;
- a negative fault code (e-stop -9, not connected -1, not ready -2) never stopped anything;
- the clean-up pass flew all 16 scan poses after the first had returned controller error 1;
- the pre-scan (cell/topness.py `WristPrescan._scan`) and the park moves called the arm directly, with no check.

## What changed

`cell/motion_outcome.py` (new) gives every arm command result one of four outcomes:

| outcome | codes | what the loop does |
|---|---|---|
| ok | 0 | goes on |
| soft | 100, 41, 101 (CODES_SOFT) | as before: retry, or check the result |
| refused | -6, -7, -8, 12 | nothing moved. Retried only from a verified pose with another candidate; when the candidates run out, the pick is abandoned before any descent. From below the hover, or with the phone on the cup, it escalates to a stop |
| fault | any other code: positive controller codes, -9 e-stop, -1 not connected, -2 not ready, unknown or non-integer codes | the sequence ends at once. No further ordinary move, no gripper command; the run ends with a stop reason. Exception: the old `auto_recover` policy (sim backends only) still clears a positive code with `arm.recover()`, and the command counts as not done |

`MO.check(arm, code, where, auto_recover, escalate)` applies the policy; `cell.sorting.check_move` wraps it
with the loop's recovery setting. `ControllerError` now lives in `cell/motion_outcome.py` (re-exported from
cell.sorting), with `kind` and `stop_reason()`.

Where it applies, all in cell/sorting.py unless noted:

- Hover (`hover_move`). The position is read before each candidate. A refusal is accepted as such only if the
  arm still reads there afterwards; otherwise it is an unknown state and the pick stops. The gate opens only on
  ok, a move error under `hover_verify_mm` (new setting, 5 mm) and a position read within 5 mm of the commanded
  hover. If every candidate is refused or not reached, the pick is abandoned (`refused_code`, no descent, no
  vacuum) and the loop goes on to the next phone with a miss. The wrist re-hover and the unit-check turn go
  through the same function. A refused re-hover abandons the pick; a refused turn leaves the yaw as it was.
- The descent gate (`descent_permitted`). Before every descent (vertical, guarded, tilted) the last hover must
  have been ok and the TCP must read within 5 mm of it; otherwise the pick is abandoned. A refused descent
  (plain, guarded approach, guarded line, tilted reorient or axis line) abandons the pick with no grip and goes
  back to the hover.
- Grip and release (`set_vacuum_gripper`, jaws) are classified. A fault stops the pick. 41 stays soft.
- The guarded commands: `GuardResult.code` goes through the same check. cell/guarded.py itself is not changed
  (that is #72).
- After the grip: a refused lift, set-back, station transit or retreat raises a stop. A refused pad transit
  tries the other half-turn yaw (the same placement for a rectangle) and stops if that is refused too. A
  refused set-down takes the existing yaw-flip path from the hover; refused again, it stops with the phone on
  the cup, with no release from above the pad.
- A fault mid-carry stops at once with the phone held. `PickResult.gripped` is kept on the stopped result.
- Parking (the park after a skip in `sort_pile.attempt`, the park after a unit set-back) and the last-item nudge
  (`nudge_phone`) are classified.
- Clean-up pass: `fly()` raises on a fault and `_cleanup_pass` ends at once with the stop reason. Refused scan
  poses are skipped as before.
- Pre-scan (cell/topness.py): a fault raises `ControllerError`, with no further pose and no park; a refused
  pose is skipped. The new `WristPrescan.auto_recover` attribute is set by sort_pile from the loop's policy.
  sort_pile catches the error around the every-round scan and the triggered planner, and stops.
- Records. `SortResults.stop_reason` and `stop_code` are new; `PickResult.refused_code`, `fault_code` and
  `stop_reason` are new. RESULT lines: `RESULT stop reason: ...` once per run; a refused pick's line reads
  `FAILED, <s> s, REFUSED code -7, ...`; `summarize()` adds `stop reason: ...` and `refused picks N`.
- A refused hover candidate that a later candidate made good, and the refused first pad-transit yaw, no longer
  mark a placed phone as failed. Before, any non-zero code in `codes` did.

The surface-aligned path (#21) and the reject area are unchanged except for the checks above. The other files
of issue #74 (arm_viam, arm_mirror_viam, arm_real) are not touched.

## Test matrix

`tests/test_sorting_refusals.py`, 37 cases, all on the fake arm:

| case | result |
|---|---|
| classification of 19 codes (0, 100, 41, 101, -6, -7, -8, 12, 1, 2, 9, 22, -1, -2, -9, -42, None, "0", True) | pass |
| `check`: recover only positive codes when allowed; e-stop, disconnect and unknown codes never recover; escalation | pass |
| reviewer `test_no_descent_without_hover[-7]`: abandoned, no set_position, no vacuum, `refused_code` -7 | pass |
| reviewer `test_no_descent_without_hover[-9]`: stopped, `fault_code` -9, no gripper command | pass |
| reviewer `test_cleanup_stops_on_controller_error`: 1 move, `stop_reason` "clean-up fault ..." | pass |
| refused first candidate, the quarter turn succeeds: placed, ok | pass |
| exhaustion (-6 on every hover), 2 rounds: both abandoned, no stop, no set_position, no vacuum, RESULT line and summary | pass |
| a refusal after which the arm reads elsewhere: stop (unknown state), no second candidate | pass |
| a hover reported ok but not reached: gate closed, no descent, no vacuum | pass |
| a refused descent: abandoned, no vacuum | pass |
| disconnect (-1) on the hover: stopped, stop reason "not connected" | pass |
| e-stop on the pad transit with the phone on the cup: stopped, `gripped`, vacuum still on, no release call | pass |
| pad transit refused at both yaws: the half turn tried, then stopped holding, no release | pass |
| pad transit refused at the first yaw: the half turn places the phone | pass |
| park fault after a skip: stopped, no move after the park | pass |
| pre-scan fault on the first pose: no further pose, no park, no pick; stop reason "pre-scan fault ..." | pass |
| WristPrescan unit: refused pose skipped (2 of 3 ok); fault raises with no further pose; auto-recover on a positive code | pass |
| reviewer `test_failed_release_no_stack_credit` (release returns -1: stop, no stack credit) | pass |
| reviewer `test_unguarded_rejected_setdown` (set-down refused at both yaws: phone kept on the cup) | pass |

One existing test changed: in `tests/test_prescan.py`, the stand-in arm's failed pose returned 9 (controller
not ready). Under this policy that is a fault and stops the scan, so the stand-in now returns -7 (a refused pose)
by default. The test still checks that a failed pose is counted and the rest still fuse.

Suites (`~/env_isaacsim/bin/python -m pytest -q tests`): 875 passed and 2 skipped on 290c4cd, 912 after
(875 + 37). Rebased onto c85acd7 (#74 merged): 903 before, 940 after. `scripts/check.sh`: CHECK OK.

The reviewer's cases folder (`python -m pytest -q -p no:cacheprovider docs/review-2026-12-19/verification/cases`):

| tree | failed | passed |
|---|---|---|
| fix/wrist-cam-tilt 290c4cd | 18 | 8 |
| this branch on 290c4cd | 12 | 14 |
| fix/wrist-cam-tilt c85acd7 (#74 merged) | 15 | 11 |
| this branch rebased on c85acd7 | 9 | 17 |

The six that now pass: `test_no_descent_without_hover[-7]` and `[-9]` and `test_cleanup_stops_on_controller_error`
(this issue), plus three from other findings that the same policy settles: `test_failed_release_no_stack_credit`,
`test_unguarded_rejected_setdown` and `test_guarded_setdown_no_release_on_fault[rejected]`. A release fault, a
refused set-down and a guard error 1 are all classified now. After the rebase, the 9 still failing belong to #72
(guard internals: non-arrival x3, sensor loss, stall, state read, stop failure) and #73 (unknown vacuum state,
wrist lost after a re-hover). The three adapter cases were fixed by #74. On 290c4cd,
`docs/review-2026-12-19/test_review_v1.py` gave the same counts as the folder: 18/8 before, 12/14 after.

## GPU check

Run on 2d2bf84 plus this branch (`SCENARIO=stuck_pair SEED=100 HEADLESS=1 python scenario-v1.py`, 05:46 UTC,
`logs/scenario-stuck_pair@refusal-100.log`, `results/scenarios/stuck_pair-100.json`): picks_ok 6/6, rejected 4
(both welded pairs flagged after the lift and taken to the reject area), drops 0, strays 0, operator items 0,
cycle 12.6 s, 1.6 min wall, no stop reason, no traceback. Same 6/6 as before the branch, so the three sim-side
differences listed below did not change the outcome: (1) the hover also needs a position read within 5 mm (SimArm
returns 0 only after settling to 1 mm); (2) a pick whose first yaw was refused but which then placed counts ok;
(3) an e-stop or refused lift, carry or set-down stops the run. A first attempt (02:52 to 03:52 UTC, then 03:55
to 05:25) gave up twice because the lock was held by the recording chain (`baseline-rerecord-high40`, 02:40 to
05:45).

## Hand-over

Done: one classification (cell/motion_outcome.py) for every arm command in the sorting loop, the clean-up and the
pre-scan; the descent gate; refusals retried only from a verified pose; exhaustion abandons before descent;
faults and unretryable refusals stop the run with `SortResults.stop_reason`; per-pick `refused_code` and
`fault_code`. Numbers: 37 new fake-arm cases; suite 940 passed on c85acd7; reviewer cases 15 failed / 11 passed
on c85acd7 down to 9 / 17. Not done: the guard internals (#72), grip routing (unknown vacuum state, wrist lost after a re-hover,
#73) and the adapters (#74). `still_holding()` still reads an unreadable vacuum state as "not holding" (a
#73 question). The soft code 2 (controller warning) is treated as a fault, as the old positive-code rule did;
if the real 850 returns 2 on moves that complete, it belongs in CODES_SOFT. Settle that on bench day. Next step:
#72 can route its new non-arrival and stall results through `MO.check` / `check_move` in the `guarded()` helper.
