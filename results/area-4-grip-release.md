# Area 4: grip state and release checks (issue #73)

External review finding 4 (docs/review-2026-12-19/). Branch `issue-73-grip-release`, cut from `fix/wrist-cam-tilt`
at 2bdc797. CPU only. No GPU run was made on this branch.

## What was wrong

At 2bdc797, `cell/sorting.py` read the grip as a yes/no question (`still_holding`), and it did not check the release
before updating records:

- A vacuum read that failed (`get_vacuum_gripper` -> (-1, -1)) counted as "not holding". After the pad transit the
  loop treated that as a drop: it switched the pump off over the pad hover and sent the clean-up to look for the phone
  (reviewer case `test_unknown_vacuum_state`).
- If the wrist camera lost the phone at the re-hover over its own centre, the loop kept the earlier estimate (the one
  the wrist had just contradicted), went down and switched the vacuum on (`test_wrist_lost_after_rehover`).
- On the unguarded path, a set-down that ended in code 100 with no arrival reading (or more than
  `setdown_arrived_mm` but at most 10 mm off) skipped the other-yaw retry and still switched the vacuum off.
- The release code was added to the list and never checked before `stack_tops`, the "released" hook and the retreat
  (#71 already stopped the run on a fault code; nothing checked a soft code or the cup's state afterwards).
- The pile set-back released after any descent that was not refused.

## What changed

`cell/sorting.py`:

| piece | rule |
|---|---|
| `grip_state(arm)` | HOLDING / EMPTY / UNKNOWN from one read. Source: `gripped_object` (sim), else the jaw width, else the vacuum. The vacuum's held bit counts only with code 0: state 1 is HOLDING; 0 (on, nothing held) and -1 (off) are EMPTY. A non-ok code, a missing, non-finite or unexpected state, or an exception is UNKNOWN. `still_holding` is now `grip_state == HOLDING`. |
| `read_grip(arm, s)` | Re-reads an UNKNOWN `grip_read_retries` (2) more times, `grip_read_pause_s` (0.1 s) apart (sim time, the fake arm's clock, else the wall clock). |
| lift check (new) | After the lift, before any carry: UNKNOWN stops the run (`CODE_GRIP_UNKNOWN` -911, kind "grip state unknown"; vacuum on, phone treated as held). EMPTY is a drop at the lift (`drop_segment` "lift"; the existing drop path: pump off, clean-up). The non-phone lift check uses the same read. |
| carry checks | After the station, set-back and pad transits: UNKNOWN stops the run the same way. It is never a drop and never a pump-off. The stop ends `sort_pile`, so no new pick starts while a phone may still be on the cup. |
| set-down gate (new) | The vacuum goes off only after a verified final set-down. That means code 0, or code 100 with the TCP within `setdown_arrived_mm` (the existing rule), or a guarded ARRIVED/CONTACT (#72). This covers the first yaw and the other-yaw retry, on the pad and the pile set-back. Otherwise the arm backs up slowly to the hover and the run stops (`CODE_SETDOWN_UNVERIFIED` -913, kind "set-down not verified"), with the phone on the cup. |
| `release_checked` | Sends the off command (a fault code still stops at once, #71), waits 0.3 s, then reads the grip back. A non-ok, non-fault code, or a HOLDING read, gets one more off command. EMPTY confirms the release. Still HOLDING, or the off command never came back ok and the cup does not read empty: the arm lifts `release_stuck_lift_mm` (20 mm) at the slow speed and the run stops (`CODE_RELEASE_FAILED` -912, kind "release failed"). The off command ok but the grip UNKNOWN: an unconfirmed release (next row). |
| confirmed release | In this order: retreat, `stack_tops` record, "released" hook, placed result. If the retreat fails, the record and the event are still written (the phone is down) and then the run stops. |
| unconfirmed release | The "release_uncertain" hook fires (new kind), then the arm retreats and reads the grip at the hover. Still not EMPTY: the run stops. EMPTY: `PickResult.release_uncertain`, not ok, no record, no "released". The pad is marked in `SortResults.pads_uncertain`. `sort_pile` records the set-down spot (so the clean-up leaves it), adds no ledger miss and adds the operator item "pad X: release not confirmed (pick n), check the pad and its count". The pile set-back takes the same read at the hover. |
| marked pad | The next set-down there uses the camera top (`stack_top_fn`) when it answers, and that clears the mark. Otherwise it plans one phone higher per mark (source "count+1 unconfirmed" or "record+1 ..."). On the record path the mark clears after the next confirmed release, because the record then includes the extra phone. On the count path the mark stays (the count never includes it). |
| wrist re-hover | No phone at the re-hover: re-images `reimage` times as at the first look, then gives up the pick (`skipped`, note "no detection at the re-hover ...") before any descent or vacuum call. |

`cell/run_audit.py` (`records_from_log`) and `cell/audit_sim.py` (`on_guard`) record `release_uncertain` on the pick
and otherwise ignore it. No geometry check reads it yet. `SortSettings.guard_hook`'s comment lists the new kind.

`tests/test_sorting.py::test_identify_hook_maps_the_held_prim_to_a_detection`: its stub `gripped_object` kept answering
"holding" after the vacuum went off, so the read-back called it a failed release. The stub now follows the vacuum.

## Reviewer cases

`~/env_mujoco/bin/python -m pytest -q docs/review-2026-12-19/verification/cases --tb=short -p no:cacheprovider`

| case | 2bdc797 | this branch |
|---|---|---|
| test_grip_routing_v1.py::test_unknown_vacuum_state | failed (dropped, vacuum off) | passed (stopped at the lift, CODE_GRIP_UNKNOWN, vacuum on) |
| test_grip_routing_v1.py::test_wrist_lost_after_rehover | failed (vacuum on) | passed (skipped, no vacuum call) |
| all 26 | 2 failed / 24 passed | 0 failed / 26 passed |

`docs/review-2026-12-19/test_review_v1.py`: 26 passed. Nothing under docs/review-2026-12-19/ was edited. The cases
assert nothing I would change.

## Tests

`tests/test_grip_release.py`, 32 fake-arm cases (style of test_sorting_refusals.py):
- the grip-state table: 10 readings, including a read that raises and the sim's `gripped_object`; re-reads.
- the lift: a read that keeps failing stops with the vacuum on, no carry; a read that fails twice and then answers is
  re-read and the pick completes; an empty cup is a drop at the lift.
- transit: a failed read at the pad hover stops before the set-down; under `sort_pile` the run ends after one pick and
  the vacuum is never switched off.
- release: the confirmed order (retreat before "released", record 8.0 mm); a failed read after the off command then
  EMPTY at the hover gives an unconfirmed release, no record, `pads_uncertain` {"bravo": 1}; failed reads at the hover
  too stop the run; an off command that returns 41 once is re-sent and the pick completes; 41 twice lifts 20 mm and
  stops; off ok but the read-back still holding lifts and stops; an off fault (-1) stops with no retry.
- final descent: a refused set-down (-6) and a set-down that times out 30 mm off target both leave the vacuum on.
- wrist: lost at the re-hover, no vacuum call; seen again, the pick completes.
- marked pad: one phone higher with no camera (the mark stays); the camera clears it; `sort_pile` lists the operator
  item and the accounting reconciles (placed 0 + operator 1, unaccounted 0); `records_from_log` notes it.

Suite: `~/env_mujoco/bin/python -m pytest -q -x tests`: 974 passed, 23 skipped (942 passed, 23 skipped at 2bdc797).
`tests/test_run_audit*.py` and `tests/test_audit_fallbacks.py` pass.

## GPU no-regression check (for the coordinator, under the GPU lock; not run here)

    scripts/with-gpu-lock.sh env SCENARIO=tight_stack SEED=100 HEADLESS=1 FT=1 CUP_CONTACT=1 GUARDED=0 python scenario-v1.py
    scripts/with-gpu-lock.sh env SCENARIO=drop_30 SEED=100 HEADLESS=1 python scenario-v1.py

The baseline is tight_stack 11/13 with 2 drops (logs/scenario-tight_stack@guardarrive0-100.log); there, all 11 pad
set-downs stopped within 0.2 mm of target. Two things to watch:
1. The read-back after the release uses SimArm's `gripped_object()` after the open action, 3 steps and 0.3 s of sim
   time. If the surface gripper still reports the phone at that point, the run stops with "release failed".
2. A phone that falls during the lift is now reported as `drop_segment` "lift" instead of at the end of the next
   transit. drop_30 drops at a random point in a carry segment, so its counts should not change.

## Decisions for the owner

1. An UNKNOWN grip after the lift or in transit stops the run. The alternative was to carry on as if holding. The
   phone may still be on the cup, and the next pick would go down into the pile under it.
2. On the unguarded path, a set-down that times out more than `setdown_arrived_mm` (5 mm) from target, or with no
   position reading, no longer releases. The run stops with the phone on the cup. Before, the phone was released
   wherever the arm stalled.
3. A release that still reads holding after two off commands lifts 20 mm at the slow speed and stops. That takes the
   load off the stack without carrying the phone anywhere. `release_stuck_lift_mm` sets the height; 0 means no lift.
4. Only a fault code on the off command (e-stop, disconnect, unknown) stops at once with no retry, as #71 decided. A
   soft or refused code gets the one retry.
5. If the grip cannot be read after the release but reads empty at the hover, the run continues. The phone counts as
   an operator item, not as placed. Its pad is planned one phone higher until the camera measures it. That is the
   worse case for a collision; at most the next phone drops one thickness further.
6. A jaw tool on a backend with no `gripped_object` cannot tell an open jaw from a held phone by width, so for jaws
   the open command's code is the release check. That holds today: no real jaw tool exists.

## Not done

- `pads_uncertain` is not counted against `max_stack`. A pad with an unconfirmed release can take one phone more than
  the cap.
- The grasp itself (`set_vacuum_gripper(True, wait=True)` code 0) is still the grip test at the pick. The new lift
  check is the first state read.
- No GPU run, so the sim read-back after the release (watch item 1 above) is unverified.
- The auditor notes `release_uncertain` but has no check on it.

## GPU check (coordinator, 2026-12-20 06:50 to 07:04 UTC, local RTX 5060 Ti)

Both runs on this branch, `HEADLESS=1 SEED=100`, logs `logs/scenario-tight_stack@griprel-100.log` (FT=1 CUP_CONTACT=1
GUARDED=0) and `logs/scenario-drop_30@griprel-100.log`.

| scenario | tree | picks ok | drops | strays | operator items | stop reason | release failed / uncertain |
|---|---|---|---|---|---|---|---|
| tight_stack 100 | this branch | 10/11 | 0 | 0 | 3 | none | 0 / 0 |
| tight_stack 100 | 2bdc797 (#72 check, same flags) | 11/13 | 2 | 2 | 3 | none | n/a |
| drop_30 100 | this branch | 7/15 (7 drops injected) | 1 | 1 | 2 | none | 0 / 0 |
| drop_30 100 | e32ccc4 (area-11 row) | 8/14 (6 injected) | 0 | 0 | 1 | none | n/a |

No "release failed" stop and no release_uncertain event in either run: the sim's gripped_object reads empty after the
vacuum-off in time. tight_stack lost one pick to "grip 1" and left one phone (skipped 18 against 13 before), drop_30
is one pick down with one more injected drop; both within the run-to-run spread of these scenarios (area-11-edge-cases.md).
Every released phone in tight_stack went through the read-back (29 "released" events, all after an EMPTY read).

## Hand-over

Done: a three-state grip read (unknown is re-read and never a drop; after the lift or in transit it stops the run with
the phone held). No vacuum-off without a verified set-down, on the pad and the pile set-back, unguarded and guarded. The
release is read back before the retreat, the record, "released" and the placed count, in that order. A release that
does not let go lifts 20 mm and stops. An unconfirmed release marks its pad, which is planned one phone higher until
the camera measures it, and becomes an operator item. A wrist that loses the phone at the re-hover abandons the pick
with no vacuum call. 32 new fake-arm cases; suite 974 passed, 23 skipped; reviewer cases 2/24 -> 0/26. Not done:
`max_stack` does not count unconfirmed pads, and the GPU check has not run. The next step is the coordinator's two GPU
commands above, watching the sim read-back after the release.
