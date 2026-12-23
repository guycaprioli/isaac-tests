# The outside review of 2026-12-23, checked against the code

The review (`chatgpt-review.md`, unchanged) read `main` at be2f85e. Every finding was checked at the same commit, by reading the
code and, where possible, by making the failure happen on the pretend arm (`verification/*.py`, run with
`~/env_mujoco/bin/python`). No program code has been changed. No real arm and no Isaac Sim run was used.

**Result: all 20 findings describe the code correctly.** 18 were made to happen on the pretend arm; 14 and the pad-capacity one
were confirmed by reading. Two (8 and 13) cannot happen with the way the programs are wired today. How often any of them would
happen on the real controller is not known.

## Before the first powered pick (one-phone program and the force guard it uses)

| Finding | Verdict | What was seen on the pretend arm | Smallest fix |
|---|---|---|---|
| 1 Failed suction reading treated as a dropped phone | Real, new | One failed reading while hanging: suction off at z 100 mm, phone still held, recorded "dropped while hanging". Two in the lift: suction off at z 51 mm | Unknown is its own answer: stop, keep suction on, tell the person (what row W11 already promises) |
| 2 Stop check measures from the wrong moment | Real, new | At 25 mm/s a stop answered after 0.1 s ran on 2.5 mm, after 0.5 s 12.5 mm; both "verified" (limit 3 mm). At the program's 10 mm/s touch speed it hides anything the arm runs on during those two calls | Read the position before sending the stop |
| 3 Presses on after too much force | Real, new | 15 N at contact, limit 10 N: a further press to 2 mm below contact was sent, then stopped on its first reading; outcome "contact" | No press when the force is already at the limit |
| 4 Press counted as finished before it starts | Real, new | One late "idle" answer: press reported done after 0.05 of 2.0 mm while the arm was still moving, force no longer watched | Require that the move started, or that the goal was reached |
| 6 Suction-only descent without a contact signal | Real, new; only with `touch = "seal"` | Position unreadable: the arm was sent to the lower limit before the program refused. Suction signal unreadable: went to z 2 mm through a 9 mm phone and recorded "nothing touched" | Check before moving; stop when the signal cannot be read |
| 7 Last 15 mm not watched | Real, new for this program (gap 7 is the sorting loop's) | Phone gone before the release, recorded "picked and put down" in force mode; in seal mode nothing reads the signal at all | Watch the signal in the final move and read it before suction off |
| Pause or stop accepted as arrival | Real, new | A stopped arm 1.2 mm from its goal counted as arrived | Stopped or paused is never arrival |
| Contact judged before a pause or stop | Real, new, **more serious than the review rated it** | A stop or pause landing on the confirming force reading was cleared by the program's own stop-then-ready sequence; the pick then ran to the end ("picked and put down"). The window is one or two readings wide | Look at the arm's state first, and never send "ready" over a stop the program did not send |
| Record written before the emergency stop | Real, new | Ctrl-C in the descent: record first, then the stop | Stop first, then write |

## Sorting loop only (not used by the first one-phone pick)

| Finding | Verdict | What was seen | Note |
|---|---|---|---|
| 5 Moves after a stop that was not verified | Real, new | Force signal lost, stop "not verified", then a retreat to 150 mm was sent | The one-phone program ends instead. The fix is in the shared guard, so do it with the group above |
| 8 Old pile picture taken for the held phone | Real, but not reachable today | Release at z 154 mm, counted as a success | Every camera-driven runner passes its own wrist measurement (`LoopDetector.hooks`); only a caller that passes none is exposed |
| 9 Impossible force reading still releases | Real, new | 500 N reading: released at z 35.8 mm, planned 18.0, success | Row Q4 protects only the record. Guarded set-down is off by default |
| 10 Sideways carry after a lift that timed out | Real; a worse consequence of gaps 13 and 14 | Pad transit sent from z 10 mm | |
| 11 "Done" from the controller is enough to release | Real, new | Set-down answered 0 without moving: released at z 150 mm, success | Row J6 is marked covered and is not |
| 12 Station detour skipped when one reading fails | Real, new | One failed joint reading: the loaded swing went across at z 150 mm in place of 350 | Row S3 is marked covered and is not in this case |
| 13 Missing pile height falls back to 150 mm | Real, but not reachable today | Source returning None: picked. Source returning "invalid": refused, code -916 | The project's own source (`cell/pile_top.py`) always returns a valid or invalid answer, never None |
| 14 Floor not checked along a joint move | Real, known (gap 20) | By reading | |
| Mixed phone thickness | Real, known (J1) | 7 phones recorded at 8 mm: planned top 56 mm | |
| Unconfirmed placements not counted against capacity | Real, known (J11) | By reading | |
| Code 101 means two things | Real, known (issue 128) | 101 is classed as soft | |

The review also confirms gaps 2, 3, 4, 5, 7, 9, 13 and 14 of `docs/loop-map-2026-12-22.md`.

## Its five priorities

They are right, and they fit the code. Two are missing from its list and belong with them: a person's stop must never be cleared
by the program (contact judged before a stop), and the final 15 mm must be watched (finding 7).

**Since then:** the ten faults of step 1 below were fixed in issue 204 (`results/area-5-stop-safety.md`). The scripts in
`verification/` show the faults on be2f85e; on later code they show the fixes, and one ends at the stop it now meets.

## Order proposed

1. The nine findings of the first table and finding 5. Files: `cell/guarded.py`, `cell/pick_one.py`. For each: its row in
   `docs/fmea-review-2026-12-20.md` first (rows W4, W9, W11 and W12 claim protections that fail in these cases), then a test
   that fails today, then the fix.
2. The sorting-loop ones stay with the ranked gap list, for when that loop is next worked on. Rows J6, Q4 and S3 need their
   status corrected.
