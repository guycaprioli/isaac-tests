# One-phone program and force guard: ten stop, press and hold faults (issue 204)

Source: the outside review of 2026-12-23 (`docs/review-2026-12-23/`), checked against be2f85e. FMEA rows W4, W9, W12 and
W14 to W20 were written before the code. Tests: `tests/test_stop_safety.py`, one or more per fault; 37 of its first 39 cases
failed on be2f85e (the other two are the cases that must keep working). Pretend arm only: no real arm, no simulator run.

| # | Fault | Before | Now |
|---|---|---|---|
| 1 | One unreadable holding signal while the phone hangs | suction off at z 100 mm, phone held | passed over; three in a row stop the arm, suction on, the person is told to treat the phone as held |
| 2 | Stop answered after 0.5 s at 25 mm/s | 12.5 mm of run-on called verified | not verified (limit 3 mm, or 0.1 s of travel) |
| 3 | 15 N at the contact, press limit 10 N | a further press was sent | no press; none either when the force cannot be read |
| 4 | One late idle read after the press command | press done after 0.05 of 2.0 mm, arm still moving | waits for the motion and its end |
| 5 | Sorting loop: force lost, stop not verified | retreat to 150 mm sent | left where it stopped |
| 6 | Suction-only descent with no signal | went to z 2 mm, "nothing touched" | does not start, or stops within three reads |
| 7 | Phone lost in the last 15 mm | "picked and put down" | "dropped while lowering"; held is read again before suction off |
| 8 | Paused or stopped within 2 mm of the goal | counted as arrived | the program ends |
| 9 | Somebody's stop lands on the contact reading | cleared; the pick ran to its end | kept: no ready, no move, no suction (tried at six different readings, pause and stop) |
| 10 | Ctrl-C with the arm moving | record written, then the stop | stop, then the record |

What changed for the sorting loop: only what follows a fault. It does not back up after an unverified stop, nor when somebody
else stopped the arm. Pick and place without a fault is unchanged.

Not covered:

* A stop by a person that lands between the program's own stop and ready calls (two controller calls back to back) reads the
  same as the program's own and is still cleared. Closing it needs a signal other than the controller state.
* The 0.1 s of allowed run-on is a guess. Issue 38 measures the real stop latency; set `STOP_ALLOW_S` in `cell/guarded.py` from it.
* A read that hangs instead of failing holds up the loop that also watches the force. How long the SDK waits is to be seen on
  the real controller.
* The other sorting-loop findings of the review (8 to 14) are open.

Hand-over: all ten faults are fixed and tested on the pretend arm. Next is the bench: repeat faults 1, 2 and 9 on the real
controller in free air, before a phone is picked.
