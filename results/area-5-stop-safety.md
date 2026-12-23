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

A second, independent review of these fixes then tried to break them on the pretend arm and with the real SDK classes on a
stub port. It found gaps in four of the ten fixes (2, 4, 9, 10) and two more holes. All six were closed the same way (row,
failing test, fix):

| Gap | Before | Now |
|---|---|---|
| Ctrl-C while the program is inside an SDK call (old fault, the SDK's own lock) | hung with the arm still moving, no stop sent: 23 of 40 runs in the review, 3 of 6 here | stop sent from a second thread: 60 of 60 runs at random moments sent the stop and ended, none hung |
| Slow run-on after the stop (10 or 18 mm/s) | called at rest on the first poll, then ran on 6 to 11 mm | at rest means under 0.1 mm in 50 ms; not verified |
| One idle read in the middle of the press | press "done" at 0.15 of 2.0 mm, arm moving | the end needs 50 ms of idle |
| A person's stop during the read of the holding signal | cleared; the arm drove home | kept |
| A command sent while the arm is paused | the SDK holds it without a limit and runs it when the pause ends | nothing is sent; the program ends |
| A controller setting can reset the tool outputs, suction with them, at a stop | never set or read | set to "do not reset" and read back; a live run refuses otherwise |

`scripts/check.sh`: CHECK OK, 1485 passed, 3 skipped, and 9 in the Viam venv.

What changed for the sorting loop: only what follows a fault. It does not back up after an unverified stop, nor when somebody
else stopped the arm. Without a fault it does the same moves; each guarded descent waits 50 ms
longer at its end to be sure the arm is at rest (guards are off by default).

Not covered:

* A stop by a person that lands between the program's own stop and ready calls (two controller calls back to back) reads the
  same as the program's own and is still cleared. Closing it needs a signal other than the controller state.
* The 0.1 s of allowed run-on is a guess. If the controller brakes only at the commanded 300 mm/s2, a good stop at the lift
  speed (40 mm/s) can read "not verified", and a phone lost in the lift would end the program: the safe side, but annoying.
  Measure at 10, 40 and 80 mm/s. Issue 38 measures the real
  stop latency; set `STOP_ALLOW_S` in `cell/guarded.py` from it.
* A read that hangs instead of failing holds up the loop that also watches the force. How long the SDK waits is to be seen on
  the real controller.
* The other sorting-loop findings of the review (8 to 14) are open.

Hand-over: all ten faults are fixed and tested on the pretend arm. Next is the bench: repeat faults 1, 2 and 9, Ctrl-C in a move,
and "does suction stay on after a stop" on the real controller in free air, before a phone is picked.
