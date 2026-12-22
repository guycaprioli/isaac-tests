# Area 6: the one-phone program (issue #189 step 1, 2026-12-22)

Branch `issue-189-one-phone`. Code: `pick-one-v1.py`, `cell/pick_one.py`. Numbers: `profiles/pick-one-v1.toml` (shared ones
read from `profiles/cell-v1.toml`), camera `profiles/pick-one-cameras-v1.json`. Page for the person setting it up:
`docs/one-phone-setup.md`, made from the numbers file. FMEA section W (13 rows, committed before the code). Tests:
`tests/test_pick_one.py`.

Owner decisions behind it (2026-12-22, PLAN.md): "One-phone program first", "Touch finds the pick height", "Cups: one in the
centre first", "Wrist camera: D435".

## What it does
One phone alone on the table. The person jogs the arm over it, clicks where the cup should land and confirms every try.
The arm goes straight across at that height, down to 30 mm over the table, then slowly (10 mm/s) until contact or 2 mm
over the table. Suction, lift to 100 mm, 5 s still to watch for swing, back down, let go. One record per try with the
picture, the camera's height beside the touched height, the force trace and what the person saw. It shares nothing with
`cell/sorting.py`. Any fault stops the arm and ends the program; nothing is cleared or retried.

## The twelve gates of the decision
| gate | in the program |
|---|---|
| 1 bolted, stop button, two people | asked before the arm is switched on; only a typed yes passes |
| 2 tool length and weight | set and read back; the length needs a caliper check first |
| 3 speed cap and boundary | set (200 mm/s, 60 deg/s, the 1.05 m box) and read back |
| 4 software floor | the table minus 1 mm (needs PR #200, on which this branch is built) |
| 5 Ctrl-C stops, nothing cleared | yes; a standing controller error refuses the start |
| 6 time limit on every move | twice the nominal time plus 3 s, then stop |
| 7 frames from one camera | `cell/frames_real.py`, one camera by serial |
| 8 camera position on the arm | the camera refuses to open without its hand-eye file; making that file is not done |
| 9 the phone's position | a click; no detector |
| 10 touch-down | by force, or by seal with `touch = "seal"` |
| 11 suction by hand, signal seen to change | the start check, with a phone held to the cup |
| 12 a record per try | `cell/recorder.py`, kind `one-phone` |

## Measured
- 32 tests pass in `~/env_isaacsim` and in `~/env_viam` (where the live run goes: it has the camera driver and the SDK).
- With the camera's height set to -5, 0, 16.5 and 60 mm over the table, the touched height is the same 8.2 mm for a 9 mm
  pretend phone (3 N on a 4 N/mm pretend contact is 0.8 mm of squeeze).

## Not done, and not checked
- **Never run on a real arm, camera or gripper**, and not on the Docker controller: the setting and reading back of tool
  length, weight, speed cap and boundary is tested on a stand-in for the SDK only.
- Six numbers are not measured; `python pick-one-v1.py --missing` lists them. The hand-eye file is a seventh item.
- The first guesses (3 N, 10 mm/s, 100 mm lift and the others marked "start") are not from hardware.
- A phone that sticks to the cup after suction goes off is not detected; the person sees it.
- The picture is taken at the start pose, so the D435 needs that pose at least 28 cm (lens) over the table.

## Hand-over
Done: the program, its numbers file and page, FMEA section W, 32 tests, a dry run. The next step starts with the Docker
controller (reads, settings read back, moves in air), then arm day: measure the six numbers, make the hand-eye file,
`LIVE=1`. The batch of 40 (#189 step 2) is separate work.
