# Area 4: drop recovery (2026-12-18)

Decisions (PLAN.md, 2026-12-18): a phone lost in the carry is logged and sorting goes on; after the
pile the arm cleans up; what it cannot reach or see goes to the operator; drops are injected at
about 1 in 10 carries in the sim; a phone dropped onto a pad or stack is re-sorted like any other;
the clean-up scan uses the arm's wrist camera, plus the overhead.

## What was built
- `SimArm.drop_rate` / `set_drops(rate, seed)` (env `DROP_RATE` in sort-bench-v1.py, sort-brand-v2.py,
  demo-record-v1.py): a carry is a joint-space move while the cup holds a phone (the pad transit and the
  station transit; the lift and the straight set-down descend are not). Decided per carry, the cup opens
  at a uniform random fraction of the move; `RESULT   drop injected: <phone> at (x, y, z) mm during <move>;
  came to rest at ...` is truth for the log only.
- Carry check in `cell/sorting.py` (`still_holding`: `gripped_object()` on SimArm, the vacuum held bit
  or the jaw width elsewhere) after the station transit and after the pad transit, before the descend.
  Gone: pump off, `PickResult(dropped=True, note="dropped in transit", drop_segment=...)`, stack not
  incremented, `RESULT   dropped in transit after <segment>: <model>, clean-up at the end`, next pick.
  `sort_pile` returns a `SortResults` (a list) with `.drops .setdowns .strays_found .strays_sorted
  .operator_items .cleanup_log`.
- Clean-up pass (`_cleanup_pass`, geometry and merge rules in `cell/cleanup.py`), run when drops exist
  (`SortSettings.cleanup`, `cleanup_always`): park, overhead over the whole table (`DetectorLoop.overhead_all`,
  no pile filter), a serpentine of wrist hover poses at 0.55 m camera height (15 poses, 1.04 x 0.59 m
  footprint, tiles of 0.467 m so any camera turn or the 60 mm offset still covers; pile patch skipped,
  pads and station surroundings included; poses the controller refuses are skipped), the detector on each
  wrist frame (`DetectorLoop.scan_frame`, D405 noise), merge within 40 mm (wrist view kept), drop
  what is not a loose phone (under the base column, inside the station, a wrist reading under 4 mm, an
  overhead-only reading on a pad plate), subtract placements (within 60 mm of a recorded set-down; a wrist
  reading higher than the known stack by more than 0.75 thickness is a phone that fell on the stack),
  pick each stray with the normal routine, report the rest: `RESULT operator: N phone(s) to collect by hand:
  <positions or not seen>`. An overhead-only stray that the wrist finds nothing under at the hover is a
  false detection, not an operator item. With `expected_phones` set, "not seen" is the shortfall.
- Demo captions (demo-record-v1.py, one separated block) and "dropped N" in the totals.
- Tests: tests/test_cleanup.py (11), suite 501 passed.

## Run: sort-bench-v1.py, 6 phones, DROP_RATE 0.5, SEED0 3, brand pads, detector at RealSense noise, station on
Command: `scripts/with-gpu-lock.sh drop-v1 env HEADLESS=1 LAYOUTS=1 N_PHONES=6 DROP_RATE=0.5 CLEANUP_DROP_RATE=0 SEED0=3 ...
PERCEPTION=detector STATION=1 DEPTH_NOISE=realsense CLASSIFIER=runs/classify-v2 DETECTOR=...best.pt python sort-bench-v1.py`
(the task's command named sort-brand-v2.py; the env names it gave belong to sort-bench-v1.py, so that is what ran).
Logs: results/logs/sort-bench-v1-drop-run1.log (first run), -run2.log (after fixes).

| | run 1 | run 2 |
|---|---|---|
| carries dropped by injection | 7 | 5 |
| drops detected by the carry check | 8 | 7 (5 injected + 2 unprompted: the cup lost phones it had just taken in the clean-up) |
| wrist poses planned / flown / frames | 15 / 15 / 14 | 15 / 15 / 14 (one frame at (-546, 546) failed in the detector: "argmin of an empty sequence") |
| wrist / overhead detections | 23 / 10 | 23 / 10 |
| after merge, not loose phones ignored | 17, none | 8 kept after ignoring 9 (base 3, station 2, overhead-only on pads 4) |
| strays | 14 (11 of them pad plates, station walls, base) | 5: 4 seen by the wrist, 1 by the overhead only (false: nothing at the hover) |
| strays re-sorted | 2 | 2 |
| operator items | 12 | 2, at the true rest positions of two phones that dropped again (-475, -76), (-419, 12) vs truth (-474, -78), (-420, 9) |
| clean-up time (sim) | 106 s, scan 31 s | 73 s, scan 31 s |

Run 1 showed the false detections the filters now remove: the pad plates (1 mm tall, boxed by the overhead as
"screen"), the station walls, the arm base. Run 2: 6 phones = 4 placed + 2 for the operator, and the
accounting by `expected_phones` matches. Pad scoring by truth: 3 placed, 1 unknown (pixel), 0 wrong.

## Not done, to know
- Clean-up carries drop too (and did, twice, with CLEANUP_DROP_RATE=0: unprompted losses of phones lying tilted
  near the station); they end as operator items, there is no second sweep.
- The wrist detector (trained on overhead frames) misses phones in some far poses (pose 5 at (-189, 546) gave 0
  detections over a phone known to rest there at (-345, 533), which then sat on a pad and was left to the
  height test); a detector trained on wrist views at 0.55 m is the fix. The overhead-only readings on pads are
  ignored by design, so such a phone is counted only by the `expected_phones` shortfall.
- Drops are injected on joint-space carries only; one run of 6 phones is a proof, not a rate.

## Hand-over
Done: injection, carry check, clean-up pass, tests, one end-to-end run at the numbers above. Next: re-run at
DROP_RATE 0.1 on 20 and 40 phones (the demo's kinds), add the scan hooks to demo-record-v1.py's perception
(it still uses the segmentation perception, so there the clean-up falls back to overhead only), and train the
detector on wrist frames. Entry points: `cell/cleanup.py`, `_cleanup_pass` in `cell/sorting.py`.

## Drop recovery at DROP_RATE 0.1 on 20 and 40 phones, three seeds (issue #22, 2026-12-20, A6000)

Runs: VM `isaac-lane-1`, tree e32ccc4, scenario `drop_30` with `DROP_RATE=0.1 N_PHONES=20` (tag `@drop10_n20`) and
`N_PHONES=40` (tag `@drop10_n40`), seeds 100, 101, 102, `TIMEOUT=3300`; 6 runs, 77.5 wall minutes, none cut short, none
crashed. Rows in `results/area-11-edge-cases.md` (`drop_30@drop10_n20@hs-canada-1`, `drop_30@drop10_n40@hs-canada-1`),
logs `logs/scenario-drop_30@drop10_n<N>@hs-canada-1-<seed>.log`. The clean-up pass runs at the same rate
(`CLEANUP_DROP_RATE` defaults to `DROP_RATE`).

| phones | seed | picks ok | drops injected | clean-up found strays, re-sorted | left for the operator | wall min |
|---|---|---|---|---|---|---|
| 20 | 100 | 21/31 | 3 | 13, 3 | 1 | 11.5 |
| 20 | 101 | 17/27 | 4 | 8, 0 | 2 | 8.7 |
| 20 | 102 | 18/28 | 2 | 11, 2 | 3 | 9.9 |
| 40 | 100 | 37/52 | 3 | 9, 3 | 5 | 19.3 |
| 40 | 101 | 34/52 | 12 | 16, 4 | 4 | 19.2 |
| 40 | 102 | 41/46 | 3 | 9, 0 | 3 | 17.0 |

Recovered against lost, taking "re-sorted" as recovered and "left for the operator" as lost: 20 phones, 5 re-sorted and
6 left over three seeds; 40 phones, 7 re-sorted and 12 left. "Clean-up found strays" counts every phone off the pads
(including phones the reject area and clean-up scan see that were never dropped), so it is larger than the injected
drops; "left for the operator" includes those. The new tree has the reject area, so the failure causes now carry
"lone phone in reject" counts of 2 to 7 per run that the earlier 6-phone drop-recovery runs did not have. Not done in
this set: the scan hooks in `demo-record-v1.py`'s perception (the second item of issue #22), and a comparison against
the same runs on the old tree.
