# Area 4: one capacity check, reservations before the lift, the bounded second look (issue #75)

External review finding 6 (docs/review-2026-12-19/, docs/external-review-2026-12-19.md section 6). Branch
`issue-75-capacity-recheck`, cut from `fix/wrist-cam-tilt` at 3c0382c. CPU only. No GPU run was made on this branch.

## What was wrong

At 3c0382c, in `cell/sorting.py`:

- **Five capacity checks, three rules.** `pad_for(zone, zones, stacks, s.max_stack)` was called from the pick routing in
  `sort_pile`, from `_cap` inside `_pick_and_place` (first look, wrist re-route, neighbour on the cup, station), from
  the unit check's unknown-pad route and from the clean-up. `_cap` fell back to `pad_for(unknown) or unk[-1]`: the
  last unknown pad even when it was full. The unit route and the clean-up fell back to `pads_of(...)[-1]`, also full.
  A station reclassification to a brand whose pads were full therefore went onto a full unknown pad (the reviewer saw
  12 -> 13 on a cap of 12). A clean-up stray of a full brand was stacked above the cap.
- **No reservation.** Nothing held a destination before the lift. A phone on the cup could end with no place to go,
  and no outcome was defined for that.
- **Second look.** Issue #73 made "nothing seen at the re-hover" abandon the pick. A second look that saw a phone
  more than any bound from the new target was still accepted. The half turn of the unit check (a hover change: the
  wrist camera moves to the other side) had no look at all.

## What changed

`cell/capacity.py` (new):

| piece | rule |
|---|---|
| `destination_for(brand, zones, stacks, settings, reserved, *, fallback, allow_reject, reject_used)` | The brand's first pad below `max_stack`. Else, with `fallback`, the first unknown pad below the cap. Else, with `allow_reject` (and the reject area in the layout and `reject_area` on), the reject area below `G.REJECT_CAPACITY` (counted by `reject_used` = `len(results.rejected)`). Else `Destination(None, "none", why)`. It never returns a full place. A zone's count is stack + reserved slots. |
| `reserve(brand, primary, ...)` | Before the pick: holds the primary pad and a fallback: the primary itself when it is an unknown pad, else the first unknown pad with room, else a reject-area slot, else none. |
| `others(reserved, own)` | A phone's own slots count as room for that phone. |
| `release(r, reserved)` | Idempotent. |

`cell/sorting.py`:

| where | before | now |
|---|---|---|
| pile routing (`sort_pile`) | `pad_for`; one-pad layouts passed the full pad and let the pick divert | `pick_destination` -> `destination_for(fallback = one-pad layout only)`. No destination: the existing `pad_full` record, no motion. |
| clean-up re-pick | `pad_for(...) or pads_of(brand)[-1]` (a full pad) | the same `pick_destination`. No destination: a `pad_full` record (one operator item "pads full for ..."), no pick. |
| first look, wrist re-route (before the grip) | `_cap`: a full unknown pad as the last resort | `_dest` (`destination_for`, fallback on, no reject). No destination: abandoned before the grip, no vacuum, `PickResult.no_destination`. `sort_pile` lists it as `pad_full` (miss to `max_misses`). |
| neighbour on the cup (gripped, not lifted) | `_cap` | `_dest`. No destination: let go where it lies, back to the hover, failed pick (the neighbour is picked or listed later). |
| station answer (held) | `_cap` | `held_destination`: pad, then the reserved fallback (unknown pad), then the reject area, then the recovery outcome. |
| unit, second trip, no reject area (held) | `pad_for(unknown) or pads_of(unknown)[-1]` | `held_destination(unknown)`. |
| recovery outcome (new) | none | A held phone with no pad, no unknown room and no reject room (or the reject area off): hook `no_destination`, carried back over the pick's hover (vacuum on), stop. `ControllerError(CODE_NO_DESTINATION = -914, kind "no destination")`, the #71 route: `PickResult.stopped`, `fault_code` -914, `SortResults.stop_reason` "fault: no destination (code -914, ...) on after the station: no destination for the held phone (...)". |
| reject for a phone | only `non-phone` and `unit` | kind `no-destination` (phones 1). `_rejected_phones` counts it as one phone, so the accounting line reconciles. |
| reservation (`attempt`) | none | `CAP.reserve` before `pick_and_place`, `CAP.release` in a `finally` whatever the outcome. `SortResults.reserved` (empty between picks) and `SortResults.reservations` (one row per pick: brand, primary, fallback, outcome, released). No primary slot: not attempted, `pad_full`. No fallback slot: the pick goes on, with one RESULT line warning that a reclassification to a full brand would stop the run. |
| second look | re-hover only: nothing seen -> skip | `second_look(target, where)` after every hover change (the re-hover over the wrist's centre and the unit check's half turn). It re-images `reimage` (1) time when nothing is seen. The pick goes on only if the centre is within `relook_bound_mm` of the target the hover was planned on. Beyond the bound, nothing seen, or no answer from the hook: skipped, no descent, no vacuum. |

`cell/run_audit.py` (`records_from_log`) and `cell/audit_sim.py` (`on_guard`) record `no_destination` on the pick
(the why). No check reads it yet. The `guard_hook` comment lists the new kind.

### The bound

`relook_bound_mm` (new `SortSettings` field), default None, which means `moved_mm` = **15 mm**. That is the existing
threshold for "the phone moved since the overhead image". The first look triggers a re-hover above it. A second look
from the new hover that again sees the centre more than 15 mm away means the phone moved again, or the wrist is
looking at another phone. The distance is computed from the target's centre saved before the hook is called (the
vision refiner moves the detection it is given), not from the hook's `wrist_shift_mm`. Retries stay bounded: one
re-image per hover change, no third hover, and the existing limit on yaw candidates stands.

Hover changes covered: pick hover (first look, as before), re-hover after a refused yaw candidate (the first look runs
at the hover reached, as before), re-hover over the wrist's centre (second look, bound), unit-check half turn (second
look, bound), pre-scan (the arm flies outside `pick_and_place`; the pick hover after it gets the first look), clean-up
hover (a clean-up pick is the same `pick_and_place`).

## Tests

`tests/test_capacity_recheck.py`, 30 fake-arm cases:

- `destination_for` never returns a full place (sweep over stack states and reject counts), and reserved slots and own slots count correctly.
- Reserve and release, including the fallback chain unknown -> reject -> none.
- A station reclassification to a full brand goes to the reserved unknown fallback, never a full pad.
- With the unknown pads full it goes to the reject area (`no-destination`, 1 phone). With the reject area full or off, the run stops: vacuum on, back over the pick's hover, `no_destination` hook (2 cases).
- Every pad and unknown pad full, in both layouts: no motion, one `pad_full` record, the accounting reconciles.
- A one-pad layout with the brand full diverts to the unknown pad before the pick.
- A wrist re-route to a full brand with no fallback: abandoned before the grip, no vacuum.
- The station and the pick agree on capacity (apple-1 full -> apple-2 for both).
- The pile and the clean-up call the same `pick_destination`, and a clean-up stray of a full brand is not stacked above the cap (2 on pad, 1 `pad_full`, accounting reconciles).
- Second look: nothing seen (2 looks), 30 mm (skip) or 10 mm (pick) from the target, the bound as a setting, no answer, the unit-check turn at 40 mm (skip) and 5 mm (pick), a first look within `moved_mm` needs no second look.
- The reservation is released on place, abandon, drop, reject and stop. During the pick it holds `{apple-1: 1, unknown-1: 1}`.
- The accounting counts a rejected phone once. `records_from_log` notes a `no_destination` stop.

Suite: `~/env_mujoco/bin/python -m pytest -q -x tests`: **1004 passed, 23 skipped** (974 + 30 on 3c0382c).
Reviewer cases: `~/env_mujoco/bin/python -m pytest -q docs/review-2026-12-19/verification/cases --tb=short -p no:cacheprovider`:
**26 passed** (unchanged; `test_full_overflow_after_wrist_reroute` uses legacy stack keys on the three-pad layout and
passed before too, so the new cases above are what check this finding).

## Decisions for the owner

1. **The pick-time policy is unchanged.** In the three-pad layout, a brand whose three pads are full goes to the
   operator as "pads full" and is not sent to the unknown pads. Pad overflow is the separate challenge #79. The
   one-pad layout keeps its old diversion to the unknown pad. The fallback reservation only covers reclassification
   *after* the lift.
   **Superseded 2026-12-20 14:50 UTC (owner, issue #98):** a known brand with every pad full now stops the run for the
   operator (code -915, "pads full for <brand>"); see results/area-4-overflow-stop.md.
2. **A held phone with no pad goes to the reject area** (kind `no-destination`, counted as one phone in the
   accounting) when the area has room. The alternative is to stop. The reject area then holds a phone the operator
   should re-sort.
3. **Where the stop leaves the phone: over the pick's hover** (the pile), vacuum on. If it falls, it lands where it
   came from, not on a full stack. The alternative, the unknown pad's hover, puts the phone over a full stack.
4. **No fallback slot (every unknown pad and the reject area full): the pick still goes on**, with a RESULT line
   warning about it. Stricter alternative: refuse picks whose class could still change (the station is wanted) in
   that state.
5. **The unit-check half turn now gets its own look.** That is one more wrist frame on split picks, and a re-split
   centre more than 15 mm from the first one skips the pick. The GPU check below shows whether this costs picks.
6. Unconfirmed releases (`pads_uncertain`, #73) are **not** counted toward a pad's cap. Counting them would fill
   pads earlier on a read fault.

## Not done

- No GPU run (for the coordinator, under the GPU lock):
  `SCENARIO=high40 SEED=100 HEADLESS=1 python scenario-v1.py`. This is the 40-phone pile that fills pads. Compare
  with the post-#21 reference in results/area-4-force-setdown.md and logs/demo-record-base-high40.log (28 good picks,
  pads at cap 8). Expected: the same good picks, no pad above 8, no `NO DESTINATION` stop.
  `SCENARIO=clutter SEED=100 HEADLESS=1 python scenario-v1.py`: non-phones to the reject area. Expected: unchanged
  reject kinds (`non-phone`, `unit`), no `no-destination`.
- "Another phone" at the second look is detected by position only (more than 15 mm from the target). There is no
  identity check (size, brand) between the looks.
- The loop has one phone in flight, so a reservation never competes with another one. It makes the fallback explicit
  and checked, and it is ready for a loop that pre-plans the next pick.
- The auditor records `no_destination` but has no check that every pad's count stays at or below the cap.

## GPU check (coordinator, 2026-12-20 07:40 to 08:15 UTC, local RTX 5060 Ti)

`HEADLESS=1 SEED=100` on this branch (f3a8883): `logs/scenario-high40@capacity-100.log`, `logs/scenario-clutter@capacity-100.log`.

| scenario | tree | picks ok | skipped | rejected | drops | operator items | stop reason | notes |
|---|---|---|---|---|---|---|---|---|
| high40 100 | this branch | 31/32 | 27 | 0 | 0 | 13 | none | cut short at the 1380 s wall budget; 5 second-look skips; no NO DESTINATION; deepest pad stack 3 (cap 8) |
| high40 100 | 290c4cd (#21 after) | 25/25 | 32 | 0 | 0 | 19 | none | same budget |
| clutter 100 | this branch | 12/14 | 20 | 4 units + 4 non-phones | 0 | 3 | none | reject kinds only `unit` and `non-phone`; the coin stays a stray |

No "no destination" event in either run, no pad above its cap (31 phones over 18 pads never stacked past 3, so the cap
itself was not exercised in the sim; the unit tests cover it), every non-phone object in clutter went to the reject
area with a sound hold. high40 is six good picks up on the post-#21 run in the same budget, within the spread of
this scenario (16 to 31 across the seeds and trees in area-3-prescan-adaptive.md and area-4-force-setdown.md); the
second-look rule cost five hovers and no pick.

### high40 three seeds on the merged tree (d55db3a, same 1380 s budget, local card, 08:19 to 09:06 UTC)

| seed | picks ok | skipped | unknown | wrong pad | drops | strays | operator items | stop reason | log |
|---|---|---|---|---|---|---|---|---|---|
| 100 | 31/32 | 27 | 3 | 0 | 0 | 0 | 13 | none | scenario-high40@capacity-100.log (branch f3a8883) |
| 101 | 23/26 | 42 | 1 | 1 | 0 | 0 | 19 | none | scenario-high40@post75-101.log |
| 102 | 22/23 | 37 | 1 | 0 | 1 | 3 | 19 | none | scenario-high40@post75-102.log |

Mean 25.3 good picks in 1380 s, no run stopped by the new rules (no refusal, guard, grip, release or destination stop),
no crash. The seeds 101 and 102 rows have no same-budget twin on the older trees (the A6000 rows ran 3300 s on a faster
card, the pre-scan rows 660 s), so they are the reference for the next change, not a before/after.

## Hand-over

Done: one capacity function (`cell/capacity.py` `destination_for`), used by the pile routing, the clean-up, the first
look and wrist re-route, the neighbour on the cup, the station and the unit route. It never returns a full pad. A
fallback slot (unknown pad, else the reject area) is reserved before every pick and released on every outcome. A held
phone with nowhere to go is rejected, or the run stops with -914 ("no destination"), vacuum on, over the pick's hover.
After every hover change there is a second look bounded at 15 mm (`relook_bound_mm`). 30 new fake-arm cases; suite
1004 passed / 23 skipped; reviewer cases 26 / 26. Not done: the two GPU no-regression runs above, an identity check
at the second look, a cap check in the auditor. The next step starts with the coordinator's high40 and clutter runs,
then the owner's answers to decisions 2 to 5.
