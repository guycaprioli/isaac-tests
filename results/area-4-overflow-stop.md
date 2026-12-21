# Area 4: pads full at pick time stops the run (issue #98)

Branch `issue-98-overflow-stop`, cut from `fix/wrist-cam-tilt` at bc7c6ce. Code commit 2d232c8.

## Why

Until now, when the overhead camera knew a phone's brand and every pad of that brand was at the stack cap, the loop
logged a `pad_full` operator item, left the phone on the pile and went on with the next phone
(results/area-4-capacity-recheck.md, "Decisions for the owner" item 1). The owner decided on **2026-12-20 at 14:50
UTC** that this is a capacity problem, not a scheduling one. The run now **stops** and waits for the operator to empty
or swap the pads and restart. Phones of other brands are **not** sorted first. The no-destination stop (-914) already
works this way for a held phone. The pad layout and capacity profile (#79: three pads per brand, cap 8, 24 per brand)
do not change.

## The rules (cell/sorting.py)

- **Where:** `sort_pile` checks `pick_destination` on the phone at the head of the pick order. If it finds no pad
  and the brand is known (`pads_full_stops(brand)`: any brand except `unknown`), the run stops there. It does not
  skip that phone and look further down the order. The clean-up pass makes the same check on each stray.
- **What the stop does:** no new pick starts and no reservation is made. Nothing moves and there is no vacuum call:
  the last pick has ended, so nothing is on the cup, and the arm stays where that pick left it (its retreat hover or
  the park pose). The clean-up pass does not run after a pile stop.
- **What it reports:**
  - `SortResults.stop_reason` = `"pads full for <brand> (code -915)"` and `stop_code` = `CODE_PADS_FULL` = -915. The
    stop has kind "pads full" and comes after -911..-914.
  - Log lines: `RESULT STOP: pads full for <brand> (...)` and the usual `RESULT stop reason: ...`. `summarize`
    prints the stop reason.
  - `SortResults.pads_full_stop` holds brand, path, x, y, pads, stack, left, left_by_brand and where (pile or
    clean-up).
  - **One** operator item names the brand and the phones left, for example: `pads full for apple: run stopped
    (3 pad(s), 6 phones, limit 2 each); 3 phone(s) left in the pile (2 samsung, 1 apple): empty or swap the apple
    pads and restart`. "Phones left" counts the phones the overhead sees outside every zone at the moment of the stop.
    In the clean-up it counts the strays not yet tried.
- **Accounting:** `N = placed + operator + unaccounted`. The stop's single operator item stands for one phone, so the
  other phones left show up as `unaccounted`. `accounting["left_at_stop"]` holds the full count, and the
  accounting line ends with `; stopped: pads full for <brand>, <n> phone(s) left in the <where>`. In the clean-up the
  strays not tried are not counted as "not seen".
- **Kept as before:**
  - The **one-pad test layout** (`G.legacy_pad_layout()`, `G.drop_zones()`) still sends a phone to the unknown pad
    before the pick when its brand pad is full. Tests depend on this (`test_legacy_full_brand_pad_diverts_to_the_unknown_pad_before_the_pick`,
    `test_a_full_brand_pad_sends_the_next_phones_to_the_unknown_pad_in_the_loop`). Only when the unknown pad is full
    too does that layout stop, in the same way.
  - The **unknown bin** keeps the old rule: an unknown phone whose unknown pads are all full is left as a `pad_full`
    operator item, and the run goes on.
  - **After the wrist look or the station:** a phone reclassified to a full brand keeps the #75 routing. It goes to
    an unknown pad, else the reject area if held. If not held, it is abandoned before the grip and recorded as
    `pad_full`. That is a reclassification, not the pick-time check, and the owner did not rule on it.
- **Not built:** "sort what fits, then stop". The issue calls that a possible later setting, off by default.

Other files:
- `cell/run_audit.py`: the auditor now reads the stop. `RunState` and `AuditReport` carry `stop_reason` and
  `stop_code`. `state_from_log` takes them from the log's first `RESULT stop reason:` line (`stop_from_log`). The
  head line ends with `; stopped: <reason>`, and a `RESULT audit:   stop: ...` line follows it. The scenario row's
  audit column reads `ok; stopped: <reason>`. The sidecar JSON has `stop_reason` and `stop_code`. A stop is
  reported but does not trip a check, and opens no issue.
- `cell/audit_sim.py`: `finish` copies the stop reason and code from the SortResults.
- `cell/scenarios.py`: `loop_report` adds `stop_reason`, `stop_code` and `pads_full_stop`.
- `scenario-v1.py`: the failure causes say `loop stopped: <reason>, <n> phone(s) left in the <where>` when the loop
  stopped with no pick in progress.

## Tests

`~/env_mujoco/bin/python -m pytest -q tests`: **1012 passed, 23 skipped** (before: 1005 passed, 23 skipped).

New fake-arm cases in `tests/test_sorting.py`:
- `test_pads_full_stops_at_the_first_overflow_phone_and_other_brands_are_not_sorted_first`: the pile is samsung,
  apple, samsung, samsung, with every apple pad at the cap (2). The samsung is placed on samsung-1. The run stops at
  the apple phone. Checked:
  - the stop reason text and code -915;
  - no arm call after the `RESULT STOP` line;
  - vacuum calls `[True, False]` (only the samsung pick);
  - the two samsungs after the apple are not picked;
  - one operator item, "3 phone(s) left in the pile (2 samsung, 1 apple)";
  - accounting placed 1, operator 1, unaccounted 2, left_at_stop 3.
- `test_pads_full_stop_when_the_first_phone_already_overflows`: no motion and no vacuum call at all.
- `test_a_brand_filling_up_during_the_run_stops_at_the_phone_after_its_last_slot`: apple-3 takes the last slot, and
  the next apple stops the run.
- `test_unknown_phones_with_the_unknown_pads_full_keep_the_old_rule`: no stop; the samsungs are still sorted.
- `test_the_one_pad_layout_still_diverts_to_the_unknown_pad_then_stops`: apple, apple, unknown, unknown, then the
  stop.
- `test_the_clean_up_stops_at_a_stray_of_a_full_brand`: a dropped phone is found by the clean-up after its pad
  filled. The pass stops with where "clean-up", one item, no "not seen", and the accounting reconciles.
- `test_the_auditor_reports_the_pads_full_stop`: checks `state_from_log`, `audit_run`, `column`, `result_lines` and
  `to_json`, plus a `save_records`/`load_records` round trip. An unstopped run adds nothing.

Updated, because they checked the old skip-and-continue behaviour:
- `test_capacity_recheck.py::test_every_pad_and_unknown_full_means_no_pick_and_a_pads_full_stop` (both layouts) and
  `::test_the_pile_and_the_clean_up_ask_the_same_function`;
- `test_cleanup.py::test_a_full_pad_stops_the_run_for_the_operator`;
- `test_reject.py::test_a_brand_fills_its_pads_in_order_then_the_run_stops_with_pads_full`;
- `test_sorting.py::test_a_full_brand_pad_sends_the_next_phones_to_the_unknown_pad_in_the_loop`.

## GPU check

The runs went in the GPU queue at 2026-12-20 14:59 UTC (`--wait-max 21600`) and ran from 17:02 to 18:37 UTC on agent1.
The 2400 s rerun (row 6) ran from 18:37 to 19:25 UTC. All runs used a frozen detached checkout of 2d232c8, so a later rebase could not change the code under a waiting run.

Command, in the @post75-101 shape (`scripts/scenarios.sh` with seed 101 and the default `TIMEOUT` 1500):
`SCENARIO=<name> SEED=101 HEADLESS=1 WALL_BUDGET_S=1380 TAG=@issue98-101 scripts/with-gpu-lock.sh --wait-max 21600 scenario-<name>@issue98-101-101 timeout -k 60 1500 ~/env_isaacsim/bin/python scenario-v1.py`

| Run (log) | picks ok | unknown | pad stacks (apple-1/2/3, unknown-1, reject) | left at end | stop reason | operator items | wall min |
|---|---|---|---|---|---|---|---|
| pads_full @post75-101 (`logs/scenario-pads_full@post75-101@hs-canada-1-101.log`, Hyperstack) | 23/24 | 3 | 8 / 8 / 3, 3, 1 | 1 (`phone_03`) | none | 5 | 12.9 |
| pads_full @issue98-101 (`logs/scenario-pads_full@issue98-101-101.log`) | 24/24 | 1 | 8 / 8 / 6, 1, 1 | 0 | none | 2 | 16.6 |
| pads_preloaded @post75-101 (`logs/scenario-pads_preloaded@post75-101@hs-canada-1-101.log`, Hyperstack) | 9/11 | 0 | samsung-1 4, other-1 2, apple-1 1, motorola-1 1, reject 1 | 0 (1 stray) | none | 2 | 4.3 |
| pads_preloaded @issue98-101 (`logs/scenario-pads_preloaded@issue98-101-101.log`) | 10/12 | 0 | samsung-1 2, other-1 2, motorola-1 2, apple-1 1, reject 2 | 0 (1 stray) | none | 3 | 4.1 |
| pads_full N=30 @issue98-n30-101 (`logs/scenario-pads_full@issue98-n30-101-101.log`, `AUDIT=1`) | 27/27 | 1 | 8 / 8 / 8, 1, 2 | 3 (`phone_03`, `phone_05`, `phone_20`) | none: **cut short** by the 1380 s wall budget | 6 | 23.5 |
| pads_full N=30 @issue98-n30b-101 (`logs/scenario-pads_full@issue98-n30b-101-101.log`, `AUDIT=1`, `WALL_BUDGET_S=2400`, timeout 2700) | 28/28 | 3 | 8 / 8 / 8, 3, 1 | **2 at the stop** (`phone_01`, `phone_02`) | **pads full for apple (code -915)** | 6 (1 from the loop: the stop) | 24.0 |

What the rows show:
- Rows 1 to 4: no stop and no `pads full` line, which matches @post75-101. With 24 phones and the 3 x 8 slots, one or
  more phones always end up on the unknown pad or in the reject area, so at seed 101 no brand reaches its cap in
  either scenario. The differences from @post75-101 are ordinary run-to-run variation, not the new rule:
  @post75-101 ran on Hyperstack and these ran on agent1. In pads_full, 1 phone went to unknown here against 3 there.
  In pads_preloaded, 10/12 against 9/11.
- Row 5: all 30 phones are apple. Pick 65 put the 24th apple phone on apple-3 (log: `warning: pad apple-3 holds 8
  phones, the limit is 8`), with 3 apple phones still in the pile. The 1380 s wall budget then ran out before the
  next pick, which is the one that would stop. So the row shows the brand filling up, not the stop.
- Row 6 is row 5 again with a 2400 s budget, and it ran from 18:37 to 19:25 UTC. This row shows the stop:
  - Pick 63 put the 24th apple phone on apple-3. Picks 64 and 65 went to unknown-1, because the overhead had no brand
    for them (`(?)`).
  - The next phone came up as apple. The loop logged `RESULT stop reason: pads full for apple (code -915)` and ended.
    It made no pick, no move and no vacuum call: the last `RESULT pick` line is 65 and the stop line comes right after it.
  - Accounting: `placed 27 + rejected 2 + operator 1 + unaccounted 0 = N 30; reconciles; stopped: pads full for apple,
    2 phone(s) left in the pile`, with `left_at_stop` 2.
  - The clean-up did not run (`cleanup_ran: False`), as the rules say.
  - The operator item reads: `pads full for apple: run stopped (3 pad(s), 24 phones, limit 8 each); 2 phone(s) left in
    the pile (1 apple, 1 unknown): empty or swap the apple pads and restart`. By the scene's ground truth both phones
    left are apple. The overhead had no brand for one of them, so the item counts it under unknown.
  - Against @post75-101: at the same seed, the 24-phone row ended with 1 phone left and no stop. Here the run stopped
    with 2 phones left, and those 2 phones are the operator's job.
- Audit, row 6 (sim): the stop shows as `stop: pads full for apple (code -915); the run ended early, not a check`.
  65 picks audited, 7 flagged.
  - Pick 63, the 8th phone on apple-3, landed face down and toppled:
    - `phone_penetration` 33.7 mm;
    - `release_offset` 64.2 mm;
    - `neighbour_shift` 75.9 mm;
    - `topple` 1.
  - `final_shift` 6 over 25 mm, worst 86.1 mm at pick 60. Picks 15, 18 and 54 to 60 put phones on stacks of 4 to 8.
  - Every other check is ok, including `setdown_force` (worst 31.9 N).
  - This is evidence about how stable 8-high stacks are (#79), not about the stop: every flagged pick came before it.
- Audit, row 5 (sim): 65 picks audited, 5 flagged.
  - `phone_penetration` 1 over 3 mm, worst 6.9 mm at pick 62, a unit wider than one phone that went to reject.
  - `final_shift` 4 over 25 mm, worst 28.0 mm at picks 15, 18, 56 and 60.
  - `setdown_force` 1 over 40 N, worst 47.8 N, also at pick 62.
  - Every other check is ok.
- Two display bugs, found in row 6 and fixed after the GPU runs (the fix commit follows 08aba8b):
  - `scenario-v1.py` printed `RESULT stop ...` lines but not the `RESULT STOP: pads full ...` line, which has the
    phone count. The prefix filter is case-sensitive. The line was always recorded and is in the loop report; it now
    prints too.
  - The audit's stop line printed the code twice. It now adds `(code N)` only when the reason does not already contain
    it, and `test_the_auditor_reports_the_pads_full_stop` covers both cases.
- The four logs, the audit sidecars and the audit record files are in `logs/`, and the scene images and scenario JSON are in `results/scenarios/` (`*@issue98-*`).

## Hand-over

Done (PR #99, issue #98):
- A known-brand phone whose brand pads are all at the cap now stops the run with `pads full for <brand> (code -915)`.
  This applies in the pile and in the clean-up.
- The stop makes one operator item naming the brand and the phones left. It makes no pick, move or vacuum call, and
  phones of other brands are not sorted first.
- The auditor, `loop_report` and the scenario row report the stop.
- The one-pad layout still diverts to the unknown pad first. The unknown bin keeps its old skip.
- CPU suite: 1012 passed, 23 skipped.

GPU at seed 101, @post75-101 command shape:
- pads_full and pads_preloaded do not stop (24/24 and 10/12). That matches @post75-101 (23/24 and 9/11), because at
  24 phones no brand reaches 24 on its pads.
- The 30-apple overflow row stops as designed with 2 phones left (28/28 picks, 24.0 min, accounting reconciles).
  It needed a 2400 s wall budget: at 1380 s the run ended one pick before the stop.

Not done:
- Wrist and station reclassification still route by #75, not by the stop; the owner's decision did not cover them.
- The 8th phone on apple-3 toppled in the overflow run (pick 63; final shift up to 86 mm on stacks of 4 to 8). That
  is evidence for #79 on whether 8 per pad holds, and is not handled here.
- Next step: the owner reviews and merges PR #99 into `fix/wrist-cam-tilt`. Issue #98 closes with the merge.
