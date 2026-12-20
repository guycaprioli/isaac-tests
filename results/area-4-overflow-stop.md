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

Queued 2026-12-20 14:59 UTC under the GPU lock (`--wait-max 21600`; the card is held by the baseline recording until
about 19:00 UTC). The runs use a frozen detached checkout of 2d232c8, and their numbers will be added here when they end.

Command, in the @post75-101 shape (`scripts/scenarios.sh` with seed 101 and the default `TIMEOUT` 1500):
`SCENARIO=<name> SEED=101 HEADLESS=1 WALL_BUDGET_S=1380 TAG=@issue98-101 scripts/with-gpu-lock.sh --wait-max 21600 scenario-<name>@issue98-101-101 timeout -k 60 1500 ~/env_isaacsim/bin/python scenario-v1.py`

1. `pads_full` (24 apple phones, 3 pads x 8).
2. `pads_preloaded` (10 phones, three pads preloaded).
3. `pads_full` with `N_PHONES=30 AUDIT=1` (tag `@issue98-n30-101`), to make the stop happen.

Neither @post75-101 log has a `pads full` line. In pads_full 24 phones exactly fill 3 x 8, and three went to the
unknown pad, so no apple pad reached the cap. pads_preloaded put at most 4 phones on a pad. So rows 1 and 2 are
expected to match @post75-101 with no stop, and row 3 is the one that shows the stop.

## Hand-over

To be written when the GPU rows are in.
