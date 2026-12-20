# Morning report, 2026-12-20 (overnight 22:00 to 08:30 UTC)

## Merged into fix/wrist-cam-tilt (main mirrors it), CI green on every push
- #1 quad ceiling high40, #56 VLM pilot (negative, shelved), #2 reject area (18 pads, cap 8), #52 post-run auditor,
  #21 surface-aligned pick by default, #74 adapter contract, #70 first-motion guard (before midnight).
- #71 refusal policy (ecc1c26), #72 guarded arrival (2bdc797), #73 grip and release (e06d5a7), #75 capacity and
  reservations (1a1e615): the four software holds from the external review, each with a GPU no-regression run.
- The reviewer's 26 verification cases: 24 failed at 14ce60e, 26 pass at a0e1050. Suite 1004 passed.
- Every hold from the review is lifted on the software side. What gates the real arm: the site review (#76) and the
  bench day. Force guards stay off by default: the agents' default, which the owner confirmed at 14:10 UTC (off until the bench
  day, on for the real arm once the F/T sensor is zeroed there). The 08:30 text attributed it to the owner before they had been asked.

## Numbers
| check | result |
|---|---|
| force-guard A/B, high40 three seeds (A6000) | pressed >1 mm: guarded 4/34, 4/40, 14/44 vs old 13/34, 12/38, 21/40; picks not worse |
| drop recovery at rate 0.1, 20 and 40 phones | 1 to 5 phones left for the operator per run, clean-up re-sorted 0 to 4 |
| #71 stuck_pair 100 | 6/6, 4 rejected, no stop |
| #72 tight_stack 100 guarded | 12/13, 0 drops, 0 non-arrival outcomes in 26 guarded descents |
| #73 tight_stack / drop_30 100 | 10/11 with 0 drops / 7/15 with 7 injected; no release-failed stop |
| #75 high40 / clutter 100 | 31/32 in the 23 min budget, no no-destination event / 12/14, only unit and non-phone rejects |
| baseline recordings (#90) | six scenes re-recorded, tree-tagged: results/area-10-baseline-recordings.md |

## Running now
- A6000: the 30-scenario edge-case suite on 2d2bf84 (post-#21), 05:25 to about 08:30 UTC; the operator session writes
  the before/after table in results/area-11-edge-cases.md. Billing 0.51 USD/h; VM kept running by the owner.
- Local card: free since 08:15.

## Waiting on the owner
- The review page session shows "needs input" (a prompt only the owner can answer).
- Open owner decisions (label needs-owner): #12, #13 (bench A and B), #39 (frame as built), #66 (planner ceiling),
  #76 (arm-day boundary check). Also: logins for codex and gemini; `loginctl enable-linger guy` for the review service.

## Decisions the agents took overnight, reviewed by the owner 14:30 to 14:55 UTC
Outcome: stop-with-phone-on-cup kept; unconfirmed release continues, wrist look added as #97; no-fallback pick goes on
with the warning (revisit after #79); pick-time overflow now STOPS the run for the operator (#98, to build); 15 mm
re-look skip kept. The force-guard default (off until the bench day) was confirmed at 14:10.
- A failed guarded set-down, an unknown grip after the lift, or a release that still holds stops the run with the phone
  on the cup (over the pad, or over the pile hover when it has no destination).
- An unconfirmed release with an empty cup at the hover lets the run continue (operator item, pad planned one higher).
- A pick whose primary pad is reserved but no fallback slot exists still goes ahead, with a warning (#75).
- Pick-time overflow still goes to the operator, not the unknown pads (#79 decides).
- Re-look bound 15 mm after every hover change; the unit-check half turn gets its own look.

## Next
- Operator's table for the post-#21 edge-case suite; then the pre-scan seeds (candidate) or stop the VM.
- #79 capacity profile, #77 scoring records, #89 held-object check at the lift, #59 auditor markers on the page.
- Re-record the six baseline scenes on one tree once the fixes settle.

## Addendum, 13:40 UTC (08:30 to 13:40)
- 94e06a7: the `sixty` crash from the post-#21 suite (None formatted in the unreachable-pick-pose message, and the
  message showed the back-to-hover figures) fixed with a regression test; #96 closed by the operator with the sixty row.
- Local card: high40 seeds 101 and 102 on the merged tree, 23/26 and 22/23 in 1380 s, no stop reason (4133b9a); with
  seed 100 (31/32) this is the three-seed reference row in results/area-4-capacity-recheck.md. Free since 09:05.
- A6000: 30-scenario suite on 94e06a7, 08:22 to 11:25 UTC, 30/30 exit 0, no Traceback. Good picks 338 / 316 / 332 and
  accounted 337 / 321 / 333 over 6ff0b5a / 2d2bf84 / 94e06a7 (bfc4d18, results/area-11-edge-cases.md). No new stop
  reason. Persistent drops against 6ff0b5a: reach_edge 7 to 5, dumped_spill 36 to 33, glare_hard 10 to 8 (new since
  2d2bf84); one seed each, so 1 to 2 picks is within spread. VM idle since 11:25, still billing.
- Review page: site menu and back links committed (3c95391); the Current/Archived split by recording tree is not done,
  the session waits on a prompt the owner has to open.
- CI green on bfc4d18; origin fix/wrist-cam-tilt and main both at bfc4d18; no open PRs.
