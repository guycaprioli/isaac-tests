# External review of 2026-12-19, reproduction files

`../external-review-2026-12-19.md` is the review (main at 14ce60e). The two files here are its companions,
uploaded by the owner and kept as received.

- `high40_audit_v1.py`: recounts the nine high40 pre-scan runs from `results/scenarios/*.json` and `logs/`
  (issue #77). `high40_audit_v1.out` is its output on the current logs. Run from the repo root:
  `python -I docs/review-2026-12-19/high40_audit_v1.py`.
- `test_review_v1.py`: 26 regression proposals for findings 1 to 6 (issues #70 to #75). At 14ce60e the two
  controls pass and 24 fail on purpose: each failure is a safeguard the reviewer expects. It is kept out of
  `tests/` so CI stays green; a fix PR moves the cases it makes pass into `tests/`. Run from the repo root:
  `python -m pytest -q -p no:cacheprovider docs/review-2026-12-19/test_review_v1.py`.

## Hand-off edition (uploaded 2026-12-20)

`../external-review-2026-12-19-handoff.md` is the full hand-off: management brief, plan amendment, task register
A1 to E2, software contracts and the eight verification files, which are extracted unchanged under `verification/`
(`cases/` holds the 26 regression proposals split by theme; the four scripts are diagnostics over saved runs).
`Phone-Sorting-Cell-Technical-Review.pdf` and `.docx` are the formatted management edition of the same review.
`verification/OUTPUTS.md` is what every file printed on the tree it was first run against here; at that revision the
cases give 24 failed, 2 passed, as the hand-off predicts. Run from the repo root:
`python -m pytest -q -p no:cacheprovider docs/review-2026-12-19/verification/cases` and
`python -I docs/review-2026-12-19/verification/<script>`.

Register to board: A1 owner decisions, A2 layout and capacity, B1 #70, B2 #74, B3 #71, B4 #73, B5 #72, C1 #10 (bench
day), C2 station policy on real devices, C3 #21 note, D1 scorer truth vs deployable inputs, D2 #75, D3+D5 batch
result and inventory, D4 #77, E1/E2 #76. The new issue numbers are in the PLAN.md section "External code review".

## Viam deployment review (pasted 2026-12-20)
`viam-deployment-review.md` (V1 to V4) and `verification/test_viam_frame_consistency.py`, which fails once at the
reviewed revision: the combined vision response fetches a second frame for the point clouds (#84). V1/V2/V4 are #85.
