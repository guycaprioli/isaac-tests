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
