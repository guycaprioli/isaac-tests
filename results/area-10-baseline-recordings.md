# Baseline recordings on the post-#21 tree (issue #90, 2026-12-20)

Six scenes re-recorded with `demo-record-v1.py` (`HEADLESS=1 AUDIT=1 SEED=100 TAG=base-<scene>`) on the local RTX 5060 Ti
under the GPU lock, one after another from 02:37 to 07:45 UTC (`logs/baseline-rerecord.log`, per-scene logs
`logs/demo-record-base-<scene>.log`, audit sidecars `logs/phone-sort-base-<scene>.audit.json`). Video at 24 fps,
1.2 x simulated time; the mp4 files stay out of git (`demo/phone-sort-base-<scene>.mp4`, highlight reels
`demo/phone-sort-highlight-base-<scene>.mp4`); the JSON records, posters and logs are committed. The owner's decision
(2026-12-20): recordings made before surface alignment (#21) are archived on the review page, these six replace them.

The chain ran while #71, #72 and #73 were being merged into the main checkout, so the scenes are not all on one tree.
Each record's `commit` field is the tree when the recording started (set by hand after the run; the chain script had
290c4cd hard-coded, see `commit_note`). All six have the 18-pad reject layout with cap 8 and surface-aligned picks.

| scene | tree | start UTC | picks (incl. clean-up) | good | placed | rejected | operator | drops | video s | mp4 MB |
|---|---|---|---|---|---|---|---|---|---|---|
| high40 | 290c4cd | 02:37 | 101 | 35 | 34 of 40 | 2 (refused units) | 7 | see log | 1368 | 243 |
| clutter | 2d2bf84 | 05:45 | 21 | 13 | 9 of 10 | 5 (2 units, 3 non-phones) | 0 | 0 | 339 | 55 |
| stuck_pair | ecc1c26 | 06:12 | 6 | 6 | 4 of 8 | 4 (refused units) | 0 | 0 | 113 | 17 |
| on_edge | 2bdc797 | 06:31 | 16 | 11 | 11 of 12 | 0 | 1 (not seen) | 0 | 292 | 46 |
| drop_30 | 2bdc797 | 06:53 | 14 | 8 | 8 of 10 | 0 | 2 | injected | 245 | 38 |
| tight_stack | e06d5a7 | 07:22 | 17 | 12 | 10 of 12 | 4 (refused units) | 0 | 0 | 304 | 48 |

"Good" counts picks that ended OK; "placed" is the accounting line's truth. high40 took 3 h 8 min of wall time for
23 min of video: the video capture slows the sim about eight-fold at 40 phones, which is why the chain held the GPU past
the one-hour rule (the owner asked for the re-record overnight). The high40, clutter and tight_stack accounting lines
report "OVER by" 1 to 3 (items counted twice, known from issue #52's auditor work); stuck_pair, on_edge and drop_30
reconcile. stuck_pair produced no highlight reel (six picks, nothing flagged).

## Hand-over

Done: six baseline recordings with audit sidecars, tree-tagged, ready for the review page's Current section (the page
splits Current from Archived on the `commit` tag; the review session owns that). Not done: the chain script should read
the tree with `git rev-parse --short HEAD` at the start of each scene instead of a fixed tag; a re-record on one tree
(a0e1050 or later) once the review fixes settle, so the six scenes compare on equal code; the "OVER by" double counts
are #52's follow-up. Next step: the page shows these six as Current, the 13 older recordings as Archived.
