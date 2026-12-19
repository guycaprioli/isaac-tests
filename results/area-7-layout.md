# Area 7: layout of 2026-12-18 (pick area under cam1, drop area under cam2)

Owner's decision, 2026-12-18: the original design has two overhead D435s, cam1 centred over the pick area (the pile) and
cam2 over the drop area (the pads), their footprints overlapping a little in the middle of the table. The sim had the pile at
(0.52, 0.15), half way out of cam1's view, and the pads in an arc all round the base.

## What moved (single source: `cell/geometry.py`)

| Item | Before | After |
|---|---|---|
| `PILE_CENTRE` | (0.52, 0.15) | (0, 0.457) = under cam1 (`(OVERHEAD_CAMERA_X, CAMERA_PIPE_Y)`), `PILE_SIZE` 0.36 unchanged |
| brand pads | `brand_zones()`, 0.68 m, 105 to 255 deg, 30 deg apart | `pad_layout()`, `PAD_RADIUS` 0.65 m, `PAD_ARC_DEG` 200 to 340 deg, 28 deg apart, all y < 0, under cam2 |
| pad order | apple north end ... unknown south end | apple west end (200 deg), samsung, google, motorola, other, unknown east end (340 deg) |
| `STATION` | (-0.286, -0.165), azimuth 210 deg | (0, -0.33), azimuth 270 deg, between google (256) and motorola (284) |
| model layout `drop_zones()` | 105 to 255 deg (would now overlap the pile) | 160 to 340 deg, still 0.68 m |
| scattered pile (`cell/phones.py`) | 0.44 m patch at (0.50, 0.12) | 0.46 m patch round the pile centre |
| demo showcase | eye (1.0, -1.2, 1.3), HFOV 70 | eye (-1.0, 0.86, 1.28), target (0.14, 0.09, 0.11), HFOV 74 (`demo-frame-v1.py`) |

Pad choice: the asked 0.60 m on 205 to 335 deg gives only 26 mm between neighbours (rectangles 0.22 x 0.13 m, long side
tangential). 60 mm needs either 0.60 m on 195 to 345 deg or a larger radius; I took 0.65 m on 200 to 340 deg: 70 mm
min clearance, farthest pad corner 0.723 m from the base. `brand_zones()` is gone; every script, test and `cell/obstacles.py`
(through `G.pad_layout()`, `G.drop_zones()`, `G.PILE_CENTRE`) reads the geometry, no coordinates are repeated. The pile near
edge is 0.277 m from the base (keep-out 0.20 m), so no outward shift was needed; farthest corner 0.662 m.

## Footprints (`layout-v1.py`, D435 69.4 deg HFOV, 1.64 m up, table plane)

- cam1 at (0, +0.457): x -1.136..+1.136, y -0.182..+1.096 (2.271 x 1.278 m).
- cam2 at (0, -0.457): x -1.136..+1.136, y -1.096..+0.182.
- Overlap band: y -0.182..+0.182 m, 363 mm wide, across the seam, over the arm base.
- Pile (0.36 m patch, and with half a phone length of spill) fully inside cam1's footprint: True; not inside cam2's.
- Six pads fully inside cam2's footprint: True; none inside cam1's; all y < 0.
- Station fully inside cam2's footprint, 138 mm from the nearest pad, farthest corner 0.448 m from the base.
- Nearest pad corner to a frame column: 0.864 m.
- Figure: `figures/layout-v1.png` (tables, columns, footprints, pile, pads, station, base, 0.85 m reach and 0.80 m tool-down circles).

## Tests

`tests/test_geometry.py` rewritten for the new numbers (per-layout radius and arc, pads south and inside cam2, 60 mm spacing,
columns, pile under cam1 and 0.20 m off the base, footprint overlap, station between google and motorola and short of
the carries' last stretch); `test_obstacles`, `test_arm_viam`, `test_sorting` had positions that now fell on pads or
the pile and were moved. Suite: 495 passed (`~/env_isaacsim/bin/python -m pytest tests -q`), before and after the merge of
fix/wrist-cam-tilt e18837f.

## Sim (GPU lock; scripts `demo-record-v1.py`, `sort-bench-v1.py`)

- `demo/layout-preview.png` (log `logs/demo-record-v1-layout-preview.log`): arm, pile under its camera, pads, station and the three
  insets all in frame and clear of each other; the overhead inset (now "overhead camera 1, pick area") shows the pile centred.
- Benchmark `ZONES=brand PHONE_SET=catalogue LAYOUTS=1 N_PHONES=8 SEED0=300` (`logs/sort-bench-layout.log`), ground-truth perception,
  station off: new layout 8 of 8 picks placed, mean cycle 11.9 s (min 10.3, max 13.2), 302 phones/hour, 0 left in the pile,
  95 s simulated; same on the first run before the merge and on the merged code. Old layout (reported): 8 of 8 at about
  11.7 to 12.1 s. Wrong pads: the ground-truth bench picks the pad from the true brand, so none by construction (the `RESULT pads`
  scoring line is detector-mode only). Phase times: descend 1.84, lift 1.83, set-down 1.70, transit to pad 2.80, transit to pile 2.60 s.
  The station detour (`STATION=1`) was not benchmarked on the new place; only the preview frame shows it.

## Hand-over

Done: geometry, tests, docs (cell-decisions 8, 17, 21, 22; arm-day; camera-day; demo; PLAN.md decision row), figure,
preview, benchmark. Not done: cam2 is not yet in the sim camera publisher (`viam-cam-pub-v2.py` publishes cam1 and the
wrist) or in the Viam sim configs (`viam/cell-local-*.json` declare cam1 only; the real configs already name cam2), so
placement checks over the drop area need it added; the station detour and the detector-mode benchmark on this layout; the
carry-sweep argument for the station at azimuth 270 deg rests on the geometry and the preview, not on a detour run;
`sort_pile`'s docstring now says `pad_layout()`; `tests/test_cleanup.py` builds its pile positions from `G.PILE_CENTRE`.
