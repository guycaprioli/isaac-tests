# Area 10: the batch recorder and the run record on the real path (issues #140, #137)

Branch `issue-140-recorder`, cut from `fix/wrist-cam-tilt` at e277e97. Owner decisions of 2026-12-22 (PLAN.md):
- records gate the first real pick (review Q6);
- a phone's identity is `<batch>-<seq>` with the pick's frames, no intake label (Q7);
- a batch is one loose pile of 40 mixed phones (Q2);
- every colour and depth frame is kept, and the writer never prunes (Q13);
- the cell profile hash goes in the manifest (#184; until it lands, the settings dict and its hash);
- restart state and resume after a stop (Phase 2 Q23, Q24).

FMEA first: section S of docs/fmea-review-2026-12-20.md (rows S1 to S8) was committed before the code (abfc1f9).

## What is in the tree

| Piece | Where | What it does |
|---|---|---|
| Recorder | `cell/recorder.py` | One folder per batch: manifest, a record per pick, every frame with its meta, a state file, a timed log |
| Frame wrapper | `cell/recorder.RecordedFrames` | Wraps any frame source with the loop's contract, `(rgb, depth_m, CameraModel, name)`. Saves each frame and the source's `last_meta`. For a sim source with no `last_meta`, it saves the camera model's intrinsics instead. `cell/frames_real.py` (#135) is not touched |
| Real-path entry | `cell/recorder.run_batch` | Refuses a threshold mismatch before any motion (S6). Sets `expected_phones` from the operator-entered count (S8). Finalises the manifest in `finally` on a normal end, a stop and an exception (S3) |
| Loop hooks | `cell/sorting.sort_pile(recorder=...)` | Records every pick, clean-up picks included. If a write fails, the run stops before the next pick or stray with nothing held: `CODE_RECORD_FAILED` -916 (S1) |
| One threshold source | `cell/sorting.check_thresholds`, `zone_threshold_of`, `ThresholdMismatch` | The classifier's calibration file is the only source. Refuses an overridden live threshold, a different station threshold, or a zone rule whose threshold differs or cannot be read. The sim scripts pass `allow_override=True`: their `THRESHOLD=` switch stays, and the live value is then checked against the settings |
| Model identity | `cell/recorder.model_identity`, `detector_classes` | sha256 prefixes (16 hex) of the detector weights, classifier weights and calibration files, plus the class lists. With `require=True`, a missing file is refused (S7) |
| Sim records | `scenario-v1.py` (`row["models"]`, a `RESULT models:` line), `demo-record-v1.py` (`numbers["models"]`) | Model hashes in the scenario JSON and the demo JSON, and the threshold check before the run |
| First contact | `real-v1.py` | The live pass writes a `first-contact` record: tree, arm firmware and serial, the first-motion outcome with its command trace, the stop reason. It is finalised on a normal end, a refusal, Ctrl-C and an exception. If the record cannot be opened, the live pass is refused. `main(record_root=...)` also records the dry run |
| Measurement | `recorder-bytes-v1.py` | Bytes per pick on Isaac-rendered frames, and real frames re-encoded through the recorder's writer |

Not changed (the owner's call, or another session's files):
- Which classifier is the default. `cell/brand.py` and `SortSettings.station_threshold` still say classify-v1 at 0.826, `scenario-v1.py` defaults to classify-v2 at 0.95, and `BRAND_THRESHOLD` is still 0.8. The real path now refuses any disagreement instead of picking one.
- `cell/frames_real.py`, the perception frame-contract code and the calibration loader (#135).

## The record format

The module docstring of `cell/recorder.py` is the source. The sibling sessions have a copy in the notes folder
(`issue-140-record-format.md`).

```
data/real/<date>/<batch>/            batch "<yyyymmdd>-<nn>"; git-ignored, as capture-v1.py's data/real
    manifest.json                    cell-batch-v1: written "open" at the start, "closed" at every end
    state.json                       cell-batch-state-v1: pad counts, uncertain pads, last stop, next seq, pick tally
    log.txt                          the run's RESULT lines, each prefixed with a UTC time (review 4.6)
    picks/<batch>-<seq>.json         cell-pick-v1, seq from 0001; created exclusively, never overwritten
    frames/<batch>-<seq>/NN-<cam>.png         colour, 8-bit RGB
                         NN-<cam>-depth.png   depth, 16-bit PNG in mm aligned to colour (0 = no reading)
                         NN-<cam>.json        cell-frame-v1: {pick, camera, look, saved, depth_unit, meta: last_meta}
```

A pick's frames are those taken since the previous pick's record: the overhead look that chose the phone and every
look during the pick. The final look that finds the pile empty stays under the next, unused number and is counted as
`trailing_frames`.

### Reconciliation

The interim finish line is: phones in = correct + unknown + wrong + reject + operator items.
- **Counted from the pick records:** brand-pad placements, unknown-pad placements, and rejected phones. A refused unit counts at least 2 phones, a no-destination phone 1, a non-phone object 0.
- **Operator items:** the loop's list plus operator entries, without the non-phone ones.
- **Correct vs wrong:** the loop cannot tell them apart. Only the operator's end-of-batch pad audit (`pad_audit()` → `{pad: {"count", "wrong"}}`) splits them; until then the manifest says `audited: false` and gives `on_brand_pads`.
- **Cross-check:** for a single session without an audit, the difference equals `cell.sorting._accounting`'s unaccounted minus over, and the loop's own accounting is kept beside it (`loop_accounting`).

### Example manifest

Batch from `recorder-bytes-v1.py`, abridged where marked:

```json
{
 "format": "cell-batch-v1", "batch": "20261222-01", "kind": "batch", "date": "2026-12-22", "status": "closed",
 "tree": {"commit": "5358a21617e97eb44bc7765e86dc67d26c7c1b88", "branch": "issue-140-recorder", "dirty": false},
 "profile": {"source": "settings (cell profile file pending, #184)", "hash": "dced9f50c1723383",
             "settings": {"hover_mm": 150.0, "approach_mm": 2.0, "...": "(every SortSettings field)"}},
 "models": {"detector": null,
            "classifier": {"weights": {"path": ".../runs/classify-v2/brand-resnet18.pt", "sha256": "e73bc40e7abcd8cb", "bytes": 44798475},
                           "calibration": {"path": ".../runs/classify-v2/brand-calibration.json", "sha256": "26b925818ff29408", "bytes": 626},
                           "classes": ["apple", "samsung", "google", "motorola", "other", "screen"],
                           "threshold_file": 0.95, "temperature": 0.528, "threshold_live": null},
            "calibration_files": []},
 "cameras": {"cam1": {"serial": null, "source": "sim", "firmware": null, "usb": null},
             "wrist": {"serial": null, "source": "sim", "firmware": null, "usb": null}},
 "arm": {"backend": "FakeArm", "firmware": null, "serial": null, "device_type": null},
 "input_count": 40, "operator": "", "lot": "sim bytes",
 "start": "2026-12-22T07:03:08.734+00:00", "end": "2026-12-22T07:03:13.233+00:00",
 "end_kind": "normal", "stop_reason": "", "stop_code": 0,
 "sessions": [{"session": 1, "start": "...", "end": "...", "end_kind": "normal", "stop_reason": "", "stop_code": 0,
               "first_seq": 1, "last_seq": 40, "tree": {"...": "..."}, "profile_hash": "dced9f50c1723383"}],
 "operator_items": [],
 "pad_counts": {"loop": {"apple-1": 8, "samsung-1": 8, "google-1": 8, "motorola-1": 8, "other-1": 8},
                "kind": {"apple-1": "brand", "...": "..."}, "uncertain": {}, "operator": null},
 "reconciliation": {"in": 40, "correct": null, "wrong": null, "on_brand_pads": 40, "unknown": 0, "reject": 0,
                    "reject_objects": 0, "operator_items": 0, "operator_items_non_phone": 0, "difference": 0,
                    "reconciles": true, "audited": false, "complete": true,
                    "line": "in 40 = brand pads 40 (correct/wrong not audited) + unknown 0 + reject 0 + operator 0; difference 0",
                    "loop_accounting": {"N": 40, "placed": 40, "operator": 0, "unaccounted": 0, "over": 0, "...": "..."}},
 "picks": 40, "frames": 82, "trailing_frames": 2, "bytes": {"frames": 31491017, "records": 110035},
 "record_failures": [], "files": {"picks": "picks/", "frames": "frames/", "state": "state.json", "log": "log.txt"}, "extra": {}
}
```

### Example pick record

Abridged where marked:

```json
{
 "format": "cell-pick-v1", "id": "20261222-01-0001", "batch": "20261222-01", "seq": 1, "session": 1, "outcome": "placed",
 "target": {"zone": "apple-1", "pad": "apple-1", "stack_after": 1},
 "detection": {"path": "box0", "model": "apple", "x": -0.12, "y": 0.3572, "z_top": 0.008, "yaw_deg": 0.0, "tilt_deg": 0.0,
               "covered": false, "confidence": 1.0, "brand": null, "brand_confidence": null, "...": "(every Detection field)"},
 "candidates": 40, "cleanup": false,
 "time": {"start": "2026-12-22T07:03:08.868+00:00", "end": "2026-12-22T07:03:08.868+00:00", "wall_s": 0.001, "cycle_s": 0.00057},
 "result": {"path": "box0", "model": "apple", "ok": true, "note": "", "codes": [0, 0, 0, 0, 0, 0, 0, 0], "zone": "apple-1",
            "stopped": false, "dropped": false, "rejected": "", "gripped": true, "...": "(every PickResult field)"},
 "frames": [{"camera": "cam1", "look": 1, "colour": "frames/20261222-01-0001/01-cam1.png",
             "depth": "frames/20261222-01-0001/01-cam1-depth.png", "meta": "frames/20261222-01-0001/01-cam1.json",
             "serial": null, "capture_time_ns": 1797922988753400981, "bytes": 363185},
            {"camera": "wrist", "look": 2, "colour": "frames/20261222-01-0001/02-wrist.png", "...": "...", "bytes": 484542}],
 "frame_bytes": 847727
}
```

On the real path, `serial`, `capture_time_ns` and the rest of the frame meta are `last_meta` from `cell/frames_real.py`.
The sim's `capture_time_ns` is host time.

## Tests

`tests/test_recorder.py` has 24 tests, all CPU, on the fake arm. Every case the brief asked for is covered:

| Brief case | Test |
|---|---|
| A full mini-batch writes a manifest that reconciles to 0 | `test_full_mini_batch_reconciles_to_zero` |
| A stop mid-batch still writes a finalised manifest | `test_a_stop_mid_batch_finalises_the_manifest` (e-stop code mid-carry on the 2nd phone) |
| An exception does the same | `test_an_exception_finalises_the_manifest` (the detector dies on the 2nd look) |
| | `test_an_exception_inside_a_pick_records_the_pick_in_flight` (the link is lost mid-carry; the pick gets its own record) |
| | `test_operator_interrupt_is_a_stop` (Ctrl-C) |
| A threshold mismatch is refused | `test_threshold_mismatch_is_refused`: station 0.826 against 0.95, zone rule 0.8, an unreadable rule, an overridden classifier, no classifier; nothing moved, no pick recorded |
| The sim path is unchanged | `test_sort_pile_without_a_recorder_is_unchanged`: the same picks, codes, notes, arm call sequence and stacks, with and without the recorder |

The other tests cover the remaining FMEA rows:
- **S1:** `test_a_failed_write_stops_before_the_next_pick` (stop code -916, one pick, nothing held) and `test_the_recorder_never_raises_on_a_bad_frame`.
- **S2:** the three `test_open_refuses_*` tests.
- **S3:** `test_a_batch_left_open_is_shown_at_the_next_start` (a killed run's open manifest is named at the next start).
- **S4 and S5:**
  - `test_resume_continues_numbering_and_pad_counts`: after a stop, resume with the operator's "taken off the cup" entry. Numbering goes on at 0003, the pad counts carry over, and the reconciliation reaches 0.
  - `test_resume_refused_without_confirmation`
  - `test_resume_refused_for_a_batch_that_ended_normally`
  - `test_a_pick_record_is_never_overwritten`
- **S7:** `test_model_identity_hashes_and_refuses_a_missing_file`.
- **S8:** `test_pad_audit_splits_correct_from_wrong` and `test_a_short_count_does_not_reconcile`.
- **`real-v1.py`:** `test_real_v1_dry_run_writes_a_first_contact_record`.

Results:
- `scripts/check.sh`: 1203 passed, 2 skipped (Isaac venv suite) and 9 passed (Viam venv), CHECK OK on the PR head. This includes the existing `test_sorting.py`, `test_sorting_refusals.py`, `test_cleanup.py` and `test_real_v1_first_motion.py`, unchanged.
- GitHub Actions: see the PR.

## Bytes per pick

Two measurements, both CPU, no lock:

1. **Isaac-rendered frames.** `recorder-bytes-v1.py --dataset dataset-train20` (log `logs/recorder-bytes-v1.log`, JSON `logs/recorder-bytes-v1.json`). A 40-phone batch through `run_batch` on the fake arm, the three-pad brand layout. Each look saves the overhead (`cam1`) and the wrist frame, using frames Isaac Sim rendered for dataset-train20 (1280 x 720, noisy depth).
2. **Real RealSense frames.** `recorder-bytes-v1.py --real-frames data/real` (log `logs/recorder-bytes-real-frames-v1.log`). Every real colour and depth pair already on disk is re-encoded through the recorder's writer (PNG level 3): five 1280 x 720 D435/D455 frames from `capture-v1.py` and the camera checks.

| | Colour | Depth | Meta | All per look | Write per look |
|---|---|---|---|---|---|
| Sim overhead (cam1), per pick | 0.254 MB | 0.036 MB | 0.4 kB | 0.29 MB | |
| Sim wrist, per pick | 0.409 MB | 0.064 MB | 0.4 kB | 0.47 MB | |
| Sim, per pick (2 looks plus a 2.8 kB pick record) | | | | **0.77 MB** | 42 ms a frame |
| Sim, per 40-phone batch (82 frames, 40 records, 6.6 kB manifest) | | | | **31.6 MB** | |
| Real frames, mean of 5 | 1.124 MB | 0.348 MB | | **1.47 MB** | 86 ms |

Reading:
- **Sim frames understate real ones.** Sim depth compresses about ten times better than real depth (0.04 against 0.35 MB): the rendered table is smooth. Sim colour is about a quarter of real colour.
- **Real-cell projection.** The real cell's look is two D455 overheads, the D405 wrist and the station colour. At 1.47 MB a D455 look and about 1.5 attempts per phone (high40), an attempt is about 3.5 to 4 MB, a 40-phone batch about 210 to 240 MB, and a month (4 batches a day, 22 days) about 19 to 21 GB. This matches the project review's "with depth" estimate of 18.5 GB a month. It is a projection: no real batch has run yet.
- **Write time.** The recorder writes synchronously on the loop's thread: about 86 ms per real look, so about 0.35 s per attempt with four looks. That is 2 to 3 % of a 12 to 14 s cycle.

## Hand-over

**Done:**
- `cell/recorder.py` writes one batch folder per batch on the real path: a `cell-batch-v1` manifest (open at the start, closed on a normal end, a stop and an exception), a `cell-pick-v1` record per pick keyed `<batch>-<seq>`, every colour and 16-bit depth frame with its `last_meta`, a restart state file with operator confirmation, and a timed log.
- `run_batch` is the real path's entry. It refuses a threshold mismatch, sets `expected_phones` from the operator's count, and reconciles phones in = brand pads (correct + wrong after the pad audit) + unknown + reject + operator items.
- `sort_pile` stops before the next pick when a record write fails (-916).
- `real-v1.py` writes a first-contact record.
- The scenario and demo JSON carry model hashes.
- 24 new CPU tests; the full suite is green.

**Numbers:**
- 0.77 MB per pick and 31.6 MB per 40-phone batch on Isaac-rendered frames.
- 1.47 MB and 86 ms per real 1280 x 720 look.

**Not done:**
- No real-sort runner script exists yet. `run_batch` is the function a bench-day runner calls, with the camera sources wrapped in `RecordedFrames`.
- The cell profile file (#184) is not in. The manifest's `profile.hash` is the settings hash until #184 lands; then pass the profile instead.
- Camera calibration file hashes depend on #136. Pass the `calib/table-frame-<serial>.json` paths to `model_identity(calibration_files=...)` when the frames module loads them.
- No pad camera inventory (O4, #108): the pad counts are the loop's.
- No second copy of the frames (Q13 leaves it open).
- The frame writes are synchronous (about 0.35 s per real attempt).
- Which classifier is the default is the owner's call. The two defaults still disagree, and the real path refuses the mismatch rather than choosing.

**Where the next step starts:**
- The bench-day runner: open a `Recorder` with the operator's count, wrap each `cell/frames_real.py` source in `RecordedFrames`, call `run_batch` with the loaded classifier, and enter the pad audit at the end.
- Then move the frame writes to a background writer if the cycle budget needs the 0.35 s back.
