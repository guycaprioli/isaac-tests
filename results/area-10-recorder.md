# Area 10: the batch recorder and the run record on the real path (issues #140, #137)

Branch `issue-140-recorder`, cut from `fix/wrist-cam-tilt` at e277e97, rebased onto 020d61d after the review of 2026-12-22 (its fixes are listed under "Review fixes" below). Owner decisions of 2026-12-22 (PLAN.md):
- records gate the first real pick (review Q6);
- a phone's identity is `<batch>-<seq>` with the pick's frames, no intake label (Q7);
- a batch is one loose pile of 40 mixed phones (Q2);
- every colour and depth frame is kept, and the writer never prunes (Q13);
- the cell profile hash goes in the manifest (#184; until it lands, the settings dict and its hash);
- restart state and resume after a stop (Phase 2 Q23, Q24).

FMEA first: section U of docs/fmea-review-2026-12-20.md was committed before the code. Rows U1 to U8 went in first (af2cae7 after the rebase), then U9 and U10 with the review fixes (42bff82). The section was S until the review: PR #196 keeps S, PR #198 has T and PR #195 takes V.

## What is in the tree

| Piece | Where | What it does |
|---|---|---|
| Recorder | `cell/recorder.py` | One folder per batch: manifest, a record per pick, every frame with its meta, a state file, a timed log |
| Frame wrapper | `cell/recorder.RecordedFrames` | Wraps any frame source with the loop's contract, `(rgb, depth_m, CameraModel, name)`. Saves each frame and the source's `last_meta`, through the call and through `capture()` (the wrist dict `WristDepthRefiner` takes, U9). For a sim source with no `last_meta`, it saves the camera model's intrinsics instead. `cell/frames_real.py` (#135) is not touched |
| Real-path entry | `cell/recorder.run_batch` | Refuses a threshold mismatch before any motion (U6). Sets `expected_phones` from the operator-entered count (U8). Finalises the manifest in `finally` on a normal end, a stop and an exception (U3). An exception gets a stop code of its cause (`cell.sorting.stop_code_of`) |
| Loop hooks | `cell/sorting.sort_pile(recorder=...)` | Records every pick, clean-up picks included. If a write fails, the run stops before the next pick or stray with nothing held: `CODE_RECORD_FAILED` -919 (U1) |
| One threshold source | `cell/sorting.check_thresholds`, `zone_threshold_of`, `ThresholdMismatch` | The classifier's calibration file is the only source. Refuses an overridden live threshold, a different station threshold, or a zone rule whose threshold differs or cannot be read. The sim scripts pass `allow_override=True`: their `THRESHOLD=` switch stays, and the live value is then checked against the settings |
| Model identity | `cell/recorder.model_identity`, `detector_classes` | sha256 prefixes (16 hex) of the detector weights, classifier weights and calibration files, plus the class lists. With `require=True`, a missing file is refused (U7) |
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
                         NN-<cam>-depth.png   depth, 16-bit PNG in the sensor's raw units aligned to colour
                                              (0 = no reading; metres = value * depth_scale)
                         NN-<cam>.json        cell-frame-v1: {pick, camera, look, session, saved, depth_unit,
                                              depth_scale, depth_clipped, aligned_to, meta: last_meta}
```

A pick's frames are those taken since the previous pick's record: the overhead look that chose the phone and every
look during the pick. The final look that finds the pile empty stays under the next, unused number and is counted as
`trailing_frames`. Frame files are created exclusively, and a look's number goes on after the files already in the
folder. So after a stop between picks, the resumed session writes look 02 beside the stopped session's 01, and the
pick record lists the older look under `frames_earlier_sessions`.

### The contract: field names the cell page reads

This is the contract for the cell page (PR #193): generate its fixture with `cell.recorder` itself, a `Recorder`
plus `RecordedFrames` on a fake source, as `tests/test_recorder.py::batch_setup` does. Do not hand-write it. A
field the page needs and the recorder does not write is a change to this list and to `tests/test_recorder.py`,
not a fallback spelling in the page. The British spelling `colour` is deliberate (as in `capture-v1.py`).

**When each file is written.**
- `manifest.json` is written at the start (`status: "open"`), at a resume (status open again, one more `sessions` entry) and at the end (`status: "closed"`). Its counts are final only when closed.
- `state.json` is rewritten after every pick and at the end. A live view reads `state.json` for progress.
- A pick record is written once, after its pick.
- A frame's three files are written when the frame is taken.

**`manifest.json`** (`format: "cell-batch-v1"`):

| Field | Type | Meaning |
|---|---|---|
| `format`, `batch`, `kind`, `date` | str | `kind` is `batch` or `first-contact` (`real-v1.py`); `batch` is `<yyyymmdd>-<nn>` |
| `status` | str | `open` or `closed` |
| `tree` | {`commit`, `branch`, `dirty`} | The commit is the full 40-hex sha; `dirty` ignores untracked files |
| `profile` | {`source`, `hash`, `settings`} | `hash` is 16 hex. Until #184 the settings dict and its hash (`source` says so); after #184 the cell profile |
| `models` | {`detector`, `classifier`, `calibration_files`} | Each file is {`path`, `sha256` (16 hex), `bytes`}. The classifier adds `classes`, `threshold_file`, `temperature`, `threshold_live`. A resume with models adds `models_by_session` |
| `cameras` | {name: {`serial`, `source`, `firmware`, `usb`}} | From the first frame of each camera (`last_meta`), or what the runner passes at the start |
| `arm` | {`backend`, `firmware`, `serial`, `device_type`} | |
| `input_count`, `operator`, `lot` | int, str, str | The operator-entered count; 0 for a first-contact record |
| `start`, `end` | ISO 8601 UTC, ms | `end` is null while open |
| `end_kind` | str or null | `normal`, `stopped` or `exception` |
| `stop_reason`, `stop_code` | str, int | The code is 0 on a normal end and on Ctrl-C. The loop's codes (-911 to -919, the controller's own), and for an exception `stop_code_of`: camera refusals -930 to -940, any other -929 |
| `sessions` | list of {`session`, `start`, `end`, `end_kind`, `stop_reason`, `stop_code`, `first_seq`, `last_seq`, `tree`, `profile_hash`} | One per start or resume |
| `operator_items` | list of {`text`, `kind`, `pick`, `session`, `at`} | `kind` is `loop` or `removed from cup` |
| `pad_counts` | {`loop`: {pad: n}, `kind`: {pad: `brand`/`unknown`/`reject`}, `uncertain`: {pad: n}, `operator`: audit or null} | |
| `reconciliation` | {`in`, `correct`, `wrong`, `on_brand_pads`, `unknown`, `reject`, `reject_objects`, `operator_items`, `operator_items_non_phone`, `difference`, `reconciles`, `audited`, `complete`, `line`, `loop_brand_pads`, `loop_accounting`} or null | Set at the close. `correct` and `wrong` are null until the operator's pad audit |
| `picks`, `frames`, `trailing_frames` | int | Final at the close |
| `bytes` | {`frames`, `records`} | |
| `record_failures` | list of str | |
| `files` | {`picks`, `frames`, `state`, `log`} | Relative paths |
| `extra` | dict | Script-specific (first-contact: `script`, `pass`, `ip`, `first_motion`, ...) |

**`state.json`** (`format: "cell-batch-state-v1"`), the live view:

| Field | Type | Meaning |
|---|---|---|
| `batch`, `updated`, `session` | str, ISO UTC, int | |
| `next_seq`, `next_pick` | int, str | The pick id the next pick gets |
| `pad_counts`, `pads_uncertain` | {pad: n} | The loop's counts |
| `last_stop` | {`reason`, `code`, `at`, `pick`?} or {} | |
| `picks` | list of {`seq`, `outcome`, `zone`, `rejected`, `phones`} | The tally, all sessions |
| `running` | {`picks`, `frames`, `bytes`, `outcomes`: {outcome: n}, `on_brand_pads`, `unknown`, `reject`, `operator_items`, `left`, `record_failures`} | The batch so far; `left` = input count minus everything accounted for |
| `last_frames` | {camera: {`pick`, `look`, `meta`, `colour`, `serial`, `capture_time_ns`, `saved`}} | The last frame of each camera, updated at each state write |

**`picks/<id>.json`** (`format: "cell-pick-v1"`):

| Field | Type | Meaning |
|---|---|---|
| `id`, `batch`, `seq`, `session` | str, str, int, int | |
| `outcome` | str | From `cell.sorting._outcome_of`: `placed`, `rejected`, `stopped`, `missed`, ...; `in flight at the exception` for the pick in flight at an exception |
| `target` | {`zone`, `pad`, `stack_after`} | `pad` and `stack_after` are null unless placed |
| `detection` | dict | Every `Detection` field |
| `candidates`, `cleanup` | int, bool | |
| `time` | {`start`, `end`, `wall_s`, `cycle_s`} | |
| `result` | dict or null | Every `PickResult` field |
| `frames` | list of {`camera`, `look`, `session`, `colour`, `depth`, `meta`, `serial`, `capture_time_ns`, `bytes`} | The paths are relative to the batch folder; `meta` is the path of the frame JSON |
| `frame_bytes` | int | |
| `frames_earlier_sessions` | list of str | Frame JSON paths an earlier session left under this pick id (a stop between picks) |

**`frames/<id>/NN-<cam>.json`** (`format: "cell-frame-v1"`): `pick`, `camera`, `look`, `session`, `saved`,
`depth_unit` (`raw`), `depth_scale` (metres per unit, or null without depth), `depth_clipped` (readings past
the 16-bit range), `aligned_to` (`colour`) and `meta`. `meta` is the source's `last_meta` as given: on the real
path it holds `serial`, `capture_time_ns`, `frame_number`, `intrinsics`, `depth_scale`, exposure and the rest of
`cell/frames_real.py`'s `META_KEYS`. A sim source gets `source: "sim"`, its camera model's intrinsics, a host-time
`capture_time_ns`, `frame_number` and `depth_noise`. The serial and capture time are under `meta`, and are
repeated in the pick record's frame entry and in `state.json`'s `last_frames`.

### Reconciliation

The interim finish line is: phones in = correct + unknown + wrong + reject + operator items.
- **Counted from the pick records:** brand-pad placements, unknown-pad placements, and rejected phones. A refused unit counts at least 2 phones, a no-destination phone 1, a non-phone object 0.
- **Operator items:** the loop's list plus operator entries, without the non-phone ones.
- **Correct vs wrong:** the loop cannot tell them apart. Only the operator's end-of-batch pad audit (`pad_audit()` → `{pad: {"count", "wrong"}}`) splits them; until then the manifest says `audited: false` and gives `on_brand_pads`.
- **Cross-check:** for a single session without an audit, the difference equals `cell.sorting._accounting`'s unaccounted minus over, and the loop's own accounting is kept beside it (`loop_accounting`).

### Example manifest

Batch from `recorder-bytes-v1.py` at 80cfe34 (`logs/recorder-bytes-v1.json`), abridged where marked:

```json
{
 "format": "cell-batch-v1", "batch": "20261222-01", "kind": "batch", "date": "2026-12-22", "status": "closed",
 "tree": {"commit": "80cfe3422fb1353d37280a2f5b1a2d4dd712446c", "branch": "issue-140-recorder", "dirty": false},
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
 "start": "2026-12-22T16:01:27.124+00:00", "end": "2026-12-22T16:01:31.533+00:00",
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
 "picks": 40, "frames": 82, "trailing_frames": 2, "bytes": {"frames": 31495937, "records": 112675},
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
 "time": {"start": "2026-12-22T16:01:27.260+00:00", "end": "2026-12-22T16:01:27.261+00:00", "wall_s": 0.001, "cycle_s": 0.00056},
 "result": {"path": "box0", "model": "apple", "ok": true, "note": "", "codes": [0, 0, 0, 0, 0, 0, 0, 0], "zone": "apple-1",
            "stopped": false, "dropped": false, "rejected": "", "gripped": true, "...": "(every PickResult field)"},
 "frames": [{"camera": "cam1", "look": 1, "session": 1, "colour": "frames/20261222-01-0001/01-cam1.png",
             "depth": "frames/20261222-01-0001/01-cam1-depth.png", "meta": "frames/20261222-01-0001/01-cam1.json",
             "serial": null, "capture_time_ns": 1797955287146250016, "bytes": 363245},
            {"camera": "wrist", "look": 2, "session": 1, "colour": "frames/20261222-01-0001/02-wrist.png", "...": "...", "bytes": 484602}],
 "frame_bytes": 847847, "frames_earlier_sessions": []
}
```

### Example state file and frame JSON

From the same run, kept with `--keep` (abridged where marked):

```json
{"format": "cell-batch-state-v1", "batch": "20261222-01", "updated": "2026-12-22T16:00:52.177+00:00",
 "next_seq": 41, "next_pick": "20261222-01-0041",
 "pad_counts": {"apple-1": 8, "samsung-1": 8, "google-1": 8, "motorola-1": 8, "other-1": 8, "...": 0},
 "pads_uncertain": {}, "last_stop": {}, "session": 1,
 "picks": [{"seq": 1, "outcome": "placed", "zone": "apple-1", "rejected": "", "phones": 1}, "..."],
 "running": {"picks": 40, "frames": 82, "bytes": {"frames": 31495937, "records": 112675}, "outcomes": {"placed": 40},
             "on_brand_pads": 40, "unknown": 0, "reject": 0, "operator_items": 0, "left": 0, "record_failures": 0},
 "last_frames": {"cam1": {"pick": "20261222-01-0041", "look": 1, "meta": "frames/20261222-01-0041/01-cam1.json",
                          "colour": "frames/20261222-01-0041/01-cam1.png", "serial": null,
                          "capture_time_ns": 1797955252068728185, "saved": "2026-12-22T16:00:52.112+00:00"},
                 "wrist": {"...": "..."}}}
```

```json
{"format": "cell-frame-v1", "pick": "20261222-01-0001", "camera": "wrist", "look": 2, "session": 1,
 "saved": "2026-12-22T16:00:47.889+00:00", "depth_unit": "raw", "depth_scale": 0.001, "depth_clipped": 0,
 "aligned_to": "colour",
 "meta": {"source": "sim", "camera": "wrist", "serial": null, "intrinsics": {"width": null, "...": null},
          "depth_scale": 0.001, "capture_time_ns": 1797955247841031348, "frame_number": 1, "depth_noise": null}}
```

On the real path, `serial`, `capture_time_ns` and the rest of the frame meta are `last_meta` from `cell/frames_real.py`.
The sim's `capture_time_ns` is host time. The sim's intrinsics are null here because `recorder-bytes-v1.py` replays
dataset frames with no camera model.

## Tests

`tests/test_recorder.py` has 28 tests, all CPU, on the fake arm. Every case the brief asked for is covered:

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
- **U1:** `test_a_failed_write_stops_before_the_next_pick` (stop code -919, one pick, nothing held) and `test_the_recorder_never_raises_on_a_bad_frame`.
- **U2:** the three `test_open_refuses_*` tests.
- **U3:**
  - `test_a_batch_left_open_is_shown_at_the_next_start` (a killed run's open manifest is named at the next start).
  - `test_a_camera_refusal_ends_with_its_own_stop_code` (`frame_stale` gives -934; an unknown refusal code -940; the block is clear of every other stop code, -916 to -918 and -920/-921 included).
  - The exception and interrupt tests check -929 and 0.
- **U4 and U5:**
  - `test_resume_continues_numbering_and_pad_counts`: after a stop, resume with the operator's "taken off the cup" entry. Numbering goes on at 0003, the pad counts carry over, and the reconciliation reaches 0.
  - `test_resume_refused_without_confirmation`
  - `test_resume_refused_for_a_batch_that_ended_normally`
  - `test_a_pick_record_is_never_overwritten`
  - `test_a_resume_never_replaces_a_frame`: an operator stop between picks, then a resume. The stopped session's look 01 under pick 0002 is byte-identical afterwards, the resumed look is 02, the pick record lists 01 under `frames_earlier_sessions`, and an existing frame file is refused rather than replaced. This test fails on the code before the fix.
- **U7:** `test_model_identity_hashes_and_refuses_a_missing_file`.
- **U8:** `test_pad_audit_splits_correct_from_wrong` and `test_a_short_count_does_not_reconcile`; `test_full_mini_batch_reconciles_to_zero` also checks the state file's `running` and `last_frames`.
- **U9:** `test_wrist_frames_through_capture_are_recorded`, which fails before the fix (0 frames recorded).
- **U10:** `test_depth_is_kept_in_raw_units_with_its_scale`: 0.2512 m at 0.0001 m a unit is kept as 2512 (millimetres kept 251), holes stay 0, readings past 6.5535 m are counted as clipped, and a source with no scale gets 0.001.
- **`real-v1.py`:** `test_real_v1_dry_run_writes_a_first_contact_record`.

Results:
- `scripts/check.sh`: after the review fixes, 1207 passed, 2 skipped (Isaac venv suite) and 9 passed (Viam venv), CHECK OK. Before them, 1203 passed, 2 skipped and 9 passed, CHECK OK. This includes the existing `test_sorting.py`, `test_sorting_refusals.py`, `test_cleanup.py` and `test_real_v1_first_motion.py`, unchanged.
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
- **Raw depth.** The sim numbers are unchanged by the switch to raw depth units: the sim's unit is 1 mm, the same as before. A D455's unit is also 1 mm. The D405's is 0.1 mm, so its depth PNG will be larger than the millimetre figure above, because the extra digit is mostly noise and compresses worse. Not measured yet: the frames on disk are capture-v1 millimetre PNGs, from which the 0.1 mm values cannot be recovered.
- **Write time.** The recorder writes synchronously on the loop's thread: about 86 ms per real look, so about 0.35 s per attempt with four looks. That is 2 to 3 % of a 12 to 14 s cycle.

## Review fixes (code review of 2026-12-22)

The review (notes folder, `review-2026-12-22-real-path.md`) gave "merge after fixes". I checked each finding against the code before fixing it; all of them held.

| Finding | What was wrong | Fix |
|---|---|---|
| F6, frames overwritten after a resume | `look` restarted at 0 under the same pick number, and `write_png` replaced the stopped session's frame | `Recorder.frame` numbers looks after the files already in the folder, and creates all three files exclusively (`write_png(..., exclusive=True)`, `_write_json(..., exclusive=True)`). The pick record lists the older looks under `frames_earlier_sessions`. FMEA U4, U9 |
| F7, wrist frames not recorded | `RecordedFrames.__getattr__` handed out the source's `capture`, which calls the unwrapped source | `RecordedFrames.capture()` calls the wrapper and returns the dict of `RealFrames.capture`. FMEA U9 |
| F5, FMEA letter | Section S collided with PR #195 and PR #196 | Renamed to U (U1 to U8, plus the new U9 and U10), in the FMEA, `cell/recorder.py`, `cell/sorting.py`, `real-v1.py`, the tests and this file |
| F17, Closes #137 | The threshold decision is still the owner's | The PR body says "Refs #137" |
| F18, millimetre depth | The D405's 0.1 mm lost in the archive | Raw 16-bit units with `depth_scale` (`depth_raw16`). FMEA U10 |
| F19, no code for a camera refusal | An exception end had stop code 0 | `cell.sorting.stop_code_of`: camera refusals -930 to -939 by code family (-940 for an unknown code), a controller fault keeps its own negative code, any other exception -929, Ctrl-C 0. The string code stays in the reason. FMEA U3 |
| F4 and item 6, the cell page's fixture | The page's hand-written fixture did not match the recorder | The field contract above. `state.json` now carries `running` (the counts so far) and `last_frames` (per camera), so the page has live counts without waiting for the close |
| Not in the review | `CODE_RECORD_FAILED` was -916, which `CODE_PILE_TOP_UNKNOWN` in `cell/pile_top.py` already holds on the tip | Renumbered to -919, the free code between -918 and -920. The test asserts the new block clears every other stop code, including #200's -921 |

## Hand-over

**Done:**
- `cell/recorder.py` writes one batch folder per batch on the real path: a `cell-batch-v1` manifest (open at the start, closed on a normal end, a stop and an exception), a `cell-pick-v1` record per pick keyed `<batch>-<seq>`, every colour and 16-bit depth frame with its `last_meta`, a restart state file with operator confirmation, and a timed log.
- `run_batch` is the real path's entry. It refuses a threshold mismatch, sets `expected_phones` from the operator's count, and reconciles phones in = brand pads (correct + wrong after the pad audit) + unknown + reject + operator items.
- `sort_pile` stops before the next pick when a record write fails (-919). An exception end records a stop code by cause (camera refusals -930 to -940, other -929).
- Frames are never replaced, including across a stop and resume; the wrist frames taken through `capture()` are recorded; depth is kept in the sensor's raw units with its scale.
- The field contract for the cell page (#188) is written down above, and `state.json` carries live counts and the last frame per camera.
- `real-v1.py` writes a first-contact record.
- The scenario and demo JSON carry model hashes.
- 28 new CPU tests; the full suite is green.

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
