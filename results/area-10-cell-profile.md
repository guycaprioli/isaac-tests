# Area 10: one cell profile for the real runner (issue #184)

Owner decision 2026-12-22 (PLAN.md "One cell profile for the real runner", project review Q9 option a;
docs/project-review-2026-12-21.md 7.12). Branch `issue-184-cell-profile`, cut from `fix/wrist-cam-tilt` at 020d61d.
CPU only. No code default, threshold or loop behaviour changed, so there is no FMEA row.

## What is built

| File | What it does |
|---|---|
| `profiles/cell-v1.toml` | The profile: tool stack, per-tool TCP offset and payload, ceiling and floors, controller reduced mode, force guard, 18 pads and the reject area, cameras (by reference, see below), models with sha256 and thresholds, speeds, batch. Each value has its source in a comment |
| `cell/cell_profile.py` | `load()`/`loads()` parse (tomllib) and validate against a schema; `unset_fields()`; `profile_hash()`; `manifest_record()`; `check_environment()`; `check_real_run()` (switches set, unset fields, model files missing or changed, all listed in one `RealRunRefused`). `python -m cell.cell_profile` prints the hash and the unset list |
| `cell/env_switches.py` | `SWITCHES`: every environment switch `cell/*.py` and `scenario-v1.py` read, with file and purpose; `scan()`, an AST scanner (literal keys, module constants such as `STACK_ENV`, `os.environ.get/[]/in`, `__import__("os").environ`, `os.getenv`; an unresolvable key is reported) |
| `tests/test_cell_profile.py` | 35 CPU tests |

The module is `cell/cell_profile.py`, not `cell/profile.py` as the issue brief said: `cell/profile.py` already holds
the arm's speed profiles (trapezoids, 20d941c).

Format rules:
- An unknown value is `{ unset = "who or what sets it" }`. `CellProfile.get()` raises on an unset field, so it can
  never be read as a value. `check_real_run` refuses while any is left.
- Where sources disagree, the field stays unset and the sources go under `candidates`. Candidates are data and are
  never read as a setting.
- The hash is the sha256 of the canonical JSON (sorted keys, no spaces) of the parsed TOML plus the sha256 of each
  referenced file, cut to 16 hex characters. That matches `SHA_PREFIX` in cell/recorder.py (PR #194). Comments,
  whitespace and key order do not change it; any value does, and so does any byte of the camera file.

## Cameras: the profile references PR #195's camera file (chosen) rather than a copy

PR #195 (`issue-135-realsense-frames`) adds `profiles/cell-profile-cameras-v1.json` (and a stand-in variant), read by
`cell/frames_real.py` `load_profile()`, with cameras by role and serial, stream modes and sensor settings. This profile
does not repeat any of it. `[cameras] file` names that file. The loader then:
- hashes its bytes into the profile hash;
- treats a missing file as the unset field `cameras.file` (so a real run is refused until #195 lands);
- treats a placeholder serial (all zeros: #195's `000000000001` to `...03`) as the unset field
  `cameras.<name>.serial`;
- raises a ProfileError when the file's roles (2 overhead, wrist, station), its overhead stream mode (D455,
  1280 x 800, crop 1280 x 720, 30 fps), the wrist and station models (D405) or the station's colour-only flag
  disagree with the decisions written in the profile.

Why: serials stay in one place, and #195's format and loader stay as they are. The decisions (Q6, Q20, 1.2 m) are
still checked against the file, and the batch manifest's one hash still covers the cameras. `frames_real.load_profile`
also accepts a dict with a `cameras_section` key, and this loader reads that shape too. So if the owner later wants a
single file, the JSON can move under a `cameras_section` table without changing either reader.

Checked against the real #195 file (copied from `origin/issue-135-realsense-frames` into a scratch root): it loads with
no error, 25 unset fields (the 22 below plus `cameras.cam1.serial`, `cameras.cam2.serial`, `cameras.station.serial`),
hash `e71bc6ae741d966c`. On this branch alone the camera file is missing: 23 unset fields, hash `838322a488de20d1`.

## Numbers

- Environment switches: **74** read: 16 in `cell/*.py`, 59 in `scenario-v1.py`, one (`STAND_PHYSICS`) in both; 0 unresolved. The review counted
  71. All 74 are in the registry, and a real run refuses every one of them.
- Profile fields: **59 set** leaves (the 19 `pads.layout` entries and the 5 keys of `cameras.overhead_stream` count one
  each). **22 unset** in the profile itself. **23** on this branch, counting the missing camera file. **25** with
  #195's camera file, counting its 3 placeholder serials.
- Tests: `tests/test_cell_profile.py` 35 passed. Full suite under `scripts/check.sh`: 1214 passed, 2 skipped (Isaac
  venv), 9 passed (Viam venv), CHECK OK.

What the tests cover:
- load and validation (10 malformed cases);
- the TCP equals the tool plus the stack (126.5 + 61.6 + 3 = 191.1 mm);
- the pads match `cell/geometry.py` `pad_layout()` to 0.1 mm and 0.01 deg, and the ceiling matches
  `cell.arm.DEFAULT_CEILING_Z_M`;
- the classifier is left unset with both candidates recorded;
- unset fields refuse a real run, and so do placeholder serials and a changed or missing model file. A profile with
  every field filled in passes;
- the hash is stable, ignores comments, blank lines and key order, changes with any value or a camera-file byte;
- `manifest_record` has the recorder's keys;
- the environment refusal names the switches, also for an empty value, and leaves unrelated variables alone;
- the registry matches the code in both directions (a new unlisted switch fails, and so does a listed switch that is
  no longer read); the scanner finds every form and catches a new switch.

Sources used for set values: PLAN.md rows of 2026-12-22 ("Tool stack order", "No unguarded descents", "F/T reading on
the real arm", "Software z floor per region", "D455 stream mode", "Station camera", "Cell host during a pilot shift",
"Batch definition", "Grip confirmation") and 2026-12-21 ("Overhead layout": 1.2 m, ceiling 1.12 m); docs/cell-decisions.md
14 (vacuum gripper, one DP-30 in the centre port); results/area-3-tool-stack.md (61.6, 3, 126.5, 191.1 mm); ICD v2
ARM-15/16/18 and FT-11; docs/arm-day.md section D (reduced mode ±1050 mm, z -50 to 1150 mm, 200 mm/s, 60 deg/s);
`cell/geometry.py` (pads, reject area, station); detector sha256 measured on agent1 2026-12-22 (`runs/` is not in git).

## Unset fields, and who or what sets each

| Field | Set by |
|---|---|
| `tool.ft_sensor_height_m_caliper` | bench day: caliper on the delivered F/T sensor (#168, FT-11). The vendor-STEP 61.6 mm is recorded beside it |
| `tool.tools.vacuum5.tcp_touch_off_mm` | bench day: TCP touch-off on the assembled stack (FMEA P11b) |
| `tool.tools.vacuum5.payload_kg`, `payload_cog_mm` | arm day: controller load identification (ARM-16, #133). Published part masses are in the comment |
| `limits.floor_z_m.pile`, `.pads`, `.station`, `.reject` | bench day: measured surfaces and stack tops plus tool length (#118) |
| `limits.collision_sensitivity` | arm day section D |
| `force.ft_collision_threshold_n` | arm day: backstop threshold measured (#134) |
| `force.setdown_force_limit_n` | owner, once the F/T sensor is read (review 1.0, 7.3) |
| `pads.survey` | bench day: pads marked on the painted table and checked against the layout |
| `models.classifier.run_dir`, `sha256`, `calibration_sha256`, `threshold`, `station_threshold` | **owner** (see decisions below; #137) |
| `speeds.carry_acc_cap_mm_s2`, `approach_acc_mm_s2`, `joint_transit_acc_deg_s2`, `transit_tcp_acc_mm_s2` | bench B: the weakest passing DP-30 seal's surviving acceleration (#13; PLAN "Grip confirmation") |
| `speeds.transit_tcp_mm_s` | **owner** (see decisions below) |
| `cameras.file` | PR #195 merging (#135) |
| `cameras.cam1.serial`, `cam2.serial`, `station.serial` (in #195's file) | the delivered cameras' serials, before bench day |

## Open owner decisions found

1. **Brand classifier and its threshold.** The code disagrees:
   - `cell/brand.py:33` (DEFAULT_WEIGHTS) and `cell/sorting.py:124` (`SortSettings.station_threshold = 0.826`) are
     classify-v1;
   - `scenario-v1.py:60` defaults to classify-v2, and its own calibration gives threshold 0.95. scenario-v1.py also
     passes that threshold as the station threshold;
   - docs/cell-decisions.md 23 recommends holding 0.826 (open, Phase 2 Q27).

   Both candidates are recorded in the profile with their sha256 (classify-v1 weights `6f33f043...`, classify-v2
   `e73bc40e...`). Choosing one fills five fields. This is the same question as #137 ("one brand-threshold source").
2. **Transit TCP speed.** `SortSettings.fast` is 250 mm/s. The arm-day reduced mode caps the TCP at 200 mm/s
   (docs/arm-day.md D, ICD ARM-18), so in reduced mode the controller would clip the loop's commanded speed. Choose
   200, or say when reduced mode ends.
3. **Default stack** (already decided, recorded here for #189): the profile says `stand`, while `DEFAULT_STACK =
   "legacy"` stays in code until the #168 flip (PLAN "Sim default tool"). The real runner must take the stack from the
   profile.

Not verified:
- The detector choice. `runs/phone-detector-v2` is the only detector the code names, so it is set, but no owner row
  names it for the pilot; bench day scores it on real frames (#186).
- The pad positions on the real table.
- Any measured value from a bench or arm day: none exists yet.

## Hand-over

Done:
- `profiles/cell-v1.toml` holds every decided and measured cell setting with its source.
- `cell/cell_profile.py` validates it, hashes it (16 hex, recorder-compatible) and refuses a real run on any of the
  74 registered environment switches, on any of the unset fields, or on a model file that is missing or changed.
- `cell/env_switches.py` plus its test keep the switch list complete.
- 35 tests; `scripts/check.sh` green.

Not done:
- the 22 unset fields (bench day, arm day, bench B, owner decisions 1 and 2, PR #195);
- any wiring into the recorder or a runner.

Where the next step starts:
- **#189 (real-cell runner):** start with `prof = cell_profile.load(path); cell_profile.check_real_run(prof)` before
  anything opens or moves. Read every setting with `prof.get("dotted.path")`. Pass `prof.cameras_file` to
  `frames_real.load_profile`. Write the controller's TCP offset and payload from `prof.active_tool`, and have the
  read-back (#107) compare against the same values.
- **#194 (recorder):** in `Recorder.open`, replace `settings_record(settings)` with
  `cell_profile.manifest_record(prof)` (same `source`/`hash`/`settings` keys plus `format`, `files`, `unset`), and use
  `prof.hash` as each session's `profile_hash`.
- **Start-of-shift checks:** write `prof.hash` next to the model hashes.
- **When #195 merges:** `cameras.file` resolves and its three placeholder serials become the remaining camera unset
  fields. No format change is needed.
- **When a new switch is added to `cell/*.py` or `scenario-v1.py`:** add it to `SWITCHES` in the same commit, or the
  registry test fails.
