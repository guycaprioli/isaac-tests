# Area 10: review page on the tailnet and the console's recordings list (2026-12-19)

Branch `fix/wrist-cam-tilt` directly (two commits). Code: `review/review-server-v1.py`,
`review/run.sh`, `review/isaac-review.service`, `review/README.md`; `demo-play-v1.py`
(Recordings panel). Figure: `figures/review-v1.png` (the recording page for high40 at pick 55).

## What it is

- URL `http://100.70.199.49:8787/` (agent1's `tailscale ip -4`; the server reads it at
  start and refuses to start without it). Plain HTTP, no login: reachable only from the
  owner's tailnet because the socket is bound to that address alone.
- Serves: the 12 recordings in `demo/` (one per `phone-sort-<name>.json`, newest first,
  with poster, scenario or pile and seed, date, picks OK of picks, skipped, phones per
  hour, highlight and log present), the 43 scenario logs with their `RESULT scenario:`
  line, and the three `| scenario | seed |` tables of `results/area-11-edge-cases.md`
  (21, 32 and 5 rows). A recording page plays the mp4 with HTTP range requests (seeking
  works; 206 responses checked on byte ranges, suffix ranges and a 416 past the end), one
  button per pick mark (67 for high40) that seeks the video and shows the pick's
  `RESULT try N:` .. `RESULT pick N:` block from `logs/demo-record-<name>.log` (14 lines
  for high40 pick 55), and a feedback box.
- Feedback: one line in `review/feedback.jsonl` (local record, not committed), a frame grab
  at the paused time with ffmpeg into `figures/review/` (not committed), one GitHub issue
  labelled `owner-feedback` plus a guessed area label (`area-11` for the edge-case
  scenarios and piles, `area-4` for drop recordings), with the observation, severity,
  video time, scenario and seed, the RESULT block and links to the clip, the log and the
  review page; the issue number and link come back on the page. The page starts nothing
  and calls no agent (owner's decision of 2026-12-19 evening: triage happens on the issue).
- Does not: authenticate, use HTTPS, write to the repository beyond `review/feedback.jsonl`
  and `figures/review/`, accept uploads, or touch any run, lock, camera or arm. Only
  `demo/`, `figures/` and `logs/` are served (`..`, other folders and `review/` itself are
  refused; checked with seven paths).

## Round trip

`submit_feedback` called on high40 pick 55 at 05:04 (the frame of the pick mark): jsonl
line written, `figures/review/high40-pick55-05m04s-20261219-200012.jpg` (130 KB, the
"pick 55: placed on the google pad" frame), issue guycaprioli/isaac-tests#50 with labels
`owner-feedback` (label created) and `area-11`, closed as a test with a comment.

## Not done

- The service is **not running**: auto mode in the building session refused both
  `review/run.sh` (`systemctl --user enable --now isaac-review.service`) and a plain
  background start of the server, so the owner starts it: `review/run.sh` from the repo
  root (no sudo). The HTTP layer was therefore tested on a fake request object, not with
  curl over the Tailscale address; `figures/review-v1.png` is the recording page rendered
  from the same code to a static file and screenshotted with headless Chrome, with the
  poster in place of the video.
- Lingering is off (`loginctl show-user guy` says `Linger=no`), so the unit stops when the
  desktop session ends; `loginctl enable-linger guy` needs the owner's password.
- The area label is a guess from the name; the triage reply relabels.

## Console (demo-play-v1.py)

The owner reported no list of recordings to choose from. Cause: the "Clips" panel is
packed last in the right column after five panels that already take the column's height,
so it was squeezed to nothing (at scale 1 the runs, locks, machine, numbers and cameras
panels alone exceed 900 px). Fix: a Recordings panel at the top of the column, one row per
`demo/phone-sort-<name>.json` (12 today; the ten newest shown, the rest in the clips list),
with date, picks OK of picks, skipped, phones per hour and HL for a highlight clip; the
playing one is lit; a click loads that recording (appended to the playlist when clips were
given on the command line). `--check` prints the list; a 6 s window run showed 141 frames,
0 errors.

## Hand-over

Done: the review page and its feedback writer, tested end to end except the socket; the
console's recordings list. Numbers above. Not done: the service start (owner: `review/run.sh`),
lingering, a curl check over the tailnet and a browser check from a phone. Next step starts
with the owner running `review/run.sh` and opening `http://100.70.199.49:8787/` on a phone;
the first real feedback issue shows whether the body reads well on GitHub mobile.

## Review hub panels 1, 3 and 4 (2026-12-19 evening, issues #58, #60, #61)

Commits 1160a0b and 96e0877 (#58), ae2d9fb (#60), c71cf89 (#61) on `fix/wrist-cam-tilt`, each pushed with
`main`; plan `docs/review-hub-plan-2026-12-19.md`. Service restarted at 20:56 (`systemctl --user restart
isaac-review.service`), all pages fetched from the Tailscale address afterwards.

- Shared piece: `Cached`, a value refreshed in a background thread at most every 60 s; `get()` returns the
  last value at once, so a page renders with stale or empty data and a note ("gh data 18 s old", the last
  error) when gh or ssh is slow or offline. A refresh that fails keeps the old value. Caches warm at start.
- Close the loop (#58): `gh issue list` for `owner-feedback` and `run-audit` (one call per label,
  `GH_NO_UPDATE_NOTIFIER=1`). A recording matches an issue by `feedback: <name>` in the title, the name
  in backticks, or the name or its scenario as a word (bare words only when they hold a digit or an
  underscore, so `full` never matches the English word). Picks come from `pick N` in title or body. On the
  recording page: a card per issue with state, labels, the latest comment (300 chars) and a link; pick
  buttons carry the count of issues on that pick; the chosen pick lists its issues under the RESULT block.
  Index: "My open feedback". Live: scn-drop_30 shows #57, #54, #53 (3 of 4 hub issues), high40 shows #50.
- Decision queue (#60): `/decisions` lists the open `needs-owner` issues (5 today: #2, #12, #13, #39, #51),
  options from the `- ` lines under an Options or Choices heading as buttons (none of today's issues has
  one, so all show the text box). `POST /decide` comments through `gh issue comment --body-file -`, removes
  the label with `gh issue edit`, records `review/decisions.jsonl`, redirects to a result page with the
  comment link, and forces both caches to refresh. Not exercised against GitHub: no decision was posted
  (that would answer a real owner question); the write path is covered by the test with gh faked.
- Live status (#61): `/status` and the top of the index. Local (read per request): the three locks with
  holder, since and pid, queue tickets with owner and age; newest `logs/*.log` and its last RESULT line.
  VM (38.128.232.153, one ssh per 60 s, BatchMode, 5 s connect, 25 s cap): GPU lock holder and queue,
  newest log and its last RESULT line, `nvidia-smi` utilisation and memory, uptime. Cost: hours since
  2026-12-19 18:05 UTC at $0.5067/h (constants `VM_START`, `VM_RATE`). CI of `main` from `gh run list`.
  Live at 20:58: local lock `issue-4-gpu-leak` with 4 tickets queued; VM `scenario-high40@prescan@hs-canada-1-103`
  with 1 queued, GPU 38 %, 8.9 of 49 GB; cost $1.46 at 2.9 h; CI success. The first VM fetch after the
  restart reported "unreachable" and the next succeeded; cause not chased (one transient in two fetches).

| page (from 100.70.199.49) | status | size | time |
|---|---|---|---|
| `/` | 200 | 53.9 kB | 31 ms |
| `/rec/scn-drop_30` | 200 | 33.8 kB | 5 ms |
| `/decisions` | 200 | 10.7 kB | 1 ms |
| `/status` | 200 | 5.1 kB | 3 ms |
| `/feedback`, `/scenario/scenario-dim-100.log` | 200 | 4.5 / 9.7 kB | 1 ms |
| `/files/demo/phone-sort-scn-drop_30.mp4` with `Range: bytes=1000-1999` | 206, 1000 B | | |
| `/files/../CLAUDE.md`, `/files/review/feedback.jsonl` | 404 | | |
| `http://127.0.0.1:8787/` | connection refused (bound to the Tailscale address only, `ss -ltnp`) | | |

### Status rows with queued and planned columns (#61 follow-up, 22:31 UTC)

Owner feedback: the cloud card read idle a minute before a seven-hour queue started, because the panel
showed only the lock holder. Commit 2064f09: each resource row (agent1 GPU, cloud VM) now has three
columns. Running: the lock holder as before. Queued: the `.queue` tickets with owner names in ticket order
and age; on the VM also the tmux session names (`tmux ls -F '#S'` added to the one cached ssh). Planned
next: the non-done entries of `cloud/hs-lane/state/plan.json` (kept by the cloud operator session; fields
set, runs, status, started_utc, expected_end_utc, note) with status, run count and expected end; "no plan"
when the file is absent, and the read fails alone. Below the table: "next free: cloud VM at about <time>",
the latest `expected_end_utc` among the non-done entries. Live after the restart (22:31 UTC, from
100.70.199.49, `/status` 200 6.5 kB 1.4 ms, `/` 200 67.1 kB 16 ms): agent1 running `scenario-two_piles-100`,
3 queued (`scenario-stuck_pair-100` 48 min, `issue-52-audit-tight_stack-guard` 37 min,
`area-3-prescan-adaptive-heap_covered-100-triggered` 8 s); VM running `scenario-backs_up@hs-canada-1-101`,
1 queued, tmux `lane-20261219-222603`, `lane-20261219-222607`; plan: running issue #36 rerun (30 runs, ends
about 02:30), queued #3 force-guard A/B (12, 05:30), queued #22 drop recovery (6, 07:15); next free: cloud
VM at about 2026-12-20 07:15 UTC (8.7 h). Side fix in the same pass: `parse_owner` accepts the shell lock
scripts' owner line `<owner> <time>` without a pid (the local gpu lock had one; the since column was empty).
Three fixture tests added (tmux section, plan reader and next-free with done/bad entries and an absent file,
the three-column panel with and without the plan file); 19 pass.

### Stale remote data after an idle stretch (2026-12-20 01:50 UTC)

Report: at 01:50 the footer read "ssh data 3.2 h old; CI data 3.2 h old" and the cloud row still showed
the 22:38 run. Cause from `journalctl --user -u isaac-review.service`: no request between 22:39:59 and
01:51:31; the caches refreshed only when a page asked (`Cached.get()` started the thread), so the first
page after three idle hours showed the old data while the refresh ran behind it. The process had one
thread (`ps -o nlwp`) and no stuck refresh; a second load 40 s later was fresh. Commit e23cab0:
`Cached.start_periodic()` runs one daemon ticker per hub cache (every 60 s, first fetch at start-up),
`_refresh` releases its busy flag in a `finally` and logs a failure to the journal, a refresh running
longer than 5 min is given up on so a hung ssh cannot block later ones, and the footer ages turn red
past 5 min (`age_html`). After the restart at 01:53: `/status` 200 in 3 ms, five threads (main plus
four tickers), cloud row `scenario-drop_30@drop10_n40@hs-canada-1-100` running with the
`tight_stack@ft_guard` and `tight_stack@ft_old` tickets queued and four lane tmux sessions; 75 s later
with no request in between the footer read ssh data 42 s old (the ticker had fired once since the restart). Four tests added (a failing fetch does not
stop later refreshes and is logged, a failure keeps the old value, a stuck refresh is re-armed, the red
age); 23 pass.

### Site menu (owner feedback "There should be a site menu", 2026-12-20 02:00 UTC)

Commits 38321ad and 3c95391: every page now opens with the same bar, Recordings, Status, Decisions with
the open `needs-owner` count as a badge (from the cache, no badge until loaded), Feedback log, then
Scenarios and Compare greyed out and marked "planned". The current page is underlined and carries
`aria-current`; plain HTML and CSS (flex-wrap), no JavaScript. The per-page back links stay; only the
index drops its own "All recordings" row. Verified from 100.70.199.49 after the restart: `/`,
`/rec/scn-drop_30`, `/scenario/scenario-dim-100.log`, `/status`, `/decisions`, `/feedback` all 200 with the
bar, the right item marked and badge 5 (7 on 2026-12-21). Headless Chrome at 390 px wide:
`figures/review-nav-phone-v1.png` (the bar wraps onto three lines, the table scrolls sideways); at 1200 px
it is one row. Fixture test on the bar and on the status, decisions and feedback pages; 24 pass; CI green.
The stale-cache fix (e23cab0) held: on 2026-12-20 02:00 the cloud row showed the force-guard run queue
(`tight_stack@ft_guard`, `tight_stack@ft_old` tickets) and on 2026-12-21 05:51 the set D run
(`high40@old@t1b63eb5-3300`, `topness` queued, plan "running set D … ends about 07:45 UTC"), ssh data
20 s old with no request for hours before.

### Recordings baseline, page side (issue #90, 2026-12-21 06:20 UTC)

Commit c58c4d7. (1) `demo-record-v1.py` writes `commit` (`git rev-parse --short HEAD` when the run starts),
`layout` (`reject-18pads-cap8`, from `pad_layout()` minus the reject area and `SortSettings.max_stack`) and a
`commit_note` into the recording JSON; not exercised in a run (nothing re-recorded, the re-record is the
owner's after #21), the expression was checked in the CPU venv. (2) The index lists Current recordings (JSON
names a commit, `git merge-base --is-ancestor aa6f962 <commit>` says it is at or after the reject-area
layout, and no newer current recording of the same scene exists) and, folded under a disclosure, Archived
recordings with the reason: no commit, older or unknown tree, or superseded. Both newest first; git is asked
once per commit and remembered. Cards say "made on tree <commit or unknown>"; picks, feedback and issues are
untouched. (3) The recording page shows "made on tree <commit> · layout <name>" with the commit linked to
GitHub, plus the archived reason. Live from 100.70.199.49 after the restart: `/` 200, "25 recordings in
demo/ (6 current, 19 archived)": the six base2-* on 62a1eda are current, the six base-* (290c4cd..e06d5a7)
are superseded by them, the 13 recordings of 2026-12-18/19 have no commit; `/rec/base-high40` shows tree
290c4cd, current layout, archived as superseded; `/rec/high40` shows tree unknown. Three fixture tests
(classification with a fake tree oracle, `tree_state` on a scratch git repository including an unknown sha,
the index sections and tree line on a temp demo/); 27 pass.

Tests: `tests/test_review_server.py`, 16 on fixtures (blocks, ranges, path safety, matching, the cache,
options, the decision writer with gh faked, locks and queue tickets, newest log, the VM report parser,
the status panel with ssh and gh faked); CI green on each push. Not done: panel 2 of the plan (flags on
picks, #52 and #56, another agent); a Tailscale Serve HTTPS front; lingering (still off).


## Live cell page (issue #188, 2026-12-22)

`/cell` and a Cell row on `/status`, both in `review/review-server-v1.py`; owner approved it read-only on 2026-12-22 as
the replacement for Viam's remote view (with the frames module #135 and the recorder #140). The page opens no camera,
takes no lock and starts no run or agent: it shows what the runner and recorder have already written under
`data/real/<date>/<batch>/`. A `Cached("cell", scan_cell, ttl=5)` ticker (local files only, so faster than the 60 s hub
caches) rescans the newest day; JSON files are memoised by path, mtime and size, so a rescan reads only what changed.
The page reloads every 10 s and shows its own data age (red past 30 s).

What it shows: batch id, state (running, finished, stopped, or unfinished when the manifest is still open and nothing has
been written for 10 min), folder, start time, tree commit (and dirty flag), cell profile hash; phones in (red if the
manifest has no operator count); the counts so far; the reconciliation difference (red and "does not reconcile" when
non-zero on a closed batch, neutral while it runs, "incomplete" when the run ended by an exception); the last pick (id,
outcome, brand, pad, cycle s, age); the stop reason and code; the operator items as a list; the latest saved colour frame
per camera (thumbnail linking to the full PNG, capture time from `last_meta.capture_time_ns`, age, red past 10 s while
the batch runs, "no frame saved yet" in red for a camera with none); and the day's batches against the interim finish
line (224 of 240 a day, no batch under 34 of 40). `/status` has one line: batch, state, count, difference, stop, last
pick age, camera count and newest frame age, with "n stale or missing" in red.

Counts. The recorder cannot tell correct from wrong (only the operator's end-of-batch pad audit can), so the page does
not either. While a batch runs it counts from the pick records by the rules of `cell.recorder.reconcile_records`: phones
on brand pads, unknown, rejected phones (a refused unit counts at least two), operator items that are phones, and picks
that ended otherwise ("not placed"). At the end it shows the manifest's own `reconciliation`: with the audit, correct and
wrong; without it, "on brand pads N (correct / wrong come from the operator's pad audit)", and the day table says "correct
not audited". A closed, unaudited batch is red against 34 of 40 only when even every brand-pad phone would fall short;
otherwise it has no verdict. The day line sums audited batches and says how many finished batches wait for the audit.

Serving: `/files/data/real/**.png` only, by the same guard as demo/, figures/ and logs/ (normalised path, no `..`, the
real path must stay under `data/real`, so a symlink out is refused; JSON, manifests and sidecars are not served). The
tailscale-only binding is untouched. `/status` never mentioned viam-server in this tree (the controller entry is the
lock name only); a test asserts neither `/status` nor `/cell` contains "viam".

Record format (rework of 2026-12-22, after the real-path review found the first version read a hand-written format that
`cell/recorder.py` does not write; on a recorder batch it showed no commit, no profile hash, every camera as "no frame
saved yet", one merged "(no serial in last_meta)" card and "?" for every count until the end). The branch is now rebased
onto `issue-140-recorder` (PR #194) and reads exactly the recorder's formats, with no alternative spellings:
- `manifest.json` (`cell-batch-v1`): `status` open/closed, `tree.commit`, `tree.dirty`, `profile.hash`, `input_count`,
  `start`, `end`, `end_kind`, `stop_reason`, `stop_code`, `operator_items[{text, kind, at}]`, `cameras{name: {serial}}`,
  `sessions[-1].start`, `reconciliation{in, correct, wrong, on_brand_pads, unknown, reject, operator_items, difference,
  audited, complete, line}` (null while open);
- `state.json` (`cell-batch-state-v1`): `last_stop{reason, code, at}` (the stop of a batch that is still open; a resumed
  batch's earlier stop is ignored unless it is newer than the session's start), `updated`;
- `picks/<batch>-<seq>.json` (`cell-pick-v1`): `id`, `seq`, `outcome`, `target.pad`, `time.end`, `time.cycle_s`,
  `result.{zone, brand, rejected, phones}`, `detection`;
- `frames/<pick>/*.json` (`cell-frame-v1`, one per saved frame, written after its PNG): `camera`, `saved`, `look`,
  `meta.{serial, capture_time_ns, frame_number}`; the colour file is the sidecar's name with `.png`. The latest frame
  of each camera comes from these sidecars, not from the pick records, because the freshest look (the one that chooses
  the next phone) is under the next, unused sequence number until its pick is recorded. Cards are keyed by camera name,
  with the serial from the frame's meta or the manifest.
A manifest whose `format` is not `cell-batch-v1` is flagged in red on the page; a missing field is shown as missing, red
where the recorder always writes it; a bad file is skipped; markup is escaped.

Tests, and what keeps the page and the recorder together. The batches in `tests/test_review_server.py` are no longer a
committed hand-written fixture (deleted): `tests/fixtures/make_cell_batches.py` drives `cell.recorder.Recorder` and
`RecordedFrames` with a fake frame source and `cell.sorting.PickResult`s, under a replaced recorder clock, and writes a
day: `-01` finished and reconciled (35 correct of 40 after the audit), `-02` stopped by the overflow stop (-915), off by
9, one operator item, 26 of 40, `-03` running with 14 picks, one overhead camera 20 s behind, no frame from the station
camera and a look for the next pick with no pick record, plus a batch on the day before (ignored). The page's constants
for the four formats are compared with the recorder's. `test_cell_page_contract_follows_the_recorder` looks up every
field the page reads in a batch the recorder wrote, at the path the page uses, and requires the page's own parse to
find a value for each: I checked it by renaming `tree.commit` and `capture_time_ns` and the frame sidecar's `camera` in
the recorder, and it failed each time. Other tests: a running batch (commit, profile hash, live counts, last pick,
frames), frames per camera including the unrecorded look, a stopped batch and an open batch's stop from `state.json`,
the reconciliation colour (red only at the end), the finish line with and without the audit, a stale frame (red only
while the batch runs), traversal refused (`..`, `%2e%2e`, symlink out, non-PNG, other `data/` folders), garbage input,
the unfinished state and the data-age colour, the wiring (nav item, 10 s refresh, Cell row, no "viam"). 41 tests pass in
that file. Live check on a spare loopback port (8799, not the service) against a day written by the recorder and
shifted to the wall clock (`make_cell_batches.py --out DIR --t0 ISO`; the frames replaced by real PNGs of `figures/`):
`/cell` 200, the `/status` Cell row, a frame PNG 200 `image/png`, the manifest 404, `/files/data/real/../../etc/passwd`
404. Static render: `figures/review-cell-v1.png` (headless Chrome at 1100 px: the running batch with commit and profile
hash, three camera cards in red past 10 s, no frame for the station camera, the day table with `-02` red under 34 of 40
and off by 9).

After #194's review fixes (merged 2026-12-22, squash 297b719) the recorder writes `running` and `last_frames` into
`state.json` after every pick (the contract in results/area-10-recorder.md). While a batch is open the page now takes
its counts (on brand pads, unknown, reject, operator items) and the difference from `state.running`, and falls back to
its own tally of the pick records when the block is absent. That closes the gap that the manifest only gets the operator
items at the batch end: a count is shown live ("1 so far"); their text still appears only after the close, because
`state.json` carries a count, not the list. Two tests added: an operator item entered while a batch is open is counted
and the difference drops by one, and the page's own tally from the pick records equals `state.running` and its newest
frame per camera equals `state.last_frames` (serial and capture time) on a recorder-written batch, so the two sets of
rules cannot drift. 41 tests pass in `tests/test_review_server.py`; the contract test needed no change for the review
fixes (the field names the page reads were not moved).

Hand-over. Done: `/cell` and the Cell row reading the recorder's real format, tested on batches the recorder wrote, with a
test that fails when a field the page reads is renamed; PNG serving from `data/real` guarded; rebased onto the merged
#194 and #195 (base `fix/wrist-cam-tilt`). Not done: a restart of `isaac-review` (the owner's: the running service does
not have `/cell` until it is restarted); the operator items' text while a batch runs (needs the list in `state.json`,
a small change in `cell/recorder.py` for #140); a check on a first real bench batch (layout, the 10 s frame and 600 s
unfinished thresholds); thumbnails are the full PNGs scaled by the browser (no PIL in the server; fine for 1280x720).
The next step starts in `load_batch` (live counts) and `latest_frames` (could read `state.last_frames` instead of
scanning sidecars if the scan ever costs).
