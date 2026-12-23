# Review page: the sorting recordings on the tailnet

A small web page served from agent1 so the owner can watch the Isaac Sim sorting
recordings from a phone or laptop on the Tailscale network and leave feedback
that lands in the GitHub work queue.

- URL: `http://<tailscale-ip>:8787/` where `<tailscale-ip>` is agent1's address
  from `tailscale ip -4` (100.70.199.49 on 2026-12-19). Plain HTTP, **no login**:
  the only protection is that the server binds to the Tailscale address and
  nothing else, so only devices on the owner's tailnet reach it. It refuses to
  start when there is no Tailscale address.
- Start: `review/run.sh` (installs `review/isaac-review.service` as a
  `systemd --user` unit and runs `systemctl --user enable --now`; falls back to
  `nohup` where `systemctl --user` is unavailable). `review/run.sh stop`,
  `status`, `restart`, `foreground`. Logs: `journalctl --user -u isaac-review`
  (or `review/server.log` in the nohup case).
- Lingering: user units stop when the owner logs out of the desktop unless
  `loginctl enable-linger guy` has been run once (needs the owner's password;
  it was off on 2026-12-19, so the page lives as long as the desktop session).
- Interpreter: `/usr/bin/python3`, stdlib only (no venv needed). Also needs
  `tailscale`, `ffmpeg` (frame grabs) and `~/.local/bin/gh` (issues).

## What it shows

- `/`: every recording in `demo/` (one per `demo/phone-sort-<name>.json`,
  highlight JSONs folded into their recording, newest first) with poster,
  scenario or pile name and seed, date, picks OK of picks, skipped, phones per
  hour, whether a highlight clip and a log exist; the scenario runs in
  `logs/scenario-*.log` with their `RESULT scenario:` line; and the scenario
  tables of `results/area-11-edge-cases.md`.
- `/rec/<name>`: the mp4 (HTML5 video with range requests, so seeking works;
  a link switches to the highlight clip) and a button per pick from the JSON's
  `marks` (frame at `video_fps`). Clicking "pick 20" seeks there, pauses, and
  shows that pick's `RESULT try 20:` .. `RESULT pick 20:` block from
  `logs/demo-record-<name>.log` (green border: OK, amber: skipped or failed).
  `?t=<s>&pick=<n>` in the URL opens at that time and pick.
- The recordings list has a Current section (recordings whose JSON names a tree commit at or
  after `aa6f962`, the reject-area layout, newest per scene) and an Archived section folded
  under a disclosure (no commit, an older or unknown commit, or superseded by a newer recording
  of the same scene). Archived entries keep their picks, feedback and issues and say "made on
  tree <commit or unknown>" with the reason; the recording page shows the tree commit, linked
  to GitHub, and the layout profile. `demo-record-v1.py` writes `commit`, `layout` and
  `commit_note` into the recording JSON since issue #90; git is asked once per commit.
- Every page starts with the same menu bar: Recordings, Status, Decisions (open count as a
  badge), Feedback log, and the planned panels Scenarios and Compare greyed out; the current
  page is underlined. Plain HTML and CSS, wraps on a phone width.
- `/scenario/<log>`: the RESULT lines of one scenario run, with a feedback box.
- `/feedback`: the local feedback log.
- `/cell` (issue #188): a read-only live view of the newest recorder batch under `data/real/<date>/<batch>/`, read in
  the recorder's own formats (`cell-batch-v1` manifest, `cell-batch-state-v1`, `cell-pick-v1`, `cell-frame-v1`; see
  `cell/recorder.py`): batch, tree commit, cell profile hash, phones in, the counts so far (the recorder's `state.json` `running` block while the batch is open: on brand pads, unknown,
  reject, operator items; correct and wrong once the operator's pad audit is in), the reconciliation difference (red
  when non-zero at the batch end), the last pick, the stop reason and code, operator items, the latest colour frame per
  camera (thumbnail linking to the full PNG, red past 10 s while the batch runs), the page's own data age, and the
  day's batches against the interim finish line. It opens no camera, takes no lock and starts nothing. The folder is
  rescanned every 5 s (local files only); the page reloads itself every 10 s. The frame PNGs are served from
  `/files/data/real/...` (PNG only, same traversal guard as the other folders). `/status` has a one-line Cell row with
  the same facts. The tests write their batches with the recorder (`tests/fixtures/make_cell_batches.py`).
- `/status` (also at the top of the index): live status, one row per resource with three
  columns: running (the lock holder), queued (the `.queue` tickets with their owner names in
  order; on the VM also its tmux session names) and planned next (the non-done entries of
  `cloud/hs-lane/state/plan.json`, kept by the cloud operator session, each with its expected
  end; the column says "no plan" when the file is absent). Local: `~/.cell-locks` and the
  newest `logs/*.log` with its last RESULT line, read on every request. Cloud VM
  (38.128.232.153): the same over one ssh per 60 s (`~/.ssh/id_ed25519_do`, BatchMode, 5 s
  connect timeout, 25 s cap), cached; the page shows "unreachable" and the last good data
  instead of waiting. The gh and ssh caches refresh every 60 s in their own threads whether
  or not anyone loads a page (before 2026-12-20 a request started the refresh, so the first
  page after an idle stretch showed hours-old data); a failed refresh keeps the old value and
  logs one line to the journal, and the footer shows a data age over 5 min in red. Below the table: "next free: cloud VM at about <time>", the latest
  `expected_end_utc` in the plan. Also the VM's cost since its start (constants `VM_START`,
  `VM_RATE` in the server) and the CI state of `main` from `gh run list`, cached 60 s.
- `/decisions` (count at the top of the index): the open `needs-owner` issues. The `- `
  lines under an `Options` or `Choices` heading in the issue body become buttons; a text
  box takes anything else. A tap posts `Owner decision (review page, <time>): <answer>`
  as a comment through `gh issue comment`, removes the `needs-owner` label, records the
  result in `review/decisions.jsonl` (not committed) and shows the comment link.
- Issues on each recording page: the `owner-feedback` and `run-audit` issues filed from
  that recording (matched by `feedback: <name>` in the title, the name in backticks, or the
  name or scenario as a word), with state, labels, the latest comment (300 chars) and a
  link; pick buttons carry the count of issues on that pick, and the chosen pick lists
  them. "My open feedback" on the index lists the open ones. Read with `gh issue list`
  (`GH_NO_UPDATE_NOTIFIER=1`), cached 60 s and refreshed in the background, so a slow or
  offline gh never delays a page: the panel shows the data's age and the last error.
- `/files/demo/...`, `/files/figures/...`, `/files/logs/...`: those three
  folders read-only, nothing else (paths are resolved and checked).

## Feedback

The box on each recording page (and the pick chosen in it) takes an
observation and a severity (note / problem / idea). Submitting:

1. appends one line to `review/feedback.jsonl` (time, recording, pick, video
   time, severity, text, issue URL, frame path, errors); this file is the local
   record and is not committed;
2. grabs one frame at the paused video time with `ffmpeg -ss <t> -i <mp4>
   -frames:v 1` into `figures/review/<name>-pick<n>-<mm>m<ss>s-<stamp>.jpg`
   (not committed; linked from the issue by path and by review URL);
3. opens a GitHub issue in `guycaprioli/isaac-tests` with
   `~/.local/bin/gh issue create`, labelled `owner-feedback` (created with
   `gh label create --force` if missing) plus an area label guessed from the
   scenario or pile name (`area-11` for the edge-case scenarios and piles,
   `area-4` for drop recordings; the triage reply corrects it), title
   `feedback: <recording> pick <n>: <first 60 chars>`, body with the
   observation, video time, scenario and seed, the pick's RESULT block, the
   frame grab and links to the clip and the log;
4. shows the issue number and link on the page. If `gh` fails the jsonl line
   is still written and the error is shown.

The page starts nothing else and calls no agent: triage happens on the issue
(the coordinating session replies before any work starts). The server never
runs a shell; form fields go to `gh` and `ffmpeg` as argument lists, the text
is capped at 4000 characters, and only POST `/feedback` writes anything.

## Not provided

No authentication, no HTTPS, no write access to the repository beyond
`review/feedback.jsonl`, `review/decisions.jsonl` and `figures/review/`, no upload, no
control of any run, lock, camera or arm. Writes to GitHub: feedback issues, decision
comments and the `needs-owner` label removal, all through `gh` as argument lists.

Tests: `tests/test_review_server.py` (fixtures only: no socket, no gh, no ssh), run by
`scripts/check.sh` and CI.
