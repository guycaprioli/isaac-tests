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
