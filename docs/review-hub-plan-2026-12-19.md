# Review hub: expanding the Tailscale review page (plan, 2026-12-19)

The review page (`review/`, `http://100.70.199.49:8787/`, tailnet only) proved its worth on its first evening:
two observations from a phone became issues #53 and #54 with the pick's log block and a frame grab, one was
triaged as scenario-by-design, the other became a real work item (#55). This plan grows it into the place
where the owner reviews, decides and gets answers, while GitHub stays the record and the queue.

## Principles
- Reachable from the phone on the tailnet, nothing else; one process, stdlib server, no build step.
- Every input lands in GitHub (issue, comment, label); the page never holds state that only it knows.
- Every row links to its evidence: recording, pick, log block, results row, commit.
- Panels are independent: each reads files or `gh` and fails alone.

## Panels, in the order they pay back

| # | Panel | What it does | Reads | Writes | Depends on |
|---|---|---|---|---|---|
| 1 | Close the loop | On each recording and pick, show the issues filed from it, their state, labels and the triage reply (latest comment); a "my open feedback" list | `gh issue list/view`, cached 60 s | nothing | review page (done) |
| 2 | Flags on picks | Auditor flags (`logs/<run>.audit.json`) and VLM notes (`logs/<run>.vlm.json`) as markers on the pick list and timeline; a run with flags sorts first | sidecars | nothing | #52, #56 |
| 3 | Decision queue | The `needs-owner` issues with one-tap answers (buttons post a comment and remove the label), so "ask me questions" works from the phone | `gh` | issue comments and labels | nothing |
| 4 | Live status | What the local card and the cloud VM are running now: lock owner, queue, last RESULT line, ETA; cloud cost at $0.51/h since start; CI state of main | lock dirs, VM over ssh (cached), `gh run list` | nothing | nothing |
| 5 | Rows and trends | The scenario table with filters (scenario, seed, tag, commit) and a per-scenario trend across commits; each row links to its log and recording | `results/area-11-edge-cases.md`, `results/scenarios/*.json` | nothing | nothing |
| 6 | Compare two runs | Two recordings side by side with synced playback (pre-scan on/off, before/after a fix), and the diff of their rows | demo/, results | nothing | panel 5 |
| 7 | Annotate a frame | Draw a box on a paused frame and tag it (this phone should have been picked first, this is a stack top, this is wrong); saved as a labelled frame and filed with the feedback issue | frame grabs | `figures/review/`, issue | panel 1 |
| 8 | Bench and hardware forms | Bench-day entry forms that write results rows (D435 noise fit numbers, cup seal angle), the camera-day checklist with live frames from the boom cameras | real camera capture scripts | results rows, commits | bench day (next week) |

## Phasing
- Week 1 (before the bench day): panels 1 to 4. They close the feedback loop, bring the auditor and VLM output to the phone, and let the owner answer questions without opening GitHub.
- Week 2 (bench week): panel 8's forms for bench A, then 5.
- After the frame: 6 and 7, and the hardware-day checklist in 8.

## Hardening along the way
- Stay tailnet only; move to Tailscale Serve (HTTPS, tailnet identity) once a second person joins.
- A read-only mode flag for showing the page on a screen in the shop.
- Tests: each panel has a unit test on a fixture directory; the server has a smoke test over a socket on 127.0.0.1.
- The service runs under systemd --user with lingering enabled (owner runs `loginctl enable-linger guy` once).

## What this is not
- Not a replacement for the GitHub board or the results files.
- Not a control surface for the arm: no button on this page moves hardware. Stops stay physical and in the controller.
