#!/usr/bin/env python3
"""Review page for the Isaac Sim sorting recordings, served on the Tailscale address only.

Lists the recordings in demo/ (one per demo/phone-sort-<name>.json, newest first) with poster,
scenario or pile name, date, picks OK of picks, skipped, phones per hour and whether a
highlight clip exists; the scenario runs in logs/scenario-*.log with their `RESULT scenario:`
line; and the scenario tables of results/area-11-edge-cases.md. A recording page plays the
mp4 (HTML5 video with range requests) with a pick list from the JSON's `marks`: clicking
"pick N" seeks the video and shows that pick's `RESULT try N:` .. `RESULT pick N:` block from
logs/demo-record-<name>.log. A feedback box on each recording (and each pick) appends a line
to review/feedback.jsonl and opens a GitHub issue in guycaprioli/isaac-tests labelled
owner-feedback (plus the area label guessed from the scenario name), with the observation,
the pick's RESULT block, a frame grab at the paused video time (figures/review/) and links to
the clip and the log. /cell is a read-only view of the newest recorder batch under data/real/ (issue #188): it
opens no camera, takes no lock and starts nothing. The page starts nothing else and calls no agent: triage happens on the
issue.

Binds only to the Tailscale IPv4 address (`tailscale ip -4`) on port 8787, plain HTTP, no
authentication beyond the tailnet. Serves demo/, figures/ and logs/ read-only, and the PNG frames under data/real/ (the /cell page); nothing else.
Stdlib only (python3). Never exposes a shell: the server takes form fields and passes them
to gh and ffmpeg as argument lists.

  review/review-server-v1.py [--port 8787]

Normally started by review/run.sh (systemd --user unit review/isaac-review.service).
"""
import argparse
import datetime as dt
import glob
import html
import json
import os
import secrets
import re
import shutil
import subprocess
import sys
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
PORT = 8787
GH_REPO = "guycaprioli/isaac-tests"
GH = os.path.expanduser("~/.local/bin/gh") if os.path.exists(os.path.expanduser("~/.local/bin/gh")) else (shutil.which("gh") or "gh")
FFMPEG = shutil.which("ffmpeg") or "/usr/bin/ffmpeg"
FEEDBACK = os.path.join(HERE, "feedback.jsonl")
SENT = {}   # token -> feedback entry, for the Post/Redirect/Get result page (last 50)
GRABS = os.path.join(REPO, "figures", "review")
SERVED = ("demo", "figures", "logs")           # read-only, nothing else
SEVERITIES = ("note", "problem", "idea")
MAX_TEXT = 4000
FEEDBACK_LABEL = "owner-feedback"
_lock = threading.Lock()
BASE_URL = ""                                   # set at start: http://<tailscale-ip>:<port>

# Area label guessed from the scenario or pile name. Every scenario of the edge-case campaign
# (results/area-11-edge-cases.md) is area 11; a drop recording is the drop-recovery work of
# area 4. The triage reply on the issue corrects the label when the guess is wrong.
AREA_BY_NAME = {"drops20": "area-4", "drop_30": "area-4", "suction_leak": "area-8"}


def area_label(name, scenario):
    key = (scenario or "").strip() or name
    if key in AREA_BY_NAME:
        return AREA_BY_NAME[key]
    if name.startswith("scn-") or name.startswith("scenario-") or scenario:
        return "area-11"
    if name in ("heap20", "high30", "high40", "scatter20", "dump40", "full"):
        return "area-11"
    return None


# --- data -----------------------------------------------------------------------------------

def tailscale_ip():
    """The machine's Tailscale IPv4 address, or None."""
    try:
        out = subprocess.run(["tailscale", "ip", "-4"], capture_output=True, text=True, timeout=10).stdout
    except Exception:
        return None
    for ln in out.splitlines():
        ln = ln.strip()
        if re.fullmatch(r"\d+\.\d+\.\d+\.\d+", ln):
            return ln
    return None


def fmt_time(seconds):
    s = max(0, int(round(seconds)))
    return f"{s // 60:02d}:{s % 60:02d}"


def _read_json(path):
    try:
        with open(path) as f:
            return json.load(f)
    except Exception:
        return None


def recordings():
    """One entry per demo/phone-sort-<name>.json that is not a highlight, newest first."""
    out = []
    for p in glob.glob(os.path.join(REPO, "demo", "phone-sort-*.json")):
        stem = os.path.basename(p)[len("phone-sort-"):-len(".json")]
        if stem.startswith("highlight"):
            continue
        j = _read_json(p)
        if not isinstance(j, dict):
            continue
        out.append(recording_info(stem, j))
    out.sort(key=lambda r: (r["recorded"], r["mtime"]), reverse=True)
    return out


def recording_info(name, j):
    d = os.path.join(REPO, "demo")
    mp4 = os.path.join(d, f"phone-sort-{name}.mp4")
    hl = os.path.join(d, f"phone-sort-highlight-{name}.mp4")
    if not os.path.isfile(hl) and name == "full":
        hl = os.path.join(d, "phone-sort-highlight.mp4")
    poster = os.path.join(d, f"poster-{name}.jpg")
    if not os.path.isfile(poster) and name == "full":
        poster = os.path.join(d, "poster.jpg")
    log = os.path.join(REPO, "logs", f"demo-record-{name}.log")
    if not os.path.isfile(log):
        log = find_log_for_clip(f"phone-sort-{name}.mp4")
    fps = float(j.get("video_fps") or 24.0)
    picks = []
    for k, frame in (j.get("marks") or {}).items():
        m = re.fullmatch(r"pick(\d+)", k)
        if m:
            picks.append((int(m.group(1)), float(frame) / fps))
    picks.sort()
    return {
        "name": name, "json": j, "recorded": str(j.get("recorded") or ""), "mtime": os.path.getmtime(os.path.join(d, f"phone-sort-{name}.json")),
        "mp4": mp4 if os.path.isfile(mp4) else None, "highlight": hl if os.path.isfile(hl) else None,
        "poster": poster if os.path.isfile(poster) else None, "log": log if log and os.path.isfile(log) else None,
        "scenario": j.get("scenario") or "", "seed": j.get("seed"), "subtitle": j.get("subtitle") or j.get("scenario_line") or "",
        "picks": picks, "fps": fps, "size_mb": os.path.getsize(mp4) / 1e6 if os.path.isfile(mp4) else None,
        "commit": (str(j.get("commit")).strip() or None) if j.get("commit") else None, "layout": j.get("layout") or "",
        "commit_note": j.get("commit_note") or "", "archived": None, "tree": None,
    }


def find_log_for_clip(clip_basename):
    for p in sorted(glob.glob(os.path.join(REPO, "logs", "demo-record*.log")), key=os.path.getmtime, reverse=True):
        try:
            with open(p, errors="replace") as f:
                for ln in f:
                    if ln.startswith("RESULT video:") and clip_basename in ln:
                        return p
        except Exception:
            pass
    return None


# --- current and archived recordings (issue #90) ---------------------------------------------------------
# A recording is current when its JSON names the tree commit it was made on, that commit is at or after
# LAYOUT_COMMIT (the reject-area layout), and no newer recording of the same scene exists. Archived
# recordings keep their picks, feedback and issues; the page just files them under Archived.

LAYOUT_COMMIT = "aa6f962"                      # merge of issue-2-reject-zone: reject area, 18 pads, stack cap 8
_TREE = {}                                     # commit -> "current" | "older" | "unknown" (git asked once per commit)


def tree_state(commit, base=None, repo=None):
    """'current' when LAYOUT_COMMIT is an ancestor of commit, 'older' when it is not, 'unknown' when git does
    not know the commit (a shallow clone, a typo) or fails."""
    base = base or LAYOUT_COMMIT
    key = (commit, base, repo)
    if key in _TREE:
        return _TREE[key]
    try:
        r = subprocess.run(["git", "-C", repo or REPO, "merge-base", "--is-ancestor", base, commit], capture_output=True, text=True, timeout=10)
        state = "current" if r.returncode == 0 else ("older" if r.returncode == 1 else "unknown")
    except Exception:
        state = "unknown"
    _TREE[key] = state
    return state


def scene_key(r):
    """What a recording is a recording of: its scenario name, else the pile name (the stem without base/base2 tags)."""
    return r.get("scenario") or re.sub(r"^(base\d*|scn)-", "", r["name"])


def classify_recordings(recs, state_fn=None):
    """Sets r['tree'] and r['archived'] (None or the reason) on each entry and returns (current, archived), both newest
    first. Archived: no commit in the JSON, a commit older than LAYOUT_COMMIT or unknown to git, or a newer current
    recording of the same scene (superseded)."""
    state_fn = state_fn or tree_state
    current, archived = [], []
    for r in recs:
        c = r.get("commit")
        if not c:
            r["tree"], r["archived"] = None, "no tree commit in the recording JSON (made before commits were written)"
        else:
            r["tree"] = state_fn(c)
            if r["tree"] == "older":
                r["archived"] = f"made on tree {c}, before the current layout ({LAYOUT_COMMIT})"
            elif r["tree"] == "unknown":
                r["archived"] = f"tree {c} is not known to this repository"
            else:
                r["archived"] = None
        (archived if r["archived"] else current).append(r)
    newest = {}
    for r in sorted(current, key=lambda r: (r["recorded"], r["mtime"]), reverse=True):
        k = scene_key(r)
        if k in newest:
            r["archived"] = f"superseded by {newest[k]['name']} ({newest[k]['recorded']}, tree {newest[k]['commit']})"
            archived.append(r)
        else:
            newest[k] = r
    current = [r for r in current if not r["archived"]]
    key = lambda r: (r["recorded"], r["mtime"])
    return sorted(current, key=key, reverse=True), sorted(archived, key=key, reverse=True)


def tree_line_html(r):
    """'made on tree <commit> · layout <name>' with the commit linked to GitHub, or the unknown note."""
    c = r.get("commit")
    if not c:
        return "<span class='muted'>made on tree unknown</span> <span class='small muted'>(no commit in the recording JSON)</span>"
    link = f"<a href='https://github.com/{GH_REPO}/commit/{e(c)}' title='{e(r.get('commit_note') or '')}'><code>{e(c)}</code></a>"
    lay = f" · layout {e(r['layout'])}" if r.get("layout") else ""
    st = {"current": "<span class='ok'>current layout</span>", "older": "<span class='warn'>before the current layout</span>",
          "unknown": "<span class='warn'>not in this repository</span>"}.get(r.get("tree"), "")
    return f"made on tree {link}{lay} {st}"


def recording(name):
    if not re.fullmatch(r"[A-Za-z0-9_.-]+", name) or name.startswith("highlight"):
        return None
    p = os.path.join(REPO, "demo", f"phone-sort-{name}.json")
    j = _read_json(p) if os.path.isfile(p) else None
    if not isinstance(j, dict):
        return None
    for r in sum(classify_recordings(recordings()), []):     # the supersession check needs the others
        if r["name"] == name:
            return r
    return recording_info(name, j)


def pick_blocks(log):
    """{'head': [...], 'picks': {n: [lines]}, 'tail': [...]} from the RESULT lines of a recording log."""
    head, picks, tail, cur = [], {}, [], None
    if not log:
        return {"head": head, "picks": picks, "tail": tail}
    try:
        with open(log, errors="replace") as f:
            lines = f.read().splitlines()
    except Exception as e:
        return {"head": [f"(cannot read {os.path.basename(log)}: {e})"], "picks": picks, "tail": tail}
    for ln in lines:
        if not ln.startswith("RESULT"):
            continue
        m = re.match(r"RESULT try (\d+):", ln)
        if m:
            cur = int(m.group(1))
            picks.setdefault(cur, []).append(ln)
            continue
        m = re.match(r"RESULT pick (\d+):", ln)
        if m:
            n = int(m.group(1))
            picks.setdefault(n, []).append(ln)
            cur = None
            continue
        if cur is not None:
            picks[cur].append(ln)
        elif not picks:
            head.append(ln)
        else:
            tail.append(ln)
    return {"head": head, "picks": picks, "tail": tail}


def pick_verdict(block):
    for ln in block:
        m = re.match(r"RESULT pick \d+: \S+ \(([^)]*)\) -> (\w+): ([^,]+)", ln)
        if m:
            return f"{m.group(1)} -> {m.group(2)}: {m.group(3)}"
    return ""


def scenario_runs():
    out = []
    for p in glob.glob(os.path.join(REPO, "logs", "scenario-*.log")):
        setup = result = ""
        try:
            with open(p, errors="replace") as f:
                for ln in f:
                    if ln.startswith("RESULT scenario setup:"):
                        setup = ln.strip()
                    elif ln.startswith("RESULT scenario:"):
                        result = ln.strip()
        except Exception as e:
            result = f"(cannot read: {e})"
        out.append({"log": os.path.basename(p), "mtime": os.path.getmtime(p), "setup": setup, "result": result})
    out.sort(key=lambda r: r["mtime"], reverse=True)
    return out


def scenario_log(name):
    if not re.fullmatch(r"scenario-[A-Za-z0-9_@.-]+\.log", name):
        return None
    p = os.path.join(REPO, "logs", name)
    return p if os.path.isfile(p) else None


def edge_tables():
    """The `| scenario | seed | ...` tables of results/area-11-edge-cases.md: [(section, header, rows)]."""
    path = os.path.join(REPO, "results", "area-11-edge-cases.md")
    tables, section, header, rows = [], "", None, []
    try:
        with open(path, errors="replace") as f:
            lines = f.read().splitlines()
    except Exception:
        return tables
    for ln in lines + [""]:
        if ln.startswith("#"):
            section = ln.lstrip("#").strip()
        if ln.startswith("|"):
            cells = [c.strip() for c in ln.strip().strip("|").split("|")]
            if header is None:
                if len(cells) > 2 and cells[0].lower() == "scenario" and cells[1].lower() == "seed":
                    header = cells
                continue
            if all(re.fullmatch(r":?-+:?", c) for c in cells):
                continue
            rows.append(cells)
        else:
            if header is not None and rows:
                tables.append((section, header, rows))
            header, rows = None, []
    return tables


def feedback_entries():
    out = []
    try:
        with open(FEEDBACK) as f:
            for ln in f:
                ln = ln.strip()
                if ln:
                    try:
                        out.append(json.loads(ln))
                    except Exception:
                        pass
    except FileNotFoundError:
        pass
    return out


# --- feedback -> jsonl + GitHub issue ----------------------------------------------------------

def frame_grab(mp4, t, stem):
    """One JPEG frame of mp4 at t seconds into figures/review/; (relative path, error)."""
    os.makedirs(GRABS, exist_ok=True)
    out = os.path.join(GRABS, f"{stem}.jpg")
    cmd = [FFMPEG, "-nostdin", "-loglevel", "error", "-y", "-ss", f"{t:.3f}", "-i", mp4, "-frames:v", "1", "-q:v", "3", out]
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
    except Exception as e:
        return None, f"ffmpeg: {e}"
    if r.returncode != 0 or not os.path.isfile(out):
        return None, f"ffmpeg exit {r.returncode}: {r.stderr.strip()[:300]}"
    return os.path.relpath(out, REPO), None


def gh_issue(title, body, labels):
    """(url, error). Label creation is idempotent; a failure there does not stop the issue."""
    errs = []
    for lab in labels:
        if lab == FEEDBACK_LABEL:
            try:
                r = subprocess.run([GH, "label", "create", lab, "-R", GH_REPO, "--force", "--color", "e99695",
                                    "--description", "Owner feedback from the review page (review/)"],
                                   capture_output=True, text=True, timeout=60)
                if r.returncode != 0:
                    errs.append(f"label: {r.stderr.strip()[:200]}")
            except Exception as e:
                errs.append(f"label: {e}")
    cmd = [GH, "issue", "create", "-R", GH_REPO, "--title", title, "--body-file", "-"]
    for lab in labels:
        cmd += ["--label", lab]
    try:
        r = subprocess.run(cmd, input=body, capture_output=True, text=True, timeout=120)
    except Exception as e:
        return None, "; ".join(errs + [f"gh: {e}"])
    if r.returncode != 0:
        # a missing area label is the likely cause: retry with the feedback label only
        if len(labels) > 1 and "label" in (r.stderr or "").lower():
            cmd2 = [GH, "issue", "create", "-R", GH_REPO, "--title", title, "--body-file", "-", "--label", FEEDBACK_LABEL]
            try:
                r2 = subprocess.run(cmd2, input=body, capture_output=True, text=True, timeout=120)
                if r2.returncode == 0:
                    m = re.search(r"https://github\.com/\S+/issues/\d+", r2.stdout)
                    return (m.group(0) if m else r2.stdout.strip()), "; ".join(errs + [f"area label dropped: {r.stderr.strip()[:200]}"]) or None
            except Exception as e:
                errs.append(f"gh retry: {e}")
        return None, "; ".join(errs + [f"gh exit {r.returncode}: {(r.stderr or r.stdout).strip()[:400]}"])
    m = re.search(r"https://github\.com/\S+/issues/\d+", r.stdout)
    return (m.group(0) if m else r.stdout.strip()), ("; ".join(errs) or None)


def submit_feedback(form):
    """Validate the form, grab the frame, write the jsonl line, open the issue. Returns the entry."""
    rec_name = (form.get("recording") or "").strip()
    text = re.sub(r"[\x00-\x08\x0b\x0c\x0e-\x1f]", "", (form.get("text") or "")).strip()[:MAX_TEXT]
    severity = (form.get("severity") or "note").strip().lower()
    if severity not in SEVERITIES:
        severity = "note"
    pick = (form.get("pick") or "").strip()
    pick = int(pick) if re.fullmatch(r"\d{1,4}", pick) else None
    try:
        t = float(form.get("t") or "")
        t = t if t >= 0 else None
    except ValueError:
        t = None
    errors = []
    if not text:
        return {"error": "empty observation"}
    rec = recording(rec_name)
    scen_log = None if rec else scenario_log(rec_name)
    if rec is None and scen_log is None:
        return {"error": f"unknown recording {rec_name!r}"}

    now = dt.datetime.now().astimezone()
    stamp = now.strftime("%Y%m%d-%H%M%S")
    entry = {"time": now.isoformat(timespec="seconds"), "recording": rec_name, "pick": pick, "t": round(t, 2) if t is not None else None,
             "severity": severity, "text": text, "issue": None, "grab": None, "errors": []}

    # context for the issue
    if rec:
        blocks = pick_blocks(rec["log"])
        block = blocks["picks"].get(pick, []) if pick is not None else []
        scen = rec["scenario"] or (f"pile {rec['name']}")
        seed = rec["seed"]
        clip_rel = os.path.relpath(rec["mp4"], REPO) if rec["mp4"] else None
        log_rel = os.path.relpath(rec["log"], REPO) if rec["log"] else None
        label = area_label(rec["name"], rec["scenario"])
        page = f"{BASE_URL}/rec/{urllib.parse.quote(rec['name'])}" + (f"?t={t:.1f}" if t is not None else "") + (f"&pick={pick}" if pick is not None and t is not None else (f"?pick={pick}" if pick is not None else ""))
        if rec["mp4"] and t is not None:
            stem = f"{rec['name']}" + (f"-pick{pick}" if pick is not None else "") + f"-{fmt_time(t).replace(':', 'm')}s-{stamp}"
            grab, err = frame_grab(rec["mp4"], t, stem)
            entry["grab"] = grab
            if err:
                errors.append(err)
    else:
        m = re.fullmatch(r"scenario-([A-Za-z0-9_@.-]+?)-(\d+)\.log", rec_name)
        scen, seed = (m.group(1), int(m.group(2))) if m else (rec_name, None)
        lines = []
        try:
            with open(scen_log, errors="replace") as f:
                lines = [ln.rstrip() for ln in f if ln.startswith("RESULT")]
        except Exception as e:
            errors.append(f"log: {e}")
        block = lines[-25:]
        clip_rel, log_rel, label = None, os.path.relpath(scen_log, REPO), area_label(rec_name, scen)
        page = f"{BASE_URL}/scenario/{urllib.parse.quote(rec_name)}"

    first = re.sub(r"\s+", " ", text)[:60]
    title = f"feedback: {rec_name}" + (f" pick {pick}" if pick is not None else "") + f": {first}"
    where = f"`{rec_name}`" + (f", pick {pick}" if pick is not None else "") + (f", at {fmt_time(t)} of the video" if t is not None else "")
    body = [f"**Owner feedback** ({severity}) on {where}.", "",
            f"Scenario or pile: {scen}" + (f", seed {seed}" if seed is not None else "") + ".", "",
            "> " + text.replace("\n", "\n> "), ""]
    if entry["grab"]:
        body += [f"Frame at {fmt_time(t)}: `{entry['grab']}` (on agent1; {BASE_URL}/files/{entry['grab']})", ""]
    if block:
        body += [f"RESULT block ({log_rel or 'log'}):", "```text"] + block + ["```", ""]
    links = []
    if clip_rel:
        links.append(f"clip `{clip_rel}` ({BASE_URL}/files/{clip_rel})")
    if log_rel:
        links.append(f"log `{log_rel}` ({BASE_URL}/files/{log_rel})")
    links.append(f"review page {page}")
    body += ["Links (agent1, Tailscale only): " + "; ".join(links), "",
             "Filed by review/review-server-v1.py and recorded in review/feedback.jsonl. Triage: the coordinating session replies here before any work starts."]
    labels = [FEEDBACK_LABEL] + ([label] if label else [])
    url, err = gh_issue(title, "\n".join(body), labels)
    entry["issue"] = url
    entry["labels"] = labels
    if err:
        errors.append(err)
    entry["errors"] = errors
    with _lock:
        with open(FEEDBACK, "a") as f:
            f.write(json.dumps(entry, ensure_ascii=False) + "\n")
    return entry


# --- review hub: a cache that never blocks, and gh as a reader ---------------------------------
# Panels that read GitHub or a remote machine go through Cached: get() returns the last value at
# once and, when it is older than ttl, refreshes it in a background thread. A page therefore
# renders with stale or empty data and an age or error note, never waiting on gh or ssh.

class Cached:
    """A value refreshed in the background. get() never blocks: it returns the last value, its age and the
    last error, and starts a refresh when the value is older than ttl. start_periodic() adds a daemon thread
    that refreshes every ttl seconds whether or not anyone asks, so an idle page does not go stale; a failed
    refresh keeps the old value, is logged, and never stops the next one. A refresh that has not ended after
    stuck_after seconds is given up on and a new one may start."""

    def __init__(self, name, fn, ttl=60.0, stuck_after=300.0):
        self.name, self.fn, self.ttl, self.stuck_after = name, fn, ttl, stuck_after
        self.value, self.error, self.at, self.busy, self.busy_since = None, None, 0.0, False, 0.0
        self.refreshes, self.failures = 0, 0
        self._lock = threading.Lock()
        self._done = threading.Event()
        self._periodic = None

    def get(self, force=False):
        """(value, age_s or None, error or None); starts a refresh when stale."""
        now = time.time()
        with self._lock:
            if self.busy and now - self.busy_since > self.stuck_after:
                log(f"cache {self.name}: refresh running for {int(now - self.busy_since)} s, giving up on it")
                self.busy = False
            start = (force or now - self.at > self.ttl) and not self.busy
            if start:
                self.busy, self.busy_since = True, now
                self._done.clear()
        if start:
            threading.Thread(target=self._refresh, daemon=True, name=f"cached-{self.name}").start()
        return self.value, (time.time() - self.at if self.at else None), self.error

    def wait(self, timeout=5.0):
        """Block until the running refresh ends (tests, and the page after a write)."""
        self._done.wait(timeout)
        return self.get()

    def _refresh(self):
        v, err = None, "refresh did not finish"
        try:
            v, err = self.fn(), None
        except Exception as ex:
            err = f"{type(ex).__name__}: {str(ex)[:300]}"
        finally:
            with self._lock:
                self.refreshes += 1
                if err is None:
                    self.value = v
                else:
                    self.failures += 1
                self.error = err
                self.at = time.time()
                self.busy = False
                self._done.set()
            if err is not None:
                log(f"cache {self.name}: refresh failed ({err}); keeping the previous value, next try in {self.ttl:g} s")

    def start_periodic(self):
        """Refresh every ttl seconds in a daemon thread, independent of requests. Idempotent."""
        if self._periodic and self._periodic.is_alive():
            return self._periodic
        self._periodic = threading.Thread(target=self._loop, daemon=True, name=f"periodic-{self.name}")
        self._periodic.start()
        return self._periodic

    def _loop(self):
        while True:
            try:
                self.get(force=not self.busy)
                self._done.wait(self.stuck_after)
            except Exception as ex:           # never let the ticker die
                log(f"cache {self.name}: periodic loop error {ex!r}")
            time.sleep(self.ttl)


def log(msg):
    """One line to stderr (the journal under systemd)."""
    print(time.strftime("%Y-%m-%d %H:%M:%S"), msg, file=sys.stderr, flush=True)


def gh_json(args, timeout=40):
    """gh ... --json as parsed JSON; raises on a non-zero exit (the caller is a Cached fn)."""
    env = dict(os.environ, GH_NO_UPDATE_NOTIFIER="1", GH_PROMPT_DISABLED="1", NO_COLOR="1")
    r = subprocess.run([GH] + list(args) + ["-R", GH_REPO], capture_output=True, text=True, timeout=timeout, env=env)
    if r.returncode != 0:
        raise RuntimeError((r.stderr or r.stdout).strip()[:300] or f"gh exit {r.returncode}")
    return json.loads(r.stdout or "null")


def gh_run(args, body=None, timeout=60):
    """gh with a write (comment, edit); (ok, stdout or stderr)."""
    env = dict(os.environ, GH_NO_UPDATE_NOTIFIER="1", GH_PROMPT_DISABLED="1", NO_COLOR="1")
    try:
        r = subprocess.run([GH] + list(args) + ["-R", GH_REPO], input=body, capture_output=True, text=True, timeout=timeout, env=env)
    except Exception as ex:
        return False, f"gh: {ex}"
    return r.returncode == 0, (r.stdout if r.returncode == 0 else (r.stderr or r.stdout)).strip()[:400]


def age_text(s):
    if s is None:
        return "never"
    s = int(s)
    return f"{s} s" if s < 90 else (f"{s // 60} min" if s < 5400 else f"{s / 3600:.1f} h")


STALE_S = 300.0


def age_html(s, stale_after=None):
    """age_text, red when the data is older than stale_after (5 min) or was never fetched."""
    t = age_text(s)
    return f"<span class='err' title='older than {int(stale_after or STALE_S)} s'>{t}</span>" if (s is None or s > (stale_after or STALE_S)) else t


# --- panel 1: close the loop (issue #58): issues filed from each recording and pick -------------

HUB_LABELS = ("owner-feedback", "run-audit")
ISSUE_FIELDS = "number,title,state,labels,body,url,updatedAt,createdAt,comments"


def slim_issue(it):
    """The fields the pages use, from one gh issue JSON object; picks named in title or body."""
    title, body = it.get("title") or "", it.get("body") or ""
    comments = it.get("comments") or []
    last = comments[-1] if comments else None
    reply = None
    if last:
        reply = {"author": ((last.get("author") or {}).get("login")) or "?", "body": (last.get("body") or "")[:300],
                 "url": last.get("url") or it.get("url"), "at": (last.get("createdAt") or "")[:16].replace("T", " ")}
    picks = sorted({int(m) for m in re.findall(r"\bpick\s+(\d{1,4})\b", title + "\n" + body, re.I)})
    return {"number": it.get("number"), "title": title, "state": (it.get("state") or "").upper(), "url": it.get("url") or "",
            "labels": [l.get("name") for l in (it.get("labels") or []) if isinstance(l, dict)],
            "updated": (it.get("updatedAt") or "")[:16].replace("T", " "), "body": body[:4000], "picks": picks,
            "n_comments": len(comments), "reply": reply}


def fetch_hub_issues():
    """Open and closed issues with any HUB_LABELS label, newest first, one gh call per label."""
    seen = {}
    for lab in HUB_LABELS:
        for it in gh_json(["issue", "list", "--state", "all", "--label", lab, "--limit", "200", "--json", ISSUE_FIELDS]) or []:
            seen[it["number"]] = slim_issue(it)
    return sorted(seen.values(), key=lambda i: i["number"], reverse=True)


HUB_ISSUES = Cached("hub-issues", fetch_hub_issues, ttl=60.0)


def _name_in(name, text):
    return re.search(r"(?<![A-Za-z0-9_-])" + re.escape(name) + r"(?![A-Za-z0-9_])", text) is not None


def issues_for(issues, rec_name, scenario=""):
    """The issues filed from one recording: `feedback: <name>` in the title, the name in
    backticks in the body, or the name or its scenario as a word anywhere (bare words only for
    names with a digit or underscore, so `full` does not match the English word)."""
    names = {rec_name}
    if scenario:
        names.add(scenario)
    if rec_name.startswith("scn-"):
        names.add(rec_name[4:])
    out = []
    for it in issues:
        text = it["title"] + "\n" + it["body"]
        hit = it["title"].startswith(f"feedback: {rec_name} ") or it["title"].startswith(f"feedback: {rec_name}:") or f"`{rec_name}`" in it["body"]
        if not hit:
            hit = any(_name_in(n, text) for n in names if re.search(r"[0-9_]", n))
        if hit:
            out.append(it)
    return out


def issue_card_html(it, show_picks=False):
    st = it["state"]
    cls = "ok" if st == "OPEN" else "muted"
    labels = " ".join(f"<span class='lab'>{e(l)}</span>" for l in it["labels"])
    reply = it.get("reply")
    reply_html = (f"<div class='small' style='margin-top:4px'><span class='muted'>{e(reply['author'])} {e(reply['at'])}:</span> {e(reply['body'])}"
                  f"{'…' if len(reply['body']) >= 300 else ''} <a href='{e(reply['url'])}'>reply</a></div>") if reply else "<div class='small muted' style='margin-top:4px'>no reply yet</div>"
    picks = (f" <span class='small muted'>picks {', '.join(map(str, it['picks']))}</span>" if show_picks and it["picks"] else "")
    return (f"<div class='card issue'><div><a href='{e(it['url'])}'><b>#{e(it['number'])}</b></a> <span class='{cls} small'>{e(st.lower())}</span> {labels}{picks} "
            f"<span class='small muted'>{e(it['updated'])}</span></div><div>{e(it['title'])}</div>{reply_html}</div>")


def hub_note(age, err, what="gh"):
    """One line under a panel: how old the data is and whether gh failed."""
    bits = [f"{what} data {age_html(age)} old" if age is not None else f"{what} data loading"]
    if err:
        bits.append(f"<span class='err'>last refresh failed: {e(err)}</span>")
    return "<div class='small muted'>" + "; ".join(bits) + "</div>"


def rec_issues_section(r):
    """(html, rows) for a recording page: the issues filed from it and the per-pick rows for the JS."""
    issues, age, err = HUB_ISSUES.get()
    mine = issues_for(issues or [], r["name"], r.get("scenario") or "")
    rows = [{"number": i["number"], "state": i["state"].lower(), "url": i["url"], "title": i["title"], "picks": i["picks"],
             "labels": i["labels"], "reply": (i["reply"] or {}).get("body", ""), "reply_by": (i["reply"] or {}).get("author", "")} for i in mine]
    cards = "".join(issue_card_html(i, show_picks=True) for i in mine) or "<div class='muted small'>none yet</div>"
    html_ = f"<h2>Issues from this recording <span class='small muted'>({len(mine)}; owner-feedback and run-audit)</span></h2><div class='cards'>{cards}</div>{hub_note(age, err)}"
    return html_, rows


def open_feedback_panel():
    """Index panel: open issues with owner-feedback or run-audit, newest first, with the triage reply."""
    issues, age, err = HUB_ISSUES.get()
    open_ = [i for i in (issues or []) if i["state"] == "OPEN"]
    cards = "".join(issue_card_html(i) for i in open_[:30]) or "<div class='muted small'>nothing open</div>"
    return f"<h2>My open feedback <span class='small muted'>({len(open_)} open of {len(issues or [])})</span></h2><div class='cards'>{cards}</div>{hub_note(age, err)}"


# --- panel 3 of the plan (issue #60): decision queue: needs-owner issues with one-tap answers -----

DECISION_LABEL = "needs-owner"
DECISIONS = os.path.join(HERE, "decisions.jsonl")   # local record; the comment on the issue is the record
DECIDED = {}                                          # token -> result, for the redirect page (last 50)
MAX_ANSWER = 2000


def parse_options(body):
    """The '- ' lines under an 'Options' or 'Choices' heading (markdown heading, bold or a
    'Options:' line); '* ' and numbered lines count too. Stops at the first other non-blank line."""
    opts, on = [], False
    for ln in (body or "").splitlines():
        s = ln.strip()
        if re.match(r"^(?:#{1,6}\s*|\*\*|__)?\s*(options|choices)\b", s, re.I):
            on, opts = True, []
            continue
        if not on:
            continue
        m = re.match(r"^(?:[-*+]|\d+[.)])\s+(.+)", s)
        if m:
            opts.append(re.sub(r"\s+", " ", m.group(1)).strip().strip("*_").strip()[:200])
        elif s == "":
            continue
        else:
            break
    return [o for o in opts if o]


def fetch_needs_owner():
    out = []
    for it in gh_json(["issue", "list", "--state", "open", "--label", DECISION_LABEL, "--limit", "100", "--json", ISSUE_FIELDS]) or []:
        s = slim_issue(it)
        s["options"] = parse_options(it.get("body") or "")
        out.append(s)
    return sorted(out, key=lambda i: i["number"])


NEEDS_OWNER = Cached("needs-owner", fetch_needs_owner, ttl=60.0)


def decision_form_html(it):
    btns = "".join(
        f"<form method='post' action='/decide' style='display:inline'><input type='hidden' name='issue' value='{e(it['number'])}'>"
        f"<input type='hidden' name='answer' value='{e(o)}'><button type='submit' class='opt'>{e(o)}</button></form>" for o in it.get("options") or [])
    free = (f"<form method='post' action='/decide' class='row' style='margin-top:6px'><input type='hidden' name='issue' value='{e(it['number'])}'>"
            f"<input type='text' name='answer' placeholder='{'or type an answer' if btns else 'your answer'}' required maxlength='{MAX_ANSWER}' style='flex:1;min-width:200px'>"
            f"<button type='submit' class='opt'>send</button></form>")
    return f"<div class='opts'>{btns}</div>{free}"


def decisions_html():
    issues, age, err = NEEDS_OWNER.get()
    cards = []
    for it in issues or []:
        body = it["body"]
        excerpt = body[:1500] + ("…" if len(body) > 1500 else "")
        reply = it.get("reply")
        last = (f"<div class='small muted'>last comment {e(reply['at'])} by {e(reply['author'])}: {e(reply['body'][:200])}</div>" if reply else "")
        cards.append(f"""<div class='card'><div><a href='{e(it['url'])}'><b>#{e(it['number'])}</b></a> {' '.join(f"<span class='lab'>{e(l)}</span>" for l in it['labels'] if l != DECISION_LABEL)} <span class='small muted'>{e(it['updated'])}</span></div>
<div style='margin:4px 0'><b>{e(it['title'])}</b></div>
<details><summary class='small muted'>the question ({len(body)} chars)</summary><pre style='max-height:50vh'>{e(excerpt)}</pre></details>{last}
{decision_form_html(it)}</div>""")
    body = f"""<h1>Decisions waiting <span class='small muted'>({len(issues or [])} open issues labelled {DECISION_LABEL})</span></h1>
<div class='small muted'>A tap posts your answer as a comment on the issue through gh and removes the {DECISION_LABEL} label; nothing else starts. Buttons come from the '- ' lines under an Options or Choices heading in the issue; the box takes anything else.</div>
<div class='cards' style='grid-template-columns:1fr'>{''.join(cards) or "<div class='muted'>nothing waiting</div>"}</div>{hub_note(age, err)}"""
    return page("Decisions waiting", body, head="<meta http-equiv='refresh' content='120'>", current="decisions")


def decisions_panel():
    """Index panel: how many decisions wait and the first titles."""
    issues, age, err = NEEDS_OWNER.get()
    items = "".join(f"<li class='small'><a href='/decisions#i{e(i['number'])}'>#{e(i['number'])}</a> {e(i['title'])}{' <span class=muted>(' + str(len(i['options'])) + ' options)</span>' if i.get('options') else ''}</li>" for i in (issues or [])[:8])
    more = f"<li class='small muted'>+{len(issues) - 8} more</li>" if issues and len(issues) > 8 else ""
    return f"<h2><a href='/decisions'>Decisions waiting</a> <span class='small muted'>({len(issues or [])})</span></h2><ul style='margin:4px 0'>{items or '<li class=\"muted small\">nothing waiting</li>'}{more}</ul>{hub_note(age, err)}"


def submit_decision(form):
    """Comment the answer on the issue and remove the needs-owner label; both through gh as
    argument lists. Returns the result dict (also appended to review/decisions.jsonl)."""
    num = (form.get("issue") or "").strip()
    answer = re.sub(r"[\x00-\x08\x0b\x0c\x0e-\x1f]", "", (form.get("answer") or "")).strip()[:MAX_ANSWER]
    if not re.fullmatch(r"\d{1,6}", num):
        return {"error": f"bad issue number {num!r}"}
    if not answer:
        return {"error": "empty answer"}
    num = int(num)
    now = dt.datetime.now().astimezone()
    comment = f"**Owner decision** (review page, {now.strftime('%Y-%m-%d %H:%M %Z')}): {answer}"
    ok, out = gh_run(["issue", "comment", str(num), "--body-file", "-"], body=comment)
    res = {"time": now.isoformat(timespec="seconds"), "issue": num, "answer": answer, "comment_url": None, "label_removed": False, "errors": []}
    if ok:
        m = re.search(r"https://github\.com/\S+", out)
        res["comment_url"] = m.group(0) if m else out
        ok2, out2 = gh_run(["issue", "edit", str(num), "--remove-label", DECISION_LABEL])
        res["label_removed"] = ok2
        if not ok2:
            res["errors"].append(f"label: {out2}")
    else:
        res["errors"].append(f"comment: {out}")
    res["url"] = f"https://github.com/{GH_REPO}/issues/{num}"
    with _lock:
        with open(DECISIONS, "a") as f:
            f.write(json.dumps(res, ensure_ascii=False) + "\n")
    NEEDS_OWNER.get(force=True)
    HUB_ISSUES.get(force=True)
    return res


def decided_html(res):
    if res.get("error"):
        return page("Not sent", f"<h1 class='err'>Not sent</h1><div>{e(res['error'])}</div><div><a href='/decisions'>&#8592; decisions</a></div>", current="decisions")
    sent = bool(res.get("comment_url"))
    body = f"""<h1>{'Answer posted' if sent else 'Answer not posted'}</h1><div class='card'>
<div>Issue <a href='{e(res['url'])}'><b>#{e(res['issue'])}</b></a></div><blockquote>{e(res['answer'])}</blockquote>
<div>{('comment: <a href="' + e(res['comment_url']) + '">' + e(res['comment_url']) + '</a>') if sent else '<span class=err>gh issue comment failed; nothing was posted</span>'}</div>
<div class='small'>{DECISION_LABEL} label {'removed' if res.get('label_removed') else '<span class=warn>still on the issue</span>'}</div>
{('<div class="err small">' + e('; '.join(res['errors'])) + '</div>') if res.get('errors') else ''}
<div style='margin-top:12px;display:flex;gap:16px'><a href='/decisions' style='font-weight:600'>&#8592; decisions</a> <a href='/'>&#8592; all recordings</a></div></div>"""
    return page("Answer posted" if sent else "Answer not posted", body, current="decisions")


# --- panel 4 of the plan (issue #61): live status: local card, cloud VM, cost, CI ---------------

LOCKS_DIR = os.path.expanduser("~/.cell-locks")
LOCK_NAMES = ("gpu", "controller", "camera")
VM_HOST, VM_USER = "38.128.232.153", "guy"
VM_KEY = os.path.expanduser("~/.ssh/id_ed25519_do")
VM_REPO = "~/code/isaac-tests"
VM_START = dt.datetime(2026, 12, 19, 18, 5, tzinfo=dt.timezone.utc)   # Hyperstack isaac-lane-1 (re)start
VM_RATE = 0.5067                                                       # USD per hour while it exists
VM_SCRIPT = (
    "echo @owner; cat ~/.cell-locks/gpu/owner 2>/dev/null; "
    "echo @queue; ls ~/.cell-locks/gpu.queue 2>/dev/null; "
    f"echo @log; f=$(ls -t {VM_REPO}/logs/*.log 2>/dev/null | head -1); echo \"$f\"; "
    "if [ -n \"$f\" ]; then echo $(( $(date +%s) - $(stat -c %Y \"$f\") )); tail -c 200000 \"$f\" | grep '^RESULT' | tail -1; fi; "
    "echo @gpu; nvidia-smi --query-gpu=utilization.gpu,memory.used,memory.total --format=csv,noheader 2>/dev/null; "
    "echo @up; uptime -p 2>/dev/null; "
    "echo @tmux; tmux ls -F '#S' 2>/dev/null"
)
PLAN_PATH = os.path.join(REPO, "cloud", "hs-lane", "state", "plan.json")   # kept by the cloud operator session


def parse_owner(text):
    """'<owner> <iso time> pid <pid>' from a lock's owner file."""
    text = (text or "").strip()
    m = re.match(r"(\S+)\s+(\d{4}-\d{2}-\d{2}T\S+)(?:\s+pid\s+(\d+))?", text)
    if not m:
        return {"owner": text or "(no owner file)", "since": "", "pid": None}
    return {"owner": m.group(1), "since": m.group(2)[:19].replace("T", " "), "pid": int(m.group(3)) if m.group(3) else None}


def parse_queue_names(names, now=None):
    """Tickets '<epoch-ns>-<pid>-<owner>' -> [{owner, pid, age_s}], oldest first."""
    now = now or time.time()
    out = []
    for n in sorted(names):
        m = re.match(r"(\d+)-(\d+)-(.+)", os.path.basename(n))
        if m:
            out.append({"owner": m.group(3), "pid": int(m.group(2)), "age_s": max(0.0, now - int(m.group(1)) / 1e9)})
    return out


def lock_status(root=None):
    """{name: {'held': owner dict or None, 'queue': [...]}} for the three cell locks."""
    root = root or LOCKS_DIR
    out = {}
    for name in LOCK_NAMES:
        d = os.path.join(root, name)
        held = None
        if os.path.isdir(d):
            try:
                with open(os.path.join(d, "owner")) as f:
                    held = parse_owner(f.read())
            except Exception:
                held = parse_owner("")
        out[name] = {"held": held, "queue": parse_queue_names(glob.glob(os.path.join(root, name + ".queue", "*")))}
    return out


def newest_log(logdir=None):
    """{'name', 'age_s', 'last'}: the newest logs/*.log and its last RESULT line, or None."""
    logs = glob.glob(os.path.join(logdir or os.path.join(REPO, "logs"), "*.log"))
    if not logs:
        return None
    p = max(logs, key=os.path.getmtime)
    last = ""
    try:
        with open(p, "rb") as f:
            f.seek(0, 2)
            f.seek(max(0, f.tell() - 200_000))
            for ln in f.read().decode(errors="replace").splitlines():
                if ln.startswith("RESULT"):
                    last = ln.strip()
    except Exception as ex:
        last = f"(cannot read: {ex})"
    return {"name": os.path.basename(p), "age_s": time.time() - os.path.getmtime(p), "last": last}


def parse_vm_report(text):
    """The VM_SCRIPT output, split at its @markers."""
    sec, cur = {}, None
    for ln in (text or "").splitlines():
        if ln.startswith("@"):
            cur = ln[1:].strip()
            sec[cur] = []
        elif cur is not None:
            sec[cur].append(ln.rstrip())
    owner = "\n".join(sec.get("owner", [])).strip()
    log = [l for l in sec.get("log", []) if l != ""]
    rep = {"held": parse_owner(owner) if owner else None,
           "queue": parse_queue_names(sec.get("queue", [])),
           "log": None, "gpu": " ".join(l.strip() for l in sec.get("gpu", []) if l.strip()) or "", "up": re.sub(r"^up ", "", " ".join(sec.get("up", [])).strip()),
           "tmux": [l.strip() for l in sec.get("tmux", []) if l.strip()]}
    if log and log[0]:
        age = None
        try:
            age = float(log[1]) if len(log) > 1 else None
        except ValueError:
            age = None
        rep["log"] = {"name": os.path.basename(log[0]), "age_s": age, "last": log[2] if len(log) > 2 else ""}
    return rep


def fetch_vm():
    cmd = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", "-o", "ServerAliveInterval=5", "-i", VM_KEY, f"{VM_USER}@{VM_HOST}", VM_SCRIPT]
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=25)
    if r.returncode != 0:
        raise RuntimeError("unreachable: " + (r.stderr.strip().splitlines() or ["ssh exit %d" % r.returncode])[-1][:200])
    return parse_vm_report(r.stdout)


def fetch_ci():
    runs = gh_json(["run", "list", "--branch", "main", "--limit", "1", "--json", "status,conclusion,displayTitle,url,updatedAt,headSha"]) or []
    return runs[0] if runs else {}


VM_STATUS = Cached("vm", fetch_vm, ttl=60.0)
CI_STATUS = Cached("ci", fetch_ci, ttl=60.0)


def vm_cost(now=None):
    """(hours since VM_START, USD) at VM_RATE."""
    now = now or dt.datetime.now(dt.timezone.utc)
    hours = max(0.0, (now - VM_START).total_seconds() / 3600.0)
    return hours, hours * VM_RATE


def parse_utc(text):
    """'2026-12-20T02:30Z' or ISO with offset -> aware datetime, or None."""
    if not text:
        return None
    t = str(text).strip().replace("Z", "+00:00")
    if re.match(r"^\d{4}-\d{2}-\d{2}T\d{2}:\d{2}\+00:00$", t):
        t = t[:-6] + ":00+00:00"
    try:
        d = dt.datetime.fromisoformat(t)
    except ValueError:
        return None
    return d if d.tzinfo else d.replace(tzinfo=dt.timezone.utc)


def read_plan(path=None):
    """Non-done entries of the cloud operator's plan.json, in file order, each with 'expected_end' parsed
    (None when missing). [] when the file is absent or not a list of dicts; one bad entry is skipped."""
    path = path or PLAN_PATH
    try:
        with open(path) as f:
            data = json.load(f)
    except (OSError, ValueError):
        return []
    if not isinstance(data, list):
        return []
    out = []
    for ent in data:
        if not isinstance(ent, dict) or ent.get("status") == "done":
            continue
        out.append({"set": str(ent.get("set", "")), "runs": ent.get("runs"), "status": str(ent.get("status") or "planned"),
                    "started": parse_utc(ent.get("started_utc")), "expected_end": parse_utc(ent.get("expected_end_utc")),
                    "note": str(ent.get("note") or "")})
    return out


def next_free(plan, now=None):
    """(resource, datetime) when the plan's last expected end is known: the cloud VM is free once every
    non-done entry has ended. None when no entry carries expected_end_utc."""
    ends = [p["expected_end"] for p in plan if p.get("expected_end")]
    if not ends:
        return None
    return ("cloud VM", max(ends))


def _plan_cell(plan, now=None):
    if not plan:
        return "<span class='muted'>no plan</span>"
    now = now or dt.datetime.now(dt.timezone.utc)
    rows = []
    for p in plan:
        end = p["expected_end"]
        when = (f"ends about {end.strftime('%H:%M')} UTC ({age_text((end - now).total_seconds()) + ' left' if end > now else 'overdue'})" if end else "no expected end")
        cls = "warn" if p["status"] == "running" else "muted"
        rows.append(f"<div class='small' title='{e(p['note'])}'><span class='{cls}'>{e(p['status'])}</span> {e(p['set'][:90])}"
                    f"{' · ' + e(str(p['runs'])) + ' runs' if p.get('runs') is not None else ''} <span class='muted'>· {e(when)}</span></div>")
    return "".join(rows)


def _queue_cell(entry, tmux=None):
    """Queued tickets in order (oldest first), then the tmux session names on the VM."""
    if not entry:
        return "<span class='muted'>no data</span>"
    q = entry.get("queue") or []
    s = ("<ol class='small' style='margin:0;padding-left:1.2em'>" + "".join(f"<li>{e(t['owner'])} <span class='muted'>({age_text(t['age_s'])})</span></li>" for t in q) + "</ol>"
         if q else "<span class='muted'>none</span>")
    if tmux:
        s += "<div class='small muted'>tmux: " + ", ".join(e(n) for n in tmux) + "</div>"
    return s


def _running_cell(entry):
    if not entry:
        return "<span class='muted'>no data</span>"
    held = entry.get("held")
    return (f"<span class='warn'>{e(held['owner'])}</span> <span class='small muted'>since {e(held['since'])} pid {e(held['pid'])}</span>" if held else "<span class='ok'>free</span>")


def _log_cell(lg):
    if not lg:
        return "<span class='muted'>no log</span>"
    last = lg.get("last") or "(no RESULT line yet)"
    return (f"<div class='small'>{e(lg['name'])} <span class='muted'>({age_text(lg.get('age_s'))} ago)</span></div>"
            f"<div class='small' title='{e(last)}' style='font-family:monospace'>{e(last[:220])}{'…' if len(last) > 220 else ''}</div>")


def status_rows():
    """The facts behind the panel; each source fails alone."""
    try:
        local = {"locks": lock_status(), "log": newest_log()}
    except Exception as ex:
        local = {"error": repr(ex)}
    vm, vm_age, vm_err = VM_STATUS.get()
    ci, ci_age, ci_err = CI_STATUS.get()
    hours, usd = vm_cost()
    try:
        plan = read_plan()
    except Exception:
        plan = []
    return {"local": local, "vm": vm, "vm_age": vm_age, "vm_err": vm_err, "ci": ci, "ci_age": ci_age, "ci_err": ci_err, "hours": hours, "usd": usd,
            "plan": plan, "next_free": next_free(plan)}


def status_panel_html():
    s = status_rows()
    local, vm = s["local"], s["vm"]
    lk = local.get("locks") or {}
    local_run = _running_cell(lk.get("gpu")) if lk else f"<span class='err'>{e(local.get('error', ''))}</span>"
    local_queue = _queue_cell(lk.get("gpu")) if lk else ""
    other = " · ".join(f"{n}: {'<span class=warn>' + e(lk[n]['held']['owner']) + '</span>' if lk[n]['held'] else 'free'}" for n in ("controller", "camera") if n in lk)
    if vm:
        vm_run = _running_cell(vm)
        vm_queue = _queue_cell(vm, vm.get("tmux"))
    else:
        vm_run = "<span class='err'>unreachable</span>" if s["vm_err"] else "<span class='muted'>loading</span>"
        vm_queue = ""
    vm_log = _log_cell(vm.get("log")) if vm else ""
    vm_gpu = f"<div class='small muted'>GPU {e(vm['gpu'])}{' · up ' + e(vm['up']) if vm.get('up') else ''}</div>" if vm and vm.get("gpu") else ""
    plan_cell = _plan_cell(s["plan"])
    try:
        cell_snap, _cell_age, cell_err = CELL.get()
        cell_html_row = cell_row_html(cell_snap, err=cell_err)
    except Exception as ex:                       # the cell row fails alone
        cell_html_row = f"<span class='err'>{e(repr(ex))}</span>"
    ci = s["ci"] or {}
    if ci:
        concl = (ci.get("conclusion") or ci.get("status") or "?")
        cls = "ok" if concl == "success" else ("err" if concl in ("failure", "cancelled", "timed_out") else "warn")
        ci_html = f"<a href='{e(ci.get('url', ''))}'><span class='{cls}'>{e(concl)}</span></a> <span class='small muted'>{e((ci.get('displayTitle') or '')[:70])} · {e((ci.get('updatedAt') or '')[:16].replace('T', ' '))} UTC</span>"
    else:
        ci_html = "<span class='err'>gh failed</span>" if s["ci_err"] else "<span class='muted'>loading</span>"
    vm_note = (f"<span class='err'>{e(s['vm_err'])}</span>; " if s["vm_err"] else "") + f"ssh data {age_html(s['vm_age'])} old"
    nf = s.get("next_free")
    if nf:
        now = dt.datetime.now(dt.timezone.utc)
        left = age_text((nf[1] - now).total_seconds()) + " from now" if nf[1] > now else "overdue"
        next_line = f"<div><b>next free:</b> {e(nf[0])} at about {nf[1].strftime('%Y-%m-%d %H:%M')} UTC <span class='small muted'>({e(left)}; the plan's last expected end)</span></div>"
    else:
        next_line = "<div class='small muted'>next free: unknown (no expected end in the plan)</div>"
    return f"""<h2><a href='/status'>Live status</a></h2><div style='overflow:auto'><table>
<tr><th style='width:7rem'></th><th>running</th><th>queued</th><th>planned next</th></tr>
<tr><td>agent1 GPU</td><td>{local_run}<div class='small muted'>{other}</div></td><td>{local_queue}</td><td class='small muted'>(local runs are not in the plan)</td></tr>
<tr><td>cloud VM {e(VM_HOST)}</td><td>{vm_run}{vm_gpu}</td><td>{vm_queue}</td><td>{plan_cell}</td></tr>
<tr><td>cell</td><td colspan='3'>{cell_html_row}</td></tr>
<tr><td>newest log</td><td colspan='3'><div class='small muted'>agent1</div>{_log_cell(local.get('log'))}{"<div class='small muted' style='margin-top:4px'>cloud VM</div>" + vm_log if vm_log else ''}</td></tr>
<tr><td>cost</td><td colspan='3'><b>${s['usd']:.2f}</b> <span class='small muted'>cloud VM since {VM_START.strftime('%Y-%m-%d %H:%M')} UTC ({s['hours']:.1f} h at ${VM_RATE}/h; bills until the VM is deleted); agent1 is owned hardware</span></td></tr>
<tr><td>CI main</td><td colspan='3'>{ci_html}</td></tr></table></div>
{next_line}
<div class='small muted'>local read live; {vm_note}; plan from {e(os.path.relpath(PLAN_PATH, REPO))}; CI data {age_html(s['ci_age'])} old</div>"""


def status_html():
    try:
        panel = status_panel_html()
    except Exception as ex:
        panel = f"<div class='err'>status panel failed: {e(repr(ex))}</div>"
    return page("Live status", f"<h1>Live status</h1>{panel}<div class='small muted' style='margin-top:8px'>refreshes every 60 s</div>",
                head="<meta http-equiv='refresh' content='60'>", current="status")


# --- live cell page (issue #188): a read-only view of the newest recorder batch ----------------------------
# Shows what the recorder (cell/recorder.py, issue #140) has already written under data/real/<date>/<batch>/:
#   manifest.json (cell-batch-v1)   status open/closed, tree.commit, profile.hash, input_count, stop, reconciliation
#   state.json (cell-batch-state-v1) written after every pick: the stop so far, the pick tally
#   picks/<batch>-<seq>.json (cell-pick-v1)   one per pick: outcome, target pad, cycle, time
#   frames/<pick>/*.json (cell-frame-v1)      one per saved frame: camera, saved time, meta (serial, capture_time_ns)
# It opens no camera, takes no lock, starts no run and no agent. The page reads exactly those formats and does not
# guess spellings: a manifest of another format is flagged in red, a missing field is shown as missing (red where the
# recorder always writes it), a bad file is skipped. tests/test_review_server.py writes its batches with the
# recorder itself and fails if a field name changes under this page.

REAL_ROOT_PARTS = ("data", "real")
FORMAT_MANIFEST = "cell-batch-v1"            # cell.recorder.FORMAT_MANIFEST; a test compares them
FORMAT_PICK = "cell-pick-v1"
FORMAT_FRAME = "cell-frame-v1"
FORMAT_STATE = "cell-batch-state-v1"
FRAME_STALE_S = 10.0              # a colour frame older than this, while the batch runs, is red
UNFINISHED_AFTER_S = 600.0        # still open and nothing written for this long: the process ended without closing it
FRAME_DIRS_MAX = 400              # newest frame folders looked at for the latest frame of each camera
# interim pilot finish line (PLAN.md, owner 2026-12-22): 224 of 240 a day, no batch under 34 of 40
FINISH_DAY, FINISH_DAY_IN, FINISH_BATCH_MIN, FINISH_BATCH_N = 224, 240, 34, 40
DATE_RE = re.compile(r"^\d{4}-\d{2}-\d{2}$")
_JSON_MEMO = {}                   # (path, mtime, size) -> parsed json, so a 5 s rescan reads only what changed


def real_root():
    return os.path.join(REPO, *REAL_ROOT_PARTS)


def _json_memo(path):
    try:
        st = os.stat(path)
    except OSError:
        return None
    key = (path, st.st_mtime_ns, st.st_size)
    if key not in _JSON_MEMO:
        if len(_JSON_MEMO) > 5000:
            _JSON_MEMO.clear()
        _JSON_MEMO[key] = _read_json(path)
    return _JSON_MEMO[key]


def _dig(d, *path):
    """d[path[0]][path[1]]... or None when any step is missing or not a dict."""
    for k in path:
        if not isinstance(d, dict):
            return None
        d = d.get(k)
    return d


def to_epoch(v):
    """Seconds since the epoch from a number (s, ms, us or ns) or an ISO string; None when it is neither."""
    if isinstance(v, bool) or v is None:
        return None
    if isinstance(v, (int, float)):
        v = float(v)
        if v > 1e17:
            return v / 1e9
        if v > 1e14:
            return v / 1e6
        if v > 1e11:
            return v / 1e3
        return v if v > 1e8 else None
    d = parse_utc(v) if isinstance(v, str) else None
    return d.timestamp() if d else None


def _int(v):
    try:
        if isinstance(v, bool):
            return None
        return int(v)
    except (TypeError, ValueError):
        return None


def _text(v):
    return None if v is None or isinstance(v, (dict, list)) else str(v)


def pad_kind_of(pad):
    """brand, unknown or reject for a pad name ("apple-2", "unknown-1", "reject"); the rule of cell.recorder.pad_kind
    (cell.geometry.brand_of_pad), kept here because this server imports nothing from cell/."""
    base, sep, num = str(pad or "").rpartition("-")
    base = base if sep and num.isdigit() else str(pad or "")
    return "unknown" if base == "unknown" else ("reject" if base == "reject" else "brand")


def pick_summary(rec, path=None):
    """One cell-pick-v1 record -> {id, seq, outcome, pad, brand, cycle_s, t, rejected, phones}; None where the record has no value."""
    rec = rec if isinstance(rec, dict) else {}
    res = rec.get("result") if isinstance(rec.get("result"), dict) else {}
    det = rec.get("detection") if isinstance(rec.get("detection"), dict) else {}
    stem = os.path.splitext(os.path.basename(path))[0] if path else None
    pid = _text(rec.get("id")) or stem
    m = re.search(r"-(\d+)$", pid or "")
    cyc = _dig(rec, "time", "cycle_s")
    cyc = res.get("cycle_s") if cyc is None else cyc
    pad = _dig(rec, "target", "pad") or res.get("zone") or _dig(rec, "target", "zone")
    t = to_epoch(_dig(rec, "time", "end"))
    if t is None and path:
        try:
            t = os.path.getmtime(path)
        except OSError:
            pass
    return {"id": pid, "seq": _int(rec.get("seq")) if _int(rec.get("seq")) is not None else (int(m.group(1)) if m else None),
            "outcome": _text(rec.get("outcome")), "pad": _text(pad), "brand": _text(res.get("brand") or det.get("brand") or res.get("model") or det.get("model")),
            "cycle_s": float(cyc) if isinstance(cyc, (int, float)) and not isinstance(cyc, bool) else None, "t": t,
            "rejected": _text(res.get("rejected")) or "", "phones": _int(res.get("phones"))}


def live_counts(picks, operator_items):
    """What the pick records say so far, by the rules of cell.recorder.reconcile_records without an audit: phones on
    brand pads (correct + wrong, not yet told apart), on unknown pads, rejected phones, operator items that are phones."""
    placed = [p for p in picks if p["outcome"] == "placed"]
    brand = sum(1 for p in placed if pad_kind_of(p["pad"]) == "brand")
    unknown = sum(1 for p in placed if pad_kind_of(p["pad"]) == "unknown")
    reject = 0
    for p in picks:
        if p["outcome"] == "rejected":
            reject += max(2, p["phones"] or 2) if p["rejected"] == "unit" else (1 if p["rejected"] == "no-destination" else 0)
    nonphone = sum(1 for o in operator_items if "not a phone" in o["text"])
    return {"on_brand_pads": brand, "unknown": unknown, "reject": reject, "operator_items": len(operator_items) - nonphone,
            "not_placed": sum(1 for p in picks if p["outcome"] not in ("placed", "rejected"))}


def _operator_items(manifest):
    out = []
    items = manifest.get("operator_items")
    for it in items if isinstance(items, list) else []:
        if isinstance(it, dict):
            out.append({"text": str(it.get("text", "")) or json.dumps(it, sort_keys=True)[:120], "t": to_epoch(it.get("at")), "kind": _text(it.get("kind")),
                        "pick": _text(it.get("pick"))})
        else:
            out.append({"text": str(it), "t": None, "kind": None, "pick": None})
    return out


def find_manifest(bdir):
    p = os.path.join(bdir, "manifest.json")
    return p if os.path.isfile(p) else None


def latest_frames(bdir, root, cameras):
    """{camera name: newest saved colour frame} from the frame sidecars (cell-frame-v1) under <batch>/frames/, newest
    folder first, stopping once every camera the manifest names has one. A frame the pick record does not list yet
    (the look that chose the next phone) counts: the sidecar is written after its PNG."""
    fdir = os.path.join(bdir, "frames")
    try:
        names = sorted(os.listdir(fdir), reverse=True)[:FRAME_DIRS_MAX]
    except OSError:
        return {}, 0
    best, seen = {}, 0
    for pick in names:
        pdir = os.path.join(fdir, pick)
        try:
            files = sorted(f for f in os.listdir(pdir) if f.endswith(".json"))
        except OSError:
            continue
        for fn in files:
            doc = _json_memo(os.path.join(pdir, fn))
            png = os.path.join(pdir, fn[:-5] + ".png")
            if not isinstance(doc, dict) or not os.path.isfile(png):
                continue
            cam = _text(doc.get("camera"))
            if not cam:
                continue
            seen += 1
            meta = doc.get("meta") if isinstance(doc.get("meta"), dict) else {}
            cap = to_epoch(meta.get("capture_time_ns"))
            t = cap if cap is not None else to_epoch(doc.get("saved"))
            if t is None:
                continue
            if cam not in best or t > best[cam]["t"]:
                best[cam] = {"camera": cam, "serial": _text(meta.get("serial")), "t": t, "t_from_meta": cap is not None, "saved": to_epoch(doc.get("saved")),
                             "frame_number": meta.get("frame_number"), "look": _int(doc.get("look")), "pick": _text(doc.get("pick")), "name": os.path.basename(png),
                             "url": "/files/data/real/" + urllib.parse.quote(os.path.relpath(png, root))}
        if cameras and all(c in best for c in cameras):
            break
    return best, seen


def load_batch(bdir, root=None, with_frames=True):
    """Everything the page shows about one batch folder, or None without a readable manifest. Never raises on a
    bad file inside the folder: that file is skipped."""
    mpath = find_manifest(bdir)
    manifest = _json_memo(mpath) if mpath else None
    if not isinstance(manifest, dict):
        return None
    root = root or real_root()
    state = _json_memo(os.path.join(bdir, "state.json"))
    state = state if isinstance(state, dict) else {}
    picks = []
    pdir = os.path.join(bdir, "picks")
    try:
        names = sorted(os.listdir(pdir))
    except OSError:
        names = []
    for n in names:
        p = os.path.join(pdir, n)
        if n.endswith(".json") and re.search(r"-\d+\.json$", n) and os.path.isfile(p):
            rec = _json_memo(p)
            if isinstance(rec, dict):
                picks.append(pick_summary(rec, p))
    picks.sort(key=lambda s: (s["seq"] if s["seq"] is not None else 1 << 30, s["id"] or ""))
    status = _text(manifest.get("status")) or ""
    finished = status == "closed"
    sessions = manifest.get("sessions") if isinstance(manifest.get("sessions"), list) else []
    sess_start = to_epoch(_dig(sessions[-1], "start")) if sessions else None
    start = to_epoch(manifest.get("start"))
    end = to_epoch(manifest.get("end")) if finished else None
    reason, code = _text(manifest.get("stop_reason")) or "", _int(manifest.get("stop_code")) or 0
    if not finished:                          # open: a resumed batch still carries the earlier session's stop; state.json has this session's
        reason, code = "", 0
        ls = state.get("last_stop") if isinstance(state.get("last_stop"), dict) else {}
        ls_t = to_epoch(ls.get("at"))
        if ls and (ls.get("reason") or ls.get("code")) and (sess_start is None or ls_t is None or ls_t >= sess_start):
            reason, code = _text(ls.get("reason")) or "", _int(ls.get("code")) or 0
    recon = manifest.get("reconciliation") if isinstance(manifest.get("reconciliation"), dict) else None
    n_in = _int(manifest.get("input_count"))
    oitems = _operator_items(manifest)
    live = live_counts(picks, oitems)
    if recon is not None:                     # the batch end: the recorder's own reconciliation
        counts = {"correct": _int(recon.get("correct")), "wrong": _int(recon.get("wrong")), "on_brand_pads": _int(recon.get("on_brand_pads")),
                  "unknown": _int(recon.get("unknown")), "reject": _int(recon.get("reject")), "operator_items": _int(recon.get("operator_items")),
                  "not_placed": live["not_placed"]}
        diff, audited, line = _int(recon.get("difference")), bool(recon.get("audited")), _text(recon.get("line"))
        complete = recon.get("complete") is not False
    else:
        counts = dict(live, correct=None, wrong=None)
        diff = None if n_in is None else n_in - (live["on_brand_pads"] + live["unknown"] + live["reject"] + live["operator_items"])
        # the recorder's own running tally in state.json (every pick, and the operator items the manifest only gets at the end)
        # wins over the page's count from the pick records, which stays as the fallback and as the test's cross-check
        run = state.get("running") if state.get("format") == FORMAT_STATE and isinstance(state.get("running"), dict) else {}
        for k in ("on_brand_pads", "unknown", "reject", "operator_items"):
            if _int(run.get(k)) is not None:
                counts[k] = _int(run.get(k))
        if _int(run.get("left")) is not None:
            diff = _int(run.get("left"))
        audited, line, complete = False, None, True
    activity = [os.path.getmtime(mpath)] + [s["t"] for s in picks if s["t"]]
    st_t = to_epoch(state.get("updated"))
    if st_t:
        activity.append(st_t)
    cams = manifest.get("cameras") if isinstance(manifest.get("cameras"), dict) else {}
    cameras = [(str(name), _text(_dig(c, "serial"))) for name, c in cams.items()]
    frames, saved = ({}, 0)
    if with_frames:
        frames, saved = latest_frames(bdir, root, [c for c, _ in cameras])
        activity += [fr["saved"] or fr["t"] for fr in frames.values()]
    last = max((s for s in picks if s["t"]), key=lambda s: s["t"], default=None) or (picks[-1] if picks else None)
    return {"id": _text(manifest.get("batch")) or os.path.basename(bdir), "dir": bdir, "name": os.path.basename(bdir), "format": _text(manifest.get("format")),
            "format_ok": manifest.get("format") == FORMAT_MANIFEST, "status": status, "end_kind": _text(manifest.get("end_kind")),
            "start": start, "end": end, "commit": _text(_dig(manifest, "tree", "commit")), "dirty": _dig(manifest, "tree", "dirty"),
            "profile": _text(_dig(manifest, "profile", "hash")), "n_in": n_in, "counts": counts, "audited": audited, "complete": complete, "recon_line": line,
            "difference": diff, "stop_reason": reason, "stop_code": code, "operator_items": oitems, "finished": finished,
            "picks": len(picks), "last_pick": last, "cameras": cameras, "frames": frames, "frames_saved": saved,
            "activity": max(activity) if activity else None, "manifest_mtime": os.path.getmtime(mpath)}


def scan_cell(root=None):
    """The newest day's batches under data/real (newest start first) and the full detail of the newest one."""
    root = root or real_root()
    snap = {"root": root, "scanned": time.time(), "date": None, "batches": [], "newest": None, "error": None}
    try:
        days = sorted((d for d in os.listdir(root) if DATE_RE.match(d) and os.path.isdir(os.path.join(root, d))), reverse=True)
    except OSError as ex:
        snap["error"] = f"cannot read {os.path.relpath(root, REPO) if root.startswith(REPO) else root}: {ex.strerror or ex}"
        return snap
    for day in days:
        found = []
        try:
            names = sorted(os.listdir(os.path.join(root, day)))
        except OSError:
            continue
        for n in names:
            bdir = os.path.join(root, day, n)
            if os.path.isdir(bdir) and find_manifest(bdir):
                try:
                    b = load_batch(bdir, root, with_frames=False)
                except Exception as ex:                          # one bad batch never hides the others
                    log(f"cell page: {bdir}: {ex!r}")
                    continue
                if b:
                    b["date"] = day
                    found.append(b)
        if found:
            found.sort(key=lambda b: (b["start"] or b["manifest_mtime"], b["name"]))
            snap["date"], snap["batches"] = day, found
            try:
                snap["newest"] = load_batch(found[-1]["dir"], root)
                snap["newest"]["date"] = day
            except Exception as ex:
                snap["error"] = f"cannot read batch {found[-1]['name']}: {ex!r}"
            break
    return snap


CELL = Cached("cell", scan_cell, ttl=5.0)     # local files only: cheap, so it refreshes faster than the hub caches


def finish_line_ok(b):
    """True/False for a closed batch against 34 of 40 (scaled to its own input count); None while it runs or when
    the pad audit has not split correct from wrong (unless even every brand-pad phone is short of the line: False)."""
    if not b["finished"]:
        return None
    need = FINISH_BATCH_MIN if b["n_in"] in (None, FINISH_BATCH_N) else -(-FINISH_BATCH_MIN * b["n_in"] // FINISH_BATCH_N)
    if b["counts"]["correct"] is not None:
        return b["counts"]["correct"] >= need
    if b["counts"]["on_brand_pads"] is not None and b["counts"]["on_brand_pads"] < need:
        return False
    return None


def _t_html(t):
    return e(dt.datetime.fromtimestamp(t, dt.timezone.utc).strftime("%Y-%m-%d %H:%M:%S")) + " UTC" if t else "<span class='muted'>unknown</span>"


def _ago(t, now, red=False):
    """Age of a wall-clock time as text, red when the caller says it is stale."""
    if t is None:
        return "<span class='muted'>no time</span>"
    txt = age_text(max(0.0, now - t))
    return f"<span class='err' title='older than {int(FRAME_STALE_S)} s while the batch runs'>{txt}</span>" if red else txt


def batch_state_html(b, now):
    if b["stop_reason"] or b["stop_code"]:
        return "<span class='err'>stopped</span>"
    if b["end_kind"] == "exception":
        return "<span class='err'>ended by an exception</span>"
    if b["finished"]:
        return "<span class='ok'>finished</span>"
    if b["activity"] and now - b["activity"] > UNFINISHED_AFTER_S:
        return f"<span class='err' title='the manifest is still open and nothing was written for {age_text(now - b['activity'])}: the run ended without closing it'>unfinished</span>"
    return "<span class='warn'>running</span>"


def diff_html(b):
    d = b["difference"]
    if d is None:
        return "<span class='muted'>not computed</span>"
    if not b["finished"]:
        return f"{d} <span class='muted small'>(open while the batch runs)</span>"
    note = "" if b["complete"] else " <span class='small err'>incomplete: the run ended by an exception</span>"
    return ("<span class='ok'>0</span>" if d == 0 else f"<span class='err'>{d:+d}</span> <span class='small err'>does not reconcile</span>") + note


def _n(v):
    return "?" if v is None else str(v)


def counts_html(b):
    c = b["counts"]
    if c["correct"] is not None or c["wrong"] is not None:
        first = f"correct <b>{_n(c['correct'])}</b> · wrong <b>{_n(c['wrong'])}</b>"
    else:
        first = (f"on brand pads <b>{_n(c['on_brand_pads'])}</b> <span class='small muted'>(correct / wrong come from the operator's pad audit"
                 f"{' at the batch end' if not b['finished'] else ': not done for this batch'})</span>")
    rest = f"unknown <b>{_n(c['unknown'])}</b> · reject <b>{_n(c['reject'])}</b> · operator items <b>{_n(c['operator_items'])}</b>"
    other = f" · not placed <b>{c['not_placed']}</b>" if c.get("not_placed") else ""
    return f"{first} · {rest}{other} <span class='small muted'>({b['picks']} pick records)</span>"


def cell_batch_html(b, now):
    in_txt = f"<b>{b['n_in']}</b> <span class='small muted'>entered by the operator</span>" if b["n_in"] is not None else "<span class='err'>no operator count in the manifest</span>"
    stop = (f"<span class='err'><b>{e(b['stop_reason'] or '(no reason)')}</b>{' · code ' + e(b['stop_code']) if b['stop_code'] else ''}</span>" if b["stop_reason"] or b["stop_code"]
            else "<span class='muted'>not stopped</span>")
    lp = b["last_pick"]
    if lp:
        cyc = "?" if lp["cycle_s"] is None else "%.1f s" % lp["cycle_s"]
        last = (f"<b>{e(lp['id'] or '?')}</b> · {e(lp['outcome'] or '?')} · brand {e(lp['brand'] or '?')} · pad {e(lp['pad'] or '?')} · cycle {cyc} · {_ago(lp['t'], now)} ago")
    else:
        last = "<span class='muted'>no pick yet</span>"
    if b["operator_items"]:
        ops = ("<ul style='margin:4px 0 0 18px;padding:0'>" + "".join(
            "<li>" + e(o["text"]) + (" <span class='small muted'>" + e(o["kind"]) + "</span>" if o["kind"] else "")
            + (" <span class='small muted'>" + _t_html(o["t"]) + "</span>" if o["t"] else "") + "</li>" for o in b["operator_items"]) + "</ul>")
    else:
        n_ops = b["counts"]["operator_items"]
        ops = ("<span class='muted'>none</span>" if b["finished"] or not n_ops else
               f"<b>{n_ops}</b> <span class='muted'>so far; the recorder writes their text into the manifest at the batch end</span>")
    commit = (e(b["commit"][:10]) + (" <span class='warn'>dirty</span>" if b["dirty"] else "")) if b["commit"] else "<span class='err'>no commit in the manifest</span>"
    profile = e(b["profile"][:16]) if b["profile"] else "<span class='err'>no cell profile hash in the manifest</span>"
    fmt = "" if b["format_ok"] else f" <span class='err'>manifest format {e(b['format'] or 'missing')}, this page reads {FORMAT_MANIFEST}: figures may be wrong</span>"
    rows = [("batch", f"<b>{e(b['id'])}</b> {batch_state_html(b, now)} <span class='small muted'>folder {e(b.get('date', ''))}/{e(b['name'])}</span>{fmt}"),
            ("started", f"{_t_html(b['start'])} <span class='small muted'>({_ago(b['start'], now)} ago)</span>" + (f" · ended {_t_html(b['end'])}" if b["end"] else "")),
            ("tree · profile", f"commit <code>{commit}</code> · cell profile <code>{profile}</code>"),
            ("phones in", in_txt),
            ("so far", counts_html(b)),
            ("reconciliation", diff_html(b) + (f" <span class='small muted'>{e(b['recon_line'])}</span>" if b["recon_line"] else "")),
            ("last pick", last),
            ("stop", stop),
            ("operator items", ops)]
    return "<table>" + "".join(f"<tr><th style='width:9rem'>{k}</th><td>{v}</td></tr>" for k, v in rows) + "</table>"


def frame_stale(fr, b, now):
    return fr is None or (not b["finished"] and now - fr["t"] > FRAME_STALE_S)


def cell_frames_html(b, now):
    cams = list(b["cameras"])
    known = {c for c, _ in cams}
    cams += [(c, fr["serial"]) for c, fr in b["frames"].items() if c not in known]
    if not cams:
        return "<div class='muted'>no cameras in the manifest and no saved frame yet</div>"
    cards = []
    for cam, serial in cams:
        fr = b["frames"].get(cam)
        serial = (fr["serial"] if fr and fr["serial"] else serial)
        red = frame_stale(fr, b, now)
        title = f"{e(cam)} <code>{e(serial)}</code>" if serial else f"{e(cam)} <span class='small muted'>no serial (sim or not reported)</span>"
        if fr is None:
            body = f"<div class='{'err' if not b['finished'] else 'muted'}' style='padding:30px 0'>no frame saved yet</div>"
            cards.append(f"<div class='card'><div class='t'>{title}</div>{body}</div>")
            continue
        src = "capture time from the frame's last_meta" if fr["t_from_meta"] else "saved time (no capture_time_ns in last_meta)"
        cards.append(f"<div class='card'><div class='t'>{title}</div>"
                     f"<a href='{e(fr['url'])}'><img src='{e(fr['url'])}' loading='lazy' alt='{e(fr['name'])}'></a>"
                     f"<div class='small'>{_t_html(fr['t'])} · <b>{_ago(fr['t'], now, red=red)}</b> ago"
                     f"{' · #' + e(fr['frame_number']) if fr['frame_number'] is not None else ''}</div>"
                     f"<div class='small muted' title='{e(src)}'>{e(fr['pick'] or '')} {e(fr['name'])}</div></div>")
    return "<div class='cards'>" + "".join(cards) + "</div>"


def cell_day_html(snap, now):
    bs = snap["batches"]
    if not bs:
        return ""
    rows, day_correct, day_in, fin_correct, fin_in, unaudited = [], 0, 0, 0, 0, 0
    for b in sorted(bs, key=lambda b: (b["start"] or b["manifest_mtime"], b["name"]), reverse=True):
        c = b["counts"]["correct"]
        ok = finish_line_ok(b)
        n = b["n_in"]
        day_correct += c or 0
        day_in += n or 0
        if b["finished"]:
            if c is not None:
                fin_correct += c
                fin_in += n or 0
            else:
                unaudited += 1
        cls = "" if ok is None else ("ok" if ok else "err")
        flag = "" if ok is None else (" ok" if ok else f" <span class='small'>under {FINISH_BATCH_MIN} of {FINISH_BATCH_N}</span>")
        shown = (f"<b>{c}</b> / {_n(n)}" if c is not None
                 else f"<b>{_n(b['counts']['on_brand_pads'])}</b> on brand pads / {_n(n)} <span class='small muted'>(correct not audited)</span>")
        diff = b["difference"]
        dtxt = "" if diff is None or not b["finished"] else (" <span class='ok small'>reconciles</span>" if diff == 0 else f" <span class='err small'>diff {diff:+d}</span>")
        stop = f"{e(b['stop_reason'])}{' · ' + e(b['stop_code']) if b['stop_code'] else ''}"
        rows.append(f"<tr><td>{e(b['id'])}</td><td>{_t_html(b['start'])}</td><td>{batch_state_html(b, now)}</td>"
                    f"<td><span class='{cls}'>{shown}{flag}</span>{dtxt}</td><td class='small'>{stop}</td></tr>")
    rate = f"{100.0 * fin_correct / fin_in:.1f} %" if fin_in else "n/a"
    line = FINISH_DAY / FINISH_DAY_IN
    day_cls = "" if not fin_in else ("ok" if fin_correct / fin_in >= line else "err")
    waiting = f"; {unaudited} finished batch{'es' if unaudited != 1 else ''} waiting for the pad audit" if unaudited else ""
    return (f"<h2>Batches on {e(snap['date'])}</h2><div style='overflow:auto'><table><tr><th>batch</th><th>started</th><th>state</th><th>correct / in</th><th>stop</th></tr>{''.join(rows)}</table></div>"
            f"<div class='small' style='margin-top:6px'>audited so far today: <b>{fin_correct}</b> correct of <b>{fin_in}</b> in "
            f"<span class='{day_cls}'>({rate})</span>{waiting}. "
            f"<span class='muted'>Interim finish line: {FINISH_DAY} of {FINISH_DAY_IN} a day ({100.0 * line:.1f} %), no batch under {FINISH_BATCH_MIN} of {FINISH_BATCH_N} (PLAN.md, owner 2026-12-22).</span></div>")


def cell_panel_html(snap, now=None, data_age=None, err=None):
    """The /cell body for a scan snapshot (None while the first scan runs)."""
    now = now or time.time()
    if snap is None:
        return "<div class='muted'>loading</div>" + (f"<div class='err'>{e(err)}</div>" if err else "")
    head = (f"<div class='small muted'>read-only: this page opens no camera, takes no lock and starts nothing; it shows what the recorder wrote. "
            f"Scanned {age_html(data_age, stale_after=30)} ago{' · <span class=err>' + e(err) + '</span>' if err else ''}.</div>")
    if snap.get("error"):
        return head + f"<div class='err' style='margin-top:10px'>{e(snap['error'])}</div>"
    b = snap["newest"]
    if not b:
        return head + "<div class='muted' style='margin-top:10px'>No batch yet: nothing under data/real has a batch manifest.</div>"
    written = f"newest file written {_ago(b['activity'], now)} ago" if b["activity"] else "no file times"
    return (head + f"<div class='small muted'>{written}</div>" + cell_batch_html(b, now)
            + f"<h2>Latest colour frame per camera <span class='small muted'>(red past {int(FRAME_STALE_S)} s while the batch runs)</span></h2>" + cell_frames_html(b, now) + cell_day_html(snap, now))


def cell_html():
    snap, age, err = CELL.get()
    try:
        body = cell_panel_html(snap, data_age=age, err=err)
    except Exception as ex:
        body = f"<div class='err'>cell panel failed: {e(repr(ex))}</div>"
    return page("Live cell", f"<h1>Live cell</h1>{body}<div class='small muted' style='margin-top:8px'>refreshes every 10 s</div>",
                head="<meta http-equiv='refresh' content='10'>", current="cell")


def cell_row_html(snap, now=None, err=None):
    """The one-line Cell row of /status."""
    now = now or time.time()
    if snap is None:
        return "<span class='muted'>loading</span>"
    if snap.get("error"):
        return f"<span class='muted'>no batch folder yet</span> <span class='small muted'>({e(snap['error'])})</span>"
    b = snap["newest"]
    if not b:
        return "<span class='muted'>no batch recorded yet</span>"
    c = b["counts"]
    lp = b["last_pick"]
    stale = [fr for fr in b["frames"].values() if frame_stale(fr, b, now)]
    newest_fr = max((fr["t"] for fr in b["frames"].values()), default=None)
    missing = [c for c, _ in b["cameras"] if c not in b["frames"]]
    bad = len(stale) + (0 if b["finished"] else len(missing))
    frames = ((f"frames {len(b['frames'])} cam, newest {_ago(newest_fr, now)}" + (f", <span class='err'>{bad} stale or missing</span>" if bad else ""))
              if b["frames"] else "<span class='muted'>no frames yet</span>")
    diff = "" if b["difference"] is None or not b["finished"] else (" · difference <span class='ok'>0</span>" if b["difference"] == 0 else f" · difference <span class='err'>{b['difference']:+d}</span>")
    stop = f" · <span class='err'>stopped: {e(b['stop_reason'] or '')}{' (' + e(b['stop_code']) + ')' if b['stop_code'] else ''}</span>" if b["stop_reason"] or b["stop_code"] else ""
    good = f"{_n(c['correct'])} correct" if c["correct"] is not None else f"{_n(c['on_brand_pads'])} on brand pads"
    return (f"<a href='/cell'><b>{e(b['id'])}</b></a> {batch_state_html(b, now)} · {good} of "
            f"{_n(b['n_in'])} in{diff}{stop} · last pick {_ago(lp['t'], now) + ' ago' if lp else 'none'} · {frames}")


# --- HTML ---------------------------------------------------------------------------------------

CSS = """
.card.archived{opacity:.72}.card.archived:hover{opacity:1}details>summary{cursor:pointer;margin:14px 0 6px}
nav.site{display:flex;flex-wrap:wrap;align-items:center;gap:4px 18px;padding:8px 0;border-bottom:1px solid #30363d;margin-bottom:8px;font-size:1rem}
nav.site a{color:#c9d1d9;padding:4px 0;border-bottom:2px solid transparent}nav.site a:hover{text-decoration:none;color:#e6edf3}
nav.site a.cur{color:#e6edf3;font-weight:700;border-bottom-color:#58a6ff}
nav.site .planned{color:#6e7681;cursor:default}nav.site .planned small{font-size:.7rem;border:1px solid #30363d;border-radius:8px;padding:0 5px;margin-left:2px}
nav.site .badge{display:inline-block;min-width:1em;background:#1f6feb;color:#fff;border-radius:9px;font-size:.75rem;padding:0 6px;margin-left:3px;font-weight:600;vertical-align:1px}
button.opt{background:#21262d;color:#e6edf3;border:1px solid #58a6ff;border-radius:6px;padding:8px 12px;margin:4px 6px 0 0;cursor:pointer;font-size:.95rem}
.opts{display:flex;flex-wrap:wrap}input[type=text]{background:#0d1117;color:#e6edf3;border:1px solid #30363d;border-radius:6px;padding:8px;font-size:1rem}
.lab{display:inline-block;background:#30363d;border-radius:10px;padding:0 7px;font-size:.75rem;margin-right:3px}
.card.issue{padding:8px 10px}
.picks button .n{display:inline-block;min-width:1em;background:#1f6feb;color:#fff;border-radius:8px;font-size:.7rem;padding:0 4px;margin-left:4px}
body{font-family:system-ui,sans-serif;background:#0d1117;color:#e6edf3;margin:0;padding:0 12px 40px}
a{color:#58a6ff;text-decoration:none}a:hover{text-decoration:underline}
h1{font-size:1.4rem;margin:14px 0 6px}h2{font-size:1.1rem;margin:22px 0 8px;color:#8b949e}
.muted{color:#8b949e}.small{font-size:.85rem}
.cards{display:grid;grid-template-columns:repeat(auto-fill,minmax(290px,1fr));gap:12px}
.card{background:#161b22;border:1px solid #30363d;border-radius:8px;padding:10px}
.card img{width:100%;aspect-ratio:16/9;object-fit:cover;border-radius:4px;background:#000}
.card .t{font-weight:600;margin:6px 0 2px}
table{border-collapse:collapse;width:100%;font-size:.85rem}td,th{border:1px solid #30363d;padding:4px 6px;text-align:left;vertical-align:top}
th{background:#161b22}
video{width:100%;max-height:70vh;background:#000;border-radius:6px}
.picks{display:flex;flex-wrap:wrap;gap:6px;margin:10px 0}
.picks button{background:#21262d;color:#e6edf3;border:1px solid #30363d;border-radius:6px;padding:6px 9px;cursor:pointer;font-size:.9rem}
.picks button.ok{border-color:#3fb950}.picks button.skip{border-color:#d29922}.picks button.sel{background:#1f6feb}
pre{background:#161b22;border:1px solid #30363d;border-radius:6px;padding:8px;overflow:auto;font-size:.8rem;max-height:40vh;white-space:pre-wrap}
form.fb{background:#161b22;border:1px solid #30363d;border-radius:8px;padding:12px;margin:14px 0}
textarea{width:100%;box-sizing:border-box;min-height:90px;background:#0d1117;color:#e6edf3;border:1px solid #30363d;border-radius:6px;padding:8px;font-size:1rem}
label.sev{margin-right:14px}input[type=submit]{background:#238636;color:#fff;border:0;border-radius:6px;padding:10px 16px;font-size:1rem;cursor:pointer;margin-top:8px}
.ok{color:#3fb950}.warn{color:#d29922}.err{color:#f85149}
.row{display:flex;gap:10px;flex-wrap:wrap;align-items:center}
"""


# --- site menu: the same bar on every page, current page highlighted; plain HTML and CSS -----------

NAV_ITEMS = (("recordings", "Recordings", "/"), ("status", "Status", "/status"), ("decisions", "Decisions", "/decisions"),
             ("cell", "Cell", "/cell"), ("feedback", "Feedback log", "/feedback"))
NAV_PLANNED = ("Scenarios", "Compare")          # panels still to come: greyed out, no link


def site_nav(current=None, decisions_open=None):
    """<nav class='site'>: one link per page, the current one marked, the open decision count as a badge
    (none when the cache has nothing yet), then the planned panels greyed out. Wraps on a phone width."""
    items = []
    for key, label, href in NAV_ITEMS:
        badge = f" <span class='badge'>{int(decisions_open)}</span>" if key == "decisions" and decisions_open else ""
        if key == current:
            items.append(f"<a class='cur' href='{href}' aria-current='page'>{label}{badge}</a>")
        else:
            items.append(f"<a href='{href}'>{label}{badge}</a>")
    for label in NAV_PLANNED:
        items.append(f"<span class='planned' title='not built yet'>{label} <small>planned</small></span>")
    return "<nav class='site'>" + "".join(items) + "<span class='small muted' style='margin-left:auto'>tailnet only, no login</span></nav>"


def decisions_open_count():
    """Open needs-owner issues from the cache, without blocking; None when nothing is loaded yet."""
    try:
        issues, _age, _err = NEEDS_OWNER.get()
    except Exception:
        return None
    return len(issues) if issues is not None else None


def page(title, body, head="", current=None, home=False):
    """current: the menu key to highlight; home: the index itself, the one page without the back row."""
    back = ("" if home else
            '<div class="row" style="margin:8px 0 10px;gap:14px;font-size:1rem"><a href="/" style="font-weight:600">&#8592; All recordings</a> <a href="/feedback" class="small muted">feedback log</a></div>')
    return f"""<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>{html.escape(title)}</title><style>{CSS}</style>{head}</head><body>
{site_nav(current, decisions_open_count())}
{back}
{body}</body></html>"""


def e(x):
    return html.escape(str(x) if x is not None else "")


def rel(p):
    return "/files/" + urllib.parse.quote(os.path.relpath(p, REPO)) if p else ""


def rec_card_html(r):
    j = r["json"]
    pph = j.get("phones_per_hour")
    tree = (f"<div class='small muted'>made on tree {e(r['commit'] or 'unknown')}{' · ' + e(r['layout']) if r['layout'] else ''}</div>"
            + (f"<div class='small warn'>archived: {e(r['archived'])}</div>" if r["archived"] else ""))
    return f"""<div class="card{' archived' if r['archived'] else ''}"><a href="/rec/{e(urllib.parse.quote(r['name']))}">{'<img src="' + e(rel(r['poster'])) + '" alt="">' if r['poster'] else ''}</a>
<div class="t"><a href="/rec/{e(urllib.parse.quote(r['name']))}">{e(r['name'])}</a> <span class="muted small">{e(r['recorded'])}</span></div>
<div class="small">{e(r['scenario'] + (f' seed {r["seed"]}' if r['seed'] is not None else '') if r['scenario'] else 'pile ' + r['name'])}</div>
<div class="small">picks OK {e(j.get('picks_ok'))} of {e(j.get('picks'))}, skipped {e(j.get('skipped', 0))}, {e(f'{pph:.0f}' if isinstance(pph, (int, float)) else '?')} phones/h</div>
<div class="small muted">{len(r['picks'])} pick marks · {'highlight clip' if r['highlight'] else 'no highlight'} · {'log' if r['log'] else 'no log'}{e(f' · {r["size_mb"]:.0f} MB' if r['size_mb'] else ' · no mp4')}</div>{tree}</div>"""


def recordings_sections_html(recs):
    """Current recordings as cards, then the archived ones under a <details> (open when nothing is current)."""
    current, archived = classify_recordings(recs)
    cur = "".join(rec_card_html(r) for r in current) or "<div class='muted'>none yet: the baseline re-record after #21 fills this section</div>"
    arc = "".join(rec_card_html(r) for r in archived)
    out = (f"<h2>Current recordings <span class='small muted'>({len(current)}; made on the current layout, tree at or after {LAYOUT_COMMIT}, newest per scene)</span></h2>"
           f"<div class='cards'>{cur}</div>")
    if archived:
        out += (f"<details{' open' if not current else ''}><summary><h2 style='display:inline'>Archived recordings</h2> <span class='small muted'>({len(archived)}; an older tree, "
                f"no tree commit, or superseded; picks, feedback and issues are kept)</span></summary><div class='cards'>{arc}</div></details>")
    return out, len(current), len(archived)


def index_html():
    recs = recordings()
    sections, n_cur, n_arc = recordings_sections_html(recs)
    runs = scenario_runs()
    run_rows = "".join(
        f"<tr><td><a href=\"/scenario/{e(urllib.parse.quote(s['log']))}\">{e(s['log'])}</a></td><td class=\"muted\">{e(time.strftime('%Y-%m-%d %H:%M', time.localtime(s['mtime'])))}</td>"
        f"<td>{e(s['result'][len('RESULT scenario:'):].strip() if s['result'] else '(no RESULT scenario line)')}</td></tr>" for s in runs)
    tables = []
    for section, header, rows in edge_tables():
        trs = []
        for cells in rows:
            tds = []
            for i, c in enumerate(cells):
                hname = header[i].lower() if i < len(header) else ""
                if hname == "log" and os.path.isfile(os.path.join(REPO, "logs", c)):
                    tds.append(f"<td><a href=\"/scenario/{e(urllib.parse.quote(c))}\">{e(c)}</a></td>")
                else:
                    tds.append(f"<td>{e(c)}</td>")
            trs.append("<tr>" + "".join(tds) + "</tr>")
        tables.append(f"<h3 class='small muted'>{e(section)}</h3><div style='overflow:auto'><table><tr>" + "".join(f"<th>{e(h)}</th>" for h in header) + "</tr>" + "".join(trs) + "</table></div>")
    body = f"""<h1>Isaac cell: sorting recordings</h1>
<div class="muted small">{len(recs)} recordings in demo/ ({n_cur} current, {n_arc} archived), {len(runs)} scenario runs in logs/. Click a recording to play it and leave feedback; each observation becomes a GitHub issue labelled owner-feedback.</div>
{index_panels_html()}
{sections}
<h2>Scenario runs (logs/scenario-*.log)</h2><div style="overflow:auto"><table><tr><th>log</th><th>when</th><th>RESULT scenario</th></tr>{run_rows}</table></div>
<h2>results/area-11-edge-cases.md</h2>{''.join(tables) or '<div class="muted">no scenario tables found</div>'}"""
    return page("Isaac cell: sorting recordings", body, current="recordings", home=True)


def index_panels_html():
    """The hub panels above the recordings list; each fails alone."""
    out = []
    for name, fn in (("live status", status_panel_html), ("decisions", decisions_panel), ("open feedback", open_feedback_panel)):
        try:
            out.append(fn())
        except Exception as ex:
            out.append(f"<h2>{e(name)}</h2><div class='err small'>panel failed: {e(repr(ex))}</div>")
    return "".join(out)


def feedback_form(recording_name, pick_options=True, with_time=True):
    sev = "".join(f'<label class="sev"><input type="radio" name="severity" value="{s}" {"checked" if s == "note" else ""}> {s}</label>' for s in SEVERITIES)
    return f"""<form class="fb" method="post" action="/feedback" id="fb">
<input type="hidden" name="recording" value="{e(recording_name)}"><input type="hidden" name="t" id="fb_t" value="">
<div class="row"><b>Feedback</b> <span class="muted small" id="fb_where">on the whole recording</span>
{'<select name="pick" id="fb_pick"><option value="">whole recording</option></select>' if pick_options else '<input type="hidden" name="pick" value="">'}</div>
<textarea name="text" placeholder="What you saw, in a sentence or two." required></textarea>
<div>{sev}</div>
<input type="submit" value="Send to the work queue (GitHub issue)">
<div class="muted small">Appends to review/feedback.jsonl and opens an issue labelled owner-feedback{' with the RESULT block and a frame grab at the paused time' if with_time else ''}. Nothing else starts: the coordinating session replies on the issue first.</div>
</form>"""


def vlm_sidecar(name):
    """logs/<name>.vlm.json from review-vlm-v1.py (issue #56), else the newest logs/<name>.*.vlm.json, else None."""
    p = os.path.join(REPO, "logs", f"{name}.vlm.json")
    if not os.path.isfile(p):
        alt = sorted(glob.glob(os.path.join(REPO, "logs", glob.escape(name) + ".*.vlm.json")), key=os.path.getmtime, reverse=True)
        p = alt[0] if alt else None
    j = _read_json(p) if p else None
    return (p, j) if isinstance(j, dict) else (None, None)


def vlm_table(name):
    """'VLM notes' table for a recording page: one row per pick reviewed by the vision LLM."""
    p, j = vlm_sidecar(name)
    if not j:
        return ""
    rows = "".join(
        f"<tr><td><a href='?pick={e(pk.get('pick'))}'>pick {e(pk.get('pick'))}</a></td><td>{e(pk.get('status', ''))}</td>"
        f"<td class='{'warn' if pk.get('flag') else 'muted'}'>{'flag' if pk.get('flag') else '-'}</td><td>{e(pk.get('confidence'))}</td>"
        f"<td class='small'>{e(pk.get('note') or '')}</td></tr>" for pk in j.get("picks", []))
    model = ", ".join(str(m) for m in (j.get("model") or []))
    return (f"<h2>VLM notes <span class='small muted'>{e(os.path.basename(p))}: {e(model)}, {e(j.get('seconds_per_frame'))} s/frame, "
            f"{e(j.get('created', ''))}; a first opinion from a vision LLM, not truth</span></h2>"
            f"<div style='overflow:auto'><table><tr><th>pick</th><th>log</th><th>VLM</th><th>conf.</th><th>VLM notes</th></tr>{rows}</table></div>")


def rec_html(r):
    j = r["json"]
    blocks = pick_blocks(r["log"])
    picks = []
    for n, t in r["picks"]:
        v = pick_verdict(blocks["picks"].get(n, []))
        cls = "ok" if ": OK" in v else ("skip" if "SKIP" in v.upper() or "FAIL" in v.upper() else "")
        picks.append({"n": n, "t": round(t, 2), "label": f"pick {n}", "time": fmt_time(t), "verdict": v, "cls": cls})
    data = {"picks": picks, "blocks": {str(k): v for k, v in blocks["picks"].items()}, "head": blocks["head"], "tail": blocks["tail"],
            "mp4": rel(r["mp4"]), "highlight": rel(r["highlight"])}
    issues_html, data["issues"] = rec_issues_section(r)
    prev = [f for f in feedback_entries() if f.get("recording") == r["name"]]
    prev_html = "".join(
        f"<li class='small'><span class='muted'>{e(f.get('time', '')[:16])}</span> <b>{e(f.get('severity'))}</b>{e(f' pick {f["pick"]}' if f.get('pick') is not None else '')}{e(f' at {fmt_time(f["t"])}' if f.get('t') is not None else '')}: {e(f.get('text'))} "
        f"{('<a href=\"' + e(f['issue']) + '\">' + e(f['issue'].rsplit('/', 1)[-1] and '#' + f['issue'].rsplit('/', 1)[-1]) + '</a>') if f.get('issue') else '<span class=err>no issue</span>'}</li>" for f in reversed(prev))
    pph = j.get("phones_per_hour")
    nums = f"picks OK {e(j.get('picks_ok'))} of {e(j.get('picks'))}, skipped {e(j.get('skipped', 0))}, unknown {e(j.get('unknown', '?'))}, wrong pad {e(j.get('wrong_pad', '?'))}, {e(f'{pph:.0f}' if isinstance(pph, (int, float)) else '?')} phones/h, cycle {e(f'{j.get("cycle_s", 0):.1f}')} s, {e(j.get('n_phones', '?'))} phones, {e(f'{j.get("duration_s", 0):.0f}')} s of video at {e(r['fps'])} fps"
    body = f"""<h1>{e(r['name'])} <span class="muted small">{e(r['recorded'])}</span></h1>
<div>{e(r['subtitle'] or ('pile ' + r['name']))}{e(f' (seed {r["seed"]})' if r['seed'] is not None and 'seed' not in (r['subtitle'] or '') else '')}</div>
<div class="small">{tree_line_html(r)}{(" · <span class='warn'>archived</span>: " + e(r['archived'])) if r.get('archived') else ''}</div>
<div class="small muted">{nums}</div>
<div class="row small" style="margin:8px 0">{'<a href="#" id="src_full">full clip</a>' if r['mp4'] else '<span class=err>no mp4 for this recording</span>'} {'· <a href="#" id="src_hl">highlight clip</a>' if r['highlight'] else ''} {'· <a href="' + e(rel(r['log'])) + '">log</a>' if r['log'] else '· <span class=warn>no log found</span>'} {'· <a href="' + e(rel(r['poster'])) + '">poster</a>' if r['poster'] else ''}</div>
<video id="v" controls preload="metadata" playsinline {'poster="' + e(rel(r['poster'])) + '"' if r['poster'] else ''} {'src="' + e(rel(r['mp4'])) + '"' if r['mp4'] else ''}></video>
<div class="row small muted"><span id="clock">00:00</span> <span id="which">full clip</span></div>
<div class="picks" id="picks"></div>
<pre id="block">{e(chr(10).join(blocks['head'][-3:]) if blocks['head'] else ('no RESULT lines: ' + ('log missing' if not r['log'] else 'empty log')))}</pre>
<div id="pick_issues" class="small"></div>
{vlm_table(r['name'])}
{feedback_form(r['name'])}
{issues_html}
<h2>Earlier feedback on this recording</h2><ul>{prev_html or '<li class="muted small">none yet</li>'}</ul>
<script id="data" type="application/json">{json.dumps(data).replace('</', '<\\/')}</script>
<script>
const D=JSON.parse(document.getElementById('data').textContent);
const v=document.getElementById('v'),P=document.getElementById('picks'),B=document.getElementById('block'),S=document.getElementById('fb_pick'),W=document.getElementById('fb_where');
let sel=null;
function esc(s){{return String(s).replace(/[&<>"]/g,c=>({{'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}}[c]));}}
function pickIssues(n){{const I=document.getElementById('pick_issues');const hits=(D.issues||[]).filter(i=>i.picks.includes(n));
I.innerHTML=hits.length?('<b>Issues on pick '+n+':</b> '+hits.map(i=>'<a href="'+esc(i.url)+'">#'+i.number+'</a> <span class="muted">'+esc(i.state)+'</span> '+esc(i.title)+(i.reply?' <span class="muted">— '+esc(i.reply_by)+': '+esc(i.reply.slice(0,160))+'</span>':'')).join('<br>')):'<span class="muted">no issue on pick '+n+' yet</span>';}}
function show(n){{sel=n;B.textContent=(D.blocks[String(n)]||['no RESULT block for pick '+n]).join('\\n');S.value=String(n);W.textContent='on pick '+n;for(const b of P.children)b.classList.toggle('sel',Number(b.dataset.n)===n);pickIssues(n);}}
for(const p of D.picks){{const b=document.createElement('button');b.type='button';b.dataset.n=p.n;b.className=p.cls;b.title=p.verdict;b.textContent=p.label+' '+p.time;
const ni=(D.issues||[]).filter(i=>i.picks.includes(p.n)).length;if(ni){{const s=document.createElement('span');s.className='n';s.textContent=ni;s.title=ni+' issue(s) on this pick';b.appendChild(s);}}
b.onclick=()=>{{if(v.src.indexOf(D.highlight)>=0&&D.highlight!==D.mp4)setSrc(D.mp4);v.currentTime=p.t;v.pause();show(p.n);}};P.appendChild(b);
const o=document.createElement('option');o.value=p.n;o.textContent='pick '+p.n+(p.verdict?' ('+p.verdict+')':'');S.appendChild(o);}}
S.onchange=()=>{{const n=Number(S.value);if(S.value){{show(n);const p=D.picks.find(x=>x.n===n);if(p)v.currentTime=p.t;}}else{{sel=null;W.textContent='on the whole recording';for(const b of P.children)b.classList.remove('sel');}}}};
function fmt(t){{t=Math.max(0,Math.round(t));return String(Math.floor(t/60)).padStart(2,'0')+':'+String(t%60).padStart(2,'0');}}
v.ontimeupdate=()=>{{document.getElementById('clock').textContent=fmt(v.currentTime);}};
function setSrc(u){{const t=v.currentTime;v.src=u;document.getElementById('which').textContent=(u===D.highlight&&u!==D.mp4)?'highlight clip':'full clip';v.load();}}
const sf=document.getElementById('src_full'),sh=document.getElementById('src_hl');
if(sf)sf.onclick=(ev)=>{{ev.preventDefault();setSrc(D.mp4);}};if(sh)sh.onclick=(ev)=>{{ev.preventDefault();setSrc(D.highlight);}};
document.getElementById('fb').onsubmit=()=>{{document.getElementById('fb_t').value=(v.src.indexOf(D.highlight)>=0&&D.highlight!==D.mp4)?'':v.currentTime.toFixed(2);}};
const q=new URLSearchParams(location.search);if(q.get('pick'))show(Number(q.get('pick')));
if(q.get('t'))v.addEventListener('loadedmetadata',()=>{{v.currentTime=Number(q.get('t'));}},{{once:true}});
</script>"""
    return page(f"{r['name']}: recording", body, current="recordings")


def scenario_html(name, path):
    try:
        with open(path, errors="replace") as f:
            lines = [ln.rstrip() for ln in f if ln.startswith("RESULT")]
    except Exception as ex:
        lines = [f"(cannot read: {ex})"]
    result = next((ln for ln in lines if ln.startswith("RESULT scenario:")), "")
    prev = [f for f in feedback_entries() if f.get("recording") == name]
    prev_html = "".join(f"<li class='small'><span class='muted'>{e(f.get('time', '')[:16])}</span> <b>{e(f.get('severity'))}</b>: {e(f.get('text'))} "
                        f"{('<a href=\"' + e(f['issue']) + '\">#' + e(f['issue'].rsplit('/', 1)[-1]) + '</a>') if f.get('issue') else '<span class=err>no issue</span>'}</li>" for f in reversed(prev))
    body = f"""<h1>{e(name)} <span class="muted small">{e(time.strftime('%Y-%m-%d %H:%M', time.localtime(os.path.getmtime(path))))}</span></h1>
<div>{e(result or '(no RESULT scenario line: the run may have stopped early)')}</div>
<div class="small"><a href="{e(rel(path))}">full log</a> · {len(lines)} RESULT lines</div>
<pre style="max-height:60vh">{e(chr(10).join(lines))}</pre>
{feedback_form(name, pick_options=False, with_time=False)}
<h2>Earlier feedback on this run</h2><ul>{prev_html or '<li class="muted small">none yet</li>'}</ul>"""
    return page(f"{name}: scenario run", body, current="recordings")


def feedback_html():
    items = feedback_entries()
    rows = "".join(
        f"<tr><td class='muted'>{e(f.get('time', '')[:16])}</td><td><a href=\"/{'scenario' if str(f.get('recording', '')).startswith('scenario-') else 'rec'}/{e(urllib.parse.quote(str(f.get('recording', ''))))}\">{e(f.get('recording'))}</a></td>"
        f"<td>{e(f.get('pick') if f.get('pick') is not None else '')}</td><td>{e(fmt_time(f['t']) if f.get('t') is not None else '')}</td><td>{e(f.get('severity'))}</td><td>{e(f.get('text'))}</td>"
        f"<td>{('<a href=\"' + e(f['issue']) + '\">#' + e(f['issue'].rsplit('/', 1)[-1]) + '</a>') if f.get('issue') else '<span class=err>none</span>'}</td>"
        f"<td>{('<a href=\"/files/' + e(urllib.parse.quote(f['grab'])) + '\">frame</a>') if f.get('grab') else ''}</td><td class='err small'>{e('; '.join(f.get('errors') or []))}</td></tr>" for f in reversed(items))
    body = f"""<h1>Feedback log <span class="muted small">review/feedback.jsonl, {len(items)} entries</span></h1>
<div style="overflow:auto"><table><tr><th>when</th><th>recording</th><th>pick</th><th>time</th><th>severity</th><th>observation</th><th>issue</th><th>frame</th><th>errors</th></tr>{rows}</table></div>"""
    return page("Feedback log", body, current="feedback")


def submitted_html(entry):
    if entry.get("error"):
        return page("Feedback not sent", f"<h1 class='err'>Not sent</h1><div>{e(entry['error'])}</div><div><a href='javascript:history.back()'>back</a></div>")
    rec = entry["recording"]
    back = f"/{'scenario' if rec.startswith('scenario-') else 'rec'}/{urllib.parse.quote(rec)}" + (f"?t={entry['t']}" if entry.get("t") is not None else "") + (f"{'&' if entry.get('t') is not None else '?'}pick={entry['pick']}" if entry.get("pick") is not None else "")
    issue = entry.get("issue")
    num = issue.rsplit("/", 1)[-1] if issue else None
    body = f"""<h1>{'Feedback sent' if issue else 'Feedback recorded, issue not opened'}</h1>
<div class="card"><div><b>{e(entry['severity'])}</b> on <a href="{e(back)}">{e(rec)}</a>{e(f' pick {entry["pick"]}' if entry.get('pick') is not None else '')}{e(f' at {fmt_time(entry["t"])}' if entry.get('t') is not None else '')}</div>
<blockquote>{e(entry['text'])}</blockquote>
<div>{('GitHub issue <a href="' + e(issue) + '"><b>#' + e(num) + '</b></a> (' + e(issue) + '), labels ' + e(', '.join(entry.get('labels', [])))) if issue else '<span class="err">gh issue create failed; the line is in review/feedback.jsonl</span>'}</div>
{('<div><img src="/files/' + e(urllib.parse.quote(entry['grab'])) + '" style="max-width:100%;margin-top:8px;border-radius:6px" alt="frame grab"><div class="small muted">' + e(entry['grab']) + '</div></div>') if entry.get('grab') else ''}
{('<div class="err small">' + e('; '.join(entry['errors'])) + '</div>') if entry.get('errors') else ''}
<div style="margin-top:12px;display:flex;gap:16px;flex-wrap:wrap"><a href="{e(back)}" style="font-weight:600">&#8592; back to this recording</a> <a href="/" style="font-weight:600">&#8592; all recordings</a> <a href="/feedback" class="small muted">feedback log</a></div></div>"""
    return page("Feedback sent" if issue else "Feedback recorded", body, current="feedback")


# --- HTTP -----------------------------------------------------------------------------------------

TYPES = {".mp4": "video/mp4", ".jpg": "image/jpeg", ".jpeg": "image/jpeg", ".png": "image/png", ".json": "application/json; charset=utf-8",
         ".log": "text/plain; charset=utf-8", ".txt": "text/plain; charset=utf-8", ".md": "text/plain; charset=utf-8", ".csv": "text/plain; charset=utf-8",
         ".svg": "image/svg+xml", ".gif": "image/gif", ".webm": "video/webm"}


class Handler(BaseHTTPRequestHandler):
    server_version = "isaac-review/1"

    def log_message(self, fmt, *args):
        sys.stdout.write("%s %s %s\n" % (time.strftime("%Y-%m-%d %H:%M:%S"), self.client_address[0], fmt % args))
        sys.stdout.flush()

    def _send_html(self, text, code=200):
        data = text.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(data)

    def _not_found(self, what="not found"):
        self._send_html(page("Not found", f"<h1>404</h1><div class='muted'>{e(what)}</div>"), 404)

    def _safe_file(self, urlpath):
        """Absolute path of a file under demo/, figures/ or logs/, or None."""
        relp = urllib.parse.unquote(urlpath[len("/files/"):])
        if not relp or relp.startswith("/") or "\x00" in relp:
            return None
        parts = os.path.normpath(relp).split(os.sep)
        if ".." in parts:
            return None
        if parts[0] in SERVED:
            root = os.path.realpath(os.path.join(REPO, parts[0]))
        elif tuple(parts[:2]) == REAL_ROOT_PARTS and parts[-1].lower().endswith(".png"):
            root = os.path.realpath(os.path.join(REPO, *REAL_ROOT_PARTS))        # the recorder's saved frames: PNG only, nothing else under data/
        else:
            return None
        full = os.path.realpath(os.path.join(REPO, *parts))
        if not full.startswith(root + os.sep) or not os.path.isfile(full):
            return None
        return full

    def _send_file(self, full):
        size = os.path.getsize(full)
        ctype = TYPES.get(os.path.splitext(full)[1].lower(), "application/octet-stream")
        start, end = 0, size - 1
        rng = self.headers.get("Range")
        partial = False
        if rng:
            m = re.fullmatch(r"bytes=(\d*)-(\d*)", rng.strip())
            if not m or (not m.group(1) and not m.group(2)):
                self.send_response(416)
                self.send_header("Content-Range", f"bytes */{size}")
                self.end_headers()
                return
            if m.group(1):
                start = int(m.group(1))
                if m.group(2):
                    end = min(int(m.group(2)), size - 1)
            else:
                start = max(0, size - int(m.group(2)))
            if start > end or start >= size:
                self.send_response(416)
                self.send_header("Content-Range", f"bytes */{size}")
                self.end_headers()
                return
            partial = True
        length = end - start + 1
        self.send_response(206 if partial else 200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(length))
        self.send_header("Accept-Ranges", "bytes")
        self.send_header("Last-Modified", self.date_time_string(os.path.getmtime(full)))
        if partial:
            self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
        self.end_headers()
        if self.command == "HEAD":
            return
        with open(full, "rb") as f:
            f.seek(start)
            left = length
            while left > 0:
                chunk = f.read(min(1 << 20, left))
                if not chunk:
                    break
                try:
                    self.wfile.write(chunk)
                except (BrokenPipeError, ConnectionResetError):
                    return
                left -= len(chunk)

    def do_HEAD(self):
        self.do_GET()

    def do_GET(self):
        path = urllib.parse.urlsplit(self.path).path
        try:
            if path == "/":
                return self._send_html(index_html())
            if path == "/feedback":
                return self._send_html(feedback_html())
            if path == "/status":
                return self._send_html(status_html())
            if path == "/cell":
                return self._send_html(cell_html())
            if path == "/decisions":
                return self._send_html(decisions_html())
            if path == "/decisions/done":
                q = urllib.parse.parse_qs(urllib.parse.urlsplit(self.path).query)
                res = DECIDED.get((q.get("k") or [""])[0])
                return self._send_html(decided_html(res)) if res else self._not_found("no recent decision")
            if path == "/feedback/sent":
                q = urllib.parse.parse_qs(urllib.parse.urlsplit(self.path).query)
                entry = SENT.get((q.get("k") or [""])[0])
                if entry is None:
                    prev = feedback_entries()
                    entry = prev[-1] if prev else None
                return self._send_html(submitted_html(entry)) if entry else self._not_found("no recent feedback")
            if path.startswith("/rec/"):
                r = recording(urllib.parse.unquote(path[len("/rec/"):]))
                return self._send_html(rec_html(r)) if r else self._not_found("no such recording")
            if path.startswith("/scenario/"):
                name = urllib.parse.unquote(path[len("/scenario/"):])
                p = scenario_log(name)
                return self._send_html(scenario_html(name, p)) if p else self._not_found("no such scenario log")
            if path.startswith("/files/"):
                full = self._safe_file(path)
                return self._send_file(full) if full else self._not_found("only demo/, figures/, logs/ and the PNG frames under data/real/ are served")
            if path == "/health":
                return self._send_html("ok")
            return self._not_found()
        except (BrokenPipeError, ConnectionResetError):
            return
        except Exception as ex:
            self.log_message("error on %s: %r", path, ex)
            self._send_html(page("Error", f"<h1 class='err'>Server error</h1><pre>{e(repr(ex))}</pre>"), 500)

    def _redirect(self, location):
        self.send_response(303)
        self.send_header("Location", location)
        self.send_header("Content-Length", "0")
        self.end_headers()

    def do_POST(self):
        path = urllib.parse.urlsplit(self.path).path
        if path not in ("/feedback", "/decide"):
            return self._not_found()
        try:
            n = int(self.headers.get("Content-Length") or 0)
        except ValueError:
            n = 0
        if n > 64 * 1024:
            return self._send_html(page("Too large", "<h1 class='err'>Feedback too large</h1>"), 413)
        raw = self.rfile.read(n).decode("utf-8", errors="replace")
        form = {k: v[0] for k, v in urllib.parse.parse_qs(raw, keep_blank_values=True).items()}
        if path == "/decide":
            try:
                res = submit_decision(form)
            except Exception as ex:
                self.log_message("decision error: %r", ex)
                res = {"error": f"server error: {ex!r}"}
            self.log_message("decision #%s -> %s %s", form.get("issue"), res.get("comment_url"), res.get("error") or "; ".join(res.get("errors") or []))
            if res.get("error"):
                return self._send_html(decided_html(res), 400)
            token = secrets.token_urlsafe(8)
            DECIDED[token] = res
            while len(DECIDED) > 50:
                DECIDED.pop(next(iter(DECIDED)))
            return self._redirect(f"/decisions/done?k={token}")
        try:
            entry = submit_feedback(form)
        except Exception as ex:
            self.log_message("feedback error: %r", ex)
            entry = {"error": f"server error: {ex!r}"}
        self.log_message("feedback %s pick %s -> %s %s", form.get("recording"), form.get("pick"), entry.get("issue"), entry.get("error") or "")
        if entry.get("error"):
            return self._send_html(submitted_html(entry), 400)
        # Post/Redirect/Get: show the result on a GET page so the browser's back gesture goes
        # recording -> list, never "resubmit the form?" and never out of the site.
        token = secrets.token_urlsafe(8)
        SENT[token] = entry
        while len(SENT) > 50:
            SENT.pop(next(iter(SENT)))
        self.send_response(303)
        self.send_header("Location", f"/feedback/sent?k={token}")
        self.send_header("Content-Length", "0")
        self.end_headers()


def warm_caches():
    """Start a periodic refresh of every hub cache (first fetch at once), so the pages always have data
    at most ttl + fetch time old, whether or not anyone has asked in the meantime."""
    for c in HUB_CACHES:
        c.start_periodic()


HUB_CACHES = [HUB_ISSUES, NEEDS_OWNER, VM_STATUS, CI_STATUS, CELL]


def main(argv=None):
    global BASE_URL
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=PORT)
    a = ap.parse_args(argv)
    ip = tailscale_ip()
    if not ip:
        print("RESULT refusing to start: no Tailscale IPv4 address (`tailscale ip -4` gave nothing); the page binds to the tailnet only", file=sys.stderr)
        return 3
    BASE_URL = f"http://{ip}:{a.port}"
    os.chdir(REPO)
    srv = ThreadingHTTPServer((ip, a.port), Handler)
    srv.daemon_threads = True
    warm_caches()
    print(f"RESULT review page: {BASE_URL}/ (Tailscale only); serving {', '.join(SERVED)} from {REPO}; feedback -> {os.path.relpath(FEEDBACK, REPO)} and {GH_REPO} issues; {len(recordings())} recordings", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
