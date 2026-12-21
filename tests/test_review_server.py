"""Unit tests for review/review-server-v1.py on fixtures: no socket, no gh, no ssh.

The module is loaded from its file (the name has a hyphen); loading it has no side effects.
"""
import importlib.util
import io
import json
import os
import time
from email.message import Message

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
SERVER = os.path.join(os.path.dirname(HERE), "review", "review-server-v1.py")


@pytest.fixture(scope="module")
def rs():
    spec = importlib.util.spec_from_file_location("review_server_v1", SERVER)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


# --- recordings and logs ---------------------------------------------------------------------

LOG = """INFO something
RESULT start: 3 phones
RESULT try 1: /World/phones/phone_1 (pixel_3 -> unknown) at (0, 0)
RESULT   phase descend 0.7 s
RESULT pick 1: /World/phones/phone_1 (pixel_3) -> google: OK, 9.2 s, , stack 1
RESULT try 2: /World/phones/phone_2 (nexus_5 -> unknown) at (0, 0)
RESULT pick 2: /World/phones/phone_2 (nexus_5) -> unknown: SKIPPED at the hover, 3.1 s, covered
RESULT clean-up: nothing left
"""


def test_pick_blocks_and_verdict(rs, tmp_path):
    log = tmp_path / "demo-record-x.log"
    log.write_text(LOG)
    b = rs.pick_blocks(str(log))
    assert b["head"] == ["RESULT start: 3 phones"]
    assert sorted(b["picks"]) == [1, 2]
    assert b["picks"][1][0].startswith("RESULT try 1:") and b["picks"][1][-1].startswith("RESULT pick 1:") and len(b["picks"][1]) == 3
    assert b["tail"] == ["RESULT clean-up: nothing left"]
    assert rs.pick_verdict(b["picks"][1]) == "pixel_3 -> google: OK"
    assert rs.pick_verdict(b["picks"][2]).endswith("SKIPPED at the hover")


def test_pick_blocks_missing_log(rs):
    assert rs.pick_blocks(None) == {"head": [], "picks": {}, "tail": []}


def test_fmt_time(rs):
    assert rs.fmt_time(0) == "00:00" and rs.fmt_time(304.12) == "05:04" and rs.fmt_time(3600) == "60:00"


def test_area_label(rs):
    assert rs.area_label("scn-clutter", "clutter") == "area-11"
    assert rs.area_label("drops20", "") == "area-4"
    assert rs.area_label("scenario-dim-100.log", "dim") == "area-11"
    assert rs.area_label("something-else", "") is None


# --- static files: only demo/, figures/ and logs/, with ranges ------------------------------------

class FakeHandler:
    """The Handler's file methods on a fake request: no socket."""

    def __new__(cls, rs, path, rng=None, cmd="GET"):
        h = rs.Handler.__new__(rs.Handler)
        h.path, h.command, h.headers, h.client_address = path, cmd, Message(), ("test", 0)
        if rng:
            h.headers["Range"] = rng
        h.wfile, h.out = io.BytesIO(), []
        h.send_response = lambda code, msg=None: h.out.append(("status", code))
        h.send_header = lambda k, v: h.out.append((k, v))
        h.end_headers = lambda: None
        return h


def test_safe_file_refuses_everything_but_the_three_folders(rs):
    h = FakeHandler(rs, "/")
    assert h._safe_file("/files/demo/poster-high40.jpg") is None or h._safe_file("/files/demo/poster-high40.jpg").endswith("demo/poster-high40.jpg")
    for bad in ("/files/../CLAUDE.md", "/files/demo/../../CLAUDE.md", "/files/cell/sorting.py", "/files/review/feedback.jsonl", "/files/", "/files/demo/%2e%2e/CLAUDE.md"):
        assert h._safe_file(bad) is None, bad


def test_range_requests(rs, tmp_path, monkeypatch):
    repo = tmp_path
    (repo / "demo").mkdir()
    data = bytes(range(256)) * 4
    (repo / "demo" / "clip.mp4").write_bytes(data)
    monkeypatch.setattr(rs, "REPO", str(repo))
    h = FakeHandler(rs, "/files/demo/clip.mp4", "bytes=100-199")
    full = h._safe_file(h.path)
    assert full and full.endswith("clip.mp4")
    h._send_file(full)
    assert ("status", 206) in h.out and ("Content-Range", "bytes 100-199/1024") in h.out and h.wfile.getvalue() == data[100:200]
    h = FakeHandler(rs, "/files/demo/clip.mp4", "bytes=-24")
    h._send_file(full)
    assert ("Content-Range", "bytes 1000-1023/1024") in h.out and h.wfile.getvalue() == data[-24:]
    h = FakeHandler(rs, "/files/demo/clip.mp4")
    h._send_file(full)
    assert ("status", 200) in h.out and ("Accept-Ranges", "bytes") in h.out and h.wfile.getvalue() == data
    h = FakeHandler(rs, "/files/demo/clip.mp4", "bytes=5000-")
    h._send_file(full)
    assert ("status", 416) in h.out and h.wfile.getvalue() == b""


# --- panel 1: issues per recording and pick ---------------------------------------------------------

def gh_issue(number, title, body="", state="OPEN", labels=("owner-feedback",), comments=()):
    return {"number": number, "title": title, "body": body, "state": state, "url": f"https://github.com/x/y/issues/{number}",
            "labels": [{"name": l} for l in labels], "updatedAt": "2026-12-19T20:00:00Z", "createdAt": "2026-12-19T19:00:00Z",
            "comments": [{"author": {"login": a}, "body": b, "createdAt": "2026-12-19T21:00:00Z", "url": f"https://github.com/x/y/issues/{number}#c"} for a, b in comments]}


def test_slim_issue_picks_and_reply(rs):
    it = rs.slim_issue(gh_issue(54, "feedback: scn-drop_30 pick 2: looks dropped", "body mentions pick 7 and Pick 12", comments=[("guy", "x" * 500)]))
    assert it["picks"] == [2, 7, 12]
    assert it["reply"]["author"] == "guy" and len(it["reply"]["body"]) == 300 and it["n_comments"] == 1
    assert rs.slim_issue(gh_issue(1, "no picks"))["reply"] is None


def test_issues_for_matches_by_title_backticks_and_scenario_word(rs):
    issues = [rs.slim_issue(x) for x in (
        gh_issue(54, "feedback: scn-drop_30 pick 2: looks dropped"),
        gh_issue(57, "area-4: pick pose unreachable: drop_30 seed 100 pick 8", labels=("run-audit",)),
        gh_issue(50, "feedback: high40 pick 55: test"),
        gh_issue(60, "unrelated: a full table of options", "the full run"),
        gh_issue(61, "about the full recording", "see `full` and its log"),
        gh_issue(62, "high400 is not high40x", "mentions high400 only"),
    )]
    assert [i["number"] for i in rs.issues_for(issues, "scn-drop_30", "drop_30")] == [54, 57]
    assert [i["number"] for i in rs.issues_for(issues, "high40", "")] == [50]
    assert [i["number"] for i in rs.issues_for(issues, "full", "")] == [61]      # bare "full" never matches


def test_cached_never_blocks_and_keeps_old_value_on_error(rs):
    calls = []

    def fn():
        calls.append(1)
        time.sleep(0.3)                                # a slow gh
        if len(calls) == 2:
            raise RuntimeError("gh offline")
        return {"n": len(calls)}

    c = rs.Cached("t", fn, ttl=1e9)
    t0 = time.monotonic()
    v, age, err = c.get()
    assert time.monotonic() - t0 < 0.1 and v is None and age is None   # returns at once, refresh in the background
    v, age, err = c.wait(5)
    assert v == {"n": 1} and err is None and age is not None
    c.get(force=True)
    v, age, err = c.wait(5)                            # second refresh fails: old value kept, error reported
    assert v == {"n": 1} and "gh offline" in err
    c.get(force=True)
    v, age, err = c.wait(5)
    assert v == {"n": 3} and err is None


def test_issue_card_and_rec_section_without_gh(rs, monkeypatch):
    it = rs.slim_issue(gh_issue(54, "feedback: scn-drop_30 pick 2: looks dropped", comments=[("guy", "triage: by design")]))
    html = rs.issue_card_html(it, show_picks=True)
    assert "#54" in html and "triage: by design" in html and "picks 2" in html
    monkeypatch.setattr(rs, "HUB_ISSUES", rs.Cached("none", lambda: [it], ttl=1e9))
    rs.HUB_ISSUES.wait(5)
    section, rows = rs.rec_issues_section({"name": "scn-drop_30", "scenario": "drop_30"})
    assert rows and rows[0]["number"] == 54 and rows[0]["picks"] == [2] and "Issues from this recording" in section
    section, rows = rs.rec_issues_section({"name": "heap20", "scenario": ""})
    assert rows == [] and "none yet" in section


# --- panel 3 of the plan: decision queue (needs-owner issues with one-tap answers) -------------------

def test_parse_options(rs):
    body = "Question text.\n\n## Options\n- cap 8 plus a second unknown bin\n- flatter pads (two stacks per brand)\n\n- a wider pad\nNot an option.\n"
    assert rs.parse_options(body) == ["cap 8 plus a second unknown bin", "flatter pads (two stacks per brand)", "a wider pad"]
    assert rs.parse_options("**Choices:**\n* yes\n1. no\n2) later\n") == ["yes", "no", "later"]
    assert rs.parse_options("no heading\n- not an option\n") == []
    assert rs.parse_options("") == [] and rs.parse_options(None) == []


def test_decisions_page_and_submit_without_gh(rs, monkeypatch, tmp_path):
    it = rs.slim_issue(gh_issue(2, "area-11: stack cap", "## Options\n- cap 8\n- cap 12\n", labels=("needs-owner", "area-11")))
    it["options"] = rs.parse_options("## Options\n- cap 8\n- cap 12\n")
    monkeypatch.setattr(rs, "NEEDS_OWNER", rs.Cached("no", lambda: [it], ttl=1e9))
    monkeypatch.setattr(rs, "HUB_ISSUES", rs.Cached("hi", lambda: [], ttl=1e9))
    rs.NEEDS_OWNER.wait(5)
    html = rs.decisions_html()
    assert "#2" in html and "cap 8" in html and "cap 12" in html and "name='answer'" in html
    assert "Decisions waiting" in rs.decisions_panel()

    calls = []

    def fake_gh_run(args, body=None, timeout=60):
        calls.append((list(args), body))
        return True, ("https://github.com/x/y/issues/2#issuecomment-1" if args[1] == "comment" else "")

    monkeypatch.setattr(rs, "gh_run", fake_gh_run)
    monkeypatch.setattr(rs, "DECISIONS", str(tmp_path / "decisions.jsonl"))
    res = rs.submit_decision({"issue": "2", "answer": " cap 8 "})
    assert res["comment_url"].endswith("#issuecomment-1") and res["label_removed"] and res["errors"] == []
    assert calls[0][0][:3] == ["issue", "comment", "2"] and "cap 8" in calls[0][1] and "Owner decision" in calls[0][1]
    assert calls[1][0] == ["issue", "edit", "2", "--remove-label", "needs-owner"]
    line = json.loads((tmp_path / "decisions.jsonl").read_text().splitlines()[-1])
    assert line["issue"] == 2 and line["answer"] == "cap 8"
    assert rs.submit_decision({"issue": "x", "answer": "y"})["error"].startswith("bad issue")
    assert rs.submit_decision({"issue": "2", "answer": "  "})["error"] == "empty answer"
    assert "Answer posted" in rs.decided_html(res)

    def failing_gh_run(args, body=None, timeout=60):
        return False, "gh: offline"

    monkeypatch.setattr(rs, "gh_run", failing_gh_run)
    res = rs.submit_decision({"issue": "2", "answer": "cap 12"})
    assert res["comment_url"] is None and not res["label_removed"] and "offline" in res["errors"][0]
    assert "not posted" in rs.decided_html(res)


# --- panel 4 of the plan: live status -------------------------------------------------------------------

def test_lock_status_and_queue(rs, tmp_path):
    root = tmp_path / "locks"
    (root / "gpu").mkdir(parents=True)
    (root / "gpu" / "owner").write_text("issue-4-gpu-leak 2026-12-19T20:42:18+00:00 pid 1073094\n")
    (root / "gpu.queue").mkdir()
    now_ns = int(time.time() * 1e9)
    (root / "gpu.queue" / f"{now_ns - 120 * 10**9}-1-scenario-clutter-100").write_text("")
    (root / "gpu.queue" / f"{now_ns - 30 * 10**9}-2-issue-1-quad").write_text("")
    (root / "camera").mkdir()                       # held, but no owner file
    st = rs.lock_status(str(root))
    assert st["gpu"]["held"] == {"owner": "issue-4-gpu-leak", "since": "2026-12-19 20:42:18", "pid": 1073094}
    assert [q["owner"] for q in st["gpu"]["queue"]] == ["scenario-clutter-100", "issue-1-quad"] and 115 < st["gpu"]["queue"][0]["age_s"] < 130
    assert st["controller"] == {"held": None, "queue": []}
    assert st["camera"]["held"]["owner"] == "(no owner file)"
    # the shell lock scripts write '<owner> <time>' with no pid
    assert rs.parse_owner("scenario-two_piles-100 2026-12-19T22:31:30+00:00") == {"owner": "scenario-two_piles-100", "since": "2026-12-19 22:31:30", "pid": None}


def test_newest_log_last_result(rs, tmp_path):
    (tmp_path / "old.log").write_text("RESULT old\n")
    time.sleep(0.02)
    (tmp_path / "new.log").write_text("noise\nRESULT first\nRESULT last one: 10/10\ntrailing\n")
    os.utime(tmp_path / "old.log", (1, 1))
    lg = rs.newest_log(str(tmp_path))
    assert lg["name"] == "new.log" and lg["last"] == "RESULT last one: 10/10" and lg["age_s"] < 5
    assert rs.newest_log(str(tmp_path / "empty")) is None


def test_parse_vm_report_and_cost(rs):
    text = ("@owner\nscenario-high40@prescan 2026-12-19T20:36:15+00:00 pid 33808\n@queue\n1797712942279778137-5-x-y\n@log\n"
            "/home/guy/code/isaac-tests/logs/scenario-high40.log\n42\nRESULT scenario: high40 seed 103: picks_ok 30/31\n@gpu\n97 %, 10000 MiB, 49140 MiB\n@up\nup 2 hours\n")
    rep = rs.parse_vm_report(text)
    assert rep["held"]["owner"] == "scenario-high40@prescan" and rep["held"]["pid"] == 33808
    assert rep["queue"][0]["owner"] == "x-y"
    assert rep["log"] == {"name": "scenario-high40.log", "age_s": 42.0, "last": "RESULT scenario: high40 seed 103: picks_ok 30/31"}
    assert rep["gpu"].startswith("97 %") and rep["up"] == "2 hours"
    empty = rs.parse_vm_report("@owner\n@queue\n@log\n\n@gpu\n@up\n")
    assert empty["held"] is None and empty["queue"] == [] and empty["log"] is None
    import datetime as dt
    hours, usd = rs.vm_cost(rs.VM_START + dt.timedelta(hours=10))
    assert hours == 10 and abs(usd - 5.067) < 1e-9
    assert rs.vm_cost(rs.VM_START - dt.timedelta(hours=1)) == (0.0, 0.0)


def test_status_panel_without_ssh_or_gh(rs, monkeypatch, tmp_path):
    monkeypatch.setattr(rs, "LOCKS_DIR", str(tmp_path / "nolocks"))
    monkeypatch.setattr(rs, "REPO", str(tmp_path))
    (tmp_path / "logs").mkdir()
    (tmp_path / "logs" / "a.log").write_text("RESULT done: 3/3\n")
    monkeypatch.setattr(rs, "VM_STATUS", rs.Cached("vm", lambda: (_ for _ in ()).throw(RuntimeError("unreachable: timed out")), ttl=1e9))
    monkeypatch.setattr(rs, "CI_STATUS", rs.Cached("ci", lambda: {"status": "completed", "conclusion": "success", "displayTitle": "x", "url": "https://ci", "updatedAt": "2026-12-19T20:00:00Z"}, ttl=1e9))
    rs.VM_STATUS.wait(5)
    rs.CI_STATUS.wait(5)
    html = rs.status_panel_html()
    assert "free" in html and "RESULT done: 3/3" in html and "unreachable" in html and "success" in html and "$" in html
    assert "Live status" in rs.status_html()


def test_parse_vm_report_tmux(rs):
    rep = rs.parse_vm_report("@owner\n@queue\n@log\n\n@gpu\n@up\nup 1 hour\n@tmux\nlane-20261219-222603\nlane-20261219-222607\n")
    assert rep["tmux"] == ["lane-20261219-222603", "lane-20261219-222607"]
    assert rs.parse_vm_report("@owner\n@queue\n@log\n")["tmux"] == []


def test_read_plan_and_next_free(rs, tmp_path):
    import datetime as dt
    plan = tmp_path / "plan.json"
    plan.write_text(json.dumps([
        {"set": "queue 1", "runs": 12, "status": "done", "started_utc": "2026-12-19T19:07Z", "expected_end_utc": "2026-12-19T22:20Z", "note": "finished"},
        {"set": "issue #36 rerun", "runs": 30, "status": "running", "started_utc": "2026-12-19T22:26Z", "expected_end_utc": "2026-12-20T02:30Z", "note": "two tmux sessions"},
        {"set": "issue #3 force-guard A/B", "runs": 12, "status": "queued", "started_utc": None, "expected_end_utc": "2026-12-20T05:30Z", "note": ""},
        "not a dict",
        {"set": "someday", "status": "planned"},
    ]))
    got = rs.read_plan(str(plan))
    assert [p["status"] for p in got] == ["running", "queued", "planned"]          # done dropped, bad entry skipped, order kept
    assert got[0]["expected_end"] == dt.datetime(2026, 12, 20, 2, 30, tzinfo=dt.timezone.utc) and got[0]["runs"] == 30
    assert got[2]["expected_end"] is None and got[2]["started"] is None
    assert rs.next_free(got) == ("cloud VM", dt.datetime(2026, 12, 20, 5, 30, tzinfo=dt.timezone.utc))
    assert rs.next_free([got[2]]) is None and rs.next_free([]) is None
    assert rs.read_plan(str(tmp_path / "absent.json")) == []
    (tmp_path / "bad.json").write_text("{not json")
    assert rs.read_plan(str(tmp_path / "bad.json")) == []
    assert rs.parse_utc("2026-12-20T02:30:15+00:00").minute == 30 and rs.parse_utc("garbage") is None and rs.parse_utc(None) is None


def test_status_panel_three_columns(rs, monkeypatch, tmp_path):
    """running / queued / planned next per resource, queue names in ticket order, and the next-free line."""
    root = tmp_path / "locks"
    (root / "gpu").mkdir(parents=True)
    (root / "gpu" / "owner").write_text("issue-4-gpu-leak 2026-12-19T20:42:18+00:00 pid 1073094\n")
    (root / "gpu.queue").mkdir()
    now_ns = int(time.time() * 1e9)
    (root / "gpu.queue" / f"{now_ns - 120 * 10**9}-1-scenario-clutter-100").write_text("")
    (root / "gpu.queue" / f"{now_ns - 30 * 10**9}-2-issue-1-quad").write_text("")
    monkeypatch.setattr(rs, "LOCKS_DIR", str(root))
    monkeypatch.setattr(rs, "REPO", str(tmp_path))
    (tmp_path / "logs").mkdir()
    (tmp_path / "logs" / "a.log").write_text("RESULT done: 3/3\n")
    plan = tmp_path / "plan.json"
    plan.write_text(json.dumps([
        {"set": "old set", "runs": 1, "status": "done", "expected_end_utc": "2026-12-19T22:20Z"},
        {"set": "issue #36 rerun", "runs": 30, "status": "running", "started_utc": "2026-12-19T22:26Z", "expected_end_utc": "2026-12-20T02:30Z", "note": "n"},
        {"set": "issue #22 drops", "runs": 6, "status": "queued", "expected_end_utc": "2026-12-20T07:15Z"},
    ]))
    monkeypatch.setattr(rs, "PLAN_PATH", str(plan))
    vm = rs.parse_vm_report("@owner\nscenario-x@hs 2026-12-19T22:30:04+00:00 pid 7\n@queue\n1797719168197164261-8-scenario-y@hs\n@log\n\n@gpu\n0 %, 560 MiB, 49140 MiB\n@up\nup 4 hours\n@tmux\nlane-a\nlane-b\n")
    monkeypatch.setattr(rs, "VM_STATUS", rs.Cached("vm", lambda: vm, ttl=1e9))
    monkeypatch.setattr(rs, "CI_STATUS", rs.Cached("ci", lambda: {"status": "completed", "conclusion": "success", "displayTitle": "x", "url": "https://ci", "updatedAt": "2026-12-19T20:00:00Z"}, ttl=1e9))
    rs.VM_STATUS.wait(5)
    rs.CI_STATUS.wait(5)
    html = rs.status_panel_html()
    assert "<th>running</th><th>queued</th><th>planned next</th>" in html
    assert html.index("scenario-clutter-100") < html.index("issue-1-quad")              # local queue in ticket order
    assert "scenario-y@hs" in html and "tmux: lane-a, lane-b" in html                  # VM queue and tmux sessions
    assert "old set" not in html and "issue #36 rerun" in html and "issue #22 drops" in html and "ends about 07:15 UTC" in html
    assert "next free:</b> cloud VM at about 2026-12-20 07:15 UTC" in html
    # plan file absent: the column is empty and the next-free line says unknown, nothing fails
    monkeypatch.setattr(rs, "PLAN_PATH", str(tmp_path / "absent.json"))
    html = rs.status_panel_html()
    assert "no plan" in html and "next free: unknown" in html and "issue-1-quad" in html


# --- the cache must survive failures and keep refreshing while nobody asks ------------------------------

def test_cached_failure_does_not_stop_later_refreshes(rs, capsys):
    calls = []

    def fn():
        calls.append(time.time())
        if len(calls) in (1, 3):
            raise RuntimeError("unreachable: timed out")
        return len(calls)

    c = rs.Cached("t", fn, ttl=0.05)
    c.start_periodic()
    deadline = time.time() + 3
    while time.time() < deadline and len(calls) < 5:
        time.sleep(0.02)
    assert len(calls) >= 5, "periodic refresh stopped after a failure"
    v, age, err = c.get()
    assert v is not None and v >= 2 and age is not None and age < 1
    assert c.failures == 2 and c.refreshes >= 5
    assert "refresh failed (RuntimeError: unreachable: timed out)" in capsys.readouterr().err
    assert c.start_periodic() is c._periodic          # idempotent


def test_cached_failure_keeps_old_value_and_reports_error(rs):
    state = {"ok": True}

    def fn():
        if not state["ok"]:
            raise RuntimeError("gh exit 1")
        return "good"

    c = rs.Cached("t2", fn, ttl=1e9)
    c.get(force=True); c.wait(5)
    state["ok"] = False
    c.get(force=True); c.wait(5)
    v, age, err = c.get()
    assert v == "good" and err == "RuntimeError: gh exit 1" and age < 5


def test_cached_stuck_refresh_is_given_up(rs):
    import threading
    gate = threading.Event()
    started = []

    def fn():
        started.append(1)
        gate.wait(10)
        return "late"

    c = rs.Cached("t3", fn, ttl=0, stuck_after=0.1)
    c.get()
    time.sleep(0.05)
    c.get()
    assert len(started) == 1                         # still busy, no second refresh yet
    time.sleep(0.1)
    c.get()                                           # busy for longer than stuck_after: re-armed
    time.sleep(0.05)
    assert len(started) == 2
    gate.set()


def test_age_html_red_past_five_minutes(rs):
    assert rs.age_html(40) == "40 s"
    assert "class='err'" in rs.age_html(400) and "6 min" in rs.age_html(400)
    assert "class='err'" in rs.age_html(None) and "never" in rs.age_html(None)
    assert rs.age_html(100, stale_after=50).startswith("<span class='err'")


# --- site menu ------------------------------------------------------------------------------------------

def test_site_nav_on_every_page(rs, monkeypatch, tmp_path):
    nav = rs.site_nav("status", decisions_open=5)
    assert nav.count("<a ") == 4 and "class='cur' href='/status'" in nav and "aria-current='page'" in nav
    assert "href='/'" in nav and "href='/decisions'>Decisions <span class='badge'>5</span>" in nav and "href='/feedback'" in nav
    assert nav.count("class='planned'") == 2 and "Scenarios <small>planned</small>" in nav and "Compare <small>planned</small>" in nav
    assert "badge" not in rs.site_nav("recordings", decisions_open=None)      # no count yet: no badge
    assert "badge" not in rs.site_nav("recordings", decisions_open=0)
    # the wrapper puts the bar before the body and drops the back link on the index only
    issue = {"number": 1, "title": "pick a pad", "body": "Options\n- a\n- b", "url": "https://x/1", "labels": ["needs-owner"], "updated": "2026-12-19", "options": ["a", "b"], "reply": None}
    monkeypatch.setattr(rs, "NEEDS_OWNER", rs.Cached("no", lambda: [issue, dict(issue, number=2)], ttl=1e9))
    rs.NEEDS_OWNER.wait(5)
    idx = rs.page("t", "<h1>BODY</h1>", current="recordings", home=True)
    assert idx.index("<nav class='site'>") < idx.index("<h1>BODY</h1>") and "All recordings" not in idx and "<span class='badge'>2</span>" in idx
    rec = rs.page("t", "<h1>BODY</h1>", current="recordings")          # a recording page: menu key shared, back link kept
    assert "&#8592; All recordings" in rec and "class='cur' href='/'" in rec
    other = rs.page("t", "<h1>BODY</h1>", current="feedback")
    assert "&#8592; All recordings" in other and "class='cur' href='/feedback'" in other
    assert "nav.site{display:flex;flex-wrap:wrap" in rs.CSS and "<script" not in rs.site_nav()
    # the real pages mark themselves
    monkeypatch.setattr(rs, "VM_STATUS", rs.Cached("vm", lambda: None, ttl=1e9))
    monkeypatch.setattr(rs, "CI_STATUS", rs.Cached("ci", lambda: {}, ttl=1e9))
    monkeypatch.setattr(rs, "LOCKS_DIR", str(tmp_path / "nolocks"))
    monkeypatch.setattr(rs, "REPO", str(tmp_path))
    (tmp_path / "logs").mkdir()
    assert "class='cur' href='/status'" in rs.status_html()
    assert "class='cur' href='/decisions'" in rs.decisions_html()
    monkeypatch.setattr(rs, "FEEDBACK", str(tmp_path / "none.jsonl"))
    assert "class='cur' href='/feedback'" in rs.feedback_html()


# --- current and archived recordings (issue #90) --------------------------------------------------------

def _rec(name, recorded, commit=None, scenario="", mtime=0):
    return {"name": name, "recorded": recorded, "mtime": mtime, "commit": commit, "scenario": scenario, "layout": "reject-18pads-cap8" if commit else "",
            "commit_note": "", "json": {}, "archived": None, "tree": None}


def test_classify_recordings(rs):
    state = {"62a1eda": "current", "290c4cd": "current", "1111111": "older", "deadbee": "unknown"}
    recs = [_rec("base2-high40", "2026-12-20 17:02", "62a1eda", "high40"), _rec("base-high40", "2026-12-20 05:45", "290c4cd", "high40"),
            _rec("base2-clutter", "2026-12-20 18:00", "62a1eda", "clutter"), _rec("scn-clutter", "2026-12-19 07:28"),
            _rec("high40", "2026-12-18 23:43"), _rec("old-tree", "2026-12-19 12:00", "1111111", "on_edge"), _rec("odd", "2026-12-19 13:00", "deadbee", "drop_30")]
    cur, arc = rs.classify_recordings(recs, state_fn=state.__getitem__)
    assert [r["name"] for r in cur] == ["base2-clutter", "base2-high40"]                      # newest per scene, newest first
    assert [r["name"] for r in arc] == ["base-high40", "odd", "old-tree", "scn-clutter", "high40"]   # newest first
    by = {r["name"]: r for r in cur + arc}
    assert by["base-high40"]["archived"].startswith("superseded by base2-high40 (2026-12-20 17:02, tree 62a1eda)")
    assert "no tree commit" in by["scn-clutter"]["archived"] and by["scn-clutter"]["tree"] is None
    assert by["old-tree"]["archived"] == f"made on tree 1111111, before the current layout ({rs.LAYOUT_COMMIT})" and by["old-tree"]["tree"] == "older"
    assert "not known" in by["odd"]["archived"] and by["odd"]["tree"] == "unknown"
    assert by["base2-high40"]["archived"] is None and by["base2-high40"]["tree"] == "current"
    assert rs.scene_key(_rec("base2-high40", "", "x", "high40")) == "high40" and rs.scene_key(_rec("base-high40", "")) == "high40" and rs.scene_key(_rec("heap20", "")) == "heap20"


def test_tree_state_with_git(rs, tmp_path):
    import subprocess
    repo = tmp_path / "r"
    repo.mkdir()
    env = dict(os.environ, GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@x", GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@x")
    def git(*a):
        return subprocess.run(["git", "-C", str(repo)] + list(a), check=True, capture_output=True, text=True, env=env).stdout.strip()
    git("init", "-q")
    shas = []
    for i in range(3):
        (repo / "f").write_text(str(i))
        git("add", "f"); git("commit", "-q", "-m", f"c{i}")
        shas.append(git("rev-parse", "--short", "HEAD"))
    assert rs.tree_state(shas[2], base=shas[1], repo=str(repo)) == "current"
    assert rs.tree_state(shas[1], base=shas[1], repo=str(repo)) == "current"
    assert rs.tree_state(shas[0], base=shas[1], repo=str(repo)) == "older"
    assert rs.tree_state("deadbee", base=shas[1], repo=str(repo)) == "unknown"
    assert rs.tree_state(shas[0], base=shas[1], repo=str(repo)) == "older"     # memoised answer unchanged


def test_index_sections_and_tree_line(rs, monkeypatch, tmp_path):
    monkeypatch.setattr(rs, "REPO", str(tmp_path))
    (tmp_path / "demo").mkdir(); (tmp_path / "logs").mkdir()
    (tmp_path / "demo" / "phone-sort-base2-high40.json").write_text(json.dumps({"recorded": "2026-12-20 17:02", "commit": "62a1eda", "layout": "reject-18pads-cap8", "scenario": "high40", "seed": 100, "picks": 40, "picks_ok": 39, "marks": {"pick1": 48}, "video_fps": 24}))
    (tmp_path / "demo" / "phone-sort-base-high40.json").write_text(json.dumps({"recorded": "2026-12-20 05:45", "commit": "290c4cd", "layout": "reject-18pads-cap8", "scenario": "high40", "seed": 100, "picks": 40, "picks_ok": 38, "marks": {"pick1": 48}, "video_fps": 24}))
    (tmp_path / "demo" / "phone-sort-high40.json").write_text(json.dumps({"recorded": "2026-12-18 23:43", "picks": 40, "picks_ok": 30, "marks": {}}))
    monkeypatch.setattr(rs, "tree_state", lambda c, base=None, repo=None: "current")
    html_out, n_cur, n_arc = rs.recordings_sections_html(rs.recordings())
    assert (n_cur, n_arc) == (1, 2)
    assert html_out.index("Current recordings") < html_out.index("base2-high40") < html_out.index("Archived recordings") < html_out.index("base-high40")
    assert "made on tree unknown" in html_out and "made on tree 290c4cd · reject-18pads-cap8" in html_out and "archived: superseded by base2-high40" in html_out
    assert "<details>" in html_out                                          # something is current: archived folded
    r = rs.recording("base-high40")
    assert r["archived"].startswith("superseded by base2-high40") and r["commit"] == "290c4cd"
    line = rs.tree_line_html(r)
    assert "github.com/guycaprioli/isaac-tests/commit/290c4cd" in line and "layout reject-18pads-cap8" in line and "current layout" in line
    assert "made on tree unknown" in rs.tree_line_html(rs.recording("high40"))
    # nothing current: the archived section opens by itself
    (tmp_path / "demo" / "phone-sort-base2-high40.json").unlink()
    monkeypatch.setattr(rs, "tree_state", lambda c, base=None, repo=None: "older")
    html_out, n_cur, n_arc = rs.recordings_sections_html(rs.recordings())
    assert n_cur == 0 and "<details open>" in html_out and f"before the current layout ({rs.LAYOUT_COMMIT})" in html_out
