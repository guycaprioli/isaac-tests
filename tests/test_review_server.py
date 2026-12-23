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
    assert nav.count("<a ") == 5 and "class='cur' href='/status'" in nav and "aria-current='page'" in nav
    assert "href='/'" in nav and "href='/decisions'>Decisions <span class='badge'>5</span>" in nav and "href='/feedback'" in nav and "href='/cell'" in nav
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


# --- live cell page (issue #188): a read-only view of the recorder's newest batch ------------------------------------
# The batches are written by cell.recorder itself (tests/fixtures/make_cell_batches.py), not by hand, so the page and
# the recorder cannot drift apart: test_cell_page_contract_follows_the_recorder fails if a field name changes.
# On 2026-12-30: batch -01 finished and reconciled (35 correct of 40), -02 stopped by the overflow stop (diff +9, 26 of 40),
# -03 running (14 picks); and one batch on the day before.

import datetime as _dt
import sys

sys.path.insert(0, os.path.join(HERE, "fixtures"))
import make_cell_batches as MCB                                                            # noqa: E402
from cell import recorder as REC                                                           # noqa: E402

T0 = MCB.T0.timestamp()                                                                    # -03 starts here; its last pick ends at +300 s
NOW = T0 + 305                                                                             # cam2's last frame is then 26 s old, the others 2 s and 6 s
B1, B2, B3 = "20261230-01", "20261230-02", "20261230-03"
DAY = "2026-12-30"


@pytest.fixture
def cell(rs, tmp_path, monkeypatch):
    """The recorder's batches written under <tmp>/data/real, REPO pointed at <tmp>."""
    root = tmp_path / "data" / "real"
    MCB.write_day(str(root), MCB.T0)
    monkeypatch.setattr(rs, "REPO", str(tmp_path))
    rs._JSON_MEMO.clear()
    return root


def lb(rs, cell, name):
    return rs.load_batch(str(cell / DAY / name), str(cell))


def test_cell_page_reads_a_recorder_written_running_batch(rs, cell):
    snap = rs.scan_cell(str(cell))
    assert snap["date"] == DAY and [b["name"] for b in snap["batches"]] == [B1, B2, B3]          # newest day only, oldest first
    b = snap["newest"]
    assert b["id"] == B3 and b["format_ok"] and not b["finished"] and b["n_in"] == 40 and b["picks"] == 14
    man = json.loads((cell / DAY / B3 / "manifest.json").read_text())
    assert man["status"] == "open" and man["reconciliation"] is None                           # what the recorder writes while a batch runs
    # commit, profile hash and the operator's count come from the recorder's own nesting (tree.commit, profile.hash)
    assert b["commit"] == man["tree"]["commit"] and b["profile"] == man["profile"]["hash"]
    # live counts, while the manifest has no reconciliation: 11 on brand pads, 1 unknown, a rejected unit of two, 1 dropped
    assert b["counts"] == {"correct": None, "wrong": None, "on_brand_pads": 11, "unknown": 1, "reject": 2, "operator_items": 0, "not_placed": 1}
    assert b["difference"] == 40 - 14 and not b["audited"]
    html_ = rs.cell_panel_html(snap, now=NOW, data_age=2.0)
    assert "no commit in the manifest" not in html_ and "no cell profile hash" not in html_ and "no operator count" not in html_
    if man["tree"]["commit"]:
        assert man["tree"]["commit"][:10] in html_
    for want in (B3, man["profile"]["hash"], "entered by the operator", "<b>40</b>", "on brand pads <b>11</b>", "unknown <b>1</b>", "reject <b>2</b>", "operator items <b>0</b>",
                 "not placed <b>1</b>", "14 pick records", "20261230-03-0014", "placed", "brand google", "pad google-2", "cycle 12.5 s", "running", "read-only",
                 "the operator's pad audit", "not stopped"):
        assert want in html_, want
    assert "<span class='err'>stopped" not in rs.cell_batch_html(b, NOW)
    assert "so far; the recorder writes their text" not in html_                               # no operator item yet: plain "none", not a count


def test_cell_frames_per_camera_serial_including_the_look_without_a_pick_record(rs, cell):
    b = lb(rs, cell, B3)
    assert set(b["frames"]) == {"cam1", "cam2", "wrist"}                                       # keyed by camera: no merged "(no serial in last_meta)" card
    assert {c: fr["serial"] for c, fr in b["frames"].items()} == {c: MCB.CAMS[c] for c in ("cam1", "cam2", "wrist")}
    assert [c for c, _ in b["cameras"]] == ["cam1", "cam2", "wrist", "station"]
    # cam1's newest frame is the look for the next pick (sequence 15): saved, with no pick record yet
    assert b["frames"]["cam1"]["pick"] == "20261230-03-0015" and abs(b["frames"]["cam1"]["t"] - (T0 + 303)) < 1e-3 and b["frames"]["cam1"]["t_from_meta"]
    assert not os.path.exists(cell / DAY / B3 / "picks" / "20261230-03-0015.json")
    html_ = rs.cell_frames_html(b, NOW)
    assert html_.count("<img ") == 3 and "no frame saved yet" in html_ and html_.count("no serial") == 0
    for serial in MCB.CAMS.values():
        assert serial in html_
    assert "href='/files/data/real/2026-12-30/20261230-03/frames/20261230-03-0015/" in html_
    assert "<div class='err' style='padding:30px 0'>no frame saved yet" in html_              # the station camera: none, red while the batch runs


def test_cell_stopped_batch_shows_reason_and_code(rs, cell):
    b = lb(rs, cell, B2)
    assert b["finished"] and b["stop_reason"] == MCB.OVERFLOW[1] and b["stop_code"] == MCB.OVERFLOW[0]
    body = rs.cell_batch_html(b, NOW)
    assert "overflow stop: apple cup full" in body and "code -915" in body and "stopped" in body
    assert "phone fell outside the cell, removed by hand" in body and "operator items <b>1</b>" in body
    assert "correct <b>26</b>" in body and "wrong <b>1</b>" in body and "unknown <b>3</b>" in body
    # a normal end (no stop reason, code 0) is not a stop
    ok = lb(rs, cell, B1)
    assert ok["stop_reason"] == "" and ok["stop_code"] == 0 and "not stopped" in rs.cell_batch_html(ok, NOW)
    # the day table and the status row carry the stop too
    snap = rs.scan_cell(str(cell))
    assert "overflow stop: apple cup full" in rs.cell_day_html(snap, NOW)
    row = rs.cell_row_html(dict(snap, newest=dict(b, date=DAY)), now=NOW)
    assert "stopped: overflow stop: apple cup full" in row and "(-915)" in row


def test_cell_open_batch_shows_its_stop_from_the_state_file(rs, tmp_path, monkeypatch):
    """The recorder writes the stop into state.json at the pick that stopped; the manifest says it only at the end."""
    root = tmp_path / "data" / "real"
    clock = MCB.Clock()
    monkeypatch.setattr(REC, "utc_now", clock)
    day = MCB.Day(str(root), DAY)
    day.clock = clock
    for s in day.sources.values():
        s.clock = clock
    r = day.open(T0)
    day.pick(r, T0 + 20, MCB.result("apple-1"))
    stop = __import__("types").SimpleNamespace(stop_reason="controller error 22", stop_code=-22, pads_uncertain=None)
    day.pick(r, T0 + 40, MCB.result("apple-1", ok=False, stopped=True, stop_reason="controller error 22"), results=stop)
    man = json.loads((root / DAY / r.batch / "manifest.json").read_text())
    assert man["status"] == "open" and man["stop_reason"] == ""                                  # nothing in the manifest yet
    monkeypatch.setattr(rs, "REPO", str(tmp_path))
    rs._JSON_MEMO.clear()
    b = rs.load_batch(str(root / DAY / r.batch), str(root))
    assert not b["finished"] and b["stop_reason"] == "controller error 22" and b["stop_code"] == -22
    assert "controller error 22" in rs.cell_batch_html(b, T0 + 45) and "code -22" in rs.cell_batch_html(b, T0 + 45)


def test_cell_nonzero_reconciliation_is_red_at_the_end_only(rs, cell):
    b1, b2, b3 = lb(rs, cell, B1), lb(rs, cell, B2), lb(rs, cell, B3)
    assert b2["difference"] == 9 and "<span class='err'>+9</span>" in rs.diff_html(b2) and "does not reconcile" in rs.diff_html(b2)
    assert rs.diff_html(b1) == "<span class='ok'>0</span>"
    assert "err" not in rs.diff_html(b3) and "open while the batch runs" in rs.diff_html(b3)      # open, not an error, while it runs
    assert "diff +9" in rs.cell_day_html(rs.scan_cell(str(cell)), NOW)
    assert "in 40 = correct 26 + wrong 1 + unknown 3 + reject 0 + operator 1; difference 9" in rs.cell_batch_html(b2, NOW)       # the recorder's own line
    # an exception ends a batch with an incomplete reconciliation: said so
    m = cell / DAY / B1 / "manifest.json"
    d = json.loads(m.read_text())
    d["reconciliation"]["complete"] = False
    m.write_text(json.dumps(d))
    assert "incomplete" in rs.diff_html(lb(rs, cell, B1))
    # no reconciliation block at all (a closed manifest the recorder did not finish writing): computed from the picks, never shown as 0
    del d["reconciliation"]
    m.write_text(json.dumps(d))
    b = lb(rs, cell, B1)
    assert b["audited"] is False and b["counts"]["correct"] is None and "correct <b>?</b>" not in rs.cell_batch_html(b, NOW)


def test_cell_finish_line_and_audit(rs, cell):
    b1, b2, b3 = lb(rs, cell, B1), lb(rs, cell, B2), lb(rs, cell, B3)
    assert b1["audited"] and b1["counts"]["correct"] == 35 and rs.finish_line_ok(b1) is True
    assert b2["counts"]["correct"] == 26 and rs.finish_line_ok(b2) is False
    assert rs.finish_line_ok(b3) is None
    html_ = rs.cell_panel_html(rs.scan_cell(str(cell)), now=NOW, data_age=2.0)
    assert "Batches on 2026-12-30" in html_ and "224 of 240" in html_ and "34 of 40" in html_
    assert "under 34 of 40" in html_ and "<b>26</b> / 40" in html_ and "<b>35</b> / 40" in html_
    assert "audited so far today: <b>61</b> correct of <b>80</b>" in html_
    # a closed batch with no pad audit: the page says correct is unknown; under 34 even if every brand-pad phone were right is red
    for name in (B1, B2):
        m = cell / DAY / name / "manifest.json"
        d = json.loads(m.read_text())
        d["reconciliation"].update(correct=None, wrong=None, audited=False)
        d["reconciliation"]["on_brand_pads"] = 36 if name == B1 else 27
        m.write_text(json.dumps(d))
    u1, u2 = lb(rs, cell, B1), lb(rs, cell, B2)
    assert u1["counts"]["correct"] is None and rs.finish_line_ok(u1) is None and rs.finish_line_ok(u2) is False
    html_ = rs.cell_panel_html(rs.scan_cell(str(cell)), now=NOW, data_age=2.0)
    assert "<b>36</b> on brand pads / 40" in html_ and "correct not audited" in html_ and "2 finished batches waiting for the pad audit" in html_


def test_cell_stale_frame_is_red_while_running_not_after(rs, cell):
    b = lb(rs, cell, B3)
    frames = rs.cell_frames_html(b, NOW)
    by = b["frames"]
    assert rs.frame_stale(by["cam2"], b, NOW) and not rs.frame_stale(by["cam1"], b, NOW) and not rs.frame_stale(by["wrist"], b, NOW)
    assert rs.frame_stale(None, b, NOW)                                                          # no frame at all
    assert frames.count("<span class='err' title='older than 10 s while the batch runs'>") == 1
    assert abs(by["cam2"]["t"] - (T0 + 278.5)) < 1e-3 and by["cam2"]["t_from_meta"]            # the capture time from last_meta, not a file time
    # the same frames in a finished batch are old but not red
    fin = dict(b, finished=True)
    assert "older than 10 s" not in rs.cell_frames_html(fin, NOW + 3600)
    # the status row goes red too, and shows the age of the newest frame
    row = rs.cell_row_html({"error": None, "newest": b, "batches": [b]}, now=NOW)
    assert "<span class='err'" in row and "frames 3 cam" in row
    assert "1 stale or missing" not in row and "2 stale or missing" in row                       # cam2 stale, the station camera missing
    only = dict(b, frames={"cam1": by["cam1"]}, cameras=[("cam1", MCB.CAMS["cam1"])])
    assert "<span class='err'" not in rs.cell_row_html({"error": None, "newest": only, "batches": []}, now=NOW)


def test_cell_traversal_is_refused(rs, cell, tmp_path):
    h = rs.Handler.__new__(rs.Handler)
    b = lb(rs, cell, B3)
    good = b["frames"]["wrist"]["url"]
    assert good.startswith("/files/data/real/2026-12-30/20261230-03/frames/") and good.endswith(".png")
    assert h._safe_file(good) == os.path.realpath(str(cell / good[len("/files/data/real/"):]))
    sidecar = good[:-4] + ".json"
    (tmp_path / "secret.png").write_bytes(b"x")
    (tmp_path / "data" / "other.png").write_bytes(b"x")
    os.symlink(str(tmp_path / "secret.png"), str(cell / DAY / B3 / "link.png"))
    for bad in ("/files/data/real/../../secret.png", "/files/data/real/2026-12-30/../../../secret.png", "/files/data/real/%2e%2e/%2e%2e/secret.png",
                "/files/data/real/2026-12-30/20261230-03/frames/../../../../../secret.png", "/files/data//etc/passwd", "/files/data/other.png", "/files/data/real",
                "/files/data/real/2026-12-30/20261230-03/manifest.json",             # only PNG frames: no manifest, no sidecar, no JSON
                sidecar, "/files/data/real/2026-12-30/20261230-03/state.json",
                "/files/data/real/2026-12-30/20261230-03/link.png",                   # a symlink out of data/real
                "/files/data/real/2026-12-30/20261230-03/nothere.png", "/files/data/real/\x00.png", "/files//etc/passwd", "/files/data/real/" + "..%2f" * 6 + "etc/passwd"):
        assert h._safe_file(bad) is None, bad
    # the older folders are unchanged
    assert h._safe_file("/files/server.pyc") is None and h._safe_file("/files/review/review-server-v1.py") is None


def test_cell_reads_defensively(rs, tmp_path):
    root = tmp_path / "data" / "real"
    day = root / "2026-12-31"
    # no root at all
    assert "cannot read" in rs.scan_cell(str(root))["error"]
    assert "cannot read" in rs.cell_panel_html(rs.scan_cell(str(root)), now=NOW, data_age=1.0)
    day.mkdir(parents=True)
    (root / "textures").mkdir()                                             # not a date folder: ignored
    assert rs.scan_cell(str(root))["newest"] is None and "No batch yet" in rs.cell_panel_html(rs.scan_cell(str(root)), now=NOW, data_age=1.0)
    # a manifest that is not JSON, one that is a list, one with odd types, picks and frames that are garbage: nothing raises
    (day / "bad1").mkdir()
    (day / "bad1" / "manifest.json").write_text("{not json")
    (day / "bad2").mkdir()
    (day / "bad2" / "manifest.json").write_text("[1, 2]")
    odd = day / "odd"
    (odd / "picks").mkdir(parents=True)
    (odd / "manifest.json").write_text(json.dumps({"format": "cell-batch-v1", "batch": 7, "start": "yesterday", "input_count": "forty", "cameras": [{"serial": 1234}, None, "5678"],
                                                     "operator_items": "none", "reconciliation": [], "tree": "main", "profile": [1], "status": 5, "stop_reason": ["e-stop"], "stop_code": "x"}))
    (odd / "picks" / "odd-0001.json").write_text("garbage")
    (odd / "picks" / "odd-0002.json").write_text(json.dumps({"id": ["x"], "result": "nope", "detection": 3, "outcome": 5, "time": {"cycle_s": "fast", "end": "bogus"}, "target": []}))
    (odd / "picks" / "odd-0003.json").write_text(json.dumps({"result": {"brand": "apple", "cycle_s": 9.5}, "target": {"pad": "apple-1"}, "outcome": "placed", "time": {"end": "2026-12-31T00:00:00+00:00"}}))
    (odd / "picks" / "notes.json").write_text("{}")
    (odd / "frames" / "odd-0004").mkdir(parents=True)
    (odd / "frames" / "odd-0004" / "01-cam.png").write_bytes(b"not a png")
    (odd / "frames" / "odd-0004" / "01-cam.json").write_text("[]")           # a sidecar that is not a document: skipped
    (odd / "frames" / "odd-0004" / "02-cam.json").write_text(json.dumps({"camera": "cam", "saved": "2026-12-31T00:00:05+00:00", "meta": "x"}))   # no PNG beside it: skipped
    snap = rs.scan_cell(str(root))
    b = snap["newest"]
    assert snap["error"] is None and b["name"] == "odd" and b["n_in"] is None and b["picks"] == 2 and b["frames"] == {} and b["format_ok"]
    html_ = rs.cell_panel_html(snap, now=time.time(), data_age=1.0)
    assert "no operator count in the manifest" in html_ and "no commit in the manifest" in html_ and "no cell profile hash" in html_ and "<script" not in html_
    assert "<b>7</b>" in rs.cell_row_html(snap)
    # a manifest of another format is flagged, not guessed at
    (odd / "manifest.json").write_text(json.dumps({"format": "isaac-cell-batch-v1", "batch": "x"}))
    rs._JSON_MEMO.clear()
    html_ = rs.cell_panel_html(rs.scan_cell(str(root)), now=NOW, data_age=1.0)
    assert "manifest format isaac-cell-batch-v1, this page reads cell-batch-v1" in html_
    # markup in the manifest is escaped
    (odd / "manifest.json").write_text(json.dumps({"format": "cell-batch-v1", "batch": "<b>x</b>", "operator_items": [{"text": "<script>alert(1)</script>"}, "<i>y</i>"], "start": T0}))
    rs._JSON_MEMO.clear()
    html_ = rs.cell_panel_html(rs.scan_cell(str(root)), now=NOW, data_age=1.0)
    assert "<script>alert" not in html_ and "&lt;script&gt;alert(1)" in html_ and "<b>x</b>" not in html_ and "<i>y</i>" not in html_


def test_cell_unfinished_batch_and_data_age(rs, cell):
    b = lb(rs, cell, B3)
    assert "running" in rs.batch_state_html(b, b["activity"] + 30)
    assert "unfinished" in rs.batch_state_html(b, b["activity"] + 3600)          # still open and nothing written for an hour
    snap = rs.scan_cell(str(cell))
    assert "<span class='err'" in rs.cell_panel_html(snap, now=NOW, data_age=400.0)     # the page's own data age goes red past 30 s
    assert "<span class='err'" not in rs.cell_panel_html(snap, now=NOW, data_age=3.0).split("Latest colour frame")[0].split("Scanned")[1].split("</div>")[0]
    assert "loading" in rs.cell_panel_html(None)


def test_cell_page_and_status_row_are_wired(rs, cell, monkeypatch):
    monkeypatch.setattr(rs, "CELL", rs.Cached("cell", lambda: rs.scan_cell(str(cell)), ttl=1e9))
    rs.CELL.get()
    rs.CELL.wait(5)
    monkeypatch.setattr(rs, "VM_STATUS", rs.Cached("vm", lambda: None, ttl=1e9))
    monkeypatch.setattr(rs, "CI_STATUS", rs.Cached("ci", lambda: {}, ttl=1e9))
    monkeypatch.setattr(rs, "LOCKS_DIR", str(cell / "nolocks"))
    (cell.parent.parent / "logs").mkdir(exist_ok=True)
    page_ = rs.cell_html()
    assert "class='cur' href='/cell'" in page_ and "http-equiv='refresh' content='10'" in page_ and B3 in page_
    st = rs.status_html()
    assert "<td>cell</td>" in st and "href='/cell'" in st and B3 in st and "11 on brand pads of 40 in" in st
    assert "viam" not in st.lower() and "viam" not in page_.lower()                    # Viam is retired: no mention on /status or /cell
    assert any(c.name == "cell" for c in rs.HUB_CACHES)                                                      # refreshed by the periodic ticker
    # a scan that fails keeps the page up with the error and no frames
    monkeypatch.setattr(rs, "CELL", rs.Cached("cell", lambda: (_ for _ in ()).throw(RuntimeError("disk gone")), ttl=1e9))
    rs.CELL.get()
    rs.CELL.wait(5)
    assert "loading" in rs.status_html() and "<td>cell</td>" in rs.status_html()


def test_cell_page_contract_follows_the_recorder(rs, cell):
    """Fails when cell/recorder.py renames or moves a field the page reads: every one is looked up in a batch the
    recorder wrote, at the path the page uses, and the page's own parse must find a value there (no gap)."""
    assert (rs.FORMAT_MANIFEST, rs.FORMAT_PICK, rs.FORMAT_FRAME, rs.FORMAT_STATE) == (REC.FORMAT_MANIFEST, REC.FORMAT_PICK, REC.FORMAT_FRAME, REC.FORMAT_STATE)

    def need(doc, *path):
        for k in path:
            assert isinstance(doc, dict) and k in doc, f"{'.'.join(path)} is not in the recorder's record"
            doc = doc[k]
        return doc

    closed = json.loads((cell / DAY / B2 / "manifest.json").read_text())
    for path in (("format",), ("batch",), ("status",), ("start",), ("end",), ("end_kind",), ("input_count",), ("stop_reason",), ("stop_code",), ("tree", "commit"), ("tree", "dirty"),
                 ("profile", "hash"), ("cameras",), ("operator_items",), ("sessions",), ("reconciliation", "in"), ("reconciliation", "correct"), ("reconciliation", "wrong"),
                 ("reconciliation", "on_brand_pads"), ("reconciliation", "unknown"), ("reconciliation", "reject"), ("reconciliation", "operator_items"),
                 ("reconciliation", "difference"), ("reconciliation", "audited"), ("reconciliation", "complete"), ("reconciliation", "line")):
        need(closed, *path)
    item = need(closed, "operator_items")[0]
    for k in ("text", "kind", "at"):
        need(item, k)
    need(need(closed, "cameras"), "cam1", "serial")
    need(need(closed, "sessions")[-1], "start")
    pick = json.loads((cell / DAY / B2 / "picks" / f"{B2}-0031.json").read_text())             # the pick that stopped the batch
    for path in (("format",), ("id",), ("seq",), ("outcome",), ("target", "pad"), ("target", "zone"), ("time", "end"), ("time", "cycle_s"), ("result", "zone"), ("result", "brand"),
                 ("result", "rejected"), ("result", "phones"), ("result", "cycle_s"), ("detection",), ("frames",)):
        need(pick, *path)
    assert pick["format"] == REC.FORMAT_PICK and pick["outcome"] == "stopped"
    frame_dir = cell / DAY / B2 / "frames" / f"{B2}-0001"
    side = json.loads(next(p for p in sorted(frame_dir.iterdir()) if p.suffix == ".json").read_text())
    for path in (("format",), ("pick",), ("camera",), ("look",), ("saved",), ("meta", "serial"), ("meta", "capture_time_ns"), ("meta", "frame_number")):
        need(side, *path)
    state = json.loads((cell / DAY / B3 / "state.json").read_text())
    for path in (("format",), ("updated",), ("last_stop",), ("pad_counts",), ("picks",)):
        need(state, *path)
    # and the page found a value for each of them on this recorder-written batch: no "?" and no red "no ... in the manifest"
    for name in (B1, B2, B3):
        b = lb(rs, cell, name)
        assert b["format_ok"] and b["commit"] == need(json.loads((cell / DAY / name / "manifest.json").read_text()), "tree", "commit")
        assert b["profile"] and b["start"] and b["n_in"] == 40 and b["last_pick"]["id"].startswith(name) and b["last_pick"]["cycle_s"] is not None
        assert b["last_pick"]["pad"] and b["last_pick"]["brand"] and b["last_pick"]["t"] and b["last_pick"]["outcome"]
        assert all(b["counts"][k] is not None for k in ("on_brand_pads", "unknown", "reject", "operator_items")) and b["difference"] is not None
        assert b["frames"] and all(fr["serial"] and fr["t_from_meta"] and fr["url"] for fr in b["frames"].values())
        html_ = rs.cell_batch_html(b, NOW)
        for gap in ("no commit in the manifest", "no cell profile hash", "no operator count", "manifest format", "<b>?</b>"):
            assert gap not in html_, (name, gap)


def _open_batch_with_operator_item(rs, tmp_path, monkeypatch):
    """A recorder-written open batch: 6 picks, then an operator item (the manifest only gets its text at the end)."""
    root = tmp_path / "data" / "real"
    clock = MCB.Clock()
    monkeypatch.setattr(REC, "utc_now", clock)
    day = MCB.Day(str(root), "2026-12-30")
    day.clock = clock
    for s in day.sources.values():
        s.clock = clock
    t = T0
    rec = day.open(t)
    for i in range(5):
        t += 25
        day.pick(rec, t, MCB.result(f"apple-{1 + i % 3}"), cams=("cam1", "wrist"))
    t += 25
    day.pick(rec, t, MCB.result("unknown-1"), cams=("cam1",))
    day.clock.t = t + 5
    rec.add_operator_item("phone fell outside the cell, removed by hand", kind="operator")
    rec.write_state()                                                                      # the recorder writes state after every pick; do it after the item too
    monkeypatch.setattr(rs, "REPO", str(tmp_path))
    rs._JSON_MEMO.clear()
    return root, rec


def test_cell_open_batch_counts_operator_items_from_the_recorders_running_state(rs, tmp_path, monkeypatch):
    root, rec = _open_batch_with_operator_item(rs, tmp_path, monkeypatch)
    man = json.loads((root / "2026-12-30" / rec.batch / "manifest.json").read_text())
    assert man["status"] == "open" and man["operator_items"] == []                          # the gap: the manifest has no item yet
    state = json.loads((root / "2026-12-30" / rec.batch / "state.json").read_text())
    assert state["running"]["operator_items"] == 1                                          # but state.json does
    b = rs.load_batch(str(root / "2026-12-30" / rec.batch), str(root))
    assert b["counts"]["operator_items"] == 1 and b["counts"]["on_brand_pads"] == 5 and b["counts"]["unknown"] == 1
    assert b["difference"] == 40 - (5 + 1 + 0 + 1) == state["running"]["left"] == 33        # not 34: the item is accounted for
    html_ = rs.cell_batch_html(b, T0 + 160)
    assert "<b>1</b> <span class='muted'>so far" in html_ and "none" not in html_.split("operator items", 1)[-1].split("</tr>")[0]


def test_cell_page_tally_agrees_with_the_recorders_running_state(rs, tmp_path, monkeypatch):
    """The page's own count from the pick records and the recorder's `running` block in state.json must say the same
    on a recorder-written batch (without operator items): fails if the two sets of rules drift apart."""
    root, rec = _open_batch_with_operator_item(rs, tmp_path, monkeypatch)
    rec.operator_items.clear()
    rec.write_state()
    rs._JSON_MEMO.clear()
    bdir = str(root / "2026-12-30" / rec.batch)
    state = json.loads(open(os.path.join(bdir, "state.json")).read())
    picks = [rs.pick_summary(json.loads(open(os.path.join(bdir, "picks", n)).read()), n) for n in sorted(os.listdir(os.path.join(bdir, "picks")))]
    mine = rs.live_counts(picks, [])
    for k in ("on_brand_pads", "unknown", "reject", "operator_items"):
        assert mine[k] == state["running"][k], k
    # last_frames (per camera) names the same serial and frame as the page found from the sidecars
    b = rs.load_batch(bdir, str(root))
    for cam, fr in b["frames"].items():
        lf = state["last_frames"][cam]
        assert lf["serial"] == fr["serial"] and abs(lf["capture_time_ns"] / 1e9 - fr["t"]) < 1e-3 and fr["t_from_meta"], cam
