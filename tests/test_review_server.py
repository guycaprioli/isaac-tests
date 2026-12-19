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
