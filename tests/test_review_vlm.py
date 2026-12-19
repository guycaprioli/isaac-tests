"""review-vlm-v1.py (issue #56): log parsing, frame timing, flags, truth and scoring; and the review page's
VLM notes table. No model, no video: a synthetic log."""
import importlib.util
import json
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _load(path, name):
    spec = importlib.util.spec_from_file_location(name, os.path.join(ROOT, path))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


vlm = _load("review-vlm-v1.py", "review_vlm_v1")

LOG = """\
RESULT start: 10 phones
RESULT try 1: cam1:box5 (None -> samsung) at (0.175, 0.418)
RESULT   phase transit pile 2.73 s
RESULT   phase descend 1.78 s
RESULT   phase lift 1.78 s
RESULT   phase transit pad 2.78 s
RESULT   phase setdown 1.83 s
RESULT pick 1: cam1:box5 (?) -> samsung: OK, 12.5 s, , stack 1
RESULT try 2: cam1:box4 (None -> unknown) at (0.1, 0.4)
RESULT   phase transit pile 2.72 s
RESULT   phase descend 1.88 s
RESULT   phase lift 1.87 s
RESULT   drop injected: phone_01
RESULT pick 2: cam1:box4 (?) -> unknown: DROPPED in transit after station transit, 11.1 s
RESULT try 3: cam1:box4 (None -> google) at (0.1, 0.4)
RESULT   phase transit pile 2.97 s
RESULT   phase descend 6.18 s
RESULT pick 3: cam1:box4 (?) -> google: FAILED, 19.4 s, could not reach the pick pose: 8 mm, 79.3 deg off (code 100), stack 0
RESULT try 4: cam1:box3 (None -> unknown)
RESULT pick 4: cam1:box3 (None) -> unknown: SKIPPED at the hover, 4.8 s, covered (wrist view at the hover)
"""


def _picks(tmp_path):
    p = tmp_path / "demo-record-x.log"
    p.write_text(LOG)
    return vlm.parse_log(str(p))


def test_parse_log(tmp_path):
    p = _picks(tmp_path)
    assert [p[n]["status"] for n in (1, 2, 3, 4)] == ["OK", "DROPPED", "FAILED", "SKIPPED"]
    assert p[1]["cycle_s"] == 12.5 and p[1]["phases"]["setdown"] == 1.83


def test_event_times(tmp_path):
    p = _picks(tmp_path)
    ev = vlm.event_times(p[1], 20.0, 20, 24)
    assert [e for e, _ in ev] == ["grip", "lift", "set-down"]
    k = 20 / 24
    assert abs(ev[1][1] - (20.0 - (1.83 + 2.78) * k)) < 1e-6
    assert abs(ev[0][1] - (ev[1][1] - 1.78 * k)) < 1e-6
    assert [e for e, _ in vlm.event_times(p[2], 80.0, 20, 24)] == ["grip", "lift", "end (dropped)"]
    assert [e for e, _ in vlm.event_times(p[3], 95.0, 20, 24)] == ["descend", "end"]
    assert [e for e, _ in vlm.event_times(p[4], 30.0, 20, 24)] == ["hover"]


def test_flags_and_truth(tmp_path):
    p = _picks(tmp_path)
    assert vlm.flagged({"phone_dropped_or_flung": "yes"}, "lift") == ["phone_dropped_or_flung"]
    assert vlm.flagged({"phone_flat_on_stack": "no"}, "grip") == []
    assert vlm.flagged({"phone_flat_on_stack": "no"}, "set-down") == ["not_flat_at_setdown"]
    assert vlm.truth("x", p[1], 1) == ("clean", "")
    assert vlm.truth("x", p[2], 2)[0] == "bad"
    assert vlm.truth("x", p[3], 3) == ("bad", "failed: could not reach (code 100)")
    assert vlm.truth("x", p[4], 4)[0] == "skip"
    assert vlm.truth("high40", p[1], 55)[0] == "bad"


def test_score():
    side = {"picks": [{"truth": "bad", "truth_why": "dropped", "flag": True, "reasons": ["arm_near_camera_or_frame"]},
                      {"truth": "bad", "truth_why": "dropped", "flag": False, "reasons": []},
                      {"truth": "clean", "truth_why": "", "flag": True, "reasons": ["phone_pressed_or_tilted"]},
                      {"truth": "clean", "truth_why": "", "flag": False, "reasons": []},
                      {"truth": "skip", "truth_why": "", "flag": False, "reasons": []}]}
    s = vlm.score(side)
    assert (s["tp"], s["fp"], s["fn"], s["tn"]) == (1, 1, 1, 1)
    assert s["precision"] == 0.5 and s["recall"] == 0.5 and s["fp_rate_clean"] == 0.5
    assert s["recall_by_kind"] == {"dropped": "1/2"}
    assert s["right_reason_recall"] == "0/2"
    assert s["clean_flags_by_question"]["phone_pressed_or_tilted"] == 1
    assert s["no_arm_q"]["tp"] == 0 and s["no_arm_q"]["fp"] == 1


def test_review_page_vlm_table(tmp_path, monkeypatch):
    srv = _load("review/review-server-v1.py", "review_server_v1")
    (tmp_path / "logs").mkdir()
    monkeypatch.setattr(srv, "REPO", str(tmp_path))
    assert srv.vlm_table("x") == ""
    (tmp_path / "logs" / "x.vlm.json").write_text(json.dumps({
        "model": ["m"], "seconds_per_frame": 3.2, "picks": [
            {"pick": 7, "status": "DROPPED", "flag": True, "confidence": 0.8, "note": "phone_dropped_or_flung <b>"}]}))
    html = srv.vlm_table("x")
    assert "VLM notes" in html and "pick 7" in html and "&lt;b&gt;" in html and "flag" in html
