"""The batch recorder and the run record on the real path (issues #140, #137; FMEA S1 to S8), on the fake arm."""
import json
import os
import stat
from functools import partial

import numpy as np
import pytest
from PIL import Image

from cell import geometry as G
from cell import recorder as R
from cell.arm_fake import FakeArm
from cell.motion_outcome import CODE_EMERGENCY_STOP
from cell.perception import Detection
from cell.sorting import (CODE_RECORD_FAILED, SortSettings, ThresholdMismatch, brand_zone_of, check_thresholds,
                          sort_pile, zone_threshold_of)


def ready_fake():
    a = FakeArm()
    a.connect(); a.motion_enable(True); a.set_mode(0); a.set_state(0)
    a.object_under_cup = True
    a.auto_recover_allowed = False
    a.ft_reading = [0.] * 6
    return a


def releases(arm):
    return sum(1 for n, kw in arm.calls if n == "set_vacuum_gripper" and not kw.get("on"))


class FakeCameraFrames:
    """A frame source with the cell.frames_real shape: a call gives (rgb, depth_m, model, name) and sets last_meta."""

    def __init__(self, name="cam1", serial="213622070001", h=48, w=64):
        self.name, self.serial, self.h, self.w = name, serial, h, w
        self.n = 0
        self.last_meta = None

    def __call__(self):
        self.n += 1
        rgb = np.full((self.h, self.w, 3), 40 + self.n, dtype=np.uint8)
        depth = np.full((self.h, self.w), 1.2, dtype=float)
        depth[0, 0] = np.nan                                   # a hole: written as 0
        self.last_meta = {"serial": self.serial, "capture_time_ns": 1_000_000 * self.n, "frame_number": self.n,
                          "exposure_us": {"colour": 8000, "depth": 6000}, "gain": {"colour": 64, "depth": 16},
                          "filters": [], "intrinsics": {"fx": 600.0, "calibration_id": "test"}, "depth_scale": 0.001}
        return rgb, depth, None, self.name


class LookingPerception:
    """Scripted pile: the n-th phone is placed once the cup has been released n times; every pick_order takes one
    overhead frame through `frames` (as DetectorPerception does), so frames land in the records."""

    def __init__(self, dets, zones, arm, frames=None, zone_of=lambda d: d.model):
        self.dets, self.zones, self.arm, self.frames, self.zone_of = dets, zones, arm, frames, zone_of
        self.fail_on_look = None
        self.looks = 0

    def placed(self):
        return {d.path for d in self.dets[:releases(self.arm)]}

    def find_phones(self):
        out = []
        for d in self.dets:
            if d.path in self.placed():
                zx, zy, _ = self.zones[self.zone_of(d)]
                out.append(Detection(d.path, d.model, zx, zy, d.z_top, d.z_centre, d.yaw_deg, d.face_up,
                                     brand=d.brand, brand_confidence=d.brand_confidence))
            else:
                out.append(d)
        return out

    def pick_order(self):
        self.looks += 1
        if self.fail_on_look is not None and self.looks == self.fail_on_look:
            raise RuntimeError("detector worker died")
        if self.frames is not None:
            self.frames()
        return [d for d in self.find_phones() if d.path not in self.placed()]

    def classify(self, det):
        return det.model


def three_phones():
    return [Detection(f"box{i}", m, 0.5 + 0.02 * i, -0.1 * i, 0.008, 0.004, 10.0 * i, True)
            for i, m in enumerate(("alpha", "alpha", "golf"))]


def open_batch(tmp_path, n=3, **kw):
    return R.Recorder.open(str(tmp_path), input_count=n, date="2027-01-05", log=lambda m: None, **kw)


def load(path):
    with open(path) as fh:
        return json.load(fh)


def batch_setup(tmp_path, n=3, dets=None):
    arm = ready_fake()
    zones = G.drop_zones()
    rec = open_batch(tmp_path, n=n, settings=SortSettings(cleanup=False, park_mm=None), arm=arm)
    cam = R.RecordedFrames(FakeCameraFrames(), rec)
    per = LookingPerception(dets or three_phones(), zones, arm, frames=cam)
    return arm, zones, rec, per


# ----- S8: a full mini-batch reconciles to zero --------------------------------------------------------------------
def test_full_mini_batch_reconciles_to_zero(tmp_path):
    arm, zones, rec, per = batch_setup(tmp_path)
    res = R.run_batch(arm, per, zones, SortSettings(cleanup=False, park_mm=None), rec, log=lambda m: None)
    assert len(res) == 3 and all(r.ok for r in res)
    assert res.accounting["N"] == 3 and res.accounting["unaccounted"] == 0 and res.accounting["over"] == 0   # expected_phones set
    man = load(os.path.join(rec.folder, "manifest.json"))
    assert man["format"] == "cell-batch-v1" and man["status"] == "closed" and man["end_kind"] == "normal"
    assert man["batch"] == "20270105-01" and man["input_count"] == 3 and man["picks"] == 3
    rc = man["reconciliation"]
    assert rc["difference"] == 0 and rc["reconciles"] and rc["in"] == 3 and rc["on_brand_pads"] == 3 and rc["unknown"] == 0
    assert man["pad_counts"]["loop"] == {**{k: 0 for k in zones}, "alpha": 2, "golf": 1}
    assert man["tree"]["commit"] and isinstance(man["tree"]["dirty"], bool)
    assert len(man["profile"]["hash"]) == 16 and man["profile"]["settings"]["cleanup"] is False
    assert man["cameras"]["cam1"]["serial"] == "213622070001"
    assert man["arm"]["backend"] == "FakeArm"
    # per-pick records keyed <batch>-<seq>, each with the frames of its look
    ids = sorted(os.listdir(os.path.join(rec.folder, "picks")))
    assert ids == ["20270105-01-0001.json", "20270105-01-0002.json", "20270105-01-0003.json"]
    p1 = load(os.path.join(rec.folder, "picks", ids[0]))
    assert p1["format"] == "cell-pick-v1" and p1["id"] == "20270105-01-0001" and p1["outcome"] == "placed"
    assert p1["target"]["pad"] == "alpha" and p1["detection"]["path"] == "box0" and p1["result"]["ok"] is True
    assert p1["time"]["start"] and p1["time"]["end"] and p1["time"]["cycle_s"] > 0
    assert len(p1["frames"]) == 1 and p1["frames"][0]["serial"] == "213622070001"
    colour = os.path.join(rec.folder, p1["frames"][0]["colour"])
    depth = os.path.join(rec.folder, p1["frames"][0]["depth"])
    meta = load(os.path.join(rec.folder, p1["frames"][0]["meta"]))
    assert Image.open(colour).mode == "RGB"
    d = np.asarray(Image.open(depth))
    assert d.dtype == np.uint16 and d[1, 1] == 1200 and d[0, 0] == 0          # 16-bit mm, a hole is 0
    assert meta["format"] == "cell-frame-v1" and meta["meta"]["frame_number"] == 1 and meta["meta"]["exposure_us"]["colour"] == 8000
    # the final look that found the pile empty is kept, under the unused next sequence number
    assert man["trailing_frames"] == 1 and man["frames"] == 4
    assert os.path.isdir(os.path.join(rec.folder, "frames", "20270105-01-0004"))
    state = load(os.path.join(rec.folder, "state.json"))
    assert state["format"] == "cell-batch-state-v1" and state["next_seq"] == 4 and state["pad_counts"]["alpha"] == 2
    log = open(os.path.join(rec.folder, "log.txt")).read()
    assert "RESULT accounting: N 3" in log and log.split(" ", 1)[0].endswith("+00:00")


def test_pad_audit_splits_correct_from_wrong(tmp_path):
    arm, zones, rec, per = batch_setup(tmp_path)
    audit = {"alpha": {"count": 2, "wrong": 1}, "golf": {"count": 1, "wrong": 0}}
    R.run_batch(arm, per, zones, SortSettings(cleanup=False, park_mm=None), rec, log=lambda m: None, pad_audit=lambda: audit)
    rc = load(os.path.join(rec.folder, "manifest.json"))["reconciliation"]
    assert rc["audited"] and rc["correct"] == 2 and rc["wrong"] == 1 and rc["difference"] == 0


def test_a_short_count_does_not_reconcile(tmp_path):
    arm, zones, rec, per = batch_setup(tmp_path, n=4)                       # the operator counted 4, three are on the table
    R.run_batch(arm, per, zones, SortSettings(cleanup=False, park_mm=None), rec, log=lambda m: None)
    rc = load(os.path.join(rec.folder, "manifest.json"))["reconciliation"]
    assert rc["difference"] == 1 and not rc["reconciles"]


# ----- S3: a stop and an exception still finalise ------------------------------------------------------------------
def test_a_stop_mid_batch_finalises_the_manifest(tmp_path):
    arm, zones, rec, per = batch_setup(tmp_path)
    orig = arm.move_joint_space_to_pose_mm
    arm.move_joint_space_to_pose_mm = lambda *a, **kw: CODE_EMERGENCY_STOP if (arm.vacuum_on and releases(arm) == 1) else orig(*a, **kw)
    res = R.run_batch(arm, per, zones, SortSettings(cleanup=False, park_mm=None), rec, log=lambda m: None)
    assert len(res) == 2 and res[1].stopped
    man = load(os.path.join(rec.folder, "manifest.json"))
    assert man["status"] == "closed" and man["end_kind"] == "stopped"
    assert "emergency stop" in man["stop_reason"] and man["stop_code"] == CODE_EMERGENCY_STOP
    assert man["picks"] == 2 and man["sessions"][0]["last_seq"] == 2
    p2 = load(os.path.join(rec.folder, "picks", "20270105-01-0002.json"))
    assert p2["outcome"] == "stopped" and p2["result"]["gripped"] is True
    rc = man["reconciliation"]
    assert rc["on_brand_pads"] == 1 and rc["difference"] == 2                # the held phone and the one left: the operator's
    st = load(os.path.join(rec.folder, "state.json"))
    assert "emergency stop" in st["last_stop"]["reason"] and st["next_seq"] == 3


def test_an_exception_finalises_the_manifest(tmp_path):
    arm, zones, rec, per = batch_setup(tmp_path)
    per.fail_on_look = 2
    with pytest.raises(RuntimeError, match="detector worker died"):
        R.run_batch(arm, per, zones, SortSettings(cleanup=False, park_mm=None), rec, log=lambda m: None)
    man = load(os.path.join(rec.folder, "manifest.json"))
    assert man["status"] == "closed" and man["end_kind"] == "exception"
    assert man["stop_reason"] == "exception: RuntimeError: detector worker died"
    assert man["picks"] == 1 and man["reconciliation"]["complete"] is False
    assert man["pad_counts"]["loop"]["alpha"] == 1


def test_an_exception_inside_a_pick_records_the_pick_in_flight(tmp_path):
    arm, zones, rec, per = batch_setup(tmp_path)
    orig = arm.move_joint_space_to_pose_mm

    def boom(*a, **kw):
        if releases(arm) == 1 and arm.vacuum_on:
            raise ConnectionError("controller link lost")
        return orig(*a, **kw)
    arm.move_joint_space_to_pose_mm = boom
    with pytest.raises(ConnectionError):
        R.run_batch(arm, per, zones, SortSettings(cleanup=False, park_mm=None), rec, log=lambda m: None)
    man = load(os.path.join(rec.folder, "manifest.json"))
    assert man["end_kind"] == "exception" and man["picks"] == 2
    p2 = load(os.path.join(rec.folder, "picks", "20270105-01-0002.json"))
    assert p2["outcome"] == "in flight at the exception" and p2["detection"]["path"] == "box1" and len(p2["frames"]) == 1


def test_operator_interrupt_is_a_stop(tmp_path):
    arm, zones, rec, per = batch_setup(tmp_path)
    orig = per.pick_order

    def interrupt():
        if per.looks >= 1:
            raise KeyboardInterrupt
        return orig()
    per.pick_order = interrupt
    with pytest.raises(KeyboardInterrupt):
        R.run_batch(arm, per, zones, SortSettings(cleanup=False, park_mm=None), rec, log=lambda m: None)
    man = load(os.path.join(rec.folder, "manifest.json"))
    assert man["end_kind"] == "stopped" and man["stop_reason"].startswith("operator interrupt")


# ----- S1: a failed write stops before the next pick ---------------------------------------------------------------
@pytest.mark.skipif(os.geteuid() == 0, reason="root ignores the folder permissions")
def test_a_failed_write_stops_before_the_next_pick(tmp_path):
    arm, zones, rec, per = batch_setup(tmp_path)
    picks = os.path.join(rec.folder, "picks")
    os.chmod(picks, stat.S_IRUSR | stat.S_IXUSR)                           # the first pick record cannot be written
    lines = []
    try:
        res = R.run_batch(arm, per, zones, SortSettings(cleanup=False, park_mm=None), rec, log=lines.append)
    finally:
        os.chmod(picks, stat.S_IRWXU)
    assert len(res) == 1 and res[0].ok                                     # the pick in progress finished; no second pick
    assert res.stop_code == CODE_RECORD_FAILED and res.stop_reason.startswith("record lost: pick record 20270105-01-0001")
    assert releases(arm) == 1 and not arm.vacuum_on                        # nothing held at the stop
    man = load(os.path.join(rec.folder, "manifest.json"))
    assert man["end_kind"] == "stopped" and man["stop_code"] == CODE_RECORD_FAILED and man["record_failures"]
    assert any("WRITE FAILED" in m for m in lines)


def test_the_recorder_never_raises_on_a_bad_frame(tmp_path):
    rec = open_batch(tmp_path)
    assert rec.frame(np.zeros((4, 4, 3), dtype=np.uint8), "not an array", "cam1", {}) is None
    assert rec.failed.startswith("frame 20270105-01-0001 look 1 cam1")


# ----- S2 and S4: refusals at the start, resume ---------------------------------------------------------------------
def test_open_refuses_without_an_input_count(tmp_path):
    for n in (None, 0, -3, True):
        with pytest.raises(R.RecordRefused, match="phone count"):
            R.Recorder.open(str(tmp_path), input_count=n, log=lambda m: None)
    assert R.Recorder.open(str(tmp_path), input_count=0, kind="first-contact", log=lambda m: None).kind == "first-contact"


def test_open_refuses_an_existing_batch_without_resume(tmp_path):
    rec = open_batch(tmp_path)
    with pytest.raises(R.RecordRefused, match="already has a folder"):
        R.Recorder.open(str(tmp_path), input_count=3, batch=rec.batch, date="2027-01-05", log=lambda m: None)
    assert open_batch(tmp_path).batch == "20270105-02"


@pytest.mark.skipif(os.geteuid() == 0, reason="root ignores the folder permissions")
def test_open_refuses_an_unwritable_root(tmp_path):
    os.chmod(tmp_path, stat.S_IRUSR | stat.S_IXUSR)
    try:
        with pytest.raises(R.RecordRefused, match="not writable"):
            open_batch(tmp_path)
    finally:
        os.chmod(tmp_path, stat.S_IRWXU)


def test_resume_continues_numbering_and_pad_counts(tmp_path):
    arm, zones, rec, per = batch_setup(tmp_path)
    orig = arm.move_joint_space_to_pose_mm
    arm.move_joint_space_to_pose_mm = lambda *a, **kw: CODE_EMERGENCY_STOP if (arm.vacuum_on and releases(arm) == 1) else orig(*a, **kw)
    R.run_batch(arm, per, zones, SortSettings(cleanup=False, park_mm=None), rec, log=lambda m: None)
    # restart: the operator took the held phone (box1) off the cup and confirms the state shown
    shown = []
    rec2 = R.Recorder.open(str(tmp_path), input_count=None, batch=rec.batch, date="2027-01-05", resume=True,
                           confirm=lambda st: shown.append(st) or {"confirmed": True, "removed_from_cup": ["box1 (galaxy) taken off the cup"]},
                           log=lambda m: None)
    assert shown[0]["next_seq"] == 3 and shown[0]["pad_counts"]["alpha"] == 1 and "emergency stop" in shown[0]["last_stop"]["reason"]
    assert rec2.next_seq == 3 and rec2.stacks["alpha"] == 1 and rec2.input_count == 3
    arm2 = ready_fake()
    dets = three_phones()[2:]                                            # only golf is left on the table
    per2 = LookingPerception(dets, zones, arm2, frames=R.RecordedFrames(FakeCameraFrames(), rec2))
    res2 = R.run_batch(arm2, per2, zones, SortSettings(cleanup=False, park_mm=None), rec2, log=lambda m: None)
    assert res2.accounting["N"] == 1                                     # 3 in, 1 placed and 1 operator item before
    man = load(os.path.join(rec2.folder, "manifest.json"))
    assert sorted(os.listdir(os.path.join(rec2.folder, "picks")))[-1] == "20270105-01-0003.json"
    assert len(man["sessions"]) == 2 and man["sessions"][1]["first_seq"] == 3 and man["end_kind"] == "normal"
    assert man["pad_counts"]["loop"]["alpha"] == 1 and man["pad_counts"]["loop"]["golf"] == 1
    assert [o["kind"] for o in man["operator_items"]] == ["removed from cup"]
    assert man["reconciliation"]["difference"] == 0                      # 2 on pads + 1 taken off the cup = 3 in


def test_resume_refused_without_confirmation(tmp_path):
    rec = open_batch(tmp_path)
    rec.finish(None, end_kind="stopped")
    with pytest.raises(R.RecordRefused, match="did not confirm"):
        R.Recorder.open(str(tmp_path), input_count=None, batch=rec.batch, date="2027-01-05", resume=True,
                        confirm=lambda st: False, log=lambda m: None)
    with pytest.raises(R.RecordRefused, match="did not confirm"):
        R.Recorder.open(str(tmp_path), input_count=None, batch=rec.batch, date="2027-01-05", resume=True, log=lambda m: None)


def test_resume_refused_for_a_batch_that_ended_normally(tmp_path):
    rec = open_batch(tmp_path)
    rec.finish(None)
    with pytest.raises(R.RecordRefused, match="ended normally"):
        R.Recorder.open(str(tmp_path), input_count=None, batch=rec.batch, date="2027-01-05", resume=True,
                        confirm=lambda st: True, log=lambda m: None)


def test_a_pick_record_is_never_overwritten(tmp_path):
    rec = open_batch(tmp_path)
    open(os.path.join(rec.folder, "picks", "20270105-01-0001.json"), "w").write("{}")
    rec.record_pick(None, outcome="test")
    assert rec.failed.startswith("pick record 20270105-01-0001") and load(os.path.join(rec.folder, "picks", "20270105-01-0001.json")) == {}


# ----- S6: one threshold source ------------------------------------------------------------------------------------
class StubClassifier:
    def __init__(self, threshold=0.95, live=None, weights_path=None):
        self.cal = {"threshold": threshold, "brands": ["apple", "samsung", "google", "motorola", "other", "screen"], "temperature": 0.53}
        self.threshold = threshold if live is None else live
        self.weights_path = weights_path


def test_threshold_mismatch_is_refused(tmp_path):
    clf = StubClassifier(0.95)
    zones = G.pad_layout()
    good = SortSettings(station=True, station_threshold=0.95)
    zone_of = partial(brand_zone_of, threshold=0.95)
    assert check_thresholds(good, clf, zone_of=zone_of) == 0.95
    cases = [(SortSettings(station=True), zone_of, "station_threshold 0.8260"),                       # the classify-v1 default
             (good, partial(brand_zone_of), "zone rule's threshold 0.8000"),                          # BRAND_THRESHOLD
             (good, lambda d: "apple", "cannot be read")]
    for s, zo, why in cases:
        with pytest.raises(ThresholdMismatch, match=why):
            check_thresholds(s, clf, zone_of=zo)
    with pytest.raises(ThresholdMismatch, match="overridden"):
        check_thresholds(good, StubClassifier(0.95, live=0.9), zone_of=zone_of)
    # run_batch refuses before any motion and before anything is recorded as a pick
    arm, _, rec, per = batch_setup(tmp_path)
    n_calls = len(arm.calls)
    with pytest.raises(ThresholdMismatch):
        R.run_batch(arm, per, zones, SortSettings(station=True), rec, classifier=clf, zone_of=zone_of, log=lambda m: None)
    with pytest.raises(ThresholdMismatch, match="no classifier"):
        R.run_batch(arm, per, zones, good, rec, zone_of=zone_of, log=lambda m: None)
    assert len(arm.calls) == n_calls and not os.listdir(os.path.join(rec.folder, "picks"))
    assert zone_threshold_of(None) is None and zone_threshold_of(brand_zone_of) == 0.8


def test_matching_thresholds_run(tmp_path):
    clf = StubClassifier(0.95)
    arm, zones, rec, per = batch_setup(tmp_path)
    res = R.run_batch(arm, per, zones, SortSettings(cleanup=False, park_mm=None, station_threshold=0.95), rec,
                      classifier=clf, zone_of=lambda d: d.model, zone_threshold=0.95, log=lambda m: None)
    assert len(res) == 3 and load(os.path.join(rec.folder, "manifest.json"))["reconciliation"]["difference"] == 0


# ----- S7: model identity ------------------------------------------------------------------------------------------
def test_model_identity_hashes_and_refuses_a_missing_file(tmp_path):
    w = tmp_path / "best.pt"
    w.write_bytes(b"detector weights")
    cdir = tmp_path / "classify-vX"
    cdir.mkdir()
    (cdir / "brand-resnet18.pt").write_bytes(b"classifier weights")
    (cdir / "brand-calibration.json").write_text(json.dumps({"threshold": 0.95, "temperature": 0.5, "brands": ["apple", "other"]}))
    cal = tmp_path / "table-frame-213622070001.json"
    cal.write_text("{}")
    m = R.model_identity(str(w), ["phone"], classifier_dir=str(cdir), calibration_files=[str(cal)], require=True)
    import hashlib
    assert m["detector"]["sha256"] == hashlib.sha256(b"detector weights").hexdigest()[:16] and m["detector"]["classes"] == ["phone"]
    assert m["classifier"]["weights"]["sha256"] == hashlib.sha256(b"classifier weights").hexdigest()[:16]
    assert m["classifier"]["classes"] == ["apple", "other"] and m["classifier"]["threshold_file"] == 0.95
    assert len(m["calibration_files"][0]["sha256"]) == 16
    clf = StubClassifier(0.95, weights_path=str(cdir / "brand-resnet18.pt"))
    m2 = R.model_identity(classifier=clf)
    assert m2["classifier"]["calibration"]["sha256"] == m["classifier"]["calibration"]["sha256"]
    with pytest.raises(R.RecordRefused, match="missing"):
        R.model_identity(str(tmp_path / "gone.pt"), require=True)
    assert R.model_identity(str(tmp_path / "gone.pt"))["detector"]["missing"] is True
    assert R.detector_classes(type("B", (), {"names": ["phone"]})()) == ["phone"]


# ----- the sim path is unchanged ---------------------------------------------------------------------------------
def test_sort_pile_without_a_recorder_is_unchanged(tmp_path):
    """The same pile through sort_pile alone and through run_batch: the same picks, codes and stacks."""
    def run(with_recorder):
        arm = ready_fake()
        zones = G.drop_zones()
        per = LookingPerception(three_phones(), zones, arm)
        stacks = {}
        s = SortSettings(cleanup=False, park_mm=None)
        if with_recorder:
            rec = open_batch(tmp_path)
            res = R.run_batch(arm, per, zones, s, rec, log=lambda m: None)
            stacks = rec.stacks
        else:
            res = sort_pile(arm, per, zones, s, log=lambda m: None, stacks=stacks)
        return [(r.path, r.ok, r.zone, r.codes, r.note) for r in res], [c[0] for c in arm.calls], {k: v for k, v in stacks.items() if v}
    plain, recorded = run(False), run(True)
    assert plain == recorded
    assert not os.path.exists(os.path.join(R.HERE, "data", "real", "2027-01-05"))   # nothing written outside the tmp root


def test_recorded_frames_passes_through_and_falls_back_to_the_camera_model(tmp_path):
    rec = open_batch(tmp_path)

    class Model:
        W, H, fx, fy, cx, cy = 64, 48, 50.0, 50.0, 31.5, 23.5

    class SimFrames:
        depth_noise = "D435"
        last_exact = "exact"

        def __call__(self):
            return np.zeros((48, 64, 3), dtype=np.uint8), np.ones((48, 64)), Model(), "cam1"
    wrapped = R.RecordedFrames(SimFrames(), rec)
    rgb, depth, model, name = wrapped()
    assert name == "cam1" and wrapped.last_exact == "exact"
    meta = load(os.path.join(rec.folder, rec.pending_frames[0]["meta"]))["meta"]
    assert meta["source"] == "sim" and meta["intrinsics"]["fx"] == 50.0 and meta["depth_noise"] == "D435" and meta["frame_number"] == 1
    wrapped.model = "swapped"                                            # attribute writes go to the source (scenario-v1 does this)
    assert wrapped._source.model == "swapped"


# ----- real-v1.py writes its run record (dry run; the live pass needs the controller) -----------------------------
def test_real_v1_dry_run_writes_a_first_contact_record(tmp_path, capsys):
    import runpy
    mod = runpy.run_path(os.path.join(R.HERE, "real-v1.py"))
    mod["main"](record_root=str(tmp_path))
    day = os.listdir(tmp_path)[0]
    folder = os.path.join(tmp_path, day, os.listdir(os.path.join(tmp_path, day))[0])
    man = load(os.path.join(folder, "manifest.json"))
    assert man["kind"] == "first-contact" and man["status"] == "closed" and man["end_kind"] == "normal"
    assert man["arm"]["backend"] == "RealArm" and man["extra"]["pass"] == "dry run"
    assert man["extra"]["dry_run_cases"] and all(man["extra"]["dry_run_cases"].values())
    assert man["reconciliation"]["in"] == 0 and man["reconciliation"]["difference"] == 0


def test_check_thresholds_allow_override_takes_the_live_value():
    clf = StubClassifier(0.95, live=0.9)                                  # a sim script's THRESHOLD=0.9
    s = SortSettings(station=True, station_threshold=0.9)
    assert check_thresholds(s, clf, zone_of=partial(brand_zone_of, threshold=0.9), allow_override=True) == 0.9
    with pytest.raises(ThresholdMismatch, match="station_threshold"):
        check_thresholds(SortSettings(station_threshold=0.95), clf, allow_override=True)


def test_a_batch_left_open_is_shown_at_the_next_start(tmp_path):
    open_batch(tmp_path)                                                   # never finished: the process was killed
    lines = []
    R.Recorder.open(str(tmp_path), input_count=3, date="2027-01-05", log=lines.append)
    assert any("batch 20270105-01 was never closed" in m for m in lines)
