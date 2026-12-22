#!/usr/bin/env python3
"""Writes tests/fixtures/cell_batches/: a fixture of the recorder's batch folders for the review page's /cell
(issue #188). Run it to regenerate; the output is committed, so the tests need no camera and no recorder.

The layout follows the recorder brief of issue #140 (cell/recorder.py, not merged when this was written):

    <root>/<date>/<batch>/manifest.json            the batch manifest (finalised at the end or on a stop)
    <root>/<date>/<batch>/picks/<batch>-<seq>.json one record per pick, keyed <batch>-<seq>
    <root>/<date>/<batch>/frames/<batch>-<seq>/<look>-<serial>-color.png (+ .json sidecar = the frame's
                                                       last_meta) and ...-depth.png (16-bit)

Three batches on 2026-12-30 and one on the day before (ignored by the page):
    b1  finished, reconciles to 0, 36 of 40 correct
    b2  stopped by the overflow stop, reconciliation off by 2 (red), 30 of 40 correct
    b3  running: no end time, 12 picks so far, one camera's last frame 20 s old, the station camera has none
The tests pass `now` explicitly, so none of this depends on the wall clock."""
import datetime as dt
import json
import os
import struct
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "cell_batches")
T0 = dt.datetime(2026, 12, 30, 10, 0, 0, tzinfo=dt.timezone.utc)      # b3 starts here
CAMS = {"overhead-1": "231122300001", "overhead-2": "231122300002", "wrist": "128422270003", "station": "128422270004"}


def png(path, w=4, h=3, rgb=(60, 120, 200)):
    raw = b"".join(b"\x00" + bytes(rgb) * w for _ in range(h))
    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)) + chunk(b"IDAT", zlib.compress(raw)) + chunk(b"IEND", b""))


def put(path, obj):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        json.dump(obj, f, indent=1, sort_keys=True)


def manifest(batch, start, **kw):
    m = {"format": "isaac-cell-batch-v1", "batch": batch, "start_time": start.isoformat(), "tree_commit": "e277e97aa1b2c3d4", "tree_dirty": False,
         "cell_profile_hash": "9f2c41d07ab3e8115c6d0f2a77b9", "input_count": 40,
         "cameras": {role: {"serial": s} for role, s in CAMS.items()}, "arm": {"serial": "XI1300", "firmware": "2.4.101"},
         "operator_items": []}
    m.update(kw)
    return m


def pick(batch, seq, t, outcome, brand="apple", pad="apple-3", cycle=11.4):
    return {"id": f"{batch}-{seq:03d}", "seq": seq, "t_end": t.timestamp(), "brand": brand, "target_pad": {"pad": pad}, "cycle_s": cycle,
            "outcome": outcome, "ok": outcome != "reject", "detections": [{"score": 0.91}], "frames": []}


def frame(day, batch, seq, role, t, pick_rec):
    d = os.path.join(day, batch, "frames", f"{batch}-{seq:03d}")
    stem = f"look1-{role}"
    rel = f"frames/{batch}-{seq:03d}/{stem}-color.png"
    png(os.path.join(ROOT, day, batch, rel))
    png(os.path.join(ROOT, day, batch, f"frames/{batch}-{seq:03d}/{stem}-depth.png"), rgb=(9, 9, 9))
    meta = {"serial": CAMS[role], "capture_time_ns": int(t.timestamp() * 1e9), "frame_number": 1000 + seq, "exposure": 8500, "gain": 16,
            "depth_scale": 0.0001, "calibration_id": "table-frame-v1"}
    put(os.path.join(ROOT, day, batch, rel[:-4] + ".json"), meta)
    pick_rec["frames"].append({"path": rel, "last_meta": meta})


def main(argv=None):
    """No arguments: rewrite the committed fixture. `--out DIR --t0 ISO` writes a copy whose b3 starts at the given time
    (a live check of the page against the wall clock: `--t0` = now minus 5 minutes)."""
    import argparse
    import shutil
    global ROOT, T0
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=ROOT)
    ap.add_argument("--t0", default=None)
    a = ap.parse_args(argv)
    ROOT = a.out
    if a.t0:
        T0 = dt.datetime.fromisoformat(a.t0.replace("Z", "+00:00"))
    shutil.rmtree(ROOT, ignore_errors=True)
    day = T0.strftime("%Y-%m-%d")
    # an older day: the page shows only the newest day's batches
    put(os.path.join(ROOT, (T0 - dt.timedelta(days=1)).strftime("%Y-%m-%d"), "b0", "manifest.json"), manifest("b0", T0 - dt.timedelta(days=1), end_time=(T0 - dt.timedelta(days=1, hours=-1)).isoformat()))

    # b1: finished, reconciles
    s1 = T0 - dt.timedelta(hours=2)
    rec = {"in": 40, "correct": 36, "unknown": 3, "wrong": 0, "reject": 1, "operator_items": 0, "difference": 0}
    put(os.path.join(ROOT, day, "b1", "manifest.json"), manifest("b1", s1, end_time=(s1 + dt.timedelta(minutes=22)).isoformat(), stop_reason="done", stop_code=0, reconciliation=rec))

    # b2: stopped, reconciliation off by 2, 30 of 40 correct
    s2 = T0 - dt.timedelta(hours=1)
    rec = {"in": 40, "correct": 30, "unknown": 5, "wrong": 1, "reject": 1, "operator_items": 1, "difference": 2}
    put(os.path.join(ROOT, day, "b2", "manifest.json"), manifest(
        "b2", s2, end_time=(s2 + dt.timedelta(minutes=14)).isoformat(), stop_reason="overflow stop: apple cup full", stop_code="OVERFLOW", reconciliation=rec,
        operator_items=[{"text": "phone fell outside the cell, removed by hand", "time": (s2 + dt.timedelta(minutes=9)).isoformat()}]))

    # b3: running, 12 picks so far: 9 correct, 1 unknown, 1 wrong, 1 reject
    outcomes = ["correct"] * 4 + ["unknown", "correct", "correct", "wrong", "correct", "correct", "reject", "correct"]
    put(os.path.join(ROOT, day, "b3", "manifest.json"), manifest(
        "b3", T0, operator_items=[{"text": "cup 2 jammed, freed by hand", "time": (T0 + dt.timedelta(minutes=2)).isoformat()}]))
    for seq, oc in enumerate(outcomes, 1):
        t = T0 + dt.timedelta(seconds=25 * seq)
        rec_ = pick("b3", seq, t, oc, brand="samsung" if seq == 12 else "apple", pad="samsung-1" if seq == 12 else "apple-3", cycle=12.5 if seq == 12 else 11.4)
        if seq == 12:        # the last pick's frames: the second overhead camera is 20 s behind, the station camera saved none
            frame(day, "b3", seq, "overhead-1", t - dt.timedelta(seconds=2), rec_)
            frame(day, "b3", seq, "overhead-2", t - dt.timedelta(seconds=22), rec_)
            frame(day, "b3", seq, "wrist", t - dt.timedelta(seconds=1), rec_)
        else:
            frame(day, "b3", seq, "overhead-1", t - dt.timedelta(seconds=2), rec_)
        put(os.path.join(ROOT, day, "b3", "picks", f"b3-{seq:03d}.json"), rec_)


if __name__ == "__main__":
    main()
