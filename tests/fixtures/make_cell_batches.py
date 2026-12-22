#!/usr/bin/env python3
"""Writes a day of batch folders for the review page's /cell (issue #188) through cell.recorder itself.

The batches are not hand-written: every file comes from `cell.recorder.Recorder` (manifest, state, pick records,
frame sidecars) driven with a fake frame source and `cell.sorting.PickResult`s, so the page and the recorder cannot
drift apart (the review of 2026-12-22 found a hand-written fixture with other field names than the recorder writes).
If the recorder's format changes, tests/test_review_server.py fails on these batches.

`write_day(root, t0)` writes, under <root>/<date of t0>/ (and one batch the day before, which the page ignores):
    <date>-01  finished at t0-1h38m, reconciles to 0 after the pad audit: 35 correct of 40
    <date>-02  stopped by the overflow stop (-915), 9 phones left in the pile (difference +9), operator item, 26 correct of 40
    <date>-03  running since t0: 14 picks so far, an overhead camera 20 s behind, no frame from the station camera, and a
               look taken for the next pick that has no pick record yet
`t0` is the start of the running batch; its last pick ends at t0+300 s. The recorder's clock is replaced while it writes,
so nothing here depends on the wall clock.

Run it to make a copy for a live look at the page (`--t0` = now minus 5 minutes):
    python tests/fixtures/make_cell_batches.py --out /tmp/x/data/real --t0 2026-12-30T10:00:00Z"""
import datetime as dt
import os
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
import numpy as np                                                    # noqa: E402

from cell import recorder as R                                        # noqa: E402
from cell.perception import Detection                                 # noqa: E402
from cell.sorting import PickResult, SortSettings                     # noqa: E402

T0 = dt.datetime(2026, 12, 30, 10, 0, 0, tzinfo=dt.timezone.utc)
CAMS = {"cam1": "231122300001", "cam2": "231122300002", "wrist": "128422270003", "station": "128422270004"}
OVERFLOW = (-915, "overflow stop: apple cup full")


class Clock:
    """Stands in for cell.recorder.utc_now while a batch is written."""

    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return dt.datetime.fromtimestamp(self.t, dt.timezone.utc).isoformat(timespec="milliseconds")


class Source:
    """A frame source with the cell.frames_real shape: a call gives (rgb, depth_m, model, name) and sets last_meta."""

    def __init__(self, clock, name, serial, rgb=(60, 120, 200)):
        self.clock, self.name, self.serial, self.rgb = clock, name, serial, rgb
        self.n, self.lag, self.last_meta = 0, 0.0, None

    def __call__(self):
        self.n += 1
        h, w = 6, 8
        colour = np.empty((h, w, 3), dtype=np.uint8)
        colour[:] = self.rgb
        depth = np.full((h, w), 1.2)
        self.last_meta = {"serial": self.serial, "capture_time_ns": int((self.clock.t - self.lag) * 1e9), "frame_number": 1000 + self.n,
                          "exposure_us": {"colour": 8000, "depth": 6000}, "depth_scale": 0.0001, "filters": []}
        return colour, depth, None, self.name


def result(pad, ok=True, cycle_s=11.4, **kw):
    return PickResult(f"/World/phones/p{pad}", pad.rsplit("-", 1)[0], ok, cycle_s, zone=pad, brand=pad.rsplit("-", 1)[0], **kw)


class Day:
    def __init__(self, root, date):
        self.root, self.date, self.clock = root, date, Clock()
        self.sources = {n: Source(self.clock, n, s) for n, s in CAMS.items()}
        self.seq = 0

    def open(self, t, n_in=40):
        self.clock.t = t
        stacks = {}
        rec = R.Recorder.open(self.root, input_count=n_in, date=self.date, operator="fixture", lot="cell page", log=lambda m: None,
                              settings=SortSettings(cleanup=False, park_mm=None), cameras={n: {"serial": s, "source": "camera"} for n, s in CAMS.items()})
        rec.frames_of = {n: R.RecordedFrames(src, rec) for n, src in self.sources.items()}
        rec._stacks = stacks
        return rec

    def look(self, rec, cam, t, lag=0.0):
        self.clock.t = t
        self.sources[cam].lag = lag
        rec.frames_of[cam]()

    def pick(self, rec, t, res, cams=("cam1",), results=None):
        """A pick that took its frames just before t and ended at t."""
        det = Detection(f"p{rec.next_seq}", res.model, 0.4, 0.1, 0.008, 0.004, 0.0, True)
        for i, cam in enumerate(cams):
            self.look(rec, cam, t - 2.0 + 0.5 * i)
        self.clock.t = t
        rec.begin_pick(det, zone=res.zone, cleanup=False, candidates=40 - rec.next_seq + 1)
        if res.zone and res.ok and not res.rejected:
            rec._stacks[res.zone] = rec._stacks.get(res.zone, 0) + 1
        rec.record_pick(res, stacks=rec._stacks, results=results)


def finished(day, rec, t, audit=None, results=None):
    day.clock.t = t
    rec.stacks = rec._stacks
    rec.finish(results, pad_audit=audit)


def write_day(root, t0=T0):
    """The fixture day under root (data/real): see the module docstring. Returns {"date", "batches": [ids]}."""
    t0 = t0.timestamp() if isinstance(t0, dt.datetime) else float(t0)
    date = dt.datetime.fromtimestamp(t0, dt.timezone.utc).strftime("%Y-%m-%d")
    old = dt.datetime.fromtimestamp(t0 - 86400, dt.timezone.utc).strftime("%Y-%m-%d")
    real_now = R.utc_now
    clock = Clock()
    R.utc_now = clock
    ids = []
    try:
        d0 = Day(root, old)                                   # the day before: one batch nobody picked from
        d0.clock = clock
        r0 = d0.open(t0 - 86400 + 3600)
        finished(d0, r0, t0 - 86400 + 3700)
        day = Day(root, date)
        day.clock = clock
        for s in day.sources.values():
            s.clock = clock

        # 01: 40 phones, 35 on brand pads, 3 unknown, one unit of two in the reject area; the audit finds all 35 correct
        t = t0 - 2 * 3600
        r = day.open(t)
        ids.append(r.batch)
        for i in range(35):
            t += 25
            day.pick(r, t, result(f"apple-{1 + i % 3}", cycle_s=11.0 + (i % 5) * 0.2), cams=("cam1", "wrist"))
        for i in range(3):
            t += 25
            day.pick(r, t, result("unknown-1"), cams=("cam1",))
        t += 25
        day.pick(r, t, result("reject", rejected="unit", phones=2, reject_reason="two phones"), cams=("cam1",))
        finished(day, r, t + 20, audit={"apple-1": {"count": 12, "wrong": 0}, "apple-2": {"count": 12, "wrong": 0}, "apple-3": {"count": 11, "wrong": 0}, "unknown-1": {"count": 3}})

        # 02: 27 on brand pads then the overflow stop; one operator item; the audit finds 26 correct and 1 wrong
        t = t0 - 3600
        r = day.open(t)
        ids.append(r.batch)
        for i in range(27):
            t += 25
            day.pick(r, t, result(f"samsung-{1 + i % 3}"), cams=("cam1",))
        for i in range(3):
            t += 25
            day.pick(r, t, result("unknown-1"), cams=("cam1",))
        t += 25
        stop = types.SimpleNamespace(stop_reason=OVERFLOW[1], stop_code=OVERFLOW[0], pads_uncertain=None, operator_items=[], accounting=None)
        day.pick(r, t, result("apple-1", ok=False, stopped=True, stop_reason=OVERFLOW[1], fault_code=OVERFLOW[0]), cams=("cam1",), results=stop)
        r.add_operator_item("phone fell outside the cell, removed by hand", kind="operator")
        stop._rec_stacks = r._stacks
        finished(day, r, t + 30, audit={"samsung-1": {"count": 9, "wrong": 1}, "samsung-2": {"count": 9, "wrong": 0}, "samsung-3": {"count": 9, "wrong": 0}, "unknown-1": {"count": 3}},
                 results=stop)

        # 03: running: 10 on brand pads, 1 unknown, a unit of two rejected, 1 dropped; never finished
        t = t0
        r = day.open(t)
        ids.append(r.batch)
        for i in range(10):
            t += 20
            day.pick(r, t, result(f"google-{1 + i % 3}"), cams=("cam1", "cam2", "wrist"))
        t += 20
        day.pick(r, t, result("unknown-1"), cams=("cam1",))
        t += 20
        day.pick(r, t, result("reject", rejected="unit", phones=2), cams=("cam1",))
        t += 20
        day.pick(r, t, result("google-1", ok=False, dropped=True), cams=("cam1",))
        t = t0 + 300                                           # the last pick: cam2's frame is 20 s older, the station camera took none
        day.look(r, "cam1", t - 2.0)
        day.look(r, "cam2", t - 1.5, lag=20.0)
        day.look(r, "wrist", t - 1.0)
        day.clock.t = t
        det = Detection("pn", "google", 0.4, 0.1, 0.008, 0.004, 0.0, True)
        r.begin_pick(det, zone="google", cleanup=False, candidates=26)
        r._stacks["google-2"] = r._stacks.get("google-2", 0) + 1
        r.record_pick(result("google-2", cycle_s=12.5), stacks=r._stacks)
        day.look(r, "cam1", t + 3.0)                           # the look for the next pick: saved, no pick record yet
    finally:
        R.utc_now = real_now
    return {"date": date, "batches": ids}


def main(argv=None):
    import argparse
    import shutil
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--t0", default=T0.isoformat())
    a = ap.parse_args(argv)
    shutil.rmtree(a.out, ignore_errors=True)
    t0 = dt.datetime.fromisoformat(a.t0.replace("Z", "+00:00"))
    print(write_day(a.out, t0))


if __name__ == "__main__":
    main()
