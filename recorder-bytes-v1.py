"""Bytes per pick of the batch recorder (issue #140), measured on Isaac-rendered frames with the fake arm. CPU only.

A 40-phone batch (one loose pile of mixed brands, owner Q2) runs through cell.recorder.run_batch on cell.arm_fake.FakeArm
with the three-pad brand layout. Each round's look saves two frames, as the real cell's pick will at the least: the
overhead (`cam1`) and the wrist (`wrist`). The pixels are frames Isaac Sim rendered for dataset-train20 (dataset-v1.py:
1280 x 720 colour and RealSense-like noisy depth, 16-bit mm, of piles under the 1.6 m overhead and the wrist camera at
its hover), read in turn, so the PNG sizes are those of rendered piles, not of synthetic test images. It writes nothing
under data/real (the review page reads that): the batch goes to data/sim-records/<date>/ (git-ignored).

    ~/env_mujoco/bin/python recorder-bytes-v1.py [--dataset ../dataset-train20] [--phones 40]

Prints RESULT lines (bytes per pick per camera and in all, ms per frame write) and writes logs/recorder-bytes-v1.json.
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import shutil
import sys
import time

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from cell import geometry as G  # noqa: E402
from cell import recorder as R  # noqa: E402
from cell.arm_fake import FakeArm  # noqa: E402
from cell.perception import Detection  # noqa: E402
from cell.sorting import SortSettings  # noqa: E402

BRANDS = ("apple", "samsung", "google", "motorola", "other")


class DatasetFrames:
    """Frames from a dataset-v1 folder for one camera (cam1 or hand), in order, as (rgb, depth_m, model, name)."""

    def __init__(self, folder, cam, name, start=0):
        self.paths = sorted(glob.glob(os.path.join(folder, "images", f"*_{cam}.png")))
        if not self.paths:
            raise SystemExit(f"no {cam} frames in {folder}/images")
        self.folder, self.cam, self.name, self.i = folder, cam, name, start
        self.ms_read = 0.0

    def __call__(self):
        t = time.perf_counter()
        p = self.paths[self.i % len(self.paths)]
        self.i += 1
        rgb = np.asarray(Image.open(p).convert("RGB"))
        d = np.asarray(Image.open(os.path.join(self.folder, "depth", os.path.basename(p)))).astype(float) / 1000.0
        self.ms_read += (time.perf_counter() - t) * 1000
        return rgb, d, None, self.name


class Pile:
    """n phones on a grid in the pile area; a phone leaves the view once the cup has released it. Each pick_order is
    one look: an overhead and a wrist frame through the recorder."""

    def __init__(self, n, arm, looks):
        cx, cy = G.PILE_CENTRE
        self.arm, self.looks = arm, looks
        self.dets = []
        for i in range(n):
            gx, gy = i % 7, i // 7
            self.dets.append(Detection(f"box{i}", BRANDS[i % len(BRANDS)], cx - 0.12 + 0.04 * gx, cy - 0.10 + 0.04 * gy,
                                       0.008, 0.004, 15.0 * i % 180, True))

    def released(self):
        return sum(1 for n, kw in self.arm.calls if n == "set_vacuum_gripper" and not kw.get("on"))

    def find_phones(self):
        return self.dets[self.released():]

    def pick_order(self):
        for f in self.looks:
            f()
        return self.find_phones()

    def classify(self, det):
        return det.model


def real_frames(root):
    """Size real frames as the recorder writes them: every colour.png / cam1.png with its depth beside it, re-encoded."""
    import tempfile
    rows = []
    pairs = []
    for c in sorted(glob.glob(os.path.join(root, "**", "*.png"), recursive=True)):
        b = os.path.basename(c)
        d = c.replace("colour.png", "depth.png") if b == "colour.png" else c[:-4] + "-depth.png"
        if (b == "colour.png" or not b.endswith("-depth.png")) and os.path.exists(d) and d != c:
            pairs.append((c, d))
    with tempfile.TemporaryDirectory() as tmp:
        for c, d in pairs:
            rgb = np.asarray(Image.open(c).convert("RGB"))
            dep = np.asarray(Image.open(d)).astype(np.uint16)
            t = time.perf_counter()
            nc, nd = R.write_png(os.path.join(tmp, "c.png"), rgb), R.write_png(os.path.join(tmp, "d.png"), dep)
            ms = (time.perf_counter() - t) * 1000
            rows.append((nc, nd, ms))
            print(f"RESULT real frame {os.path.relpath(c, root)}: {rgb.shape[1]}x{rgb.shape[0]} colour {nc / 1e6:.3f} MB, "
                  f"depth {nd / 1e6:.3f} MB, write {ms:.0f} ms")
    if not rows:
        raise SystemExit(f"no colour/depth pairs under {root}")
    a = np.array(rows)
    print(f"RESULT real frames mean over {len(rows)}: colour {a[:, 0].mean() / 1e6:.3f} MB, depth {a[:, 1].mean() / 1e6:.3f} MB, "
          f"colour+depth {(a[:, 0] + a[:, 1]).mean() / 1e6:.3f} MB, write {a[:, 2].mean():.0f} ms")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--dataset", default=os.path.join(os.path.dirname(HERE.split("/.claude/")[0] + "/"), "dataset-train20")
                    if "/.claude/" in HERE else os.path.join(HERE, "dataset-train20"))
    ap.add_argument("--phones", type=int, default=40)
    ap.add_argument("--root", default=os.path.join(HERE, "data", "sim-records"))
    ap.add_argument("--keep", action="store_true", help="keep the batch folder (default: removed after measuring, the JSON keeps the example records)")
    ap.add_argument("--real-frames", metavar="DIR", help="instead: re-encode the real RealSense colour/depth PNG pairs under DIR "
                    "(capture-v1 layouts) through the recorder's PNG writer and report their size and write time")
    args = ap.parse_args(argv)
    if args.real_frames:
        return real_frames(args.real_frames)
    arm = FakeArm()
    arm.connect(); arm.motion_enable(True); arm.set_mode(0); arm.set_state(0)
    arm.object_under_cup = True
    arm.auto_recover_allowed = False
    zones = G.pad_layout()
    settings = SortSettings(cleanup=False, park_mm=None, max_picks=2 * args.phones)
    rec = R.Recorder.open(args.root, input_count=args.phones, settings=settings, arm=arm, lot="sim bytes", log=lambda m: None,
                          models=R.model_identity(classifier_dir=os.path.join(os.path.dirname(args.dataset), "runs", "classify-v2")))
    over = DatasetFrames(args.dataset, "cam1", "cam1")
    wrist = DatasetFrames(args.dataset, "hand", "wrist")
    looks = [R.RecordedFrames(over, rec), R.RecordedFrames(wrist, rec)]
    pile = Pile(args.phones, arm, looks)
    lines = []
    t0 = time.perf_counter()
    res = R.run_batch(arm, pile, zones, settings, rec, zone_of=lambda d: d.model, log=lines.append)
    wall = time.perf_counter() - t0
    picks = sorted(glob.glob(os.path.join(rec.folder, "picks", "*.json")))
    per_cam, rec_bytes = {}, []
    for p in picks:
        with open(p) as fh:
            doc = json.load(fh)
        rec_bytes.append(os.path.getsize(p))
        for f in doc["frames"]:
            for k in ("colour", "depth", "meta"):
                per_cam.setdefault(f"{f['camera']} {k}", []).append(os.path.getsize(os.path.join(rec.folder, f[k])))
    man_p = os.path.join(rec.folder, "manifest.json")
    with open(man_p) as fh:
        man = json.load(fh)
    n = len(picks)
    total = sum(sum(v) for v in per_cam.values()) + sum(rec_bytes)
    frames_ms = (wall * 1000 - over.ms_read - wrist.ms_read) / max(1, man["frames"])   # the loop on the fake arm costs < 1 ms a pick
    out = {"phones": args.phones, "picks": n, "placed": sum(1 for r in res if r.ok), "frames": man["frames"],
           "bytes_per_pick": total / max(1, n), "per_camera_per_pick": {k: sum(v) / max(1, n) for k, v in per_cam.items()},
           "pick_record_bytes_mean": sum(rec_bytes) / max(1, n), "manifest_bytes": os.path.getsize(man_p),
           "batch_bytes": man["bytes"]["frames"] + man["bytes"]["records"], "ms_per_frame_write": frames_ms,
           "reconciliation": man["reconciliation"]["line"], "dataset": os.path.relpath(args.dataset, HERE)}
    with open(picks[0]) as fh:
        out["example_pick"] = json.load(fh)
    out["example_manifest"] = man
    print(f"RESULT recorder bytes: {n} picks of {args.phones} phones, {man['frames']} frames ({man['trailing_frames']} trailing), "
          f"{out['bytes_per_pick'] / 1e6:.2f} MB per pick, {out['batch_bytes'] / 1e6:.1f} MB per batch")
    for k, v in sorted(out["per_camera_per_pick"].items()):
        print(f"RESULT   {k}: {v / 1e6:.3f} MB per pick")
    print(f"RESULT   pick record {out['pick_record_bytes_mean'] / 1e3:.1f} kB mean, manifest {out['manifest_bytes'] / 1e3:.1f} kB; "
          f"{frames_ms:.0f} ms per frame write (PNG level 3, colour + depth + meta)")
    print(f"RESULT reconciliation: {out['reconciliation']}")
    os.makedirs(os.path.join(HERE, "logs"), exist_ok=True)
    with open(os.path.join(HERE, "logs", "recorder-bytes-v1.json"), "w") as fh:
        json.dump(out, fh, indent=1)
    if not args.keep:
        shutil.rmtree(rec.folder)


if __name__ == "__main__":
    main()
