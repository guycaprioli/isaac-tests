"""A stand-in "real" lot tree from a writer's image set, to test label-v1.py end to end
before any camera exists. Each layout of the set becomes one capture folder of the lot
whose brand has the most phones in that layout (a presorted lot is one brand; the writer's
piles are mixed, so the other brands' phones are deliberate label noise and the comparison
reports how many the classifier flags).

    python scripts/make-fake-lot.py --dataset /home/guy/code/isaac-tests/dataset-val20 --out data/fake-lot/2026-12-18

writes data/fake-lot/<date>/<brand>/<arr>_sim/{cam1.png, cam1-depth.png, hand.png, hand-depth.png, meta.json};
meta.json carries the brand, the arrangement, lighting "sim", the intrinsics and camera_world
per camera from the writer, and `source` per camera (dataset and file_name) so
`label-v1.py --compare <dataset>/annotations.json` can find the truth. --depth-noise D435
adds cell.depth_noise's RealSense profile to the (exact) depth, so the colour fallback is
exercised the way a real D435 at 1.6 m would force it. --copy copies files (default: hard
links, falling back to copies across filesystems).
"""
import argparse
import json
import os
import shutil
import sys

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)


def link_or_copy(src, dst, copy=False):
    if os.path.exists(dst):
        os.remove(dst)
    if copy:
        shutil.copy2(src, dst)
        return
    try:
        os.link(src, dst)
    except OSError:
        shutil.copy2(src, dst)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dataset", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--depth-noise", default=None, help="D435 or D405: add cell.depth_noise's profile to the depth")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--copy", action="store_true")
    args = ap.parse_args(argv)
    ds = os.path.abspath(args.dataset)
    coco = json.load(open(os.path.join(ds, "annotations.json")))
    brand_of_cat = {c["id"]: c.get("brand", "other") for c in coco["categories"]}
    by_layout = {}
    for im in coco["images"]:
        by_layout.setdefault(im["layout"], []).append(im)
    counts = {}
    for a in coco["annotations"]:
        im = next(i for i in coco["images"] if i["id"] == a["image_id"])
        if im["camera"] != "cam1":          # count phones once per layout, on the overhead frame
            continue
        counts.setdefault(im["layout"], {})
        b = brand_of_cat[a["category_id"]]
        counts[im["layout"]][b] = counts[im["layout"]].get(b, 0) + 1
    rng = np.random.default_rng(args.seed)
    noise = None
    if args.depth_noise:
        import cv2
        from cell.depth_noise import realsense_like
        noise = (cv2, realsense_like)
    per_brand = {}
    for layout in sorted(by_layout):
        c = counts.get(layout, {})
        brand = max(sorted(c), key=lambda b: c[b]) if c else "other"
        arr = per_brand.get(brand, 0) + 1
        per_brand[brand] = arr
        cap_dir = os.path.join(os.path.abspath(args.out), brand, f"{arr:02d}_sim")
        os.makedirs(cap_dir, exist_ok=True)
        meta = {"brand": brand, "arrangement": arr, "lighting": "sim", "intrinsics": {}, "camera_world": {}, "source": {},
                "note": f"fake lot from {os.path.basename(ds)} layout {layout}; phones per brand {c}"}
        for im in by_layout[layout]:
            cam = im["camera"]
            link_or_copy(os.path.join(ds, im["file_name"]), os.path.join(cap_dir, f"{cam}.png"), args.copy)
            dsrc = os.path.join(ds, im["depth_file"])
            ddst = os.path.join(cap_dir, f"{cam}-depth.png")
            if noise is None:
                link_or_copy(dsrc, ddst, args.copy)
            else:
                cv2, realsense_like = noise
                d = cv2.imread(dsrc, cv2.IMREAD_UNCHANGED).astype(float) / 1000.0
                d = np.where(d > 0, d, np.nan)
                noisy = realsense_like(d, args.depth_noise, rng)
                cv2.imwrite(ddst, np.where(np.isfinite(noisy), noisy * 1000.0, 0.0).clip(0, 65535).astype(np.uint16))
            meta["intrinsics"][cam] = {k: im[k] for k in ("fx", "fy", "cx", "cy")}
            meta["camera_world"][cam] = im["camera_world"]
            meta["source"][cam] = {"dataset": os.path.basename(ds), "image_id": im["id"], "file_name": im["file_name"], "layout": layout}
        json.dump(meta, open(os.path.join(cap_dir, "meta.json"), "w"), indent=1)
    print(f"RESULT fake lot: {len(by_layout)} layouts of {os.path.basename(ds)} into {args.out}: "
          + ", ".join(f"{b} {n}" for b, n in sorted(per_brand.items()))
          + (f"; depth noise {args.depth_noise}" if args.depth_noise else "; exact depth"), flush=True)


if __name__ == "__main__":
    main()
