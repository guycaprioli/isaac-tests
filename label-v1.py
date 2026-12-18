"""Area 2 step 4: label the real photos of a presorted lot (docs/camera-day.md sections 9
and 10, docs/labelling.md for the ten-line workflow). Runs in ~/env_gputest; no GPU lock
(detector inference on saved images, CLAUDE.md).

    python label-v1.py data/real/<date>/<lot>            propose: detector boxes, lot brand per
                                                         box, depth or colour masks, annotations.json,
                                                         LabelMe files beside the images, sheets/
    python label-v1.py data/real/<date>                  every lot folder under a date folder
    python label-v1.py <lot> --import                    read the corrected LabelMe files back
    python label-v1.py <lot> --face                      fill truth.screen_visible from classify-v2
    python label-v1.py <lot> --compare <truth coco>      score against a writer's annotations.json
                                                         (the fake lot from dataset-val20)
    python label-v1.py <lot> --sheets                    redraw the contact sheets only

Options: --weights runs/phone-detector-v2/weights/best.pt --conf 0.25 --imgsz 1280 --device 0
--lift-mm 4 --no-depth (colour masks only) --no-labelme --classifier runs/classify-v2
--face-threshold 0.9. Prints RESULT lines; the numbers also land in annotations.json's info.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from cell import labelling as L  # noqa: E402
from cell.brand import SCREEN, brand_mass, crop_box  # noqa: E402

DEFAULT_WEIGHTS = os.path.join(HERE, "runs/phone-detector-v2/weights/best.pt")
DEFAULT_CLASSIFIER = os.path.join(HERE, "runs/classify-v2")


def coco_path(lot_dir: str) -> str:
    return os.path.join(lot_dir, "annotations.json")


def median_areas(coco: dict) -> dict:
    """Median box area per camera over the lot: the yardstick for an oversize (merged) box."""
    by_cam = {}
    cam_of = {im["id"]: im["camera"] for im in coco["images"]}
    for a in coco["annotations"]:
        by_cam.setdefault(cam_of[a["image_id"]], []).append(a["bbox"][2] * a["bbox"][3])
    return {k: float(np.median(v)) for k, v in by_cam.items() if v}


def write_sheets(lot_dir: str, coco: dict) -> int:
    """One contact sheet per capture under <lot>/sheets/, every camera side by side with its
    boxes drawn, and <lot>/review.txt listing the images to look at."""
    med = median_areas(coco)
    out = os.path.join(lot_dir, "sheets")
    os.makedirs(out, exist_ok=True)
    by_cap = {}
    for im in coco["images"]:
        by_cap.setdefault(im["capture"], []).append(im)
    n = 0
    for cap, ims in by_cap.items():
        panels = []
        for im in ims:
            rgb = L.read_rgb(os.path.join(lot_dir, im["file_name"]))
            anns = L.annotations_of(coco, im["id"])
            caption = f"{im['camera']}: {len(anns)} boxes" + (f"  REVIEW: {', '.join(im['review_reasons'])}" if im.get("review") else "")
            drawn = L.draw_boxes(rgb, anns, med.get(im["camera"]))
            panels.append((caption, drawn))
            region = L.boxes_region(anns, im["width"], im["height"])
            if region:                                        # the overhead pile is small in its frame: show it enlarged too
                x0, y0, x1, y1 = region
                panels.append((f"{im['camera']} enlarged ({x1 - x0} x {y1 - y0} px)", L.enlarged_panel(rgb, anns, region, med.get(im["camera"]))))
        title = f"{coco['info']['lot']} / {cap}   lot brand: {coco['info'].get('lot_brand') or 'unlabelled'}"
        cv2.imwrite(os.path.join(out, f"{cap}.png"), L.contact_sheet(panels, title))
        n += 1
    with open(os.path.join(lot_dir, "review.txt"), "w") as fh:
        for im in coco["images"]:
            if im.get("review"):
                fh.write(f"{im['file_name']}: {', '.join(im['review_reasons'])}\n")
    return n


def write_labelme(lot_dir: str, coco: dict) -> int:
    n = 0
    for im in coco["images"]:
        with open(L.labelme_path(lot_dir, im), "w") as fh:
            json.dump(L.labelme_export(coco, im), fh, indent=1)
        n += 1
    return n


def propose(lot_dir: str, args, detector) -> dict:
    caps = L.find_captures(lot_dir)
    brand, held_out = L.lot_brand(lot_dir, caps)
    coco = L.new_coco(lot_dir, brand, held_out, detector={"weights": os.path.relpath(args.weights, HERE), "conf": args.conf, "imgsz": args.imgsz},
                      lift_mm=args.lift_mm, use_depth=not args.no_depth)
    t0, n_boxes, n_depth_frames, ms = time.time(), 0, 0, []
    proposals_of = {}
    for cap in caps:
        for fr in cap.frames:
            rgb = L.read_rgb(fr.rgb_path)
            depth = None if args.no_depth else L.read_depth_mm(fr.depth_path)
            n_depth_frames += depth is not None
            t1 = time.time()
            boxes = [[b.x0, b.y0, b.x1, b.y1, b.conf] for b in detector.boxes(rgb, fr.rgb_path)]
            ms.append(1000 * (time.time() - t1))
            im = L.add_image(coco, lot_dir, cap, fr, rgb.shape[1], rgb.shape[0])
            proposals_of[im["id"]] = L.propose_image(rgb, depth, boxes, args.lift_mm, use_depth=not args.no_depth, intrinsics=L.image_intrinsics(im))
            n_boxes += len(boxes)
    # the lot's typical box per camera, then the review flags and the annotations
    med = {}
    cam_of = {im["id"]: im["camera"] for im in coco["images"]}
    for iid, props in proposals_of.items():
        med.setdefault(cam_of[iid], []).extend(p["bbox"][2] * p["bbox"][3] for p in props)
    med = {k: float(np.median(v)) for k, v in med.items() if v}
    for im in coco["images"]:
        props = proposals_of[im["id"]]
        L.set_review(im, L.review_reasons(props, med.get(im["camera"])))
        for p in props:
            L.add_annotation(coco, im, p, brand)
    sources = {}
    for a in coco["annotations"]:
        sources[a["mask_source"]] = sources.get(a["mask_source"], 0) + 1
    n_review = sum(1 for im in coco["images"] if im["review"])
    coco["info"].update({"proposal_stats": {"images": len(coco["images"]), "boxes": n_boxes, "review_images": n_review, "mask_sources": sources,
                                            "detector_ms_per_image": float(np.mean(ms)) if ms else None, "seconds": time.time() - t0}})
    L.write_coco(coco_path(lot_dir), coco)
    n_sheets = write_sheets(lot_dir, coco)
    n_lm = 0 if args.no_labelme else write_labelme(lot_dir, coco)
    print(f"RESULT propose {coco['info']['lot']}: brand {brand or 'unlabelled'}{' (held out)' if held_out else ''}, {len(caps)} captures, "
          f"{len(coco['images'])} images ({n_depth_frames} with depth), {n_boxes} boxes, masks {sources}, {n_review} images for review, "
          f"{np.mean(ms) if ms else 0:.0f} ms per image on {getattr(detector, 'device', '?')}, {time.time() - t0:.1f} s; "
          f"{n_sheets} sheets, {n_lm} LabelMe files, {os.path.relpath(coco_path(lot_dir), HERE)}", flush=True)
    return coco


def do_import(lot_dir: str, args) -> dict:
    coco = L.load_coco(coco_path(lot_dir))
    use_depth = coco["info"].get("use_depth", True) and not args.no_depth
    lift = coco["info"].get("lift_mm", args.lift_mm)
    totals, n_files = {"kept": 0, "moved": 0, "added": 0, "deleted": 0}, 0
    for im in coco["images"]:
        path = L.labelme_path(lot_dir, im)
        if not os.path.exists(path):
            continue
        with open(path) as fh:
            data = json.load(fh)
        rgb = L.read_rgb(os.path.join(lot_dir, im["file_name"]))
        depth = L.read_depth_mm(os.path.join(lot_dir, im["depth_file"])) if use_depth and im.get("depth_file") else None

        def remask(bbox, rgb=rgb, depth=depth):
            mask, (u0, u1, v0, v1), source, sigma = L.propose_mask(rgb, depth, L.xywh_to_xyxy(bbox), lift, use_depth, L.image_intrinsics(im))
            polys = L.polygons_from_mask(mask) if source != "box" else []
            if not polys:
                polys, source = L.box_polygon(bbox), "box"
            return {"segmentation": polys, "area": int(mask.sum()), "mask_source": source,
                    "depth_sigma_mm": None if not np.isfinite(sigma) else round(float(sigma), 2)}
        stats = L.labelme_import(coco, im, data, remask)
        for k in totals:
            totals[k] += stats[k]
        n_files += 1
    L.renumber(coco)
    L.write_coco(coco_path(lot_dir), coco)
    write_sheets(lot_dir, coco)
    n_corr = totals["moved"] + totals["added"] + totals["deleted"]
    print(f"RESULT import {coco['info']['lot']}: {n_files} LabelMe files of {len(coco['images'])} images; boxes kept {totals['kept']}, "
          f"moved {totals['moved']}, added {totals['added']}, deleted {totals['deleted']}: {n_corr} corrections "
          f"({100 * n_corr / max(1, totals['kept'] + totals['moved'] + totals['deleted']):.1f}% of the proposals); "
          f"{sum(1 for im in coco['images'] if im['review'])} images still flagged", flush=True)
    return coco


def do_face(lot_dir: str, args) -> dict:
    from cell.brand import BrandClassifier
    clf = BrandClassifier.from_dir(args.classifier)
    if SCREEN not in clf.brands:
        sys.exit(f"{args.classifier} has no '{SCREEN}' class; --face needs classify-v2 or later")
    k_screen = clf.brands.index(SCREEN)
    coco = L.load_coco(coco_path(lot_dir))
    lot = coco["info"].get("lot_brand")
    thr = args.face_threshold
    n_screen = n_back = n_unsure = n_disagree = 0
    t0 = time.time()
    for im in coco["images"]:
        anns = L.annotations_of(coco, im["id"])
        if not anns:
            continue
        rgb = L.read_rgb(os.path.join(lot_dir, im["file_name"]))
        H, W = rgb.shape[:2]
        crops = []
        for a in anns:
            l, t, r, b = crop_box(a["bbox"], W, H)
            crops.append(rgb[t:b, l:r])
        probs = clf.probabilities(crops)
        reasons = [r for r in im["review_reasons"] if r not in ("face unsure", "brand disagrees")]
        for a, p in zip(anns, probs):
            p_s = float(p[k_screen])
            mass = brand_mass(p, clf.brands)
            k = int(np.argmax(mass))
            conf = float(mass[k])
            pred = clf.brands[k] if conf >= clf.threshold else None
            a["pred"] = {"brand": pred, "confidence": round(conf, 4), "p_screen": round(p_s, 4), "classifier": os.path.relpath(clf.run_dir, HERE)}
            if p_s >= thr:
                a["truth"]["screen_visible"] = True; n_screen += 1
            elif p_s <= 1.0 - thr:
                a["truth"]["screen_visible"] = False; n_back += 1
            else:
                a["truth"]["screen_visible"] = None; n_unsure += 1
                if "face unsure" not in reasons:
                    reasons.append("face unsure")
            if lot is not None and pred is not None and pred != lot:
                n_disagree += 1
                if "brand disagrees" not in reasons:
                    reasons.append("brand disagrees")
        L.set_review(im, reasons)
    coco["info"]["face_pass"] = {"classifier": os.path.relpath(clf.run_dir, HERE), "threshold": thr, "screen": n_screen, "back": n_back,
                                 "unsure": n_unsure, "brand_disagrees": n_disagree}
    L.write_coco(coco_path(lot_dir), coco)
    write_sheets(lot_dir, coco)
    n = n_screen + n_back + n_unsure
    print(f"RESULT face {coco['info']['lot']}: {n} boxes, screen_visible filled on {n_screen + n_back} ({100 * (n_screen + n_back) / max(1, n):.1f}%: "
          f"{n_screen} screen, {n_back} back at p_screen {thr:.2f} / {1 - thr:.2f}), {n_unsure} unsure for review; "
          f"classifier names another brand than the lot on {n_disagree} boxes; {sum(1 for im in coco['images'] if im['review'])} images flagged; "
          f"{time.time() - t0:.1f} s", flush=True)
    return coco


def do_compare(lot_dir: str, truth_path: str) -> dict:
    coco = L.load_coco(coco_path(lot_dir))
    truth = L.load_coco(truth_path)
    n = L.compare_to_truth(coco, truth)
    coco["info"]["compare"] = {"truth": os.path.relpath(truth_path, HERE), **n}
    L.write_coco(coco_path(lot_dir), coco)
    src = ", ".join(f"{k} {v['iou_mean']:.3f} (n {v['n']})" for k, v in sorted(n["by_source"].items()))
    print(f"RESULT compare {coco['info']['lot']}: {n['images']} images, truth {n['truth']} phones ({n['truth_visible']} visible), "
          f"found {n['found']} (recall {n['recall']:.3f}; on visible {n['recall_visible']:.3f}), {n['proposals']} proposals, "
          f"{n['extra']} extra, {n['merged']} merged, precision {n['precision']:.3f}; polygon IoU mean {n['polygon_iou_mean']:.3f} "
          f"median {n['polygon_iou_median']:.3f}, {100 * n['polygon_iou_over_0.7']:.1f}% over 0.7, by mask source {src}; "
          f"screen_visible filled on {n['face_filled']} matched boxes, agreement {n['face_agreement']:.3f}; "
          f"lot label right on {n['lot_label_right']} of {n['lot_label_right'] + n['lot_label_wrong']}, classifier flagged "
          f"{n['flag_on_wrong']} of the {n['lot_label_wrong']} wrong and {n['flag_on_right']} of the right", flush=True)
    return n


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("paths", nargs="+", help="lot folders, or date folders holding lots")
    ap.add_argument("--import", dest="do_import", action="store_true")
    ap.add_argument("--face", action="store_true")
    ap.add_argument("--compare", metavar="TRUTH_COCO")
    ap.add_argument("--sheets", action="store_true")
    ap.add_argument("--weights", default=DEFAULT_WEIGHTS)
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--imgsz", type=int, default=1280)
    ap.add_argument("--device", default="0")
    ap.add_argument("--lift-mm", type=float, default=4.0)
    ap.add_argument("--no-depth", action="store_true", help="colour masks only (also when depth files exist)")
    ap.add_argument("--no-labelme", action="store_true")
    ap.add_argument("--classifier", default=DEFAULT_CLASSIFIER)
    ap.add_argument("--face-threshold", type=float, default=0.9)
    args = ap.parse_args(argv)
    lots = [d for p in args.paths for d in L.lot_dirs(os.path.abspath(p))]
    if not lots:
        sys.exit(f"no lot folders under {args.paths} (a lot holds <arr>_<lighting>/ folders with camera PNGs)")
    detector = None
    for lot in lots:
        if args.do_import:
            do_import(lot, args)
        elif args.face:
            do_face(lot, args)
        elif args.compare:
            do_compare(lot, os.path.abspath(args.compare))
        elif args.sheets:
            coco = L.load_coco(coco_path(lot))
            print(f"RESULT sheets {coco['info']['lot']}: {write_sheets(lot, coco)} sheets", flush=True)
        else:
            if detector is None:
                from cell.perception_detector import UltralyticsBoxes
                detector = UltralyticsBoxes(args.weights, conf=args.conf, imgsz=args.imgsz, device=args.device)
            propose(lot, args, detector)


if __name__ == "__main__":
    main()
