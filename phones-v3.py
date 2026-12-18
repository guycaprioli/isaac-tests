"""Phone stand-ins with textures photographed off real phones (Area 2, real data): the
texture pipeline of cell/texture_capture.py on capture-v1.py's texture captures, its
synthetic self-test, and the classifier score on rendered crops. Runs in ~/env_gputest
(the detector and classify-v2 need torch; numpy and cv2 do the rest; no GPU lock: inference
on saved images). The USD asset itself is written by cell.phones.ensure_asset(...,
real_texture=True) in the Isaac venv when a scene first uses the model (dataset-v1.py
PHONE_SET=real), from the files this script writes under assets/phones/<model>_real/.

    python phones-v3.py --selftest                      synthetic captures of catalogue textures
                                                        (perspective warp + D435 noise), recovered and
                                                        scored; writes a report and, with --selftest-assets
                                                        <dir>, the recovered textures as real-texture
                                                        folders for an Isaac render check
    python phones-v3.py --capture data/real/<date>/textures/<model>/back_1 [more folders]
                                                        the pipeline on real captures: model and face
                                                        from meta.json (or --model, --face), the
                                                        detector's box when it fires, else the depth
    python phones-v3.py --capture <folder> --model real_1 --face back --length 0 --width 0
                                                        a phone outside the catalogue: the model is made
                                                        from the measurement (cell.phones.generic_model)
    python phones-v3.py --score <dataset dir>           classify-v2 on the crops of a rendered dataset,
                                                        per model: raw and confident brand accuracy
    python phones-v3.py --sheet <dataset dir>           contact sheet of the rendered crops per model and face

Options: --top auto|left|right|up|down (where the phone's top end points in the image; auto reads
the bump end on a back and takes the protocol's placement, top to the image right, on a screen),
--no-detector, --weights runs/phone-detector-v2/weights/best.pt, --conf 0.25, --asset-dir
assets/phones, --inset-mm 1.0, --classifier runs/classify-v2. Prints RESULT lines.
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
from cell import phones as P  # noqa: E402
from cell import texture_capture as T  # noqa: E402

DEFAULT_WEIGHTS = os.path.join(HERE, "runs/phone-detector-v2/weights/best.pt")
DEFAULT_CLASSIFIER = os.path.join(HERE, "runs/classify-v2")
SELFTEST_MODELS = ("iphone_11", "galaxy_s20", "pixel_3", "moto_g_power", "oneplus_7t")
SELFTEST_POSES = ((0.42, 0.0, 0.0), (0.42, 12.0, 25.0), (0.38, 20.0, 100.0), (0.50, 8.0, -60.0), (0.60, 15.0, 170.0))


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    what = ap.add_mutually_exclusive_group(required=True)
    what.add_argument("--selftest", action="store_true")
    what.add_argument("--capture", nargs="+", metavar="FOLDER")
    what.add_argument("--score", metavar="DATASET_DIR")
    what.add_argument("--sheet", metavar="DATASET_DIR", help="contact sheet of the rendered crops, one row per model, screen and back")
    ap.add_argument("--selftest-assets", default=None, help="write the recovered selftest textures as real-texture folders here")
    ap.add_argument("--selftest-captures", default=None, help="also save the synthetic captures in capture-v1's layout here")
    ap.add_argument("--noise", default="D435", help="depth noise profile for the selftest (D435, D405, none)")
    ap.add_argument("--model", default=None, help="model name (catalogue, or real_<n> for an unknown phone)")
    ap.add_argument("--face", choices=T.FACES, default=None)
    ap.add_argument("--top", choices=T.TOPS, default="auto")
    ap.add_argument("--length", type=float, default=None, help="unknown phone: length in mm (0 or omitted: measured)")
    ap.add_argument("--width", type=float, default=None)
    ap.add_argument("--thickness", type=float, default=8.0)
    ap.add_argument("--no-detector", action="store_true")
    ap.add_argument("--weights", default=DEFAULT_WEIGHTS)
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--imgsz", type=int, default=1280)
    ap.add_argument("--device", default="0")
    ap.add_argument("--asset-dir", default=str(P.ASSET_DIR))
    ap.add_argument("--inset-mm", type=float, default=1.0)
    ap.add_argument("--lift-mm", type=float, default=T.LIFT_MM)
    ap.add_argument("--classifier", default=DEFAULT_CLASSIFIER)
    ap.add_argument("--report", default=None, help="JSON report path (default beside the inputs)")
    return ap.parse_args(argv)


def detector(args):
    if args.no_detector or not os.path.exists(args.weights):
        if not args.no_detector:
            print(f"RESULT detector: weights missing at {args.weights}; depth only", flush=True)
        return None
    from cell.perception_detector import UltralyticsBoxes
    return UltralyticsBoxes(args.weights, conf=args.conf, imgsz=args.imgsz, device=args.device)


def boxes_for(det, rgb):
    if det is None:
        return None
    bx = [b.as_list() for b in det.boxes(rgb)]
    return bx or None


# ----- real captures ------------------------------------------------------------------------

def model_for(args, meta, info):
    """The PhoneModel to write for: the catalogue's by name, else a generic one from the
    measurement (or --length/--width), saved beside the textures."""
    name = args.model or meta.get("model")
    if not name:
        raise SystemExit("no model name: give --model or capture with capture-v1.py --texture <model>")
    try:
        return P.get_model(name, args.asset_dir)
    except KeyError:
        L = args.length if args.length else info["length_mm"]
        W = args.width if args.width else info["width_mm"]
        return P.generic_model(name, L, W, args.thickness, label=name)


def run_capture(args):
    det = detector(args)
    results = []
    for folder in args.capture:
        cap = T.load_capture(folder)
        face = args.face or cap.meta.get("face")
        if face not in T.FACES:
            raise SystemExit(f"{folder}: face unknown; give --face screen|back")
        name = args.model or cap.meta.get("model")
        known = None
        try:
            known = P.get_model(name, args.asset_dir) if name else None
        except KeyError:
            known = None
        t0 = time.time()
        bx = boxes_for(det, cap.rgb)
        try:
            crop, info = T.extract_texture(cap, known, face, boxes=bx, top=args.top, lift_mm=args.lift_mm, inset_mm=args.inset_mm)
        except LookupError as e:
            print(f"RESULT {folder}: no phone found ({e}); detector boxes {len(bx or [])}", flush=True)
            results.append({"capture": folder, "error": str(e)})
            continue
        model = known or model_for(args, cap.meta, info)
        if known is None:
            # a generic model: size the texture to its own measurement
            crop, info = T.extract_texture(cap, model, face, boxes=bx, top=args.top, lift_mm=args.lift_mm, inset_mm=args.inset_mm)
        info["model"] = model.name
        paths = T.write_texture(model, face, crop, info, asset_dir=args.asset_dir)
        diff = "" if info["diff_length_mm"] is None else f"; catalogue {info['catalogue_length_mm']} x {info['catalogue_width_mm']} mm, difference {info['diff_length_mm']:+.1f} x {info['diff_width_mm']:+.1f} mm"
        print(f"RESULT {folder}: {model.name} {face}: measured {info['length_mm']:.1f} x {info['width_mm']:.1f} mm{diff}; "
              f"distance {info['distance_m']:.3f} m, tilt {info['tilt_deg']:.1f} deg, {info['source_px_per_mm']:.2f} source px/mm against "
              f"{info['texture_px_per_mm']:.2f} in the texture; mask {info['mask_source']}, top {info['top']} (score {info['top_score']}), "
              f"boxes {len(bx or [])}; wrote {paths[face]} in {time.time() - t0:.1f} s", flush=True)
        results.append(dict(info, paths=paths))
    rep = args.report or os.path.join(os.path.dirname(os.path.abspath(args.capture[0])), "phones-v3-report.json")
    with open(rep, "w") as fh:
        json.dump(results, fh, indent=1)
    print(f"RESULT report {rep}; real-texture models now: {P.real_models(args.asset_dir)}", flush=True)


# ----- the synthetic self-test ------------------------------------------------------------------

def run_selftest(args):
    det = detector(args)
    tmp = os.path.join(HERE, "dataset-selftest-textures") if args.selftest_captures is None else args.selftest_captures
    rows = []
    t_all = time.time()
    for name in SELFTEST_MODELS:
        m = P.get_model(name)
        tex_dir = os.path.join(tmp, "textures", name)
        paths = P.make_textures(m, 0, tex_dir)
        originals = {f: cv2.cvtColor(cv2.imread(str(p)), cv2.COLOR_BGR2RGB) for f, p in paths.items()}
        for face in T.FACES:
            for i, (dist, tilt, yaw) in enumerate(SELFTEST_POSES):
                cap, truth = T.synth_capture(originals[face], m.size_mm, distance_m=dist, tilt_deg_=tilt, yaw_deg=yaw,
                                             noise=args.noise, seed=i + 11)
                if args.selftest_captures:
                    cap.folder = T.save_capture(os.path.join(args.selftest_captures, name, f"{face}_{i + 1}"), cap.rgb, cap.depth_mm, cap.K,
                                                dict(cap.meta, model=name, face=face))
                t0 = time.time()
                bx = boxes_for(det, cap.rgb)
                row = {"model": name, "face": face, "distance_m": dist, "tilt_deg": tilt, "yaw_deg": yaw, "truth_top": truth["top"],
                       "detector_boxes": len(bx or [])}
                # auto on a back reads the bump end; a screen has no such cue, so the owner places the top
                # end to the image right (docs/photo-protocol.md) or passes --top: the test passes the truth
                top = "auto" if face == "back" else truth["top"]
                try:
                    crop, info = T.extract_texture(cap, m, face, boxes=bx, top=top, inset_mm=args.inset_mm)
                except LookupError as e:
                    row["error"] = str(e)
                    rows.append(row)
                    print(f"RESULT selftest {name} {face} pose {i + 1}: FAILED {e}", flush=True)
                    continue
                err = T.texture_error(crop, originals[face])
                row.update({"length_err_mm": round(info["length_mm"] - truth["length_mm"], 2),
                            "width_err_mm": round(info["width_mm"] - truth["width_mm"], 2),
                            "top": info["top"], "top_ok": info["top"] == truth["top"], "top_score": info["top_score"],
                            "mask_source": info["mask_source"], "mae": round(err["mae"], 2), "corr": round(err["corr"], 3),
                            "mae_flipped": round(err["mae_flipped"], 2), "tilt_err_deg": round(info["tilt_deg"] - truth["tilt_deg"], 2),
                            "seconds": round(time.time() - t0, 2)})
                rows.append(row)
                if args.selftest_assets and i == 1:
                    T.write_texture(m, face, crop, dict(info, synthetic=True), asset_dir=args.selftest_assets)
    ok = [r for r in rows if "error" not in r]
    backs = [r for r in ok if r["face"] == "back"]
    n_box = sum(1 for r in rows if r["detector_boxes"])
    print(f"RESULT selftest: {len(ok)} of {len(rows)} captures recovered ({len(SELFTEST_MODELS)} models x 2 faces x {len(SELFTEST_POSES)} poses, noise {args.noise}); "
          f"detector fired on {n_box}; "
          f"length error mean {np.mean([abs(r['length_err_mm']) for r in ok]):.2f} mm max {max(abs(r['length_err_mm']) for r in ok):.2f}, "
          f"width error mean {np.mean([abs(r['width_err_mm']) for r in ok]):.2f} mm max {max(abs(r['width_err_mm']) for r in ok):.2f}; "
          f"top end right on {sum(r['top_ok'] for r in backs)} of {len(backs)} backs by auto (screens take the top as given); texture MAE mean {np.mean([r['mae'] for r in ok]):.2f} max {max(r['mae'] for r in ok):.2f} of 255, "
          f"correlation mean {np.mean([r['corr'] for r in ok]):.3f} min {min(r['corr'] for r in ok):.3f}; flipped MAE mean {np.mean([r['mae_flipped'] for r in ok]):.2f}; "
          f"mask sources {dict(zip(*np.unique([r['mask_source'] for r in ok], return_counts=True)))}; "
          f"{np.mean([r['seconds'] for r in ok]):.2f} s per capture; {time.time() - t_all:.1f} s in all", flush=True)
    for r in rows:
        if "error" in r or not r.get("top_ok") or r["mae"] > 8:
            print(f"RESULT selftest look: {r}", flush=True)
    rep = args.report or os.path.join(HERE, "phones-v3-selftest.json")
    with open(rep, "w") as fh:
        json.dump(rows, fh, indent=1)
    if args.selftest_assets:
        print(f"RESULT selftest assets: {P.real_models(args.selftest_assets)} under {args.selftest_assets} "
              f"(faces {[P.real_faces(n, args.selftest_assets) for n in P.real_models(args.selftest_assets)]})", flush=True)
    print(f"RESULT report {rep}", flush=True)


# ----- classify-v2 on rendered crops --------------------------------------------------------------

def screen_visible(truth: dict, camera: str):
    """The writer's screen_visible, or before that key existed: face_up for the cameras that
    look down, not face_up for the station camera that looks up (classify-v2's rule)."""
    sv = truth.get("screen_visible")
    if sv is None and truth.get("face_up") is not None:
        sv = bool(truth["face_up"]) if camera != "station" else not bool(truth["face_up"])
    return bool(sv)


def run_score(args):
    from cell.brand import BrandClassifier, crop_from
    coco = json.load(open(os.path.join(args.score, "annotations.json")))
    clf = BrandClassifier.from_dir(args.classifier)
    cats = {c["id"]: c for c in coco["categories"]}
    imgs = {im["id"]: im for im in coco["images"]}
    per = {}
    cache = {}
    n = 0
    for a in coco["annotations"]:
        im = imgs[a["image_id"]]
        tr = a.get("truth", {})
        if tr.get("covered"):
            continue
        if im["file_name"] not in cache:
            bgr = cv2.imread(os.path.join(args.score, im["file_name"]))
            cache[im["file_name"]] = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB) if bgr is not None else None
        rgb = cache[im["file_name"]]
        if rgb is None:
            continue
        crop = crop_from(rgb, a["bbox"])
        if crop is None:
            continue
        brand, conf, probs = clf.classify(crop)
        cat = cats[a["category_id"]]
        screen = screen_visible(tr, im["camera"])
        key = (cat["name"], im["camera"], "screen" if screen else "back")
        d = per.setdefault(key, {"n": 0, "confident": 0, "right": 0, "raw_right": 0, "screen_mass": 0.0, "brand": cat.get("brand")})
        d["n"] += 1
        truth_brand = cat.get("brand")
        raw = clf.brands[int(np.argmax(probs))]
        d["raw_right"] += int(raw == (("screen" if screen else truth_brand)))
        d["screen_mass"] += clf.screen_probability(probs)
        if brand is not None:
            d["confident"] += 1
            d["right"] += int(brand == truth_brand)
        n += 1
    for key in sorted(per):
        d = per[key]
        print(f"RESULT score {key[0]} ({d['brand']}) {key[1]} {key[2]}: {d['n']} crops, raw right {d['raw_right'] / d['n']:.2f}, "
              f"confident {d['confident']} ({100 * d['confident'] / d['n']:.0f}%), confident right {d['right']} of {d['confident']}, "
              f"mean screen mass {d['screen_mass'] / d['n']:.2f}", flush=True)
    for face in ("back", "screen"):
        ds = [d for k, d in per.items() if k[2] == face]
        if ds:
            nn = sum(d["n"] for d in ds); nc = sum(d["confident"] for d in ds); nr = sum(d["right"] for d in ds)
            print(f"RESULT score all {face} crops: {nn}, raw right {sum(d['raw_right'] for d in ds) / nn:.2f}, confident {nc} ({100 * nc / nn:.0f}%), "
                  f"confident right {nr} of {nc}, mean screen mass {sum(d['screen_mass'] for d in ds) / nn:.2f}", flush=True)
    print(f"RESULT score: {n} uncovered crops from {args.score} with {args.classifier} (threshold {clf.threshold:.3f})", flush=True)


def run_sheet(args, per_cell: int = 6, cell_px: int = 160):
    """<dataset>/real-texture-sheet.png: for every model of the dataset one row per face with
    up to `per_cell` uncovered crops from the overhead and hand cameras, each captioned with
    the camera, beside the texture files the asset was built from."""
    coco = json.load(open(os.path.join(args.score or args.sheet, "annotations.json")))
    cats = {c["id"]: c for c in coco["categories"]}
    imgs = {im["id"]: im for im in coco["images"]}
    cells = {}
    cache = {}
    for a in coco["annotations"]:
        tr = a.get("truth", {})
        if tr.get("covered"):
            continue
        im = imgs[a["image_id"]]
        key = (cats[a["category_id"]]["name"], "screen" if screen_visible(tr, im["camera"]) else "back")
        if len(cells.setdefault(key, [])) >= per_cell:
            continue
        if im["file_name"] not in cache:
            cache[im["file_name"]] = cv2.imread(os.path.join(args.sheet, im["file_name"]))
        bgr = cache[im["file_name"]]
        if bgr is None:
            continue
        x, y, w, h = [int(round(v)) for v in a["bbox"]]
        pad = int(0.15 * max(w, h))
        crop = bgr[max(0, y - pad):y + h + pad, max(0, x - pad):x + w + pad]
        if crop.size == 0:
            continue
        sc = cell_px / max(crop.shape[:2])
        crop = cv2.resize(crop, (max(1, int(crop.shape[1] * sc)), max(1, int(crop.shape[0] * sc))))
        tile = np.full((cell_px, cell_px, 3), 40, np.uint8)
        oy, ox = (cell_px - crop.shape[0]) // 2, (cell_px - crop.shape[1]) // 2
        tile[oy:oy + crop.shape[0], ox:ox + crop.shape[1]] = crop
        cv2.putText(tile, im["camera"], (4, cell_px - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
        cells[key].append(tile)
    rows = []
    label_w = 220
    for key in sorted(cells):
        name, face = key
        tex = os.path.join(args.asset_dir, f"{name}_real", f"{face}.png")
        src = cv2.imread(tex)
        if src is not None:
            sc = cell_px / max(src.shape[:2])
            src = cv2.resize(src, (max(1, int(src.shape[1] * sc)), max(1, int(src.shape[0] * sc))))
        srct = np.full((cell_px, cell_px, 3), 60, np.uint8)
        if src is not None:
            oy, ox = (cell_px - src.shape[0]) // 2, (cell_px - src.shape[1]) // 2
            srct[oy:oy + src.shape[0], ox:ox + src.shape[1]] = src
        cv2.putText(srct, "texture file", (4, cell_px - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
        lab = np.full((cell_px, label_w, 3), 25, np.uint8)
        cv2.putText(lab, name, (6, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.putText(lab, f"{face}: {len(cells[key])} crops", (6, 75), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1, cv2.LINE_AA)
        tiles = cells[key] + [np.full((cell_px, cell_px, 3), 25, np.uint8)] * (per_cell - len(cells[key]))
        rows.append(np.hstack([lab, srct] + tiles))
    if not rows:
        print("RESULT sheet: no uncovered crops in the dataset", flush=True)
        return
    sheet = np.vstack(rows)
    out = os.path.join(args.sheet, "real-texture-sheet.png")
    cv2.imwrite(out, sheet)
    print(f"RESULT sheet: {len(rows)} rows (model x face) of up to {per_cell} crops each, {sheet.shape[1]} x {sheet.shape[0]} px, {out}", flush=True)


def main(argv=None):
    args = parse_args(argv)
    if args.selftest:
        run_selftest(args)
    elif args.capture:
        run_capture(args)
    elif args.sheet:
        run_sheet(args)
    else:
        run_score(args)
    print("RESULT done.", flush=True)


if __name__ == "__main__":
    main()
