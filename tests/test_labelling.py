"""cell/labelling.py (label-v1.py's library) on synthetic data: masks from depth and colour,
polygons, the lot folder walk, the COCO writer's keys, the review flags, the LabelMe export
and import round trip and the comparison with a truth file. No model, no torch.
    source ~/env_isaacsim/bin/activate && python -m pytest tests/test_labelling.py -q
"""
import json
import os
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from cell import labelling as L  # noqa: E402
from cell.brand import BRANDS  # noqa: E402
from cell.perception_detector import polygon_mask  # noqa: E402

TABLE_RGB = (205, 182, 150)
PHONE_RGB = (40, 40, 45)
TABLE_MM = 1600.0


def scene(phones, w=240, h=180, table_rgb=TABLE_RGB):
    """A table image and its depth (mm) with axis-aligned phones (x, y, w, h, thickness_mm, rgb),
    later phones lying on earlier ones. Returns (rgb, depth, rect masks in draw order)."""
    rgb = np.zeros((h, w, 3), dtype=np.uint8)
    rgb[:] = table_rgb
    depth = np.full((h, w), TABLE_MM)
    masks = []
    for (x, y, pw, ph, t, colour) in phones:
        m = np.zeros((h, w), dtype=bool)
        m[y:y + ph, x:x + pw] = True
        rgb[m] = colour
        depth[m] = np.minimum(depth[m], TABLE_MM) - t
        masks.append(m)
    return rgb, depth, masks


def mask_iou(a, b):
    return (a & b).sum() / max(1, (a | b).sum())


def loose(x, y, w, h, px=3):
    return [x - px, y - px, x + w + px, y + h + px, 0.9]


# ----- masks ---------------------------------------------------------------------------

def test_depth_mask_exact_depth():
    rgb, depth, (m,) = scene([(60, 50, 80, 40, 8.0, PHONE_RGB)])
    mask, region, source, sigma = L.propose_mask(rgb, depth, loose(60, 50, 80, 40))
    assert source == "depth"
    assert sigma < 1.0
    assert mask_iou(mask, m) > 0.95


def test_depth_levels_leave_the_phone_lying_across():
    # phone A, and phone B lying across A's right end (8 mm higher): A's box gets A's visible part only
    rgb, depth, (ma, mb) = scene([(40, 60, 100, 40, 8.0, PHONE_RGB), (120, 30, 40, 100, 8.0, (90, 60, 60))])
    visible_a = ma & ~mb
    mask, _, source, _ = L.propose_mask(rgb, depth, loose(40, 60, 100, 40))
    assert source == "depth"
    # B's raised part is left out entirely; B's own ends inside the loose box lie at A's
    # height and the depth cannot tell them from A (a person moves the box in LabelMe)
    assert (mask & ma & mb).sum() == 0
    assert mask_iou(mask, visible_a) > 0.85


def test_fill_holes_fills_small_holes_only():
    m = np.zeros((60, 80), dtype=bool)
    m[10:50, 10:70] = True
    m[20:23, 30:33] = False                                                     # a missing-depth speck: filled
    m[25:45, 40:60] = False                                                     # a phone lying across: 17 percent, stays open
    f = L.fill_holes(m)
    assert f[20:23, 30:33].all() and not f[30:40, 45:55].any()


def test_planes_separate_a_tilted_phone_lying_across():
    # phone A flat on the table; phone B across A's right end, tilted so its depth runs from
    # the table up over A: no depth gap separates them, the plane fit does
    rgb, depth, (ma, mb) = scene([(40, 60, 100, 40, 8.0, PHONE_RGB), (120, 20, 40, 120, 8.0, (90, 60, 60))])
    ramp = np.linspace(0.0, 30.0, 120)[:, None] * np.ones((1, 40))              # B slopes 30 mm along its length
    depth[20:140, 120:160] = TABLE_MM - 8.0 - ramp                              # B at the table at its top end, 38 mm up at the bottom
    depth[ma & ~mb] = TABLE_MM - 8.0
    visible_a = ma & ~mb
    intr = {"fx": 600.0, "fy": 600.0, "cx": 120.0, "cy": 90.0}
    mask, _, source, _ = L.propose_mask(rgb, depth, loose(40, 60, 100, 40), intrinsics=intr)
    assert source == "depth"
    assert (mask & ma & mb).sum() < 0.05 * (ma & mb).sum()
    assert mask_iou(mask, visible_a) > 0.85
    # the same scene without intrinsics still works through the default pinhole
    mask2, _, source2, _ = L.propose_mask(rgb, depth, loose(40, 60, 100, 40))
    assert source2 == "depth" and mask_iou(mask2, visible_a) > 0.85


def test_boxes_region_enlarges_a_small_pile_only():
    anns = [{"bbox": [600, 300, 60, 30]}, {"bbox": [640, 320, 50, 40]}]
    x0, y0, x1, y1 = L.boxes_region(anns, 1280, 720)
    assert x0 < 600 and y0 < 300 and x1 > 690 and y1 > 360 and (x1 - x0) * (y1 - y0) < 0.3 * 1280 * 720
    assert L.boxes_region([{"bbox": [10, 10, 1200, 600]}], 1280, 720) is None
    assert L.boxes_region([], 1280, 720) is None


def test_noisy_depth_falls_back_to_colour():
    rgb, depth, (m,) = scene([(60, 50, 80, 40, 8.0, PHONE_RGB)])
    depth = depth + np.random.default_rng(0).normal(0, 11.0, depth.shape)      # a D435 at 1.6 m
    mask, _, source, sigma = L.propose_mask(rgb, depth, loose(60, 50, 80, 40))
    assert source == "colour"
    assert sigma > 5.0
    assert mask_iou(mask, m) > 0.9


def test_no_depth_uses_colour_and_same_colour_falls_to_box():
    rgb, _, (m,) = scene([(60, 50, 80, 40, 8.0, PHONE_RGB)])
    mask, _, source, sigma = L.propose_mask(rgb, None, loose(60, 50, 80, 40))
    assert source == "colour" and mask_iou(mask, m) > 0.9 and not np.isfinite(sigma)
    rgb2, _, _ = scene([(60, 50, 80, 40, 8.0, TABLE_RGB)])                   # a phone the table's colour
    mask2, (u0, u1, v0, v1), source2, _ = L.propose_mask(rgb2, None, loose(60, 50, 80, 40))
    assert source2 == "box"
    assert mask2[v0:v1, u0:u1].all() and mask2.sum() == (u1 - u0) * (v1 - v0)


def test_propose_image_polygons_round_trip():
    rgb, depth, (m,) = scene([(60, 50, 80, 40, 8.0, PHONE_RGB)])
    props = L.propose_image(rgb, depth, [loose(60, 50, 80, 40), [200, 150, 230, 175, 0.3]])
    assert len(props) == 2
    p = props[0]
    assert p["mask_source"] == "depth" and p["score"] == pytest.approx(0.9)
    back = polygon_mask({"segmentation": p["segmentation"]}, rgb.shape[1], rgb.shape[0])
    assert mask_iou(back, m) > 0.9
    assert p["area"] == pytest.approx(m.sum(), rel=0.05)
    assert props[1]["mask_source"] == "box" and props[1]["segmentation"] == L.box_polygon(props[1]["bbox"])


def test_polygons_from_mask_simplifies_a_rectangle():
    m = np.zeros((100, 100), dtype=bool)
    m[20:60, 10:70] = True
    polys = L.polygons_from_mask(m)
    assert len(polys) == 1 and len(polys[0]) == 8                              # four corners
    assert mask_iou(polygon_mask({"segmentation": polys}, 100, 100), m) > 0.95


# ----- the lot folder -----------------------------------------------------------------

def make_lot(root, brand, captures, meta_extra=None, with_depth=True):
    lot = os.path.join(root, brand)
    for name in captures:
        d = os.path.join(lot, name)
        os.makedirs(d, exist_ok=True)
        rgb, depth, _ = scene([(60, 50, 80, 40, 8.0, PHONE_RGB)])
        for cam in ("cam1", "cam2"):
            cv2.imwrite(os.path.join(d, f"{cam}.png"), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            if with_depth:
                cv2.imwrite(os.path.join(d, f"{cam}-depth.png"), depth.astype(np.uint16))
        cv2.imwrite(os.path.join(d, "sheet-old.png"), np.zeros((4, 4, 3), dtype=np.uint8))   # not a frame
        meta = {"brand": brand, "lighting": "full", **(meta_extra or {})}
        json.dump(meta, open(os.path.join(d, "meta.json"), "w"))
    return lot


def test_find_captures_lot_dirs_and_brand(tmp_path):
    date = tmp_path / "2026-12-18"
    apple = make_lot(str(date), "apple", ["01_full", "02_half", "10_room"])
    mixed = make_lot(str(date), "mixed", ["01_full"], {"held_out": True})
    os.makedirs(os.path.join(apple, "sheets"))                                 # label-v1's own output is not a capture
    cv2.imwrite(os.path.join(apple, "sheets", "01_full.png"), np.zeros((4, 4, 3), dtype=np.uint8))
    caps = L.find_captures(apple)
    assert [c.name for c in caps] == ["01_full", "02_half", "10_room"]
    assert [c.arrangement for c in caps] == [1, 2, 10]
    assert caps[0].lighting == "full" and caps[1].lighting == "full"          # meta.json wins over the folder name
    assert [f.cam for f in caps[0].frames] == ["cam1", "cam2"]
    assert all(f.depth_path and os.path.exists(f.depth_path) for f in caps[0].frames)
    assert L.lot_brand(apple, caps) == ("apple", False)
    assert L.lot_brand(mixed, L.find_captures(mixed)) == (None, True)
    assert sorted(os.path.basename(d) for d in L.lot_dirs(str(date))) == ["apple", "mixed"]
    assert L.lot_dirs(apple) == [apple]
    # the folder name alone gives the brand when meta.json has none
    plain = make_lot(str(tmp_path / "other-day"), "samsung", ["03_full"])
    for c in L.find_captures(plain):
        c.meta.pop("brand")
    assert L.lot_brand(plain, L.find_captures(plain))[0] == "samsung"


# ----- the COCO file ------------------------------------------------------------------

WRITER_IMAGE_KEYS = {"id", "file_name", "depth_file", "width", "height", "camera", "fx", "fy", "cx", "cy", "camera_world"}
WRITER_ANN_KEYS = {"id", "image_id", "category_id", "bbox", "area", "segmentation", "iscrowd", "truth"}


def build_coco(tmp_path, brand="apple", meta_extra=None):
    lot = make_lot(str(tmp_path), brand, ["01_full"], meta_extra)
    caps = L.find_captures(lot)
    coco = L.new_coco(lot, *L.lot_brand(lot, caps))
    for cap in caps:
        for fr in cap.frames:
            rgb, depth = L.read_rgb(fr.rgb_path), L.read_depth_mm(fr.depth_path)
            im = L.add_image(coco, lot, cap, fr, rgb.shape[1], rgb.shape[0])
            props = L.propose_image(rgb, depth, [loose(60, 50, 80, 40), [150, 120, 200, 160, 0.4]])
            L.set_review(im, L.review_reasons(props))
            for p in props:
                L.add_annotation(coco, im, p, coco["info"]["lot_brand"])
    return lot, coco


def test_coco_writer_keys_and_truth_fields(tmp_path):
    intr = {"intrinsics": {"cam1": {"fx": 900.0, "fy": 900.0, "cx": 120.0, "cy": 90.0}}, "camera_world": {"cam1": list(np.eye(4).reshape(-1))}}
    lot, coco = build_coco(tmp_path, "google", intr)
    path = os.path.join(lot, "annotations.json")
    L.write_coco(path, coco)
    back = L.load_coco(path)
    assert back["info"]["lot"] == "google" and back["info"]["lot_brand"] == "google" and back["info"]["held_out"] is False
    assert len(back["images"]) == 2 and len(back["annotations"]) == 4
    im = back["images"][0]
    assert WRITER_IMAGE_KEYS <= set(im)
    assert im["file_name"] == "01_full/cam1.png" and im["depth_file"] == "01_full/cam1-depth.png" and im["camera"] == "cam1"
    assert im["fx"] == 900.0 and im["camera_world"][0] == 1.0 and im["arrangement"] == 1 and im["lighting"] == "full"
    assert back["images"][1]["fx"] is None                                     # cam2 had no intrinsics in meta.json
    assert im["review"] is True and "low confidence" in im["review_reasons"]
    a = back["annotations"][0]
    assert WRITER_ANN_KEYS <= set(a)
    assert a["truth"] == {"lot_brand": "google", "screen_visible": None}
    assert a["mask_source"] == "depth" and a["score"] == pytest.approx(0.9) and a["iscrowd"] == 0
    assert a["bbox"][2] > 0 and a["bbox"][3] > 0 and a["area"] > 0
    # the training scripts' lookups: brand per category, the five brands with their own ids, unlabelled last
    brand_of_cat = {c["id"]: c.get("brand") for c in back["categories"]}
    assert brand_of_cat[a["category_id"]] == "google"
    assert [c["name"] for c in back["categories"]] == BRANDS + [L.UNLABELLED]
    assert brand_of_cat[len(BRANDS) + 1] is None


def test_mixed_lot_is_unlabelled_and_held_out(tmp_path):
    lot, coco = build_coco(tmp_path, "mixed", {"held_out": True})
    assert coco["info"]["lot_brand"] is None and coco["info"]["held_out"] is True
    assert all(c["name"] == L.UNLABELLED for c in coco["categories"] if c["id"] == coco["annotations"][0]["category_id"])
    assert coco["annotations"][0]["truth"]["lot_brand"] is None


def test_review_reasons():
    ok = {"bbox": [10, 10, 80, 40], "score": 0.9, "mask_source": "depth"}
    assert L.review_reasons([]) == ["no boxes"]
    assert L.review_reasons([ok]) == []
    assert L.review_reasons([dict(ok, score=0.3)]) == ["low confidence"]
    assert L.review_reasons([ok, dict(ok, bbox=[20, 15, 80, 40])]) == ["overlapping boxes"]          # IoU 0.52: a double
    assert L.review_reasons([ok, dict(ok, bbox=[70, 30, 80, 40])]) == []                               # 0.08: touching neighbours
    assert L.review_reasons([dict(ok, bbox=[10, 10, 160, 80])], median_area=80 * 40) == ["oversize box"]
    assert L.review_reasons([dict(ok, mask_source="box")]) == ["box mask"]
    assert L.flag_annotation(dict(ok, mask_source="box")) and not L.flag_annotation(ok)


# ----- LabelMe -------------------------------------------------------------------------

def test_labelme_export_and_import_round_trip(tmp_path):
    lot, coco = build_coco(tmp_path, "apple")
    im = coco["images"][0]
    anns = L.annotations_of(coco, im["id"])
    assert len(anns) == 2
    data = L.labelme_export(coco, im)
    assert data["imagePath"] == "cam1.png" and data["imageHeight"] == im["height"] and data["flags"] == {"review": True}
    assert [s["shape_type"] for s in data["shapes"]] == ["rectangle", "rectangle"]
    assert [s["label"] for s in data["shapes"]] == ["apple", "apple"]
    assert [s["group_id"] for s in data["shapes"]] == [anns[0]["id"], anns[1]["id"]]
    assert data["shapes"][0]["flags"] == {"screen": False, "back": False}
    x, y, w, h = anns[0]["bbox"]
    assert data["shapes"][0]["points"] == [[x, y], [x + w, y + h]]
    assert L.labelme_path(lot, im) == os.path.join(lot, "01_full", "cam1.json")

    # unchanged file: everything kept, masks preserved, the image counted as reviewed
    seg_before = [list(a["segmentation"][0]) for a in anns]
    anns[0]["pred"] = {"brand": "apple", "confidence": 0.98}
    stats = L.labelme_import(coco, im, json.loads(json.dumps(data)))
    assert stats == {"kept": 2, "moved": 0, "added": 0, "deleted": 0}
    kept = L.annotations_of(coco, im["id"])
    assert [a["segmentation"][0] for a in kept] == seg_before and all(a["edited"] is False for a in kept)
    assert kept[0]["pred"]["brand"] == "apple"                                    # the face pass's answer survives a kept box
    assert im["reviewed"] is True and im["review"] is True                      # the file still said review

    # a person moves box 1 (and marks it a screen), deletes box 2, adds a samsung box, clears review
    edited = L.labelme_export(coco, im)
    edited["flags"]["review"] = False
    s0 = edited["shapes"][0]
    s0["points"] = [[p[0] + 10, p[1] + 5] for p in s0["points"]]
    s0["flags"] = {"screen": True, "back": False}
    edited["shapes"] = [s0, {"label": "Samsung", "points": [[150.0, 120.0], [200.0, 160.0]], "group_id": None,
                             "shape_type": "rectangle", "flags": {"screen": False, "back": True}, "description": ""}]
    calls = []

    def remask(bbox):
        calls.append(list(bbox))
        return {"segmentation": L.box_polygon(bbox), "area": int(bbox[2] * bbox[3]), "mask_source": "colour", "depth_sigma_mm": None}
    stats = L.labelme_import(coco, im, edited, remask)
    assert stats == {"kept": 0, "moved": 1, "added": 1, "deleted": 1}
    assert len(calls) == 2
    new = L.annotations_of(coco, im["id"])
    assert len(new) == 2 and len(coco["annotations"]) == 4                     # the other image untouched
    moved, added = new
    assert moved["bbox"] == [x + 10, y + 5, w, h] and moved["edited"] is True and moved["mask_source"] == "colour"
    assert moved["truth"] == {"lot_brand": "apple", "screen_visible": True} and moved["score"] == pytest.approx(0.9)
    assert added["bbox"] == [150, 120, 50, 40] and added["score"] is None and added["truth"]["screen_visible"] is False
    cats = {c["id"]: c["name"] for c in coco["categories"]}
    assert cats[moved["category_id"]] == "apple" and cats[added["category_id"]] == "samsung"
    assert im["review"] is False and im["review_reasons"] == []
    assert coco["info"]["corrections"] == {"kept": 2, "moved": 1, "added": 1, "deleted": 1, "reviewed_images": 2}
    L.renumber(coco)
    assert [a["id"] for a in coco["annotations"]] == [1, 2, 3, 4]
    # a polygon shape is the mask itself
    poly = {"label": "apple", "points": [[20.0, 20.0], [60.0, 20.0], [60.0, 50.0], [20.0, 50.0]], "group_id": None,
            "shape_type": "polygon", "flags": {}}
    L.labelme_import(coco, im, {"flags": {}, "shapes": [poly]})
    (only,) = L.annotations_of(coco, im["id"])
    assert only["mask_source"] == "labelme" and only["bbox"] == [20, 20, 40, 30] and only["area"] == 1200
    assert only["truth"]["screen_visible"] is None
    # an unknown label becomes its own category rather than being dropped
    L.labelme_import(coco, im, {"flags": {}, "shapes": [dict(poly, label="Nokia ")]})
    assert any(c["name"] == "nokia" and c["brand"] == "nokia" for c in coco["categories"])


# ----- contact sheet ------------------------------------------------------------------

def test_draw_boxes_and_contact_sheet(tmp_path):
    lot, coco = build_coco(tmp_path)
    im = coco["images"][0]
    rgb = L.read_rgb(os.path.join(lot, im["file_name"]))
    anns = L.annotations_of(coco, im["id"])
    anns[0]["truth"]["screen_visible"] = True
    bgr = L.draw_boxes(rgb, anns)
    assert bgr.shape == rgb.shape and not np.array_equal(bgr, cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    sheet = L.contact_sheet([("cam1", bgr), ("cam2", bgr[:100])], "lot / 01_full", panel_width=480)
    assert sheet.shape[1] == 960 and sheet.shape[0] > 28 + 22 + 100
    region = L.boxes_region(anns, rgb.shape[1], rgb.shape[0], max_fraction=1.0)
    big = L.enlarged_panel(rgb, anns, region, target_width=480)
    assert big.shape[1] == 480 and big.shape[0] == int(round((region[3] - region[1]) * 480 / (region[2] - region[0])))


# ----- comparison with a truth file --------------------------------------------------

def test_compare_to_truth(tmp_path):
    lot, coco = build_coco(tmp_path, "apple", {"source": {"cam1": {"dataset": "val", "file_name": "images/00000_cam1.png"},
                                                          "cam2": {"dataset": "val", "file_name": "images/00000_hand.png"}}})
    assert coco["images"][0]["source"] == {"dataset": "val", "file_name": "images/00000_cam1.png"}
    # a writer-like truth: the same phone as the proposals' first box, an iphone_x at 1.6 m, face up
    world = list(np.eye(4).reshape(-1)); world[14] = 1.6
    rect = L.box_polygon([60, 50, 80, 40])
    truth = {"images": [{"id": 7, "file_name": "images/00000_cam1.png", "width": 240, "height": 180, "camera": "cam1", "fx": 924.0, "camera_world": world},
                        {"id": 8, "file_name": "images/00000_hand.png", "width": 240, "height": 180, "camera": "hand", "fx": 924.0, "camera_world": world}],
             "categories": [{"id": 3, "name": "iphone_x", "brand": "apple"}, {"id": 5, "name": "galaxy_s2", "brand": "samsung"}],
             "annotations": [{"id": 1, "image_id": 7, "category_id": 3, "bbox": [60, 50, 80, 40], "area": 3200, "segmentation": rect,
                              "truth": {"face_up": True, "z_top": 0.008, "covered": False}},
                             {"id": 2, "image_id": 8, "category_id": 5, "bbox": [60, 50, 80, 40], "area": 3200, "segmentation": rect,
                              "truth": {"face_up": False, "z_top": 0.008, "covered": False}},
                             {"id": 3, "image_id": 8, "category_id": 5, "bbox": [0, 0, 6, 6], "area": 36, "segmentation": L.box_polygon([0, 0, 6, 6]),
                              "truth": {"face_up": False, "z_top": 0.008, "covered": True}}]}
    for im in coco["images"]:
        a = L.annotations_of(coco, im["id"])[0]
        a["truth"]["screen_visible"] = True
        a["pred"] = {"brand": "apple" if im["camera"] == "cam1" else "samsung", "confidence": 0.99}
    n = L.compare_to_truth(coco, truth)
    assert n["images"] == 2 and n["truth"] == 3 and n["truth_visible"] == 2
    assert n["found"] == 2 and n["found_visible"] == 2 and n["recall_visible"] == 1.0
    assert n["proposals"] == 4 and n["extra"] == 2 and n["merged"] == 0 and n["precision"] == 0.5
    assert n["polygon_iou_mean"] > 0.9
    assert n["face_filled"] == 2 and n["face_agree"] == 1                        # cam2's phone lies face down
    assert n["lot_label_right"] == 1 and n["lot_label_wrong"] == 1
    assert n["flag_on_wrong"] == 1 and n["flag_on_right"] == 0
    assert n["by_source"]["depth"]["n"] == 2
