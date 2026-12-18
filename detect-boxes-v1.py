"""Area 3 step 1: run the phone detector over a saved image set and write its boxes to a
JSON file, so the geometry side (cell/perception_detector.py, JsonBoxes) can run in the
Isaac venv without torch. DATASET=dataset-val20 WEIGHTS=runs/classify-v1/phone-detector/weights/best.pt
CONF=0.25 IMGSZ=1280 OUT=<dataset>/boxes-<weights run name>.json. Runs in ~/env_gputest.
"""
import json, os, time
import cv2
import numpy as np

from cell.perception_detector import UltralyticsBoxes, JsonBoxes

HERE = os.path.dirname(os.path.abspath(__file__))
DATASET = os.path.join(HERE, os.environ.get("DATASET", "dataset-val20"))
WEIGHTS = os.path.join(HERE, os.environ.get("WEIGHTS", "runs/classify-v1/phone-detector/weights/best.pt"))
CONF = float(os.environ.get("CONF", "0.25"))
IMGSZ = int(os.environ.get("IMGSZ", "1280"))
run_name = os.path.basename(os.path.dirname(os.path.dirname(WEIGHTS)))
OUT = os.environ.get("OUT", os.path.join(DATASET, f"boxes-{run_name}.json"))

coco = json.load(open(os.path.join(DATASET, "annotations.json")))
src = UltralyticsBoxes(WEIGHTS, conf=CONF, imgsz=IMGSZ)
boxes, n_boxes = {}, 0
t0 = time.time()
for im in coco["images"]:
    rgb = cv2.cvtColor(cv2.imread(os.path.join(DATASET, im["file_name"])), cv2.COLOR_BGR2RGB)
    b = src.boxes(rgb, im["file_name"])
    boxes[im["file_name"]] = b
    n_boxes += len(b)
dt = time.time() - t0
JsonBoxes.write(OUT, boxes, weights=os.path.relpath(WEIGHTS, HERE), conf=CONF, imgsz=IMGSZ, dataset=os.path.relpath(DATASET, HERE),
                names=list(src.model.names.values()))
print(f"RESULT boxes: {len(coco['images'])} images, {n_boxes} boxes ({len(coco['annotations'])} truth instances), "
      f"{1000 * dt / len(coco['images']):.0f} ms per image on {src.device}; written to {os.path.relpath(OUT, HERE)}", flush=True)
