"""Area 3 step 1 side job: retrain the one-class phone detector (nano YOLO, 1280 px) on the
catalogue image set, into its own run directory so nothing overwrites it. The weights in
runs/classify-v1/phone-detector were replaced by a one-epoch smoke run on 2026-12-18
(results.csv: one epoch, mAP50 0.16), which is why detect-boxes-v1.py got three boxes per
phone from them. EPOCHS=30 DATA=runs/classify-v1/yolo/data.yaml NAME=phone-detector-v2.
Runs in ~/env_gputest under the GPU lock (training).
"""
import os, time
from ultralytics import YOLO

HERE = os.path.dirname(os.path.abspath(__file__))
EPOCHS = int(os.environ.get("EPOCHS", "30"))
DATA = os.path.join(HERE, os.environ.get("DATA", "runs/classify-v1/yolo/data.yaml"))
NAME = os.environ.get("NAME", "phone-detector-v2")
t0 = time.time()
model = YOLO("yolo11n.pt")
model.train(data=DATA, epochs=EPOCHS, imgsz=1280, batch=8, workers=4, project=os.path.join(HERE, "runs"), name=NAME,
            exist_ok=True, plots=False, verbose=False)
best = os.path.join(HERE, "runs", NAME, "weights", "best.pt")
m = YOLO(best).val(data=DATA, imgsz=1280, batch=8, plots=False, verbose=False)
print(f"RESULT detector-v2: {EPOCHS} epochs in {(time.time() - t0) / 60:.1f} min; mAP50 {m.box.map50:.3f}, mAP50-95 {m.box.map:.3f}, "
      f"precision {m.box.mp:.3f}, recall {m.box.mr:.3f}; weights {os.path.relpath(best, HERE)}", flush=True)
