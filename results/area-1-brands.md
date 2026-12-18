# Area 1: brand recognition with an unknown bin

## Step 1: the 20-model catalogue (catalogue-v1.py, 2026-12-18)

- `cell/catalogue.py`: 20 historic models, four per brand in `BRANDS =
  ("apple", "samsung", "google", "motorola", "other")`, 2010 to 2020, with
  the public spec-sheet dimensions and masses (source named per entry):
  iPhone 4, 6, X, 11; Galaxy S II, S5, S8, S20; Nexus 5, Pixel, Pixel 3,
  Pixel 4a; Droid RAZR, Moto G (2013), Moto G5 Plus, Moto G Power (2020);
  Lumia 920, HTC One M8, LG G4, OnePlus 7T. Lengths 115.2 to 160.9 mm,
  widths 58.6 to 76.1 mm, thickness 6.9 to 11.6 mm, 116 to 199 g. The block
  comment at the top says the owner may edit the list; `brand` is the sort
  key and `UNKNOWN = "unknown"` is the bin label, not a brand.
- `cell/phones.py`: `PhoneModel` gains `brand` (default "other"), `year`,
  `label`, `back_colours` (the seed picks one), `end_bezel_mm` and
  `top_panel`; `CameraBump` gains `flash` and `lens_scale`. All default, so
  the eight stand-ins render pixel-identical to the committed PNGs (checked
  for all 24). `get_model(name)` looks in `MODELS` then `CATALOGUE`;
  `models_by_brand()` and `all_models()` added.
- Texture generator: brand glyphs `apple` (bitten apple with leaf),
  `samsung` (wordmark bar across the width with letter gaps), `google`
  (ring G open to the right), `motorola` (batwing M cut from a disc), drawn
  in the phone's upright frame (top end at +x); a `diagonal` lens layout
  for square modules; a flash dot beside single lenses; two-tone top panel
  for the first Pixels; home-button era fronts (`home-round`, `home-pill`,
  `keys`) with wide end bezels and an earpiece slot. Camera layouts used:
  single (round or in a square module), dual vertical (`2 row`), triple
  module (`3 row`), triple across in a round module (`3 column`), square
  module with two lenses on the diagonal. Brand "other" carries only generic
  marks on purpose, so no single logo stands for it.
- Assets: 20 models x seeds 0, 1, 2 = 60 phones, 240 files, 0.82 MB,
  built in 3.5 s with plain USD and PIL under `assets/phones/<name>_s<seed>/`
  (committed, as the first 24 were). Contact sheet catalogue-v1-sheet.png.
- Tests: `tests/test_catalogue.py`, 7 tests (20 models, 4 per brand, size
  ranges 100 to 180 x 50 to 90 x 6 to 14 mm, names unique and USD-safe,
  brand marks and layouts, lookups, all 20 assets build for one seed into a
  temp dir, seeds pick different back colours). Suite: 213 passing.
- Not done, for step 2 onward: the brand zones (`cell/geometry.py`,
  `cell/sorting.py`, another session), a `random_pile(..., models=
  CATALOGUE)` run under RTX, and the detector and classifier retrain.
- Approximate by design: bump positions, colours and bezel widths are read
  off product photographs; the Nexus 5 shows a plain bar where the real
  back has a "nexus" wordmark; curved edges, rounded corners and the S8's
  edge screen are not modelled.

## Steps 2 and 3, first pass (2026-12-18, main session)

- Brand zones and brand sorting merged (`cell/geometry.py` `brand_zones()`,
  `cell/sorting.py` `zone_of` / `brand_zone_of`, `Detection.brand`,
  `sort-brand-v1.py`, `sort-bench-v1.py ZONES=brand`); 244 tests pass.
- sort-brand-v1 on a 10-phone pile of the 20-model catalogue (ground-truth
  brand, threshold 0.8): 8 of 9 picks, 0 phones on the wrong pad, one
  set-down 42 mm off its zone centre (the known wrist-branch set-down
  issue, retried half a turn round in the loop), one phone left in the
  pile; 12.1 s per cycle. The catalogue assets render and pick like the
  old stand-ins.
- Image sets from the catalogue: dataset-train20 (300 layouts, 600 images,
  4113 instances, 11.5 min) and dataset-val20 (40 layouts, 80 images, 537
  instances).
- classify-v1, first pass: the one-class phone detector (nano YOLO, 30
  epochs, 6.7 min) reaches mAP50 0.91 and recall 0.81, better than the
  eight-class detector's 0.80, as expected once identity is not its job.
  The brand classifier (resnet18 on 160 px crops with 15 percent padding,
  1668 training crops, 12 epochs) reaches raw accuracy 0.74 on the 228
  held-out crops; temperature 1.02 (already calibrated); the threshold for
  under 2 percent wrong on the calibration half came out at 0.81, and on
  the test half confident answers cover 60 percent with 0.94 accuracy
  (target 0.98), unknown rates 22 to 48 percent per brand. Most val crops
  are the overhead camera's 86 x 42 px phones, where a logo is a few
  pixels; the wrist crops are ten times larger. Next pass: report per
  camera, more layouts and texture seeds, and a larger crop size, then
  decide whether the overhead classifier is worth keeping or the wrist
  crop alone carries the brand decision as the plan's risk note expects.
- sort-bench-v1 with `ZONES=brand PHONE_SET=catalogue`, 3 layouts x 8
  phones from the 20-model catalogue, ground-truth brand: 24 of 24 picks,
  12.0 s per cycle (9.8 to 14.9), 301 phones/hour, every pile emptied,
  4.8 min wall (sort-bench-brand.log). Step 2's "within one failure of
  today's" is met: the catalogue phones pick and place like the old
  stand-ins.
- classify-v1 pass 2 (same images, 224 px crops, 20 epochs, 1.8 min):
  raw accuracy 0.81 (0.74 before); confident on 56 percent at 0.953
  accuracy (threshold 0.84, temperature 1.18). Per camera the overhead
  crops score 0.86 and the hand-camera crops 0.75: the close view is
  worse, not better, because the hand camera's random hovers cut phones at
  the frame edge and because a face-up phone shows only its screen from
  any angle. Pass 3 drops border-cut crops and reports face up against
  face down, which is the number that says what the under-view station
  would add.
- classify-v1 pass 3 (border-cut crops dropped: 1256 train, 161 val; 224 px,
  20 epochs): raw accuracy 0.81; threshold 0.83 gives confident answers on
  64 percent of the test half at 1.000 accuracy (step 3's 0.98 met, on 81
  test crops). The split that matters: phones lying face down (back
  visible) are read at 0.97 overhead and 1.00 from the hand camera with a
  12 percent unknown rate; phones lying face up (screen visible) at 0.60
  and 0.39 with a 74 percent unknown rate. The brand lives on the back.
  That is the quantitative case for the under-view station: it turns a
  face-up phone's unknown into a back view, so the unknown rate should
  fall from about 34 percent overall toward the face-down figure of 12
  percent, at one detour per face-up phone. Per camera the two views are
  now level (0.81 overhead, 0.83 hand) once border-cut crops are gone.
- Note: classify-v1 passes 2 and 3 were run with EPOCHS_DET=1 and
  overwrote `runs/classify-v1/phone-detector/weights/best.pt` with a
  one-epoch model (mAP50 0.16). The Area 3 agent retrained the one-class
  detector into `runs/phone-detector-v2` (30 epochs, mAP50 0.924, recall
  0.849); that is the detector to use, and classify-v1 now keeps those
  weights by default (EPOCHS_DET=0) and writes any retrain to its own
  folder.
