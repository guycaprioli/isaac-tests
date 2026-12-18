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
