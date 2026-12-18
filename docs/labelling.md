# Labelling the presorted-lot photos with label-v1.py

The real-photo labelling path of PLAN-v2 Area 2 step 4 (docs/camera-day.md
sections 9 and 10). The detector proposes, the lot gives the brand, a person
corrects boxes in LabelMe and fills what the classifier could not. Numbers
from the stand-in lot are in results/area-2-data.md.

## Per lot, ten lines

1. Photograph the lot into `data/real/<date>/<lot>/<arr>_<lighting>/` with
   `cam1.png`, `cam2.png`, `cam1-depth.png`, `cam2-depth.png` and a
   `meta.json` holding at least `{"brand": "apple"}` (or `"mixed"` with
   `"held_out": true`); intrinsics per camera under `"intrinsics"` help the
   masks. The folder name alone also names the brand when meta.json lacks it.
2. `source ~/env_gputest/bin/activate && python label-v1.py data/real/<date>/<lot>`
   (or the date folder for every lot at once). No GPU lock: inference on
   saved images. It writes `annotations.json`, `sheets/<arr>_<lighting>.png`,
   `review.txt` and a `cam1.json` beside every `cam1.png` (LabelMe files).
3. Open `sheets/` in an image viewer and page through: green boxes need
   nothing, orange ones are low-confidence, oversize or had no usable mask;
   the caption says why an image is flagged; the overhead pile is shown
   enlarged next to the full frame.
4. `labelme data/real/<date>/<lot>/<arr>_<lighting>/` opens the capture
   folder with the proposals loaded. Fix a box by dragging its corners; delete
   a box on a cable or a case; draw a missing phone as a rectangle labelled
   with the brand; split a merged box into two. Leave the `group_id` alone
   (it ties an unmoved box to its mask). Only the images in `review.txt`
   need opening unless the sheet showed something else.
5. In LabelMe, a shape's flags `screen` or `back` state which face is up when
   you can tell; the file-level flag `review` cleared means you looked at it.
6. `python label-v1.py data/real/<date>/<lot> --import` reads every LabelMe
   file back: unmoved boxes keep their masks, moved and new ones get a fresh
   depth or colour mask, deleted ones go; the RESULT line counts kept, moved,
   added and deleted (the correction count against the sim figure is the
   detector's sim-to-real gap before fine-tuning).
7. `python label-v1.py data/real/<date>/<lot> --face` fills
   `truth.screen_visible` where classify-v2 is sure (screen probability above
   0.9 or below 0.1), leaves the rest null and flags their images
   "face unsure"; it also flags "brand disagrees" where a confident brand
   differs from the lot (a mis-sorted phone, or a wrong confident answer:
   both worth a look). Fill the unsure ones in LabelMe with the flags and run
   `--import` again; the import keeps what the face pass filled unless a flag
   says otherwise.
8. For the mixed lot, label each box with its brand in LabelMe (the
   categories are the five brands plus `unlabelled`); `--import` turns the
   labels into categories.
9. `--sheets` redraws the sheets after any step; a `S` or `B` after a box's
   score shows the face it carries.
10. Training reads the lot like a writer set: `category.brand`, `bbox`,
    `truth.screen_visible`. Annotations whose `screen_visible` is still null
    must be skipped by the loader (classify-v2's `load_items` takes a present
    key as a value today). `mask_source` says whether a polygon is a depth
    or colour proposal, the box, or drawn in LabelMe.

## Checking the tool against truth

`scripts/make-fake-lot.py --dataset dataset-val20 --out data/fake-lot/exact`
regroups a writer set into the lot layout (each layout goes to the brand with
the most phones in it; `--depth-noise D435` adds the RealSense noise), and
`label-v1.py <lot> --compare dataset-val20/annotations.json` scores boxes
found, polygon IoU, screen_visible agreement and the lot label against the
writer's truth. Results and the hand-over: results/area-2-data.md.
