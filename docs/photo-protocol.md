# Photo protocol: what to put under the D435 and how

For the owner, with the one RealSense D435 that is attached to agent1 today
(serial 244222072115, on a USB 2 port, results/hardware-log.md). Two kinds of
photo are wanted, and both are taken with `capture-v1.py` in `~/env_viam`,
which holds the camera lock while it runs (so a Viam camera test in another
session waits, and the other way round).

The camera today looks across the room, not down at a table (the smoke
capture under `data/real/2026-12-18/smoke/1_room/`). Everything below starts
with pointing it down.

## 1. Texture captures: one phone, one face, for the stand-ins

These give each stand-in model a photographed screen and back
(`phones-v3.py`, `assets/phones/<model>_real/`), so the simulator renders
real logos and real wallpapers instead of the drawn ones, and the brand
classifier can be tried on them before any pile is photographed.

Setup
- Camera straight down, lens 0.35 to 0.50 m above the surface. Closer is
  better for the texture: at 0.40 m a 150 mm phone is about 340 px long in
  the 1280 x 720 colour frame (2.3 px per mm; the stand-in's texture is 3.4
  px per mm, so the real photo is upsampled 1.5x). Not under 0.30 m: the D435
  gives no depth nearer than about 0.28 m at this resolution, and the depth
  is what finds the phone and its plane. Not over 0.60 m: the texture gets
  soft and the length measurement coarser (0.7 mm per pixel).
- A plain, matte, mid-grey or light background that is not the phone's
  colour: a sheet of card, a grey cutting mat, a wooden desk. Not glass, not
  black (a black phone on a black mat leaves the colour mask nothing to
  separate; the depth still finds it, but the edge is then 1 to 2 mm rough).
- Even room light, no lamp reflected in the screen (move the lamp, not the
  phone, until the screen shows no bright patch on the live colour frame).
  Switch the display off for the screen face unless the wallpaper is wanted.
- One phone at a time, flat on the surface, nothing else within 10 cm of it.
  A case can stay on if the lot will be sorted with cases on; otherwise off.

Orientation
- Place the phone with its top end (the camera-lens end) pointing to the
  camera's right, as seen on the live colour frame. On a back the pipeline
  finds the top end by itself (the camera bump is the busiest part of the
  face) and reports which end it chose; on a screen there is no such cue, so
  the placement decides, or pass `--top left|right|up|down` to
  `phones-v3.py`.
- A tilt up to about 20 degrees (a phone with a camera bump rocks) is fine:
  the plane is fitted and the image rectified.

Commands, per phone and face
```
source ~/env_viam/bin/activate
python capture-v1.py --texture iphone_11 --face back        # catalogue name, or real_1, real_2, ... for an unknown model
python capture-v1.py --texture iphone_11 --face screen      # after turning the phone over
```
Each call streams for 3 s (auto-exposure settles), takes 5 frames, saves the
colour frame and the median depth as
`data/real/<date>/textures/<model>/<face>_<n>/cam1.png`, `cam1-depth.png`,
`meta.json`, and prints the depth coverage and the depth at the image centre
(it should read the surface distance, 350 to 500 mm, with coverage over 90
percent; a reading of 0 or coverage under 60 percent means the camera is too
close or the surface too dark or glossy for the stereo).

Then, in `~/env_gputest`:
```
python phones-v3.py --capture data/real/<date>/textures/iphone_11/back_1 data/real/<date>/textures/iphone_11/screen_1
```
It runs the detector, falls back to the depth when the detector misses, fits
the plane, measures the phone and writes `assets/phones/iphone_11_real/back.png`
(plus `sides.png` in the back's rail colour), `screen.png` and `measure.json`.
The RESULT line gives the measured length and width against the catalogue's
(a difference above 3 mm means the wrong model name, a case, or the phone
was not flat). For a model not in `cell/catalogue.py`, name it `real_1`,
`real_2`, ... and the pipeline makes a model of the measured size
(`assets/phones/real_1_real/model.json`); it sorts as brand "other" until
someone edits that file.

Catalogue names: iphone_4, iphone_6, iphone_x, iphone_11, galaxy_s2,
galaxy_s5, galaxy_s8, galaxy_s20, nexus_5, pixel, pixel_3, pixel_4a,
droid_razr, moto_g, moto_g5_plus, moto_g_power, lumia_920, htc_one_m8, lg_g4,
oneplus_7t.

What the simulator then does: `PHONE_SET=real python dataset-v1.py` piles the
models that have photographed faces, each through its `_real` asset (the
faces not photographed are drawn as before), and `phones-v3.py --score
<dataset dir>` runs classify-v2 on the rendered crops.

## 2. Pile captures: the presorted lots

The real-data protocol of docs/camera-day.md section 9, with one camera and
no frame yet. Same camera placement but higher: 0.8 to 1.6 m (the cell's
cameras sit at 1.64 m; at 1.0 m a phone is about 135 px long, which the
detector trained at 1280 px handles; at 1.6 m 85 px, the design case).
```
python capture-v1.py --lot apple --arr 1 --lighting room              # one capture
python capture-v1.py --lot apple --arr 2 --lighting room --every 10 --count 6
                                                                      # a series: shuffle between shots
python capture-v1.py --lot mixed --arr 1 --lighting room --held-out   # the listed acceptance lot
```
Folders: `data/real/<date>/<lot>/<arr>_<lighting>/cam1.png`,
`cam1-depth.png`, `meta.json` (lot brand, arrangement, lighting, serial,
intrinsics). The lot name is the brand (apple, samsung, google, motorola,
other) or `mixed`. Then `label-v1.py data/real/<date>/<lot>` in
`~/env_gputest` and the ten lines of docs/labelling.md.

Keep a paper log (lot, arrangement, lighting, time) beside the table; it is
the cross-check for `meta.json`.

## 3. What is not needed

- No udev rules, no firmware update, no sudo: the camera streams as it is
  (USB 2: 1280 x 720 at 6 fps, which these still photos do not mind). A USB 3
  port or cable raises the frame rate for later, not the photos.
- No calibration board for these photos: the texture pipeline uses the
  camera's own intrinsics from the stream, and the pile photos are labelled
  in pixels.
