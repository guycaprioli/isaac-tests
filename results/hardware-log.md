# Hardware log

A running record of real hardware on agent1, newest last. Procedures live in
docs/camera-day.md and docs/arm-day.md; this file holds what was observed.

## 2026-12-18: first RealSense D435 attached

- Intel RealSense D435, serial 244222072115, firmware 5.13.0.55 (the Viam
  module's auto-update target is 5.17.0.10; the update is a do_command on
  the module, Linux only, to be done once the camera is on USB 3).
- Enumerated at USB 2.1, 480 Mb/s: it is plugged into a Genesys Logic USB 2
  hub (05e3:0610) on bus 3, which is a 480 Mb/s root. On this link the
  camera offers depth up to 1280 x 720 at 6 fps and colour 1920 x 1080 at
  8 fps; 640 x 480 at 15 fps streamed at about 12 fps. The machine has
  10 Gb/s roots (buses 4, 6, 8, 10); the camera needs one of those ports,
  or a USB 3 cable and hub, for the planned 1280 x 720 at 15 to 30 fps.
- Permissions: no RealSense udev rules installed (needs the one sudo), but
  the logged-in user holds an ACL on /dev/video* and pyrealsense2
  (installed into ~/env_viam) streams without them. The rules are still
  wanted for the metadata and the firmware update path.
- Colour intrinsics at 640 x 480: fx 607.1, fy 607.3, cx 310.0, cy 243.1,
  distortion reported as inverse Brown-Conrady with all-zero coefficients
  (normal for the D435 colour stream). Scaled to 1280 x 720 that is fx
  about 910, against the 924 the sim assumed from the 69.4 deg datasheet
  field of view: 1.5 percent narrower, within the calibration's job.
- First aligned frame saved under data/real/first-light/ (colour.png and
  depth.png in millimetres; the meta.json the capture was meant to write
  is absent, per the audit). Mode 1280 x 720 at 6 fps, depth valid on 73
  percent of pixels, median range 3.06 m.

## 2026-12-18 evening: both D435s on the boom stand, USB 3

- Second camera: D435 serial 243322071016, firmware 5.13.0.55. Both cameras
  now enumerate at 5 Gb/s (USB 3.2) on one USB 3.2 hub on bus 4, which is
  ample for two cameras at 1280 x 720 and 15 to 30 fps (about 170 MB/s
  together at 15 fps against roughly 500 MB/s usable).
- camera-check-v1 at 1280 x 720 and 15 fps (12.3 and 12.7 fps seen over
  3 s including start-up): camera 244222072115 sees its surface 1.23 m
  below, tilted 18 deg (roll +6, pitch -17), depth valid on 100 percent of
  pixels, 0.74 px/mm (a 150 mm phone 111 px); camera 243322071016 sees
  its surface 1.51 m below, tilted 12 deg (roll +5, pitch -11), depth
  valid 96 percent, 0.60 px/mm (91 px per phone). Both need levelling
  toward a degree before the calibration; heights are in the cell's range
  (the cell's cameras sit 1.64 m up, 0.56 px/mm).

## 2026-12-18 (later): first captures through capture-v1.py, camera lock

- Same D435 (serial 244222072115, firmware 5.13.0.55, still USB 2.1). Modes
  the link offers, enumerated through pyrealsense2 2.59.2: depth 1280x720 at
  6 fps only, 848x480 at 6/8/10, 640x480 at 6/15/30; colour 1280x720 at
  6/10/15, 640x480 at 6/15/30. `capture-v1.py` takes 1280x720 at 6 for both
  and falls back down that list.
- Streaming at 1280x720/6: 14 frames in the 3 s settle (4.7 fps achieved),
  colour auto-exposure settled at 166 (units of 100 us) and gain 64, depth
  exposure 8500 us gain 16, both on auto. Depth scale 1.000 mm. Colour
  intrinsics at 1280x720 straight from the stream: fx 910.7, fy 911.0, cx
  625.0, cy 364.6 (the same as the first-light frame).
- The camera is pointed across the room (door, chair, desk), not at a
  table: depth coverage 77 percent, centre pixel at 2.16 m, 10th/50th/90th
  percentiles 1.6/3.1/4.2 m, nearest surface the pole at the left edge
  (10k pixels under 0.6 m). Nothing phone-shaped within 1 m, so no phone
  was photographed today; docs/photo-protocol.md says what to place and how.
- The smoke capture went to `data/real/2026-12-18/smoke/1_room/` (in the
  main checkout's ignored `data/`), and `label-v1.py` ran on it as a lot:
  the sim-trained detector put 15 boxes on the furniture, 13 of them box
  masks, and flagged the image (low confidence, overlap, oversize, box
  mask), which is the right outcome for a frame with no phone.
- A camera lock now exists beside the GPU and controller locks:
  `~/.cell-locks/camera`, taken by `capture-v1.py` for the whole call
  (`cell/locks.py`) or by `scripts/with-camera-lock.sh` round any command;
  `scripts/check.sh --env` lists it. Nothing about the camera, its firmware
  or the system was changed.

## 2026-12-18 evening: a D405 attached

- Intel RealSense D405, serial 261122272404, firmware 5.15.1.55, plugged
  into the USB 2 hub on bus 3 (the socket the first D435 had), so it
  enumerates at 480 Mb/s; it needs a USB 3 port like the two D435s. The
  mount check now picks a mode from what each camera offers, since the
  D405's mode list differs from the D435's.
- At that moment both D435s were held by the camera-day agent's live Viam
  test (a second viam-server with the RealSense module), so the check
  reported them busy; the check now says so when it happens.

## 2026-12-18 night: all three cameras on USB 3

- D405 261122272404 moved to a machine socket on bus 6: 5 Gb/s, 1280 x 720
  at 15 fps (11.7 seen). Both D435s unchanged on the bus 4 hub at 5 Gb/s.
- Mount check: D435 243322071016 at 1.49 m, tilt 5.4 deg (roll +5.3, pitch
  +0.9), 0.61 px/mm; D435 244222072115 at 1.13 m reports a 44 deg tilt with
  only 26 percent of pixels on its dominant plane, so it is looking partly
  at something other than the floor (frames saved under data/real/check to
  see); D405 at 0.46 m, 45 deg tilt, 1.41 px/mm.
