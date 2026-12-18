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
- First aligned frame saved under data/real/first-light/ (colour.png,
  depth.png in millimetres, meta.json); see the RESULT lines in this
  session for the mode and depth coverage.
