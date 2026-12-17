# Results

Machine, environments and known issues are in CLAUDE.md. Scripts print
`RESULT ...` lines; full logs sit next to each script as `name.log`.

## 2026-12-17

### lite6_smoke.py
62.4 fps with a window (probably capped by the display).

### camera_load.py (headless, 1280x720 colour + depth per camera, copied to CPU each frame)

| cameras | fps  | GPU memory (MB) |
|---------|------|-----------------|
| 1       | 43.4 | 2147            |
| 2       | 27.7 | 2381            |
| 3       | 20.3 | 2680            |
| 4       | 16.0 | 2916            |
| 5       | 13.2 | 3151            |

About 270 MB of GPU memory per added camera. No Xid errors in dmesg afterwards.
CPU governor was on powersave.

### two_cams.py (v1)
- Overview camera at 1.6 m: a phone is about 85 px long.
- A bright spot hid the dark phone nearest the arm.
- Wrist camera saw the table but was tilted and upside down.

### two_cams-v2.py (even light, wrist camera aimed from the end link's start pose)
- Bright spot gone: all five phones visible in overview-v2.png under the dome light.
- Wrist camera the right way up (same "up" as the overview camera) but tilted:
  looking (0.24, 0.00, -0.97), about 14 degrees off straight down toward +X.
- Cause: the camera was aimed from the end link's pose before the simulation
  started. During the first 200 frames the arm settled under its joint drives:
  the end link moved from (0.118, 0, 0.162) m to about (0.130, 0, 0.171) m and
  pitched about 14 degrees, taking the camera with it.
- The end effector in the start pose sits over the near end of the dark phone,
  so part of that phone is under the arm in the overview. That is the arm's
  pose, not a lighting problem.

### two_cams-v3.py (wrist camera levelled after the arm settles)
- Lets the arm settle for 200 frames, reads the camera's real world pose from
  the renderer (camera_params annotator), works out the link's real pose from
  it, and sets a new camera transform that looks straight down. One correction
  pass was enough; the second pass measured 0.0 degrees residual.
- Wrist camera at (0.190, 0.000, 0.171) m looking (0.00, 0.00, -1.00).
  Depth range across the frame 0.158 to 0.166 m (phone top to table top), so
  the view is flat.
- wrist-v3.png shows the dark phone as a rectangle with edges parallel to the
  frame. The darker patch on it is the arm's own shadow under the dome light.
- USD does report the settled link pose after play (0.130, 0, 0.171 m), so
  reading the link transform after settling would also have worked. The
  renderer readout was kept because it is the ground truth for the picture.
- Note for the next step: the camera is bolted to the end link, so when the arm
  moves the camera tilts with the flange, as a real wrist camera would. Keeping
  it straight down then is a matter of commanding the flange to point down.

### two_cams-v4.py (arm moved so the wrist camera sits over a chosen phone)
- `PHONE=phone3` (default) picks the phone; the camera goal is 0.25 m above the
  table top over the phone's centre, looking straight down.
- Joints are found by a closed-loop damped-least-squares IK in the running sim:
  the physics Jacobian of link6 (world frame, linear rows then angular rows,
  checked by nudging each joint), the link pose from USD, and the link's
  settled orientation kept so the camera stays level.
- Result: camera at (0.300, 0.120, 0.255) m, 0.1 deg off straight down,
  0.1 mm from phone3's centre; depth 0.241 to 0.250 m across the frame.
  Joints (deg): 31.3, 9.2, 42.8, 75.5, -21.7, -157.8. Converged in 27 updates
  of 6 frames.
- Two things bit on the way:
  - The asset's joint drives are weak. Joint 4 turns at about 6 deg/s with
    its 32 N.m effort cap (the 180 deg/s velocity limit is never reached);
    raising the cap to 300 N.m gives a 57 deg step within a second. The
    drives need retuning to the real arm's spec when the 850 model goes in.
  - Integrating IK targets with slow joints winds the targets up (joint 4's
    target ran to its 360 deg limit) and the arm keeps moving after the pose
    is reached. Fix: a target may lead its joint by at most 0.05 rad, and the
    move counts as done only when every joint is within 0.6 deg of its target.
    Runs without that ended 4.6 and 12.4 deg off vertical.
- Headless the sim does about 50 frames/s with no cameras rendering.
