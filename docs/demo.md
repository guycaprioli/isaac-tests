# The office-screen demo: recording, console, launcher

Two scripts and a launcher. `demo-record-v1.py` records the Isaac Sim arm sorting a pile
of phones into a video with captions; `demo-play-v1.py` is the "Phone sorting cell:
development console" window that plays it on a loop as its main panel beside live panels
read from disk; `scripts/demo.sh` starts the console from a shell or from the desktop
icon. Numbers for the recording in this checkout are at the end of this file and in
`results/area-10-hygiene.md`.

## What the console shows

Title "Phone sorting cell: development console", dark layout, 1600 x 900, opened at double size (3200 x 1800, `--scale 2`) on a screen 2000 px or taller so it reads from across the room,
resizable (the text scales with the window height), cycles through every clip in demo/ in turn (a single clip loops), F11 for fullscreen and Escape to
leave it, space pauses, n is the next clip, q quits.

- Main panel: the replay, looping forever; a caption strip under it with the clip name,
  the simulated clock (from the recorder's JSON, so it reads simulated seconds, not
  video seconds) and the frame counter; buttons for pause, next, previous, restart,
  fullscreen. The decoder is restarted on any error and the clip list is rescanned
  every 10 s, so a new recording in `demo/` appears without a restart.
- Runs: the newest `*.log` in `logs/` (or the repo root), its age, and its last ten `RESULT` lines;
  green and "run in progress" in the header when the log changed in the last two minutes.
- Locks: `~/.cell-locks/{gpu,controller,camera}`, the owner written in each and how long
  it has been held; "free" in green.
- Machine: `nvidia-smi --query-gpu=utilization.gpu,memory.used,memory.total`, the load
  average over the core count, RAM used.
- Latest numbers: the JSON the recorder writes beside the video (picks, unknown, wrong
  pads, detours, cycle time, phones per hour, simulated against wall time) and the
  station-on row of the benchmark table in `results/area-1-brands.md`.
- Live cameras: `~/viam/exchange/{cam1,wrist,station}/colour.png` when the file is
  fresher than 10 s (the Viam camera publisher writes them), else a grey tile reading
  "no live camera". Nothing in the console talks to the GPU, the controller or Viam;
  every panel is a file read, refreshed every 4 s (`--refresh`) in a worker thread.
- Clips: every `demo/*.mp4`, `demo/*.avi` and `demo/frames*/` folder, newest first;
  click one to play it.

Interpreter: the system `python3` on this machine has no tkinter and no `PIL.ImageTk`;
`~/env_viam/bin/python` (uv's CPython 3.12, Tk 9.0, Pillow 13, numpy) has both, so
`demo.sh` picks it and `demo-play-v1.py` re-executes itself under it when started with
another interpreter. uv's Tk is built without Xft: its font families are the X core bitmap
fonts and "DejaVu Sans" resolves to `fixed`, so the console draws all of its text with PIL
and the DejaVu TrueType files into images and uses Tk only for the window, the image
surfaces and the event loop. Video frames come from an `ffmpeg` pipe (rawvideo rgb24,
scaled to the panel; `/usr/bin/ffmpeg`), PNG folders through PIL, and `cv2.VideoCapture`
is the fallback when ffmpeg is missing. PySide6 was not needed and was not installed.

## Starting it

- From a shell: `scripts/demo.sh` (extra arguments go to `demo-play-v1.py`: clip paths,
  `--screen 1` for the second monitor from `xrandr`, `--fullscreen`, `--refresh 2`).
- From the desktop: `~/Desktop/Phone Sorting Console.desktop`, written by
  `scripts/demo.sh --install-launcher` with absolute paths into the checkout it is run
  from, made executable and marked trusted with `gio set ... metadata::trusted true`
  (no sudo; without `gio` the first double-click asks to trust it). The committed copy
  is `demo/phone-sorting-console.desktop`, pointing at `/home/guy/code/isaac-tests`;
  after a merge or a move of the checkout, run `--install-launcher` again from the new
  place. The icon is `demo/phone-sorting-console.png`. When started from the desktop,
  output goes to `~/.cache/phone-sorting-console.log`.
- Headless check of every data path (no window): `scripts/demo.sh --check`.

### At login, without sudo

Either a desktop autostart entry (GNOME runs it when the session starts):

    mkdir -p ~/.config/autostart
    cp demo/phone-sorting-console.desktop ~/.config/autostart/
    # add a line  X-GNOME-Autostart-Delay=10  to let the session settle first;
    # change Exec to  /home/guy/code/isaac-tests/scripts/demo.sh --fullscreen  for a kiosk

or a systemd user unit (template, not installed), `~/.config/systemd/user/phone-sorting-console.service`:

    [Unit]
    Description=Phone sorting cell: development console
    After=graphical-session.target
    PartOf=graphical-session.target

    [Service]
    Environment=DISPLAY=:0
    ExecStart=/home/guy/code/isaac-tests/scripts/demo.sh --fullscreen
    Restart=on-failure
    RestartSec=5

    [Install]
    WantedBy=graphical-session.target

then `systemctl --user daemon-reload && systemctl --user enable --now phone-sorting-console`.
Both run as the user, no root. The console exits on q; `Restart=on-failure` does not
restart a clean exit.

## Re-recording after a better run

The recorder runs the same loop as `sort-brand-v2.py` with the classify-v2 classifier,
the station on and no ground truth in the loop, on the catalogue pile (`N_PHONES=10
SEED=5` by default). It needs the GPU lock and the Isaac venv:

    cd /home/guy/code/isaac-tests
    scripts/with-gpu-lock.sh demo-record env HEADLESS=1 ~/env_isaacsim/bin/python demo-record-v1.py \
        2>&1 | tee demo-record-v1.log | grep -E "RESULT|Error|Traceback"

Outputs in `demo/`: `phone-sort-<TAG>.mp4` (TAG defaults to `full`), its `.json` for the
console, `poster.jpg`, and `phone-sort-highlight.mp4` (the first three picks) when the
full cut runs over three minutes. Frames go to `demo/frames-<TAG>/` and are removed after
the encode unless `KEEP_FRAMES=1`. Pile kinds, `PILE=`: `default` (random models with replacement), `each` (every catalogue model once, shuffled; N above 20 cycles them with repeats), `high` (0.18 m patch, phones released 25 mm above each other, a mound), `scattered` (a 0.46 m patch round the pile centre (0, 0.457), centres at least 0.12 m apart, near edge 0.227 m and far corner 0.724 m from the base), `dumped` (a loose column from 0.25 m up above a point near the pile centre, random 3D orientations; high and dumped settle for 6 s). `MAX_PICKS` defaults to 3 x `N_PHONES`; with `TAG` other than `full` the poster is `poster-<TAG>.jpg` and the highlight `phone-sort-highlight-<TAG>.mp4`. A different pile: `SEED=7`; a longer one: `N_PHONES=14
MAX_PICKS=40`. To check the framing before spending the lock on a full run, `PREVIEW=1`
writes one composed frame to `demo/preview-frame.png` (add `PILE=high N_PHONES=40` to see a pile kind) and exits; the showcase camera is
set by `EYE="x,y,z" TARGET="x,y,z" HFOV=74` (metres; the default, eye (-1.0, 0.86, 1.28) looking at
(0.14, 0.09, 0.11), is a three-quarter view from the north-west at 40 degrees elevation, found by
`demo-frame-v1.py` (a pinhole search for the layout of 2026-12-18: pile under cam1 on the north
table, pads and station under cam2 on the south) so the arm, pile, station and all six pads stay clear of the insets and the
caption bar; no column or rail crosses it). The bottom-left 480 x 270 inset (standing view) covers only foreground rail and tabletop at this framing. The station is built with `style="slr"`: an SLR camera lying on its back with its lens pointing up (the lens cavity is the dark surround of the underside frame); a warm strip on the lens, the pop-up flash window on the pentaprism hump (with a small light that glows on the table after the frame) and a red record LED light while the underside frame is taken (station dwell: the arm holds still 0.6 simulated s, the flash fires, the frame is taken 0.25 s later, the indicator stays lit 0.5 s more with the arm still holding, caption "holding still for the underside picture"); `INDICATOR=1` lights it in `PREVIEW=1`. Capture rate:
`EVERY=3` simulation steps of 1/60 s is 20 frames per simulated second, encoded at 24 fps,
so the video runs at 1.2 x simulated time; `EVERY=2` with `VIDEO_FPS` left at 24 would run
at 0.8 x. Capture cost: the render products are on for `WARM=2` of every 3 steps; if more
than 40 % of the first 40 frames repeat, they stay on (`CAPTURE=always` forces it). The
videos and frame folders are ignored by git (`demo/*.mp4`, `demo/frames*/`); only
`poster.jpg`, the icon and the desktop file are committed. Commit the new JSON if the
numbers should travel with the checkout.

## Playing the video without the PC

The MP4 is H.264 in an MP4 container with `yuv420p` pixels and `+faststart`, which every
TV, phone and browser made in the last decade decodes:

- USB stick: copy `demo/phone-sort-full.mp4` to a FAT32 or exFAT stick, plug it into the
  TV, open it from the TV's media player and set repeat to "one" or "all" in the player's
  menu (most Samsung, LG and Sony players have it). Some TVs refuse files over 4 GB on
  FAT32; this one is far smaller (size below).
- Casting: open the file in Chrome (`file:///home/guy/code/isaac-tests/demo/phone-sort-full.mp4`),
  right-click the video for "Loop", then the Cast menu to a Chromecast or Google TV; or
  from a phone, VLC's "Cast to" with the file copied over. A Miracast or AirPlay screen
  mirror of the console window works as well, with the whole console visible.
- A Raspberry Pi or any small box: `vlc --loop --fullscreen phone-sort-full.mp4` or
  `mpv --loop=inf --fs`.

## The recording in this checkout

See `results/area-10-hygiene.md`, section "Demo recording and console", for the video's
length, size, frame count, real-time factor and the numbers of the run it shows.

## The reject area, three pads per brand and drops in the carry (2026-12-19)

The drop side now shows 18 brand pads (three per brand: `apple-1` to `apple-3` and so on; the brand's pads fill in order, 8 phones
each, and the console totals show `pads full N` when a brand has no room left) and a reject area at the west end of the outer arc.
Captions: "pick N: not a phone, to the reject area" (a gripped object that is not a phone, carried there when the hold is sound),
"pick N: not one phone, to the reject area" (a refused stuck pair or stack), "<brand>: all three pads full, phone left for the
operator", and for a drop "phone dropped at (x, y) m, will collect at the end" (from the hold watch's TCP position, or where the wrist camera
saw the phone). The totals line reads `sorted S  unknown U  rejected R  pads full P  dropped D`. The default framing is the result
of `demo-frame-v1.py` for the new layout (EYE 0.02,0.98,1.50, TARGET -0.05,0.13,0.12, HFOV 81). Recording for the owner:

    HEADLESS=1 SCENARIO=clutter SEED=100 TAG=scn-clutter-reject scripts/with-gpu-lock.sh scn-clutter-reject timeout -k 60 2400 \
      ~/env_isaacsim/bin/python demo-record-v1.py > demo-record-scn-clutter-reject.log 2>&1 < /dev/null

`HOLD_WATCH=0` records with the old drop handling (hold read after each segment). Status of that recording: see
`results/area-11-edge-cases.md`, "Reject area", hand-over.
