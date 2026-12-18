# Local data capture (`cell-local-capture.json`)

The Viam data manager writing to disk on this machine, with cloud sync off (there is no Viam
account, by decision 5 of PLAN-v2). Nothing leaves the machine; nothing prunes the folder by
itself. Numbers from the two runs on 2026-12-18 in `results/area-5-viam.md`.

## What is captured

`viam/cell-local-capture.json` is `cell-local-vision.json` plus:

| Resource | Method | Rate | What one capture is | Measured size |
| --- | --- | --- | --- | --- |
| `cam1-color` (a second `isaac:camera:sim` on cam1's exchange folder with `sensors: ["color"]`) | `GetImages` | 0.2 Hz (one every 5 s) | one `.capture` file holding the 1280 x 720 colour frame as JPEG | 21 kB per capture, about 15 MB per hour |
| `arm850` | `JointPositions` | 1 Hz | one reading (6 joint angles in degrees) appended to the open `.prog` file | 131 bytes per reading, 0.47 MB per hour |

and the service itself:
```
{"name": "data_manager", "api": "rdk:service:data_manager", "model": "rdk:builtin:builtin",
 "attributes": {"capture_dir": "/home/guy/viam/data", "sync_disabled": true, "capture_disabled": false, "tags": ["sim"]}}
```
Depth is left out on purpose: `GetImages` on a camera whose `sensors` include `depth` also stores
the raw 16-bit depth frame, 1.84 MB each, which is 1.34 GB per hour at 0.2 Hz (measured over
two minutes: 44.8 MB). To capture it anyway, add `"depth"` to `cam1-color`'s `sensors` (or
capture `cam1` itself); the `ReadImage` collector would give colour only on the real module, but
the sim module does not answer `GetImage`, so `GetImages` on a colour-only component is the
path that works for both.

The data manager logs `datamanager can't sync as the robot is not cloud managed` once at
start; with `sync_disabled` true that is the whole of it, and capture runs regardless.

## Where it goes

```
~/viam/data/
  rdk_component_camera/cam1-color/GetImages/2026-12-18T13_54_39.144984Z.capture   (one per image)
  rdk_component_arm/arm850/JointPositions/2026-12-18T13_50_53.816345Z.prog        (the open file)
  rdk_component_arm/arm850/JointPositions/2026-12-18T13_50_53.816345Z.capture     (closed files)
```
A `.prog` file is the one being written; it becomes `.capture` when it reaches
`maximum_capture_file_size_bytes` (default 262,144) or when the service stops or reconfigures.
Image captures close at once (one image is over the limit), so an image never stays in `.prog`
for long; the joint-position file fills at 131 B/s and would roll over after about 33 minutes.
Each file is a length-delimited protobuf stream: one `DataCaptureMetadata`, then `SensorData`
messages (`viam.proto.app.datasync`). The server log is `~/viam/logs/viam-server-cell-local-capture.log`.

## Reading it

```
~/env_viam/bin/python viam/capture-read.py                 # one line per file, totals
~/env_viam/bin/python viam/capture-read.py --export ~/viam/export
```
`--export` writes each image as `<component>/GetImages/<timestamp>.jpg` (or `.dep` for raw depth)
and each tabular file as `.jsonl` with one `{"time": ..., "positions": {"values": [...]}}` line per
reading. The JPEGs open with any viewer; the `.dep` files are the Viam raw depth layout
(`DEPTHMAP`, width and height as big-endian uint64, big-endian uint16 millimetres), the same
bytes `viam-cam-v2.py` decodes.

## Pruning

Nothing prunes automatically. The data manager's own `delete_every_nth_when_disk_full` only
acts when the disk is nearly full, and only on files it would otherwise sync. So:
- Everything: `rm -rf ~/viam/data` (the service recreates the folder on its next capture).
- Older than a week: `find ~/viam/data -name '*.capture' -mtime +7 -delete`.
- Keep the disk in bounds: with colour at 0.2 Hz and joints at 1 Hz a day of continuous
  capture is about 0.37 GB, a week 2.6 GB; at depth too, 32 GB per day. Check with
  `du -sh ~/viam/data`.
- Do not delete `.prog` files while the server runs on the capture config (it holds them open);
  `viam/stop.sh` first, or `viam/run.sh cell-local-vision` to go back to the config without
  capture, which closes them as `.capture`.
- To pause capture without stopping the server, set `capture_disabled: true` on the service in
  `~/viam/config/cell-local-capture.json`; viam-server watches the file and reconfigures.

## Starting a capture run

Under `~/.cell-locks/controller` (and the GPU lock if the Isaac publisher has to run for live
frames; without fresh frames `cam1-color` answers stale-frame errors and the collector writes
nothing; the server log says nothing about it at the info level, so judge by the file count,
`viam/capture-read.py`):
```
viam/run.sh cell-local-capture        # 7 resources ready in about 6 s
...
viam/run.sh cell-local-vision         # back to the no-capture config when done
```
