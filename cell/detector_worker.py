"""The phone detector as a worker process, so the Isaac venv never needs ultralytics.

Started by cell.perception_detector.SubprocessBoxes with the gputest venv's Python:

    python -m cell.detector_worker --weights runs/phone-detector-v2/weights/best.pt --conf 0.25 --imgsz 1280 --device 0

Protocol on the pipes, binary, one request at a time:
  request:  12 bytes, three little-endian uint32 (height, width, channels), then
            height * width * channels bytes of uint8 RGB.
  response: 4 bytes little-endian uint32 length, then that many bytes of JSON:
            {"boxes": [[x0, y0, x1, y1, conf, label], ...], "ms": <inference ms>}
  startup:  one response with {"ready": true, "names": [...], "device": "..."}.
A zero-height request ends the worker. `--fake` answers every frame with one fixed
box and loads no model (the pipe protocol's test, in any venv).
"""
from __future__ import annotations

import argparse
import json
import struct
import os
import sys
import time

import numpy as np

HEADER = struct.Struct("<III")
LENGTH = struct.Struct("<I")


def _read_exact(stream, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = stream.read(n - len(buf))
        if not chunk:
            raise EOFError
        buf.extend(chunk)
    return bytes(buf)


def send(stream, payload: dict) -> None:
    data = json.dumps(payload).encode()
    stream.write(LENGTH.pack(len(data)) + data)
    stream.flush()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", default="")
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--imgsz", type=int, default=1280)
    ap.add_argument("--device", default="0")
    ap.add_argument("--fake", action="store_true")
    ap.add_argument("--noise-test", action="store_true", help="print a line before the hello (test of the stdout guard)")
    args = ap.parse_args(argv)
    # The protocol owns the original stdout. Everything else that writes to fd 1 (ultralytics logs to
    # stdout, and on a fresh machine its first import prints "Creating new Ultralytics Settings"; torch
    # and print() too) goes to stderr instead. Found on the first cloud VM (2026-12-19): that one line
    # was read by the parent as a message length and both sides waited forever.
    proto_fd = os.dup(sys.stdout.fileno())
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    sys.stdout = sys.stderr
    stdin, stdout = sys.stdin.buffer, os.fdopen(proto_fd, "wb", buffering=0)
    if args.noise_test:
        print("noise before the hello", flush=True)   # must land on stderr, never in the protocol
    if args.fake:
        names = ["phone"]
        predict = lambda rgb: ([[10.0, 20.0, 110.0, 70.0, 0.9, "phone"]], 0.0)   # noqa: E731
        device = "fake"
    else:
        from ultralytics import YOLO      # the gputest venv
        import torch
        device = args.device if args.device == "cpu" or torch.cuda.is_available() else "cpu"
        model = YOLO(args.weights)
        model.predict(np.zeros((64, 64, 3), dtype=np.uint8), imgsz=64, device=device, verbose=False)
        names = [str(v) for v in model.names.values()]

        def predict(rgb):
            t0 = time.time()
            res = model.predict(rgb, imgsz=args.imgsz, conf=args.conf, device=device, verbose=False)[0]
            rows = [[float(v) for v in b] + [float(s), str(model.names[int(c)])]
                    for b, c, s in zip(res.boxes.xyxy.cpu().numpy(), res.boxes.cls.cpu().numpy(), res.boxes.conf.cpu().numpy())]
            return rows, 1000.0 * (time.time() - t0)
    send(stdout, {"ready": True, "names": names, "device": str(device)})
    while True:
        try:
            h, w, c = HEADER.unpack(_read_exact(stdin, HEADER.size))
        except EOFError:
            return 0
        if h == 0:
            return 0
        rgb = np.frombuffer(_read_exact(stdin, h * w * c), dtype=np.uint8).reshape(h, w, c)
        rows, ms = predict(rgb)
        send(stdout, {"boxes": rows, "ms": ms})


if __name__ == "__main__":
    sys.exit(main())
