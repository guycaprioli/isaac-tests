"""Read what the Viam data manager wrote under ~/viam/data (sync off, so nothing else reads it).

    ~/env_viam/bin/python viam/capture-read.py [DATA_DIR] [--export OUT_DIR] [--limit N]

Each .capture (or in-progress .prog) file is a length-delimited protobuf stream: one
DataCaptureMetadata, then SensorData messages (viam.proto.app.datasync). A camera GetImages
capture holds one image per file (the JPEG colour or the DEPTHMAP raw depth); a JointPositions
file holds one reading per message, about 130 bytes each. Prints one line per file; with
--export writes the images as .jpg / .dep files and the tabular readings as .jsonl.
"""
import argparse, glob, json, os, sys

from google.protobuf.json_format import MessageToDict
from viam.proto.app.datasync import DataCaptureMetadata, SensorData


def varint(b, i):
    r = s = 0
    while True:
        x = b[i]; i += 1; r |= (x & 0x7F) << s; s += 7
        if not x & 0x80:
            return r, i


def read(path):
    b = open(path, "rb").read()
    n, i = varint(b, 0)
    md = DataCaptureMetadata(); md.ParseFromString(b[i:i + n]); i += n
    msgs = []
    while i < len(b):
        n, i = varint(b, i)
        sd = SensorData(); sd.ParseFromString(b[i:i + n]); i += n
        msgs.append(sd)
    return md, msgs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("data_dir", nargs="?", default=os.path.expanduser("~/viam/data"))
    ap.add_argument("--export", default=None)
    ap.add_argument("--limit", type=int, default=0)
    a = ap.parse_args()
    files = sorted(glob.glob(os.path.join(a.data_dir, "**", "*.capture"), recursive=True)
                   + glob.glob(os.path.join(a.data_dir, "**", "*.prog"), recursive=True))
    if a.limit:
        files = files[:a.limit]
    total = 0
    for f in files:
        md, msgs = read(f)
        size = os.path.getsize(f); total += size
        kind = "binary" if msgs and msgs[0].WhichOneof("data") == "binary" else "tabular"
        first = msgs[0].metadata.time_received.ToDatetime().isoformat(timespec="seconds") if msgs else "-"
        extra = ""
        if kind == "binary" and msgs:
            head = msgs[0].binary[:8]
            extra = "jpeg" if head[:2] == b"\xff\xd8" else ("depth" if head == b"DEPTHMAP" else head.hex())
        print(f"{os.path.relpath(f, a.data_dir)}  {size:>9} B  {md.component_name}/{md.method_name}  {len(msgs):>4} msg  {kind} {extra}  {first}")
        if a.export:
            stem = os.path.join(a.export, md.component_name, md.method_name)
            os.makedirs(stem, exist_ok=True)
            base = os.path.splitext(os.path.basename(f))[0]
            if kind == "binary":
                for k, sd in enumerate(msgs):
                    ext = ".jpg" if sd.binary[:2] == b"\xff\xd8" else (".dep" if sd.binary[:8] == b"DEPTHMAP" else ".bin")
                    with open(os.path.join(stem, f"{base}{'-' + str(k) if k else ''}{ext}"), "wb") as fh:
                        fh.write(sd.binary)
            else:
                with open(os.path.join(stem, base + ".jsonl"), "w") as fh:
                    for sd in msgs:
                        fh.write(json.dumps({"time": sd.metadata.time_received.ToDatetime().isoformat(), **MessageToDict(sd.struct)}) + "\n")
    print(f"RESULT capture-read: {len(files)} files, {total} bytes ({total / 1e6:.1f} MB)" + (f", exported to {a.export}" if a.export else ""))


if __name__ == "__main__":
    main()
