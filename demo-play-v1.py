#!/usr/bin/env python3
"""Phone sorting cell: development console. A desktop window for the office screen: the
recorded Isaac replay of the arm sorting phones as the main panel, and a column of live
panels refreshed every few seconds from files on disk (never from the GPU or the controller).

Interpreter: tkinter plus PIL.ImageTk. The system python3 on this machine has neither, so
the script re-executes itself under ~/env_viam/bin/python when they are missing (that venv
has tk 9.0, Pillow 13 and numpy). Video decoding goes through an ffmpeg pipe (rawvideo
rgb24, scaled to the panel), or PIL for a folder of PNG frames; ffmpeg absent and cv2
present falls back to cv2.VideoCapture.

  demo-play-v1.py [clips...] [--repo DIR] [--screen N] [--fullscreen] [--refresh S]
                  [--fps F] [--duration S] [--stats] [--check] [--install-launcher]

Keys: F11 toggles fullscreen, Escape leaves it, space pauses, n next clip, q quits.
Clips: demo/*.mp4 and demo/frames*/ folders under the repo (newest first) unless given.
The Recordings panel (top of the right column) lists every demo/phone-sort-<name>.json,
newest first, with date, picks OK of picks, skipped, phones per hour and HL when a
highlight clip exists; clicking a row loads that recording.
--check tests every panel's data path without a window and exits.
--install-launcher writes ~/Desktop/Phone Sorting Console.desktop pointing at this
checkout's scripts/demo.sh, marks it executable and trusted (gio), and exits.
"""
import glob
import json
import os
import queue
import re
import shutil
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
VIAM_PY = os.path.expanduser("~/env_viam/bin/python")
TITLE = "Phone sorting cell: development console"


def _bootstrap():
    """Re-exec under the viam venv when this interpreter lacks tkinter or PIL.ImageTk."""
    try:
        import tkinter  # noqa: F401
        import PIL.ImageTk  # noqa: F401
        return
    except Exception as e:
        if os.environ.get("DEMO_PLAY_BOOTSTRAPPED") or not os.path.exists(VIAM_PY) or os.path.realpath(sys.executable) == os.path.realpath(VIAM_PY):
            sys.stderr.write(f"demo-play: this interpreter has no tkinter/PIL.ImageTk ({e}); install python3-tk and pillow, or use ~/env_viam\n")
            sys.exit(2)
        os.environ["DEMO_PLAY_BOOTSTRAPPED"] = "1"
        os.execv(VIAM_PY, [VIAM_PY, os.path.abspath(__file__)] + sys.argv[1:])


if "--check" not in sys.argv and "--install-launcher" not in sys.argv:
    _bootstrap()

from PIL import Image, ImageDraw, ImageFont  # noqa: E402

# --- paths --------------------------------------------------------------------------------

def repo_root():
    """The checkout this script lives in; a worktree under .claude/worktrees reports the main
    checkout, where the runs and their logs are."""
    p = HERE
    marker = os.sep + ".claude" + os.sep + "worktrees" + os.sep
    if marker in p + os.sep:
        return p.split(marker)[0]
    return p


def find_clips(repo):
    """Newest first: demo/*.mp4, demo/*.avi, and demo/frames*/ folders of PNGs."""
    d = os.path.join(repo, "demo")
    items = glob.glob(os.path.join(d, "*.mp4")) + glob.glob(os.path.join(d, "*.avi"))
    items += [f for f in glob.glob(os.path.join(d, "frames*")) if os.path.isdir(f) and glob.glob(os.path.join(f, "*.png"))]
    items.sort(key=lambda f: os.path.getmtime(f), reverse=True)
    return items


def clip_json(clip):
    """The recorder's numbers beside the clip: <stem>.json, else the newest demo/*.json."""
    stem = os.path.splitext(clip)[0] if os.path.isfile(clip) else clip.rstrip("/")
    cands = [stem + ".json", stem.replace("-highlight", "") + ".json"]
    cands += sorted(glob.glob(os.path.join(os.path.dirname(stem), "*.json")), key=os.path.getmtime, reverse=True)
    for c in cands:
        if os.path.isfile(c):
            try:
                with open(c) as f:
                    return json.load(f)
            except Exception:
                continue
    return None


# --- decoders -------------------------------------------------------------------------------

def ffprobe(path):
    """(duration_s, fps, nb_frames) or None."""
    if not shutil.which("ffprobe"):
        return None
    try:
        out = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
                              "stream=r_frame_rate,nb_frames,duration", "-of", "json", path],
                             capture_output=True, text=True, timeout=10).stdout
        s = json.loads(out)["streams"][0]
        num, den = s.get("r_frame_rate", "24/1").split("/")
        fps = float(num) / float(den or 1)
        dur = float(s.get("duration") or 0)
        n = int(s.get("nb_frames") or round(dur * fps))
        return dur, fps, n
    except Exception:
        return None


class FFmpegDecoder:
    """Frames of a video file as PIL images of size (w, h), read in a thread from an ffmpeg
    pipe. next() returns (index, image) or None at the end; close() stops it."""

    def __init__(self, path, w, h, start_s=0.0, fps=None):
        self.path, self.w, self.h = path, int(w), int(h)
        self.q = queue.Queue(maxsize=8)
        self.err = None
        info = ffprobe(path)
        self.fps = fps or (info[1] if info else 24.0)
        self.n = info[2] if info else 0
        self.index = int(start_s * self.fps)
        cmd = ["ffmpeg", "-v", "error", "-nostdin"]
        if start_s > 0:
            cmd += ["-ss", f"{start_s:.3f}"]
        cmd += ["-i", path, "-an", "-vf", f"scale={self.w}:{self.h}:flags=bilinear", "-f", "rawvideo", "-pix_fmt", "rgb24", "-"]
        self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=self.w * self.h * 3 * 4)
        self.done = False
        self.t = threading.Thread(target=self._reader, daemon=True)
        self.t.start()

    def _reader(self):
        size = self.w * self.h * 3
        try:
            while True:
                buf = self.proc.stdout.read(size)
                if len(buf) < size:
                    break
                img = Image.frombuffer("RGB", (self.w, self.h), buf, "raw", "RGB", 0, 1)
                self.q.put((self.index, img))
                self.index += 1
        except Exception as e:
            self.err = e
        finally:
            try:
                err = self.proc.stderr.read().decode(errors="replace").strip()
                if err:
                    self.err = self.err or RuntimeError(err[-300:])
            except Exception:
                pass
            self.q.put(None)

    def next(self, timeout=0.5):
        try:
            return self.q.get(timeout=timeout)
        except queue.Empty:
            if self.proc.poll() is not None and self.q.empty():
                return None
            return "wait"

    def close(self):
        try:
            self.proc.kill()
            self.proc.wait(timeout=2)
        except Exception:
            pass


class PngDecoder:
    """A folder of PNG frames, sorted by name, resized with PIL."""

    def __init__(self, folder, w, h, start_s=0.0, fps=24.0):
        self.files = sorted(glob.glob(os.path.join(folder, "*.png")))
        self.w, self.h, self.fps = int(w), int(h), fps
        self.n = len(self.files)
        self.index = min(int(start_s * fps), max(0, self.n - 1))
        self.err = None

    def next(self, timeout=None):
        if self.index >= self.n:
            return None
        try:
            img = Image.open(self.files[self.index]).convert("RGB").resize((self.w, self.h), Image.BILINEAR)
        except Exception as e:
            self.err = e
            img = Image.new("RGB", (self.w, self.h), (40, 40, 40))
        i = self.index
        self.index += 1
        return i, img

    def close(self):
        pass


class Cv2Decoder:
    """cv2.VideoCapture when ffmpeg is missing."""

    def __init__(self, path, w, h, start_s=0.0, fps=None):
        import cv2
        self.cv2, self.w, self.h = cv2, int(w), int(h)
        self.cap = cv2.VideoCapture(path)
        self.fps = fps or (self.cap.get(cv2.CAP_PROP_FPS) or 24.0)
        self.n = int(self.cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0)
        if start_s > 0:
            self.cap.set(cv2.CAP_PROP_POS_MSEC, start_s * 1000)
        self.index = int(start_s * self.fps)
        self.err = None

    def next(self, timeout=None):
        ok, frame = self.cap.read()
        if not ok:
            return None
        frame = self.cv2.resize(frame, (self.w, self.h))
        img = Image.fromarray(frame[:, :, ::-1])
        i = self.index
        self.index += 1
        return i, img

    def close(self):
        self.cap.release()


def open_decoder(clip, w, h, start_s=0.0):
    if os.path.isdir(clip):
        return PngDecoder(clip, w, h, start_s)
    if shutil.which("ffmpeg"):
        return FFmpegDecoder(clip, w, h, start_s)
    try:
        import cv2  # noqa: F401
        return Cv2Decoder(clip, w, h, start_s)
    except Exception:
        raise RuntimeError("neither ffmpeg nor cv2 is available to decode " + clip)


# --- collectors: everything the right column shows, read from disk ---------------------------

def age_text(seconds):
    if seconds < 90:
        return f"{seconds:.0f} s ago"
    if seconds < 5400:
        return f"{seconds / 60:.0f} min ago"
    if seconds < 172800:
        return f"{seconds / 3600:.1f} h ago"
    return f"{seconds / 86400:.1f} d ago"


def collect_runs(repo, n_lines=10):
    logs = glob.glob(os.path.join(repo, "logs", "*.log")) + glob.glob(os.path.join(repo, "*.log"))
    if not logs:
        return {"title": "Runs: no logs", "lines": []}
    newest = max(logs, key=os.path.getmtime)
    age = time.time() - os.path.getmtime(newest)
    try:
        with open(newest, "rb") as f:
            f.seek(0, 2)
            size = f.tell()
            f.seek(max(0, size - 200_000))
            text = f.read().decode(errors="replace")
        lines = [ln.strip() for ln in text.splitlines() if ln.startswith("RESULT")]
        if not lines:
            lines = [ln.rstrip() for ln in text.splitlines() if ln.strip()][-n_lines:]
    except Exception as e:
        lines = [f"(cannot read: {e})"]
    live = age < 120
    return {"title": f"{os.path.basename(newest)}  ({'running, ' if live else ''}{age_text(age)})", "lines": lines[-n_lines:], "live": live}


def collect_locks():
    root = os.path.expanduser("~/.cell-locks")
    out = []
    for name in ("gpu", "controller", "camera"):
        d = os.path.join(root, name)
        if os.path.isdir(d):
            try:
                with open(os.path.join(d, "owner")) as f:
                    owner = f.read().strip().split()[0]
            except Exception:
                owner = "?"
            out.append((name, owner, age_text(time.time() - os.path.getmtime(d))))
        else:
            out.append((name, "free", ""))
    for d in sorted(glob.glob(os.path.join(root, "*"))):
        name = os.path.basename(d)
        if name.endswith(".queue") and os.path.isdir(d):      # the fair lock's ticket queue (scripts/lock-lib.sh)
            n = len(os.listdir(d))
            if n:
                out.append((name[:-6] + " queue", f"{n} waiting", ""))
            continue
        if name not in ("gpu", "controller", "camera") and os.path.isdir(d):
            out.append((name, "held", age_text(time.time() - os.path.getmtime(d))))
    return out


def collect_machine():
    gpu = "nvidia-smi not found"
    if shutil.which("nvidia-smi"):
        try:
            out = subprocess.run(["nvidia-smi", "--query-gpu=utilization.gpu,memory.used,memory.total", "--format=csv,noheader"],
                                 capture_output=True, text=True, timeout=8).stdout.strip().splitlines()
            if out:
                util, used, total = [v.strip() for v in out[0].split(",")[:3]]
                gpu = f"GPU {util}, memory {used} of {total}"
            else:
                gpu = "nvidia-smi: no output"
        except Exception as e:
            gpu = f"nvidia-smi: {type(e).__name__}"
    try:
        with open("/proc/loadavg") as f:
            l1, l5, l15 = f.read().split()[:3]
        load = f"load {l1} / {l5} / {l15} on {os.cpu_count()} cores"
    except Exception:
        load = "load ?"
    try:
        with open("/proc/meminfo") as f:
            mi = dict(ln.split(":") for ln in f.read().splitlines() if ":" in ln)
        avail = int(mi["MemAvailable"].split()[0]) / 1048576
        total = int(mi["MemTotal"].split()[0]) / 1048576
        ram = f"RAM {total - avail:.0f} of {total:.0f} GB used"
    except Exception:
        ram = ""
    return [gpu, load, ram]


def collect_numbers(repo, clip):
    """The recorder's JSON beside the clip and the last row of the last benchmark table in
    results/area-1-brands.md."""
    rows = []
    j = clip_json(clip) if clip else None
    if j is None:
        js = sorted(glob.glob(os.path.join(repo, "demo", "*.json")), key=os.path.getmtime, reverse=True)
        if js:
            try:
                with open(js[0]) as f:
                    j = json.load(f)
            except Exception:
                j = None
    if j:
        rows.append(("recording", f"{j.get('clip', '?')}  {j.get('recorded', '')[:16]}"))
        rows.append(("picks", f"{j.get('picks_ok', '?')} OK of {j.get('picks', '?')}, {j.get('skipped', 0)} skipped"))
        rows.append(("unknown / wrong pad", f"{j.get('unknown', '?')} / {j.get('wrong_pad', '?')}"))
        rows.append(("detours", f"{j.get('detours', '?')}, mean {j.get('detour_s', float('nan')):.1f} s"))
        rows.append(("cycle", f"{j.get('cycle_s', float('nan')):.1f} s, {j.get('phones_per_hour', float('nan')):.0f} phones/h"))
        rows.append(("sim / wall", f"{j.get('sim_s', 0):.0f} s / {j.get('wall_s', 0) / 60:.1f} min, x{j.get('real_time_factor', 0):.2f}"))
    else:
        rows.append(("recording", "none yet (demo-record-v1.py writes demo/*.json)"))
    bench = os.path.join(repo, "results", "area-1-brands.md")
    try:
        with open(bench) as f:
            lines = f.read().splitlines()
        header, last = None, None
        for i, ln in enumerate(lines):
            if ln.startswith("| run |") or ln.startswith("| run|"):
                header = [c.strip() for c in ln.strip("|").split("|")]
                last = None
                for ln2 in lines[i + 2:]:
                    if not ln2.startswith("|"):
                        break
                    last = [c.strip() for c in ln2.strip("|").split("|")]
                    break   # the first data row of the table is the station-on benchmark
        if header and last:
            d = dict(zip(header, last))
            rows.append(("benchmark", d.get("run", "?")))
            rows.append(("  unknown / wrong", f"{d.get('unknown', '?')} / {d.get('wrong pad', '?')}"))
            rows.append(("  cycle", f"{d.get('cycle s', '?')} s, {d.get('phones/h', '?')} phones/h, detours {d.get('detours', '?')}"))
    except Exception:
        rows.append(("benchmark", "results/area-1-brands.md not found"))
    return rows


def collect_recordings(repo):
    """Every recording in demo/ (one per phone-sort-<name>.json that is not a highlight),
    newest first, with the recorder's summary numbers and the clip to play."""
    out = []
    d = os.path.join(repo, "demo")
    for p in glob.glob(os.path.join(d, "phone-sort-*.json")):
        name = os.path.basename(p)[len("phone-sort-"):-len(".json")]
        if name.startswith("highlight"):
            continue
        try:
            with open(p) as f:
                j = json.load(f)
        except Exception:
            continue
        if not isinstance(j, dict):
            continue
        clip = os.path.join(d, f"phone-sort-{name}.mp4")
        hl = os.path.join(d, f"phone-sort-highlight-{name}.mp4" if name != "full" else "phone-sort-highlight.mp4")
        pph = j.get("phones_per_hour")
        out.append({"name": name, "recorded": str(j.get("recorded") or "")[:16], "picks": j.get("picks", "?"), "picks_ok": j.get("picks_ok", "?"),
                    "skipped": j.get("skipped", 0), "pph": pph if isinstance(pph, (int, float)) else None, "scenario": j.get("scenario") or "",
                    "clip": clip if os.path.isfile(clip) else None, "highlight": hl if os.path.isfile(hl) else None, "mtime": os.path.getmtime(p)})
    out.sort(key=lambda r: (r["recorded"], r["mtime"]), reverse=True)
    return out


def collect_cameras(max_age_s=10.0, size=(176, 99)):
    """name -> PIL image or None, for ~/viam/exchange/<cam>/colour.png fresher than max_age_s."""
    out = {}
    base = os.path.expanduser("~/viam/exchange")
    for cam in ("cam1", "wrist", "station"):
        p = os.path.join(base, cam, "colour.png")
        img = None
        try:
            if os.path.isfile(p) and time.time() - os.path.getmtime(p) < max_age_s:
                img = Image.open(p).convert("RGB")
                img.thumbnail((size[0], size[1]), Image.BILINEAR)
        except Exception:
            img = None
        out[cam] = img
    return out


# --- launcher ---------------------------------------------------------------------------------

def make_icon(path, size=256):
    """A simple icon: dark rounded tile, an arm in two segments over a phone, a green status dot."""
    img = Image.new("RGBA", (size, size), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    d.rounded_rectangle((8, 8, size - 8, size - 8), radius=48, fill=(18, 24, 32, 255), outline=(60, 80, 100, 255), width=4)
    d.rectangle((40, 196, 216, 212), fill=(120, 96, 70, 255))                       # table
    d.rounded_rectangle((132, 168, 196, 196), radius=6, fill=(70, 130, 190, 255))   # phone
    d.line((70, 196, 70, 100), fill=(230, 230, 230, 255), width=22)                 # arm base link
    d.line((70, 100, 150, 70), fill=(230, 230, 230, 255), width=20)                 # upper arm
    d.line((150, 70, 164, 150), fill=(230, 230, 230, 255), width=18)                # forearm down to the phone
    d.ellipse((58, 88, 82, 112), fill=(200, 200, 200, 255))
    d.ellipse((138, 58, 162, 82), fill=(200, 200, 200, 255))
    d.ellipse((150, 136, 178, 164), fill=(90, 90, 90, 255))                         # cup
    d.ellipse((196, 36, 224, 64), fill=(60, 200, 110, 255))                         # status dot
    img.save(path)
    return path


def install_launcher(repo_dir, desktop_dir=None):
    """~/Desktop/Phone Sorting Console.desktop -> <this checkout>/scripts/demo.sh; returns its path."""
    desktop_dir = desktop_dir or (subprocess.run(["xdg-user-dir", "DESKTOP"], capture_output=True, text=True).stdout.strip()
                                  if shutil.which("xdg-user-dir") else os.path.expanduser("~/Desktop"))
    os.makedirs(desktop_dir, exist_ok=True)
    icon = os.path.join(repo_dir, "demo", "phone-sorting-console.png")
    if not os.path.isfile(icon):
        os.makedirs(os.path.dirname(icon), exist_ok=True)
        make_icon(icon)
    sh = os.path.join(repo_dir, "scripts", "demo.sh")
    text = ("[Desktop Entry]\nType=Application\nName=Phone Sorting Console\n"
            "Comment=Phone sorting cell: development console (arm replay and live panels)\n"
            f"Exec={sh}\nIcon={icon}\nPath={repo_dir}\nTerminal=false\nCategories=Development;\nStartupNotify=true\n")
    out = os.path.join(desktop_dir, "Phone Sorting Console.desktop")
    with open(out, "w") as f:
        f.write(text)
    os.chmod(out, 0o755)
    trusted = "not marked (gio not found)"
    if shutil.which("gio"):
        env = dict(os.environ)
        env.setdefault("DBUS_SESSION_BUS_ADDRESS", f"unix:path=/run/user/{os.getuid()}/bus")
        r = subprocess.run(["gio", "set", out, "metadata::trusted", "true"], capture_output=True, text=True, env=env)
        trusted = "trusted (gio metadata::trusted true)" if r.returncode == 0 else f"gio failed: {r.stderr.strip()}; the first double-click asks to trust it"
    return out, trusted


# --- the window --------------------------------------------------------------------------------

def screen_geometry(n):
    """(x, y, w, h) of connected monitor n from xrandr, or None."""
    if not shutil.which("xrandr"):
        return None
    try:
        out = subprocess.run(["xrandr", "--query"], capture_output=True, text=True, timeout=5).stdout
    except Exception:
        return None
    mons = []
    for ln in out.splitlines():
        if " connected" in ln:
            m = re.search(r"(\d+)x(\d+)\+(\d+)\+(\d+)", ln)
            if m:
                w, h, x, y = map(int, m.groups())
                mons.append((x, y, w, h))
    return mons[n] if 0 <= n < len(mons) else None


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("clips", nargs="*", help="video files or PNG folders; default demo/* under the repo")
    ap.add_argument("--playlist", nargs="+", default=None, help="same as listing clips")
    ap.add_argument("--repo", default=repo_root())
    ap.add_argument("--screen", type=int, default=None, help="monitor index from xrandr")
    ap.add_argument("--fullscreen", action="store_true")
    ap.add_argument("--refresh", type=float, default=4.0, help="seconds between panel refreshes")
    ap.add_argument("--fps", type=float, default=None, help="override the playback rate")
    ap.add_argument("--duration", type=float, default=None, help="exit after this many seconds (tests)")
    ap.add_argument("--stats", action="store_true", help="print frames per second to stderr")
    ap.add_argument("--check", action="store_true", help="exercise every data path without a window")
    ap.add_argument("--scale", type=float, default=None,
                    help="window size as a multiple of 1600x900 (text follows); default 2 on a screen 2000 px or taller, else 1")
    ap.add_argument("--install-launcher", action="store_true")
    a = ap.parse_args(argv)
    clips = list(a.clips) + list(a.playlist or [])
    clips = [os.path.abspath(c) for c in clips] or find_clips(a.repo)

    if a.install_launcher:
        out, trusted = install_launcher(a.repo if os.path.isfile(os.path.join(a.repo, "scripts", "demo.sh")) else HERE)
        print(f"RESULT launcher: {out}; {trusted}")
        return 0
    if a.check:
        t0 = time.time()
        print(f"RESULT repo {a.repo}; clips {[os.path.basename(c) for c in clips]}")
        print(f"RESULT runs: {collect_runs(a.repo)}")
        print(f"RESULT locks: {collect_locks()}")
        print(f"RESULT machine: {collect_machine()}")
        print(f"RESULT numbers: {collect_numbers(a.repo, clips[0] if clips else None)}")
        recs = collect_recordings(a.repo)
        print(f"RESULT recordings: {len(recs)}: " + ", ".join(f"{r['name']} {r['recorded']} {r['picks_ok']}/{r['picks']}" for r in recs))
        cams = collect_cameras()
        print(f"RESULT cameras: { {k: (v.size if v is not None else None) for k, v in cams.items()} }")
        if clips:
            dec = open_decoder(clips[0], 960, 540)
            n, t1 = 0, time.time()
            while time.time() - t1 < 5.0:
                r = dec.next()
                if r is None:
                    break
                if r != "wait":
                    n += 1
            dec.close()
            print(f"RESULT decode: {os.path.basename(clips[0])} {n} frames in {time.time() - t1:.1f} s at 960x540 "
                  f"({n / max(time.time() - t1, 1e-6):.0f} fps, {type(dec).__name__}, fps {dec.fps:.1f}, {dec.n} frames)")
        print(f"RESULT check done in {time.time() - t0:.1f} s")
        return 0

    import tkinter as tk
    from PIL import ImageTk

    # The uv-built Tk on this machine has no Xft (its font families are the X core bitmap
    # fonts; "DejaVu Sans" resolves to "fixed"), so every piece of text is drawn with PIL
    # and the DejaVu TrueType files into images; Tk only holds the window, the image
    # surfaces and the event loop.
    BG, PANEL, EDGE, FG, DIM, ACCENT, OK, WARN = (13, 17, 23), (22, 27, 34), (48, 54, 61), (230, 237, 243), (139, 148, 158), (88, 166, 255), (63, 185, 80), (210, 153, 34)
    FONT_DIR = "/usr/share/fonts/truetype/dejavu"
    _fonts = {}

    def font(kind="sans", size=13):
        key = (kind, size)
        if key not in _fonts:
            name = {"sans": "DejaVuSans.ttf", "bold": "DejaVuSans-Bold.ttf", "mono": "DejaVuSansMono.ttf"}[kind]
            try:
                _fonts[key] = ImageFont.truetype(os.path.join(FONT_DIR, name), size)
            except Exception:
                _fonts[key] = ImageFont.load_default()
        return _fonts[key]

    def rgb(c):
        return "#%02x%02x%02x" % c

    def text_panel(width, title, rows, scale=1.0, mono=False, min_height=0):
        """A panel image: accent title, then rows of (text, colour) or plain strings."""
        fs = int(13 * scale)
        f_title, f_body = font("bold", fs), font("mono" if mono else "sans", fs - 1 if mono else fs)
        lh = int(fs * 1.45)
        pad = int(10 * scale)
        h = max(min_height, pad + lh + int(4 * scale) + lh * max(1, len(rows)) + pad)
        img = Image.new("RGB", (width, h), PANEL)
        d = ImageDraw.Draw(img)
        d.rectangle((0, 0, width - 1, h - 1), outline=EDGE)
        d.text((pad, pad - 2), title, fill=ACCENT, font=f_title)
        y = pad + lh + int(4 * scale)
        for r in rows:
            text, colour = (r, FG) if isinstance(r, str) else r
            # clip the text to the panel width
            while text and d.textlength(text, font=f_body) > width - 2 * pad:
                text = text[:-2]
            d.text((pad, y), text, fill=colour, font=f_body)
            y += lh
        return img

    class ImgLabel:
        """A Tk label that shows a PIL image and keeps its own requested size small so the
        packer never grows a column to an image rendered from that column's own size."""

        def __init__(self, parent, bg=PANEL, **pack):
            self.lab = tk.Label(parent, bg=rgb(bg), bd=0, width=16, height=9, highlightthickness=0)
            self.lab.pack(**pack)
            self.photo = None

        def set(self, img):
            try:
                if self.photo is not None and self.photo.width() == img.width and self.photo.height() == img.height:
                    self.photo.paste(img)
                    return
            except Exception:
                pass
            self.photo = ImageTk.PhotoImage(img)
            self.lab.configure(image=self.photo, width=img.width, height=img.height)

    root = tk.Tk()
    root.title(TITLE)
    root.configure(bg=rgb(BG))
    geo = screen_geometry(a.screen) if a.screen is not None else None
    sc = a.scale
    if sc is None:   # the 4K office screen: double size so the window and its text read from across the room
        sh = (geo[3] if geo else None) or (screen_geometry(0) or (0, 0, 0, root.winfo_screenheight()))[3]
        sc = 2.0 if sh >= 2000 else 1.0
    W, H = int(1600 * sc), int(900 * sc)
    root.geometry(f"{W}x{H}+{geo[0] + 40}+{geo[1] + 40}" if geo else f"{W}x{H}")
    root.minsize(1100, 650)
    try:
        icon_path = os.path.join(a.repo, "demo", "phone-sorting-console.png")
        if not os.path.isfile(icon_path):
            icon_path = os.path.join(HERE, "demo", "phone-sorting-console.png")
        if os.path.isfile(icon_path):
            root.iconphoto(True, ImageTk.PhotoImage(Image.open(icon_path)))
    except Exception:
        pass

    state = {"clips": clips, "i": 0, "dec": None, "paused": False, "photo": None, "size": (0, 0), "fullscreen": a.fullscreen,
             "json": None, "frames": 0, "t_fps": time.monotonic(), "n_fps": 0, "errors": 0, "next_due": None, "resize_job": None,
             "last_index": 0, "placeholder": None, "scale": 1.0, "runs": None, "locks": [], "machine": [], "numbers": [], "cams": {},
             "caption": "", "status": ("idle", DIM), "clip_rows": [], "recs": collect_recordings(a.repo), "rec_rows": []}
    clips_given = bool(a.clips or a.playlist)

    def scale():
        return state["scale"]

    def col_width():
        return int(430 * scale())

    # --- layout: header, left (video, caption, controls), right (panels)
    header = ImgLabel(root, bg=BG, side="top", fill="x", padx=12, pady=(8, 4))
    body = tk.Frame(root, bg=rgb(BG))
    body.pack(side="top", fill="both", expand=True, padx=12, pady=(0, 10))
    right = tk.Frame(body, bg=rgb(BG), width=col_width())
    right.pack(side="right", fill="y", padx=(12, 0))
    right.pack_propagate(False)
    left = tk.Frame(body, bg=rgb(BG))
    left.pack(side="left", fill="both", expand=True)
    video_frame = tk.Frame(left, bg=rgb(PANEL), highlightbackground=rgb(EDGE), highlightthickness=1)
    video_frame.pack(side="top", fill="both", expand=True)
    video = tk.Label(video_frame, bg="#000000", bd=0, width=16, height=9, highlightthickness=0)
    video.pack(side="top", fill="both", expand=True)
    caption = ImgLabel(video_frame, side="top", fill="x")
    controls = ImgLabel(left, bg=BG, side="top", fill="x", pady=(8, 0))
    # The recordings list goes first in the column so it is always on screen: the five panels
    # under it take the column's full height on most screens, and the clip panel after them
    # (every file in demo/, packed to expand) was squeezed out of view.
    rec_panel = ImgLabel(right, side="top", fill="x", pady=(0, 8))
    panels = {name: ImgLabel(right, side="top", fill="x", pady=(0, 8)) for name in ("runs", "locks", "machine", "numbers", "cams")}
    clip_panel = ImgLabel(right, side="top", fill="both", expand=True)

    # --- renderers
    def render_header():
        w = max(root.winfo_width() - 24, 400)
        s = scale()
        img = Image.new("RGB", (w, int(34 * s)), BG)
        d = ImageDraw.Draw(img)
        d.text((0, 2), TITLE, fill=FG, font=font("bold", int(19 * s)))
        clock = time.strftime("%a %d %b  %H:%M:%S")
        f = font("sans", int(13 * s))
        d.text((w - d.textlength(clock, font=f), int(8 * s)), clock, fill=DIM, font=f)
        st, colour = state["status"]
        txt = "● " + st
        d.text((w - d.textlength(clock, font=f) - d.textlength(txt, font=f) - int(24 * s), int(8 * s)), txt, fill=colour, font=f)
        header.set(img)

    def render_caption():
        w = max(video_frame.winfo_width() - 2, 200)
        s = scale()
        img = Image.new("RGB", (w, int(30 * s)), PANEL)
        ImageDraw.Draw(img).text((int(10 * s), int(6 * s)), state["caption"], fill=FG, font=font("sans", int(13 * s)))
        caption.set(img)

    buttons = [("pause", "‖ pause"), ("next", "▶▶ next"), ("prev", "◀◀ previous"), ("restart", "↻ restart"), ("full", "⛶ fullscreen (F11)")]
    hit = []

    def render_controls():
        w = max(left.winfo_width(), 400)
        s = scale()
        h = int(34 * s)
        img = Image.new("RGB", (w, h), BG)
        d = ImageDraw.Draw(img)
        f = font("sans", int(13 * s))
        x = 0
        hit.clear()
        for key, label in buttons:
            if key == "pause" and state["paused"]:
                label = "▶ play"
            tw = d.textlength(label, font=f)
            bw = int(tw + 28 * s)
            d.rectangle((x, 0, x + bw, h - 1), fill=PANEL, outline=EDGE)
            d.text((x + int(14 * s), int(8 * s)), label, fill=FG, font=f)
            hit.append((x, x + bw, key))
            x += bw + int(8 * s)
        hint = "F11 fullscreen, Esc leaves it, space pauses, n next, q quits"
        fh = font("sans", int(12 * s))
        d.text((w - d.textlength(hint, font=fh), int(9 * s)), hint, fill=DIM, font=fh)
        controls.set(img)

    def render_runs():
        v = state["runs"]
        rows = [] if v is None else [(v["title"], OK if v.get("live") else DIM)] + [(ln, FG) for ln in v["lines"]]
        panels["runs"].set(text_panel(col_width(), "Runs: newest log in the repo", rows or ["(reading)"], scale(), mono=True))

    def render_locks():
        rows = [(f"{n:<11}{o:<26}{ag}", OK if o == "free" else WARN) for n, o, ag in state["locks"]] or ["(reading)"]
        panels["locks"].set(text_panel(col_width(), "Locks: ~/.cell-locks", rows, scale(), mono=True))

    def render_machine():
        panels["machine"].set(text_panel(col_width(), "Machine", state["machine"] or ["(reading)"], scale(), mono=True))

    def render_numbers():
        rows = [f"{k:<20}{v}" for k, v in state["numbers"]] or ["(reading)"]
        panels["numbers"].set(text_panel(col_width(), "Latest numbers", rows, scale(), mono=True))

    def render_cams():
        s = scale()
        w = col_width()
        tile_w = (w - int(4 * 10 * s)) // 3
        tile_h = int(tile_w * 9 / 16)
        fs = int(13 * s)
        pad = int(10 * s)
        h = pad + int(fs * 1.45) + tile_h + int(fs * 1.6) + pad
        img = Image.new("RGB", (w, h), PANEL)
        d = ImageDraw.Draw(img)
        d.rectangle((0, 0, w - 1, h - 1), outline=EDGE)
        d.text((pad, pad - 2), "Live cameras: ~/viam/exchange", fill=ACCENT, font=font("bold", fs))
        y = pad + int(fs * 1.45)
        for k, cam in enumerate(("cam1", "wrist", "station")):
            x = pad + k * (tile_w + pad)
            frame = state["cams"].get(cam)
            if frame is not None:
                img.paste(frame.resize((tile_w, tile_h), Image.BILINEAR), (x, y))
            else:
                d.rectangle((x, y, x + tile_w, y + tile_h), fill=(42, 47, 54))
                t = "no live camera"
                fsm = font("sans", int(11 * s))
                d.text((x + (tile_w - d.textlength(t, font=fsm)) / 2, y + tile_h / 2 - fs / 2), t, fill=DIM, font=fsm)
            d.text((x, y + tile_h + int(3 * s)), cam, fill=DIM, font=font("sans", int(11 * s)))
        panels["cams"].set(img)

    REC_ROWS = 10

    def render_recs():
        """Recordings in demo/, newest first, one row each: name, date, picks OK of picks, skipped,
        phones per hour and HL when a highlight clip exists; the one playing is lit. Click to load."""
        s = scale()
        w = col_width()
        fs = int(13 * s)
        f_title, f_body = font("bold", fs), font("mono", fs - 1)
        lh = int(fs * 1.45)
        pad = int(10 * s)
        recs = state["recs"]
        shown = recs[:REC_ROWS]
        n_rows = max(1, len(shown) + (1 if len(recs) > REC_ROWS else 0))
        h = pad + lh + int(4 * s) + lh * n_rows + pad
        img = Image.new("RGB", (w, h), PANEL)
        d = ImageDraw.Draw(img)
        d.rectangle((0, 0, w - 1, h - 1), outline=EDGE)
        d.text((pad, pad - 2), f"Recordings: demo/ ({len(recs)}, newest first; click to play)", fill=ACCENT, font=f_title)
        y = pad + lh + int(4 * s)
        state["rec_rows"] = []
        cur = os.path.normpath(state["clips"][state["i"]]) if state["clips"] else None
        for k, r in enumerate(shown):
            playing = r["clip"] is not None and os.path.normpath(r["clip"]) == cur
            if playing:
                d.rectangle((2, y, w - 3, y + lh - 1), fill=EDGE)
            pph = f"{r['pph']:.0f}/h" if r["pph"] is not None else ""
            text = f"{r['name'][:16]:<16} {r['recorded'][5:]:<11} {str(r['picks_ok']):>2}/{str(r['picks']):<3} skip {str(r['skipped']):<3}{pph:>6} {'HL' if r['highlight'] else ''}"
            while text and d.textlength(text, font=f_body) > w - 2 * pad:
                text = text[:-2]
            d.text((pad, y + int(2 * s)), text, fill=FG if (playing or r["clip"]) else DIM, font=f_body)
            state["rec_rows"].append((y, y + lh, k))
            y += lh
        if len(recs) > REC_ROWS:
            d.text((pad, y + int(2 * s)), f"+{len(recs) - REC_ROWS} older (in the clips list below)", fill=DIM, font=f_body)
        if not recs:
            d.text((pad, y + int(2 * s)), "none yet: demo-record-v1.py writes demo/phone-sort-*.json", fill=DIM, font=f_body)
        rec_panel.set(img)

    def render_clips():
        s = scale()
        w, h = col_width(), max(clip_panel.lab.winfo_height(), int(60 * s))
        fs = int(13 * s)
        lh = int(fs * 1.5)
        pad = int(10 * s)
        img = Image.new("RGB", (w, h), PANEL)
        d = ImageDraw.Draw(img)
        d.rectangle((0, 0, w - 1, h - 1), outline=EDGE)
        d.text((pad, pad - 2), "Clips: demo/ (click to play)", fill=ACCENT, font=font("bold", fs))
        y = pad + int(fs * 1.45)
        state["clip_rows"] = []
        for k, c in enumerate(state["clips"]):
            if y + lh > h:
                break
            if k == state["i"]:
                d.rectangle((2, y, w - 3, y + lh - 1), fill=EDGE)
            name = os.path.basename(c.rstrip("/"))
            try:
                size = os.path.getsize(c) / 1e6 if os.path.isfile(c) else len(glob.glob(os.path.join(c, "*.png")))
                extra = f"  {size:.0f} MB" if os.path.isfile(c) else f"  {size} frames"
            except Exception:
                extra = ""
            d.text((pad, y + int(3 * s)), name + extra, fill=FG if k == state["i"] else DIM, font=font("sans", fs))
            state["clip_rows"].append((y, y + lh, k))
            y += lh
        if not state["clips"]:
            d.text((pad, y), "none yet: demo-record-v1.py writes demo/*.mp4", fill=DIM, font=font("sans", fs))
        clip_panel.set(img)

    def render_all():
        render_header(); render_caption(); render_controls(); render_recs(); render_runs(); render_locks(); render_machine(); render_numbers(); render_cams(); render_clips()

    # --- player
    def video_size():
        w, h = max(video.winfo_width(), 16), max(video.winfo_height(), 9)
        if w / h > 16 / 9:
            w = int(h * 16 / 9)
        else:
            h = int(w * 9 / 16)
        return max(w - w % 2, 32), max(h - h % 2, 18)

    def placeholder(text):
        w, h = video_size()
        if state["placeholder"] == (w, h, text):
            return
        img = Image.new("RGB", (w, h), (20, 24, 30))
        d = ImageDraw.Draw(img)
        f = font("sans", max(14, h // 26))
        for k, ln in enumerate(text.split("\n")):
            d.text(((w - d.textlength(ln, font=f)) / 2, h * 0.42 + k * h / 18), ln, fill=(140, 150, 160), font=f)
        state["photo"] = ImageTk.PhotoImage(img)
        video.configure(image=state["photo"])
        state["placeholder"] = (w, h, text)

    def set_caption(text):
        if text != state["caption"]:
            state["caption"] = text
            render_caption()

    def open_clip(start_s=0.0):
        if state["dec"] is not None:
            state["dec"].close()
            state["dec"] = None
        state["next_due"] = None
        if not state["clips"]:
            set_caption("No recording yet: demo-record-v1.py (Isaac venv, HEADLESS=1) writes demo/*.mp4")
            placeholder("no recording yet\n\ndemo/*.mp4 will play here")
            render_clips()
            return
        clip = state["clips"][state["i"]]
        w, h = video_size()
        try:
            state["dec"] = open_decoder(clip, w, h, start_s)
            state["size"] = (w, h)
            state["json"] = clip_json(clip)
            state["placeholder"] = None
        except Exception as e:
            state["errors"] += 1
            set_caption(f"cannot open {os.path.basename(clip)}: {e}")
            placeholder(f"cannot open {os.path.basename(clip)}")
            root.after(3000, next_clip)
        render_clips()
        render_recs()

    def next_clip(step=1):
        if state["clips"]:
            state["i"] = (state["i"] + step) % len(state["clips"])
        open_clip()

    def toggle_pause():
        state["paused"] = not state["paused"]
        render_controls()

    def set_fullscreen(on):
        state["fullscreen"] = bool(on)
        root.attributes("-fullscreen", state["fullscreen"])
        root.configure(cursor="none" if state["fullscreen"] else "")

    def rescan():
        found = find_clips(a.repo) if not clips_given else state["clips"]
        if found != state["clips"]:
            cur = state["clips"][state["i"]] if state["clips"] else None
            state["clips"] = found
            state["i"] = found.index(cur) if cur in found else 0
            if cur not in found:
                open_clip()
            render_clips()

    def sim_clock(index):
        j = state["json"]
        if j and j.get("sim_fps"):
            t = j.get("sim_start_s", 0.0) + index / float(j["sim_fps"])
        else:
            t = index / (state["dec"].fps if state["dec"] else 24.0)
        return f"{int(t // 60):02d}:{t % 60:04.1f}"

    def tick():
        """One video frame; reschedules itself at the clip's rate."""
        dec = state["dec"]
        fps = a.fps or (dec.fps if dec else 24.0)
        period = 1.0 / max(fps, 1.0)
        now = time.monotonic()
        if state["next_due"] is None or now - state["next_due"] > 0.5:
            state["next_due"] = now
        if dec is not None and not state["paused"]:
            r = dec.next(timeout=0.2)
            if r is None:
                if dec.err and dec.index < 2:
                    state["errors"] += 1
                    set_caption(f"decoder error on {os.path.basename(state['clips'][state['i']])}: {dec.err}; retrying")
                    state["dec"] = None
                    root.after(2000, lambda: open_clip(0.0))
                elif len(state["clips"]) > 1 and not dec.err:
                    next_clip(1)                # several clips: cycle through them in turn
                else:
                    open_clip(0.0)              # loop: restart the clip (or the decoder after an error mid-way)
            elif r != "wait":
                index, img = r
                state["last_index"] = index
                try:
                    if state["photo"] is None or state["photo"].width() != img.width or state["photo"].height() != img.height:
                        state["photo"] = ImageTk.PhotoImage(img)
                        video.configure(image=state["photo"])
                    else:
                        state["photo"].paste(img)
                except Exception:
                    state["photo"] = ImageTk.PhotoImage(img)
                    video.configure(image=state["photo"])
                state["n_fps"] += 1
                state["frames"] += 1
                if index % 6 == 0:
                    name = os.path.basename(state["clips"][state["i"]].rstrip("/"))
                    total = f" / {dec.n}" if dec.n else ""
                    set_caption(f"{name}      simulated clock {sim_clock(index)}      frame {index}{total}")
        elif dec is None and not state["clips"]:
            placeholder("no recording yet\n\ndemo/*.mp4 will play here")
        if state["next_due"] is None:
            state["next_due"] = time.monotonic()
        state["next_due"] += period
        root.after(max(1, int((state["next_due"] - time.monotonic()) * 1000)), tick)

    def on_resize(_evt=None):
        if state["resize_job"] is not None:
            root.after_cancel(state["resize_job"])
        state["resize_job"] = root.after(400, apply_resize)

    def apply_resize():
        state["resize_job"] = None
        new_scale = min(2.4, max(1.0, root.winfo_height() / 900.0))
        if abs(new_scale - state["scale"]) > 0.05:
            state["scale"] = new_scale
            right.configure(width=col_width())
        render_all()
        if state["dec"] is not None and video_size() != state["size"]:
            open_clip(state["last_index"] / max(state["dec"].fps, 1.0))
        elif state["dec"] is None:
            state["placeholder"] = None

    root.bind("<Configure>", lambda e: on_resize() if e.widget is root else None)

    def on_controls_click(evt):
        for x0, x1, key in hit:
            if x0 <= evt.x <= x1:
                {"pause": toggle_pause, "next": lambda: next_clip(1), "prev": lambda: next_clip(-1),
                 "restart": lambda: open_clip(0.0), "full": lambda: set_fullscreen(not state["fullscreen"])}[key]()
                return

    def on_clips_click(evt):
        for y0, y1, k in state["clip_rows"]:
            if y0 <= evt.y <= y1 and k != state["i"]:
                state["i"] = k
                open_clip()
                return

    def on_recs_click(evt):
        """Load the clicked recording's full clip; a clip not in the playlist (clips given on
        the command line) is appended to it."""
        for y0, y1, k in state["rec_rows"]:
            if y0 <= evt.y <= y1:
                r = state["recs"][k] if k < len(state["recs"]) else None
                if not r or not r["clip"]:
                    return
                clip = os.path.normpath(r["clip"])
                paths = [os.path.normpath(c) for c in state["clips"]]
                if clip not in paths:
                    state["clips"].append(r["clip"])
                    paths.append(clip)
                idx = paths.index(clip)
                if idx != state["i"] or state["dec"] is None:
                    state["i"] = idx
                    open_clip()
                return

    controls.lab.bind("<Button-1>", on_controls_click)
    clip_panel.lab.bind("<Button-1>", on_clips_click)
    rec_panel.lab.bind("<Button-1>", on_recs_click)

    # --- panel refresh: a worker thread collects from disk, the UI thread renders
    results = queue.Queue()

    def worker():
        while True:
            try:
                clip = state["clips"][state["i"]] if state["clips"] else None
                results.put(("runs", collect_runs(a.repo)))
                results.put(("recs", collect_recordings(a.repo)))
                results.put(("locks", collect_locks()))
                results.put(("machine", collect_machine()))
                results.put(("numbers", collect_numbers(a.repo, clip)))
                results.put(("cams", collect_cameras(size=(480, 270))))
            except Exception as e:
                results.put(("error", repr(e)))
            time.sleep(max(1.0, a.refresh))

    threading.Thread(target=worker, daemon=True).start()

    def apply_results():
        try:
            while True:
                kind, val = results.get_nowait()
                if kind == "runs":
                    state["runs"] = val
                    state["status"] = ("run in progress", OK) if val.get("live") else ("idle", DIM)
                    render_runs()
                elif kind == "recs":
                    if val != state["recs"]:
                        state["recs"] = val
                        render_recs()
                elif kind in ("locks", "machine", "numbers", "cams"):
                    state[kind] = val
                    {"locks": render_locks, "machine": render_machine, "numbers": render_numbers, "cams": render_cams}[kind]()
        except queue.Empty:
            pass
        render_header()
        if a.stats:
            dt = time.monotonic() - state["t_fps"]
            if dt >= 5.0:
                sys.stderr.write(f"demo-play: {state['n_fps'] / dt:.1f} fps shown, {state['frames']} frames, {state['errors']} errors\n")
                state["t_fps"], state["n_fps"] = time.monotonic(), 0
        root.after(500, apply_results)

    def rescan_loop():
        rescan()
        root.after(10000, rescan_loop)

    root.bind("<F11>", lambda e: set_fullscreen(not state["fullscreen"]))
    root.bind("<Escape>", lambda e: set_fullscreen(False))
    root.bind("<space>", lambda e: toggle_pause())
    root.bind("<n>", lambda e: next_clip(1))
    root.bind("<q>", lambda e: root.destroy())
    root.protocol("WM_DELETE_WINDOW", root.destroy)

    root.update_idletasks()
    render_all()
    root.after(100, open_clip)
    root.after(120, tick)
    root.after(150, apply_results)
    root.after(10000, rescan_loop)
    if a.fullscreen:
        root.after(200, lambda: set_fullscreen(True))
    if a.duration:
        root.after(int(a.duration * 1000), root.destroy)
    try:
        root.mainloop()
    finally:
        if state["dec"] is not None:
            state["dec"].close()
        if a.stats:
            sys.stderr.write(f"demo-play: done, {state['frames']} frames, {state['errors']} errors\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
