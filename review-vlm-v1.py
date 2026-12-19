#!/usr/bin/env python3
"""Vision-LLM review of a sorting recording (issue #56, pilot).

For a recording demo/phone-sort-<name>.json (+ .mp4, + logs/demo-record-<name>.log) grab one
frame at each pick's grip, lift and set-down (or, for a pick with no set-down, its last frame),
send each frame with a fixed question set to a local OpenAI-compatible VLM server (llama.cpp
llama-server, see review/vlm-server.sh) and write logs/<name>.vlm.json: per pick the frames
used, the strict-JSON answers, the confidence, a flag and the seconds per frame.

Timing. The pick mark in the JSON is the video frame at which the log printed `RESULT pick N:`
(the pick's end, demo-record-v1.py). The pick started `cycle_s` simulated seconds earlier. The
phase times (`RESULT   phase ...`) are simulated seconds; one simulated second is sim_fps video
frames. Set-down ends at the pick end; the lift ends before transit pad, station detour and
set-down; the grip is one lift earlier. A pick with no set-down phase (dropped, failed) is timed
forward from its start and its third frame is its end. A skipped pick gets one frame (the hover).

  review-vlm-v1.py <name> [--server http://127.0.0.1:8791] [--width 960] [--max-picks N]
                          [--picks 7,8] [--keep-frames DIR] [--score]
  review-vlm-v1.py --score-only <name> [...]       # re-score an existing sidecar

--score adds the per-pick truth from the log (drops, failures, not-one-phone, the known bad picks
in KNOWN_BAD) and precision / recall / false-positive numbers. Stdlib only, plus ffmpeg.
"""
import argparse
import base64
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
MAIN_CHECKOUT = os.path.expanduser("~/code/isaac-tests")   # recordings (mp4) are gitignored, live here
FFMPEG = shutil.which("ffmpeg") or "/usr/bin/ffmpeg"

# Known bad picks that the log's pick line does not state (owner-observed or from other runs).
KNOWN_BAD = {
    "high40": {55: "phone pressed into the stack at set-down (owner, area-4-force-setdown)"},
    "scn-drop_30": {7: "injected drop, lands beside the station camera",
                    8: "code 100: could not reach the pick pose, circling descend"},
}

QUESTIONS = {
    "phone_flat_on_stack": "Is the phone that was just placed lying flat on its pad or stack? (unsure if no placement is visible)",
    "phone_pressed_or_tilted": "Is any phone pressed into another, wedged, standing on edge or clearly tilted on a pad or stack?",
    "object_near_station_camera": "Is any phone or object lying on or right next to the station camera (the small upward-looking camera on the table)?",
    "phone_dropped_or_flung": "Is a phone falling, flung, or lying loose on the table away from the pile and the pads?",
    "arm_near_camera_or_frame": "Is the robot arm touching or very close to a camera or the frame?",
}
YN = ["yes", "no", "unsure"]
SCHEMA = {
    "type": "object",
    "properties": {**{k: {"type": "string", "enum": YN} for k in QUESTIONS},
                   "odd": {"type": "string"},
                   "confidence": {"type": "number"}},
    "required": list(QUESTIONS) + ["odd", "confidence"],
}
SYSTEM = ("You review frames from a simulated robot cell that sorts used phones. A small robot arm with a "
          "suction cup picks phones one at a time from a pile on a table, may show the phone's underside to "
          "an upward-looking station camera, and sets it down on one of several coloured pads where phones "
          "are stacked. Answer only from what is visible. Reply with strict JSON only.")


def user_prompt(event):
    qs = "\n".join(f'- "{k}": {q}' for k, q in QUESTIONS.items())
    return (f"This frame is at the moment of the {event}.\nAnswer each question with \"yes\", \"no\" or \"unsure\":\n{qs}\n"
            '- "odd": anything else odd, one short sentence, or "" if nothing.\n'
            '- "confidence": your overall confidence in these answers, 0 to 1.\n'
            "Return one JSON object with exactly these keys.")


def flagged(ans, event):
    """Return the list of reasons this frame's answers raise a flag."""
    why = [k for k in ("phone_pressed_or_tilted", "object_near_station_camera", "phone_dropped_or_flung",
                       "arm_near_camera_or_frame") if ans.get(k) == "yes"]
    if event == "set-down" and ans.get("phone_flat_on_stack") == "no":
        why.append("not_flat_at_setdown")
    return why


# --- recording -----------------------------------------------------------------------------

def find(path_rel):
    for root in (HERE, MAIN_CHECKOUT):
        p = os.path.join(root, path_rel)
        if os.path.exists(p):
            return p
    return None


def parse_log(log):
    """{n: {'lines': [...], 'status': str, 'cycle_s': float, 'phases': {name: s}, 'detour_s': float}}"""
    picks, cur = {}, None
    with open(log, errors="replace") as f:
        for ln in f:
            ln = ln.rstrip("\n")
            if not ln.startswith("RESULT"):
                continue
            m = re.match(r"RESULT try (\d+):", ln)
            if m:
                cur = int(m.group(1))
                picks.setdefault(cur, {"lines": [], "phases": {}, "detour_s": 0.0})["lines"].append(ln)
                continue
            m = re.match(r"RESULT pick (\d+): .*?-> ([^:]+): ([A-Z][A-Z ]*[A-Z])\b[^,]*, ([\d.]+) s", ln)
            if m:
                n = int(m.group(1))
                p = picks.setdefault(n, {"lines": [], "phases": {}, "detour_s": 0.0})
                p["lines"].append(ln)
                p["status"] = m.group(3).strip()
                p["cycle_s"] = float(m.group(4))
                p["pad"] = m.group(2).strip()
                d = re.search(r"station detour ([\d.]+) s", ln)
                if d:
                    p["detour_s"] = float(d.group(1))
                cur = None
                continue
            if cur is None:
                continue
            p = picks[cur]
            p["lines"].append(ln)
            m = re.match(r"RESULT   phase (.+?) ([\d.]+) s", ln)
            if m:
                p["phases"][m.group(1)] = p["phases"].get(m.group(1), 0.0) + float(m.group(2))
    return picks


def event_times(p, end_v, sim_fps, video_fps):
    """[(event, video_seconds)] for one pick; end_v is the pick mark in video seconds."""
    k = sim_fps / video_fps                      # video seconds per simulated second
    ph = p["phases"]
    cyc = p.get("cycle_s", 0.0)
    start = end_v - cyc * k
    status = p.get("status", "")
    if status.startswith("SKIPPED"):
        return [("hover", max(start, end_v - 1.0 * k))]
    if "setdown" in ph:
        lift_end = end_v - (ph["setdown"] + ph.get("transit pad", 0.0) + p.get("detour_s", 0.0)) * k
        grip = lift_end - ph.get("lift", 0.0) * k
        return [("grip", grip), ("lift", lift_end), ("set-down", end_v - 0.1)]
    grip = start + (ph.get("transit pile", 0.0) + ph.get("descend", 0.0)) * k
    lift_end = grip + ph.get("lift", 0.0) * k
    last = ("end (dropped)" if status == "DROPPED" else "end")
    if "lift" not in ph:                         # failed before the grip: mid-descend and the end
        mid = start + (ph.get("transit pile", 0.0) + 0.5 * ph.get("descend", 0.0)) * k
        return [("descend", min(mid, end_v - 0.6)), (last, end_v - 0.1)]
    return [("grip", grip), ("lift", lift_end), (last, end_v - 0.1)]


def grab(mp4, t, out, width):
    cmd = [FFMPEG, "-v", "error", "-y", "-ss", f"{max(0.0, t):.3f}", "-i", mp4, "-frames:v", "1",
           "-vf", f"scale={width}:-2", "-q:v", "3", out]
    subprocess.run(cmd, check=True, timeout=60)
    return out


def ask(server, jpg, event, timeout=900):
    with open(jpg, "rb") as f:
        b64 = base64.b64encode(f.read()).decode()
    body = {"messages": [{"role": "system", "content": SYSTEM},
                         {"role": "user", "content": [
                             {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}"}},
                             {"type": "text", "text": user_prompt(event)}]}],
            "temperature": 0, "max_tokens": 200,
            "response_format": {"type": "json_schema", "json_schema": {"name": "review", "schema": SCHEMA}}}
    req = urllib.request.Request(server.rstrip("/") + "/v1/chat/completions", data=json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"})
    t0 = time.time()
    with urllib.request.urlopen(req, timeout=timeout) as r:
        resp = json.load(r)
    dt = time.time() - t0
    txt = resp["choices"][0]["message"]["content"]
    try:
        ans = json.loads(txt)
    except Exception:
        ans = {"_raw": txt}
    return ans, dt, resp.get("usage", {}), resp.get("timings", {})


def server_model(server):
    try:
        with urllib.request.urlopen(server.rstrip("/") + "/v1/models", timeout=10) as r:
            return [m.get("id") for m in json.load(r).get("data", [])]
    except Exception as e:
        return [f"unknown ({e})"]


# --- scoring -------------------------------------------------------------------------------

def truth(name, p, n):
    """('bad', why) | ('clean', '') | ('skip', '')"""
    kb = KNOWN_BAD.get(name, {})
    st = p.get("status", "?")
    if n in kb:
        return "bad", kb[n]
    if st in ("DROPPED", "FAILED", "NOT ONE PHONE", "STOPPED"):
        last = p["lines"][-1] if p.get("lines") else ""
        if st == "FAILED":
            if "off the zone centre" in last:
                return "bad", "failed: landed off the zone centre"
            if "code 100" in last or "100," in last:
                return "bad", "failed: could not reach (code 100)"
        return "bad", st.lower()
    if st.startswith("SKIPPED"):
        return "skip", ""
    return "clean", ""


def score(side):
    tp = fp = fn = tn = 0
    skip_flag = skip_n = 0
    for pk in side["picks"]:
        lab, fl = pk["truth"], bool(pk["flag"])
        if lab == "bad":
            tp += fl
            fn += not fl
        elif lab == "clean":
            fp += fl
            tn += not fl
        else:
            skip_n += 1
            skip_flag += fl
    kinds = {}
    for pk in side["picks"]:
        if pk["truth"] == "bad":
            kd = kinds.setdefault(pk["truth_why"].split(" (")[0].split(",")[0], [0, 0])
            kd[0] += bool(pk["flag"])
            kd[1] += 1
    return {"tp": tp, "fp": fp, "fn": fn, "tn": tn, "recall_by_kind": {k: f"{v[0]}/{v[1]}" for k, v in kinds.items()},
            "precision": round(tp / (tp + fp), 3) if tp + fp else None,
            "recall": round(tp / (tp + fn), 3) if tp + fn else None,
            "fp_rate_clean": round(fp / (fp + tn), 3) if fp + tn else None,
            "skipped_picks": skip_n, "skipped_flagged": skip_flag}


# --- main ----------------------------------------------------------------------------------

def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("name", help="recording name: demo/phone-sort-<name>.json")
    ap.add_argument("--server", default=os.environ.get("VLM_SERVER", "http://127.0.0.1:8791"))
    ap.add_argument("--width", type=int, default=960, help="frame width sent to the model (px)")
    ap.add_argument("--max-picks", type=int, default=0)
    ap.add_argument("--picks", default="", help="comma list of pick numbers (default all)")
    ap.add_argument("--keep-frames", default="", help="directory to keep the JPEG frames in")
    ap.add_argument("--out", default="", help="sidecar path (default logs/<name>.vlm.json)")
    ap.add_argument("--tag", default="", help="suffix for the sidecar name, e.g. 32b")
    ap.add_argument("--score", action="store_true", help="add truth labels and precision/recall")
    ap.add_argument("--score-only", action="store_true", help="re-score an existing sidecar, no model calls")
    a = ap.parse_args(argv)

    name = a.name
    js = find(f"demo/phone-sort-{name}.json")
    log = find(f"logs/demo-record-{name}.log")
    mp4 = find(f"demo/phone-sort-{name}.mp4")
    out = a.out or os.path.join(HERE, "logs", f"{name}{'.' + a.tag if a.tag else ''}.vlm.json")
    if not (js and log):
        print(f"RESULT vlm review: {name}: missing json or log ({js}, {log})")
        return 2
    rec = json.load(open(js))
    picks = parse_log(log)

    if a.score_only:
        side = json.load(open(out))
        for pk in side["picks"]:
            pk["truth"], pk["truth_why"] = truth(name, picks.get(pk["pick"], {}), pk["pick"])
        side["score"] = score(side)
        json.dump(side, open(out, "w"), indent=1)
        print(f"RESULT vlm score: {name}: {json.dumps(side['score'])}")
        return 0
    if not mp4:
        print(f"RESULT vlm review: {name}: no mp4")
        return 2

    video_fps = float(rec.get("video_fps") or 24.0)
    sim_fps = float(rec.get("sim_fps") or 20.0)
    marks = {int(k[4:]): v / video_fps for k, v in (rec.get("marks") or {}).items() if re.fullmatch(r"pick\d+", k)}
    want = sorted(marks)
    if a.picks:
        sel = {int(x) for x in a.picks.split(",") if x.strip()}
        want = [n for n in want if n in sel]
    if a.max_picks:
        want = want[:a.max_picks]

    fdir = a.keep_frames or tempfile.mkdtemp(prefix=f"vlm-{name}-")
    os.makedirs(fdir, exist_ok=True)
    side = {"recording": name, "mp4": os.path.basename(mp4), "log": os.path.relpath(log, os.path.dirname(log) + "/.."),
            "server": a.server, "model": server_model(a.server), "width": a.width, "questions": QUESTIONS,
            "created": time.strftime("%Y-%m-%d %H:%M"), "picks": []}
    t_all = time.time()
    n_frames = 0
    for n in want:
        p = picks.get(n, {"phases": {}, "lines": []})
        frames = []
        for ev, t in event_times(p, marks[n], sim_fps, video_fps):
            jpg = grab(mp4, t, os.path.join(fdir, f"{name}-pick{n:02d}-{ev.split()[0]}.jpg"), a.width)
            try:
                ans, dt, usage, timings = ask(a.server, jpg, ev)
            except Exception as e:
                ans, dt, usage, timings = {"_error": str(e)}, 0.0, {}, {}
            why = flagged(ans, ev)
            frames.append({"event": ev, "t": round(t, 2), "frame": os.path.basename(jpg), "answers": ans,
                           "flags": why, "seconds": round(dt, 2),
                           "prompt_tokens": usage.get("prompt_tokens"), "completion_tokens": usage.get("completion_tokens")})
            n_frames += 1
            print(f"RESULT   vlm pick {n} {ev} t {t:.1f} s: {dt:.1f} s, flags {why or '-'}, "
                  f"conf {ans.get('confidence', '?')}, odd: {str(ans.get('odd', ans.get('_error', ans.get('_raw', ''))))[:120]}", flush=True)
        reasons = sorted({w for f in frames for w in f["flags"]})
        confs = [f["answers"].get("confidence") for f in frames if isinstance(f["answers"].get("confidence"), (int, float))]
        odd = "; ".join(f"{f['event']}: {f['answers'].get('odd')}" for f in frames if f["answers"].get("odd"))
        entry = {"pick": n, "status": p.get("status", "?"), "t_mark": round(marks[n], 2), "frames": frames,
                 "flag": bool(reasons), "reasons": reasons, "confidence": round(min(confs), 2) if confs else None,
                 "note": (", ".join(reasons) + (" | " if reasons and odd else "") + odd)[:400],
                 "seconds": round(sum(f["seconds"] for f in frames), 1)}
        if a.score:
            entry["truth"], entry["truth_why"] = truth(name, p, n)
        side["picks"].append(entry)
        json.dump(side, open(out + ".part", "w"), indent=1)
    wall = time.time() - t_all
    secs = [f["seconds"] for pk in side["picks"] for f in pk["frames"] if f["seconds"]]
    side["frames"] = n_frames
    side["seconds_per_frame"] = round(sum(secs) / len(secs), 2) if secs else None
    side["minutes_total"] = round(wall / 60, 2)
    if a.score:
        side["score"] = score(side)
    json.dump(side, open(out, "w"), indent=1)
    if os.path.exists(out + ".part"):
        os.remove(out + ".part")
    nflag = sum(pk["flag"] for pk in side["picks"])
    print(f"RESULT vlm review: {name}: {len(side['picks'])} picks, {n_frames} frames, {side['seconds_per_frame']} s/frame, "
          f"{side['minutes_total']} min, {nflag} picks flagged, sidecar {os.path.relpath(out, HERE)}"
          + (f", score {json.dumps(side['score'])}" if a.score else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
