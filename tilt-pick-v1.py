"""Face-normal approach feasibility on the uf850 (area-4-tilt-pick step 3). No phones: a reach map.

Phase A (controller IK only, seconds): the UFACTORY Docker controller's own inverse
kinematics for the tilted pick pose (cell.tilt_pick.tilted_pick) on a 60 mm grid over the
pile footprint, tool tilts 0 to 40 deg in 8 tilt directions, for the real tool (xArm
Vacuum Gripper, TCP 95 mm) and the sim's 200 mm stalk; pass = IK code 0 and every joint
2 deg inside the 850's limits. Also the gripper body's lowest corner relative to the cup
tip (pure geometry of the 92 x 92 x 75 mm body, 20 mm cups).

Phase B (Isaac, SimArm with the vacuum5 tool body, gripper off, oracle attached): on a
3 x 3 grid over the pile (centre, edges, corners at +-0.15 m) and tool tilts 5 to 30 deg
in four directions plus vertical: hover vertical at 150 mm -> tilted approach point 30 mm
back along the tool axis -> contact (TCP on the face centre at 30 mm) -> back -> hover
vertical, all with the loop's slow profile (80 mm/s, 1000 mm/s^2). Records per pose:
code, TCP error at approach and contact (reachable: code 0, within 3 mm and 2 deg at
both), joint angles and the margin to the asset's limits, the lowest point of link1 to
link6 (tool and wrist camera excluded) above the table and against a 70 mm pile, the
body's lowest corner, and the sim time in and out against the vertical pick there.

    HEADLESS=1 python tilt-pick-v1.py   (under scripts/with-gpu-lock.sh)
Env: WALL_MIN (default 38): stop phase B at this wall time and report what was done.
"""
import os
import sys
import time
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS", "1") == "1"
WALL_MIN = float(os.environ.get("WALL_MIN", "38"))
OUT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, OUT)
t_wall = time.time()
app = SimulationApp({"headless": HEADLESS, "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import json, math
import numpy as np
import omni.timeline, omni.usd
from pxr import Usd, UsdGeom, Gf
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.prims import Articulation
from isaacsim.storage.native import get_assets_root_path
from cell import geometry as G
from cell import build as B
from cell import tools as TL
from cell import tilt_pick as TP
from cell.arm_sim import SimArm

LIMITS_850 = [(-360, 360), (-132, 132), (-242, 3.5), (-360, 360), (-124, 124), (-360, 360)]   # reach-v2.py
SLOW = (80.0, 1000.0)
HOVER_MM = 150.0
CONTACT_Z = 0.030
STANDOFF = 0.030
PILE_H_MM = 70.0
DIRS4 = (0, 90, 180, 270)
cx, cy = G.PILE_CENTRE
half = G.PILE_SIZE / 2


def body_lowest_dz_mm(rpy, spec):
    """Lowest corner of the pad body relative to the cup tip (TCP), mm (negative: below it)."""
    if not spec.body_size:
        return None
    R = TP.rpy_to_matrix(*rpy)
    bx, by, bz = spec.body_size
    top = spec.tool_length            # flange is tool_length back along the axis from the TCP
    lo = 1e9
    for sx in (-1, 1):
        for sy in (-1, 1):
            for z_from_flange in (0.0, bz):
                p_tool = np.array([sx * bx / 2, sy * by / 2, z_from_flange - top])   # TCP frame, z along the tool
                lo = min(lo, float((R @ p_tool)[2]))
    return lo * 1000


# ---------------- phase A: controller IK ---------------------------------------------------------
def phase_a():
    from xarm.wrapper import XArmAPI
    api = XArmAPI("127.0.0.1", is_radian=False, baud_checkset=False, check_joint_limit=False)
    if not api.connected:
        print("RESULT phase A: no controller at 127.0.0.1, skipped", flush=True)
        return None
    api.clean_error(); api.motion_enable(True); api.set_mode(0); api.set_state(0)
    out = {}
    xs = np.round(np.arange(cx - half, cx + half + 1e-6, 0.06), 3)
    ys = np.round(np.arange(cy - half, cy + half + 1e-6, 0.06), 3)
    tilts = (0, 5, 10, 15, 20, 25, 30, 35, 40)
    dirs = tuple(range(0, 360, 45))
    for tool_mm in (95, 200):
        api.set_tcp_offset([0, 0, tool_mm, 0, 0, 0]); api.set_state(0)
        ok = {t: {d: 0 for d in dirs} for t in tilts}
        n_pts = 0
        worst_margin = {t: 999.0 for t in tilts}
        for x in xs:
            for y in ys:
                n_pts += 1
                for t in tilts:
                    for d in (dirs if t else (0,)):
                        p = TP.tilted_pick(float(x), float(y), CONTACT_Z, t, d, 0.0, STANDOFF)
                        good = True
                        for pose in (p.contact_mm, p.approach_mm):
                            c, q = api.get_inverse_kinematics([*pose, *p.rpy], input_is_radian=False, return_is_radian=False)
                            if c != 0:
                                good = False
                                break
                            m = min(min(a - lo, hi - a) for a, (lo, hi) in zip(q[:6], LIMITS_850))
                            worst_margin[t] = min(worst_margin[t], m)
                            if m < 2.0:
                                good = False
                                break
                        if t == 0:
                            for dd in dirs:
                                ok[t][dd] += good
                        else:
                            ok[t][d] += good
        out[tool_mm] = {"n_points": n_pts, "ok": ok, "worst_margin": worst_margin}
        for t in tilts:
            row = ", ".join(f"{d}: {ok[t][d]}/{n_pts}" for d in dirs)
            print(f"RESULT phase A tool {tool_mm} mm tilt {t:2d}: reachable (IK code 0, joints 2 deg inside limits, approach and contact) {row}; "
                  f"least joint margin {worst_margin[t]:.1f} deg", flush=True)
    api.disconnect()
    return out


phase_a_out = phase_a()
for t in (0, 10, 20, 23.5, 30, 40):
    for yaw_rel in (0, 45):
        rpy = TP.tool_rpy_for_normal(t, 90, yaw_rel)
        print(f"RESULT body geometry: tool tilt {t} deg, tool yaw {yaw_rel} deg to the tilt: vacuum5 body lowest corner "
              f"{body_lowest_dz_mm(rpy, TL.VACUUM5):+.1f} mm from the cup tip", flush=True)

# ---------------- phase B: Isaac -----------------------------------------------------------------
stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.ensure_physics_scene(stage)
root = get_assets_root_path()
stage_utils.add_reference_to_stage(usd_path=root + "/Isaac/Robots/Ufactory/uf850/uf850.usd", path="/World/uf850")
arm = Articulation("/World/uf850")
link6 = stage.GetPrimAtPath("/World/uf850/link6")
spec = TL.VACUUM5
sim = SimArm(app, stage, arm, link6, tool=spec, gripper=False)
omni.timeline.get_timeline_interface().play()
app.update(); app.update()
arm.set_dof_max_efforts(np.full((1, arm.num_dofs), 1000.0))
for _ in range(60):
    app.update()
B.build_cell(stage)
sim.connect(); sim.motion_enable(True); sim.set_mode(0); sim.set_state(0)
oracle = sim.attach_ik_oracle()
print(f"RESULT IK oracle: {'attached' if oracle else 'not available: ' + str(sim.ik_oracle_error)}; tool {spec.name}, TCP {spec.tool_length * 1000:.0f} mm", flush=True)
sim.tune_drives()
lo_deg, hi_deg = np.degrees(sim.lo), np.degrees(sim.hi)
bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
link_prims = []
for i in range(1, 7):
    p = stage.GetPrimAtPath(f"/World/uf850/link{i}")
    if i < 6:
        link_prims.append(p)
    else:
        link_prims += [c for c in p.GetChildren() if c.GetName() not in ("tool", "wrist_cam") and not c.GetName().startswith("cup_joint")]


def lowest_link_mm():
    bbox.Clear()
    lo = 1e9
    for p in link_prims:
        r = bbox.ComputeWorldBound(p).ComputeAlignedRange()
        if not r.IsEmpty():
            lo = min(lo, r.GetMin()[2])
    return lo * 1000


def pose_err(target_xyz, target_rpy):
    _, pos = sim.get_position()
    dp = math.dist(pos[:3], target_xyz)
    R1, R2 = TP.rpy_to_matrix(*pos[3:6]), TP.rpy_to_matrix(*target_rpy)
    c = (np.trace(R1.T @ R2) - 1) / 2
    return dp, math.degrees(math.acos(max(-1.0, min(1.0, c))))


def move(xyz, rpy):
    t0 = sim.sim_time
    code = sim.set_position(*xyz, *rpy, speed=SLOW[0], mvacc=SLOW[1], wait=True)
    dp, da = pose_err(xyz, rpy)
    return code, dp, da, sim.sim_time - t0


def recover():
    try:
        sim.clean_error(); sim.motion_enable(True); sim.set_state(0)
    except Exception:
        pass


positions = [(cx, cy)] + [(cx + sx * 0.15, cy + sy * 0.15) for sx, sy in ((-1, -1), (1, -1), (-1, 1), (1, 1))] \
    + [(cx + sx * 0.15, cy + sy * 0.15) for sx, sy in ((0, -1), (0, 1), (-1, 0), (1, 0))]
rows = []
stopped = None
for (x, y) in positions:
    hover = (x * 1000, y * 1000, HOVER_MM)
    vert = TP.tool_down_rpy(0.0)
    code = sim.set_position(*hover, *vert, speed=250, mvacc=2500, wait=True)
    if code != 0:
        recover()
    t_vert = None
    for t in (0, 5, 10, 15, 20, 25, 30):
        for d in (DIRS4 if t else (None,)):
            if (time.time() - t_wall) / 60 > WALL_MIN:
                stopped = f"wall budget {WALL_MIN} min"
                break
            p = TP.tilted_pick(x, y, CONTACT_Z, t, d or 0, 0.0, STANDOFF)
            r = {"x": x, "y": y, "tilt": t, "dir": d, "rpy": p.rpy}
            if t == 0:
                c1, e1, a1, s1 = move(p.contact_mm, p.rpy)            # the loop's straight descend
                r.update(code_app=c1, err_app=(e1, a1), code_con=c1, err_con=(e1, a1))
                tin = s1
            else:
                c0, e0, a0, s0 = move(p.approach_mm, p.rpy)
                c1, e1, a1, s1 = move(p.contact_mm, p.rpy)
                r.update(code_app=c0, err_app=(e0, a0), code_con=c1, err_con=(e1, a1))
                tin = s0 + s1
            _, q = sim.get_servo_angle()
            q = np.array(q[:6], dtype=float)
            margins = np.minimum(q - lo_deg[:6], hi_deg[:6] - q)
            r["q"] = [round(v, 1) for v in q]
            r["margin_deg"] = float(margins.min())
            r["margin_joint"] = int(np.argmin(margins)) + 1
            r["low_link_mm"] = lowest_link_mm()
            r["body_dz_mm"] = body_lowest_dz_mm(p.rpy, spec)
            # out: back along the axis, then up to the vertical hover
            if t == 0:
                c2, _, _, s2 = move(hover, vert)
                tout = s2
            else:
                c2, _, _, s2 = move(p.approach_mm, p.rpy)
                c3, _, _, s3 = move(hover, vert)
                tout = s2 + s3
                c2 = c2 or c3
            if c2 != 0:
                recover()
                sim.set_position(*hover, *vert, speed=250, mvacc=2500, wait=True)
            r["t_in"], r["t_out"] = tin, tout
            r["reachable"] = bool(r["code_app"] == 0 and r["code_con"] == 0 and r["err_app"][0] <= 3 and r["err_app"][1] <= 2
                                  and r["err_con"][0] <= 3 and r["err_con"][1] <= 2)
            if t == 0:
                t_vert = tin + tout
            r["t_extra"] = (tin + tout - t_vert) if t_vert is not None else None
            rows.append(r)
            print(f"RESULT pose ({x:+.3f}, {y:.3f}) tilt {t:2d} dir {d}: {'REACHED' if r['reachable'] else 'NOT REACHED'}, "
                  f"codes {r['code_app']}/{r['code_con']}, err approach {r['err_app'][0]:.1f} mm {r['err_app'][1]:.2f} deg, "
                  f"contact {r['err_con'][0]:.1f} mm {r['err_con'][1]:.2f} deg; joints {r['q']}, least margin {r['margin_deg']:.0f} deg (J{r['margin_joint']}); "
                  f"lowest link {r['low_link_mm']:.0f} mm ({r['low_link_mm'] - PILE_H_MM:+.0f} over a 70 mm pile); body corner {r['body_dz_mm']:+.0f} mm from the cup tip; "
                  f"time in {tin:.2f} s out {tout:.2f} s, extra over vertical {r['t_extra'] if r['t_extra'] is None else round(r['t_extra'], 2)} s", flush=True)
        if stopped:
            break
    if stopped:
        break

# ---------------- summary --------------------------------------------------------------------------
print(f"RESULT phase B: {len(rows)} poses{'; stopped early: ' + stopped if stopped else ''}", flush=True)
for t in (0, 5, 10, 15, 20, 25, 30):
    for d in (DIRS4 if t else (None,)):
        rs = [r for r in rows if r["tilt"] == t and r["dir"] == d]
        if not rs:
            continue
        n_ok = sum(r["reachable"] for r in rs)
        ex = [r["t_extra"] for r in rs if r["t_extra"] is not None and r["reachable"]]
        fails = [f"({r['x']:+.2f},{r['y']:.2f})" for r in rs if not r["reachable"]]
        print(f"RESULT reach tilt {t:2d} dir {d}: {n_ok}/{len(rs)} reached; least joint margin {min(r['margin_deg'] for r in rs):.0f} deg; "
              f"lowest link {min(r['low_link_mm'] for r in rs):.0f} mm; extra time over vertical "
              f"{(sum(ex) / len(ex)) if ex else float('nan'):.2f} s mean; not reached at {' '.join(fails) or '-'}", flush=True)
# the partial-tilt view: per position and direction the largest tool tilt reached, and the residual left for face tilts
print("RESULT partial tilt: residual = face tilt - min(face tilt, largest tool tilt reached at that position and direction)", flush=True)
for ft in (10, 15, 20, 25, 30):
    res = []
    for (x, y) in positions:
        for d in DIRS4:
            reached = [r["tilt"] for r in rows if r["x"] == x and r["y"] == y and r["dir"] == d and r["reachable"]]
            if not any(r["x"] == x and r["y"] == y and r["dir"] == d for r in rows):
                continue
            tmax = max([0] + [t for t in reached if t <= ft])
            res.append(ft - tmax)
    if res:
        print(f"RESULT partial tilt face {ft}: residual median {float(np.median(res)):.0f} deg, max {max(res):.0f}, "
              f"zero on {sum(v == 0 for v in res)}/{len(res)} position-direction pairs", flush=True)
with open(os.path.join(OUT, "tilt-pick-v1.json"), "w") as fh:
    json.dump({"phase_a": phase_a_out, "rows": rows, "stopped": stopped, "wall_min": (time.time() - t_wall) / 60,
               "contact_z": CONTACT_Z, "standoff": STANDOFF, "tool": spec.name}, fh, indent=1, default=str)
print(f"RESULT done: wall {(time.time() - t_wall) / 60:.1f} min, sim {sim.sim_time:.0f} s", flush=True)
app.close()
