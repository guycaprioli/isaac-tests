"""clearance-v1.py with the tool stack (issue #168): how high and how far the 850 can get, against the frame.

The same kinematic IK searches as clearance-v1.py (flange straight up, flange horizontal at increasing radius, at the
lower ring's height). The tool is the 0.20 m cup on the stack STACK=legacy|stand (cell.tools): its tip lies
tool_length = 0.20 m + stack.mount_m out along the flange axis, and on "stand" the corners of the camera stand plate
and the D405 body (cell.tools.ToolStack.plate_box, camera_body_box) are reported too, at each search's last reached
pose with the tool yaw the IK left. HEADLESS=1 as usual.
"""
import os
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
app = SimulationApp({"headless": HEADLESS,
    "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import math
import numpy as np
import omni.timeline, omni.usd
from pxr import Usd, UsdGeom, Gf
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.prims import Articulation
from isaacsim.storage.native import get_assets_root_path
from cell import geometry as G
from cell import build as B
from cell import ik
from cell import tools as T

STACK = T.get_stack()
TOOL = 0.20 + STACK.mount_m
print(f"RESULT stack: {STACK.name}, tool tip {TOOL * 1000:.1f} mm from the flange (F/T "
      f"{'unknown, left out' if STACK.ft_sensor_m is None else f'{STACK.ft_m * 1000:.1f} mm'})", flush=True)


def stand_corners():
    """World corners of the stand plate and the D405 body at the current pose ([] on legacy)."""
    if not STACK.stand:
        return []
    M = ik.link_world(link6)
    out = []
    for centre, size in (STACK.plate_box(), STACK.camera_body_box()):
        for sx in (-0.5, 0.5):
            for sy in (-0.5, 0.5):
                for sz in (-0.5, 0.5):
                    out.append(M.Transform(Gf.Vec3d(centre[0] + sx * size[0], centre[1] + sy * size[1], centre[2] + sz * size[2])))
    return out
stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.build_cell(stage, collide=False)   # geometry only
root = get_assets_root_path()
stage_utils.add_reference_to_stage(usd_path=root + "/Isaac/Robots/Ufactory/uf850/uf850.usd", path="/World/uf850")
arm = Articulation("/World/uf850")
link6 = stage.GetPrimAtPath("/World/uf850/link6")
robot = stage.GetPrimAtPath("/World/uf850")
omni.timeline.get_timeline_interface().play()
app.update(); app.update()
arm.set_dof_max_efforts(np.full((1, arm.num_dofs), 1000.0))
jac_row = arm.link_names.index("link6") - 1


def set_joints(q):
    q = np.asarray(q, dtype=float)[None]
    arm.set_dof_positions(q); arm.set_dof_velocities(np.zeros_like(q)); arm.set_dof_position_targets(q)
    for _ in range(3):
        app.update()


q_ready = arm.get_dof_position_targets().numpy()[0].astype(float)   # the asset's ready pose
set_joints(q_ready)
p0 = ik.link_world(link6).ExtractTranslation()
print(f"RESULT start: ready pose joints (deg) {np.round(np.degrees(q_ready), 1).tolist()}, flange at ({p0[0]:.3f}, {p0[1]:.3f}, {p0[2]:.3f}) m", flush=True)


def robot_bbox():
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    r = cache.ComputeWorldBound(robot).ComputeAlignedRange()
    return r.GetMin(), r.GetMax()


def aim(R_now, direction):
    """Smallest rotation of R_now that points the flange z axis along `direction` (world)."""
    a = (Gf.Vec3d(0, 0, 1) * R_now).GetNormalized()
    return R_now * Gf.Matrix3d(Gf.Rotation(a, Gf.Vec3d(*direction).GetNormalized()))


def reach_to(pos, direction, seed):
    set_joints(seed)
    R = aim(ik.link_world(link6).ExtractRotationMatrix(), direction)
    res = ik.move_link(app, arm, link6, jac_row, pos, R, kinematic=True, iters=80, step=0.2,
                       damping=0.03, pos_tol=0.005, ang_tol_deg=2.0)
    return res


def search(label, make_pos, values, direction, tip_axis):
    """Walk `values` until the IK fails; report the last success with bbox and tool tip."""
    seed = q_ready
    best = None
    for v in values:
        res = reach_to(make_pos(v), direction, seed)
        if not res["converged"]:
            break
        seed = res["joints"]
        mn, mx = robot_bbox()
        p = ik.link_world(link6).ExtractTranslation()
        tip = Gf.Vec3d(*direction).GetNormalized() * TOOL + p
        best = (v, p, tip, mn, mx, res["joints"], stand_corners())
    if best is None:
        print(f"RESULT {label}: not even the first value reached", flush=True)
        return None
    v, p, tip, mn, mx, q, corners = best
    if corners:
        print(f"RESULT {label}: stand plate and D405 body corners up to z {max(c[2] for c in corners):.3f} m, "
              f"out to {max(math.hypot(c[0], c[1]) for c in corners):.3f} m from centre", flush=True)
    print(f"RESULT {label}: flange reached ({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}) m; tool tip ({TOOL:.3f} m) at "
          f"({tip[0]:.3f}, {tip[1]:.3f}, {tip[2]:.3f}) m; arm body spans z up to {mx[2]:.3f} m and "
          f"{max(abs(mn[0]), abs(mx[0]), abs(mn[1]), abs(mx[1])):.3f} m from centre; joints (deg) {np.round(np.degrees(q), 1).tolist()}", flush=True)
    return best


print(f"RESULT frame: camera pipe underside {G.CAMERA_PIPE_Z - G.PIPE_R:.3f} m, camera underside {G.OVERHEAD_CAMERA_Z - 0.0125:.3f} m "
      f"(at y = +-{G.CAMERA_PIPE_Y:.3f}), lower ring underside {G.LOWER_RING_Z - G.PIPE_R:.3f} m at {G.COLUMN_Y - G.PIPE_R:.3f} m from centre, "
      f"columns at {math.hypot(G.COLUMN_X, G.COLUMN_Y) - G.PIPE_R:.3f} m from centre", flush=True)

up = search("highest, tool up, over the arm", lambda z: (0.20, 0.0, z), np.arange(0.50, 1.60, 0.025), (0, 0, 1), 2)
up_cam = search("highest, tool up, under a camera pipe", lambda z: (0.0, G.CAMERA_PIPE_Y, z), np.arange(0.50, 1.60, 0.025), (0, 0, 1), 2)
out = search("farthest, tool horizontal, at 0.30 m height", lambda r: (r, 0.0, 0.30), np.arange(0.60, 1.20, 0.02), (1, 0, 0), 0)
out_ring = search("farthest, tool horizontal, at the lower ring height", lambda r: (r, 0.0, G.LOWER_RING_Z), np.arange(0.40, 1.20, 0.02), (1, 0, 0), 0)
out_ring_lo = search("farthest, tool horizontal, 0.25 m below the lower ring", lambda r: (r, 0.0, G.LOWER_RING_Z - 0.25), np.arange(0.40, 1.20, 0.02), (1, 0, 0), 0)
out_ring_up = search("farthest, tool pointing up, flange at the lower ring height", lambda r: (r, 0.0, G.LOWER_RING_Z - 0.20), np.arange(0.40, 1.20, 0.02), (0, 0, 1), 2)
out_diag = search("farthest, tool horizontal, toward a column", lambda r: (r / math.sqrt(2), r / math.sqrt(2), 0.30), np.arange(0.60, 1.30, 0.02), (1, 1, 0), 0)

if up:
    tip_z = max(up[2][2], up_cam[2][2] if up_cam else 0)
    body_z = max(up[4][2], up_cam[4][2] if up_cam else 0)
    print(f"RESULT verdict overhead: highest tool tip {tip_z:.3f} m, highest arm body {body_z:.3f} m; "
          f"camera underside {G.OVERHEAD_CAMERA_Z - 0.0125:.3f} m leaves {G.OVERHEAD_CAMERA_Z - 0.0125 - tip_z:.3f} m; "
          f"camera pipe underside leaves {G.CAMERA_PIPE_Z - G.PIPE_R - tip_z:.3f} m", flush=True)
if out:
    far_tip_low = max(math.hypot(b[2][0], b[2][1]) for b in (out, out_diag) if b)
    print(f"RESULT verdict at table height: farthest tool tip {far_tip_low:.3f} m from centre; nothing of the frame is "
          f"down there nearer than the columns at {math.hypot(G.COLUMN_X, G.COLUMN_Y) - G.PIPE_R:.3f} m "
          f"({math.hypot(G.COLUMN_X, G.COLUMN_Y) - G.PIPE_R - far_tip_low:.3f} m margin); table edge at {G.TABLE_HALF_LENGTH:.3f} m", flush=True)
if out_ring:
    near_ring = max(math.hypot(b[2][0], b[2][1]) for b in (out_ring, out_ring_lo, out_ring_up) if b)
    print(f"RESULT verdict lower ring: at ring height the tool tip gets out to {near_ring:.3f} m from centre; rails at "
          f"{G.COLUMN_Y - G.PIPE_R:.3f} m leave {G.COLUMN_Y - G.PIPE_R - near_ring:.3f} m with the arm centred, "
          f"{G.COLUMN_Y - G.PIPE_R - near_ring - G.ARM_CENTRE_TOLERANCE:.3f} m if it sits {G.ARM_CENTRE_TOLERANCE * 1000:.0f} mm off centre", flush=True)
print("RESULT done.", flush=True)
app.close()
