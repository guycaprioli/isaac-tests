"""Wrist swing of the tilted pick against the vertical one, from the controller's own IK (read only).

Reads the Docker controller's current TCP offset and never changes it (other runs may be
using it as their IK oracle): each 95 mm TCP pose is re-expressed for that offset along the
tool axis. For 5 pile positions, tool tilts 5/10/20/30 deg in four directions, prints the
largest joint change between the vertical pick and the tilted one, with the tool yaw kept
and with the tool yaw free (best of 36; a round cup does not care about yaw).

    python tilt-wrist-v1.py   (Isaac venv for the xarm SDK; no GPU, no lock: IK reads only)
"""
import numpy as np
from xarm.wrapper import XArmAPI
from cell import geometry as G, tilt_pick as T

TOOL_MM = 95.0
api = XArmAPI("127.0.0.1", is_radian=False, baud_checkset=False, check_joint_limit=False)
L = float(api.tcp_offset[2])
print(f"RESULT controller TCP offset now {api.tcp_offset[:3]} (read only, not changed)", flush=True)


def ik(p_mm, rpy):
    pp = np.array(p_mm) + (L - TOOL_MM) * T.tool_axis(*rpy)
    c, q = api.get_inverse_kinematics([*pp, *rpy], input_is_radian=False, return_is_radian=False)
    return c, (np.array(q[:6]) if c == 0 else None)


def wd(a, b):
    return float(np.max(np.abs(((a - b + 180) % 360) - 180)))


cx, cy = G.PILE_CENTRE
res = {}
for (x, y) in [(cx, cy), (cx - 0.15, cy - 0.15), (cx + 0.15, cy + 0.15), (cx - 0.15, cy + 0.15), (cx + 0.15, cy - 0.15)]:
    _, qv = ik((x * 1000, y * 1000, 30), T.tool_down_rpy(0))
    for t in (5, 10, 20, 30):
        for d in (0, 90, 180, 270):
            fixed = wd(ik((x * 1000, y * 1000, 30), T.tool_rpy_for_normal(t, d, 0))[1], qv)
            sols = [ik((x * 1000, y * 1000, 30), T.tool_rpy_for_normal(t, d, yaw)) for yaw in range(-180, 180, 10)]
            best = min(wd(q, qv) for c, q in sols if c == 0)
            res.setdefault(t, []).append((fixed, best))
for t, v in sorted(res.items()):
    f = sorted(a for a, b in v)
    b = sorted(b for a, b in v)
    print(f"RESULT wrist swing tilt {t}: largest joint change from the vertical pick, tool yaw kept: median {f[len(f) // 2]:.0f} "
          f"max {f[-1]:.0f} deg; tool yaw free (best of 36): median {b[len(b) // 2]:.0f} max {b[-1]:.0f} deg", flush=True)
api.disconnect()
