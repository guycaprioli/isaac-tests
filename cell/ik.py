"""Closed-loop Jacobian IK for an Isaac Sim articulation (from two_cams-v4).

Two modes:
- tracked: joint position targets are updated every `frames` simulation frames
  and may lead the measured joints by at most `lead` rad; the move counts as
  done only once every joint is within `settled` rad of its target.
- kinematic: joint positions are set directly (no drive dynamics), `frames`
  simulation frames per IK update. For reach sweeps and other geometry questions.
"""
import math
import numpy as np
from pxr import Gf, Usd, UsdGeom


def link_world(prim):
    return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())


def rot_error(R_now, R_goal):
    """World-frame rotation vector (rad) that turns R_now into R_goal (Gf row-vector matrices)."""
    d = (R_now.GetInverse() * R_goal).ExtractRotation()
    axis, ang = d.GetAxis(), math.radians(d.GetAngle())
    return np.array([axis[0], axis[1], axis[2]]) * ang


def tool_down_rotation(R_now, axis=(0, 0, 1)):
    """Smallest rotation of R_now that points the link's local `axis` straight down (world -z)."""
    a = Gf.Vec3d(*axis) * R_now            # local axis in world (row-vector convention)
    a = a.GetNormalized()
    down = Gf.Vec3d(0, 0, -1)
    rot = Gf.Rotation(a, down)             # takes a onto down
    return R_now * Gf.Matrix3d(rot)


def move_link(app, arm, link_prim, jac_row, target_pos, R_target, *, kinematic=False,
              iters=400, frames=6, step=0.12, lead=0.05, settled=0.01, damping=0.05,
              pos_tol=0.002, ang_tol_deg=0.5, log=None, log_every=25):
    """Drive the articulation until `link_prim` sits at target_pos with rotation R_target.

    Returns a dict: converged, iterations, pos_err_m, ang_err_deg, joints (rad), targets (rad).
    """
    lo, hi = (a.numpy()[0].astype(float) for a in arm.get_dof_limits())
    target_pos = Gf.Vec3d(*target_pos)
    targets = arm.get_dof_position_targets().numpy()[0].astype(float)
    converged = False
    it = 0
    for it in range(iters):
        now = link_world(link_prim)
        p = now.ExtractTranslation()
        dp = np.array([target_pos[i] - p[i] for i in range(3)])
        dw = rot_error(now.ExtractRotationMatrix(), R_target)
        pos_err, ang_err = float(np.linalg.norm(dp)), math.degrees(float(np.linalg.norm(dw)))
        q = arm.get_dof_positions().numpy()[0].astype(float)
        behind = float(np.max(np.abs(targets - q))) if not kinematic else 0.0
        if log and it % log_every == 0:
            log(f"ik {it:3d}: position error {pos_err * 1000:.1f} mm, angle error {ang_err:.2f} deg"
                + ("" if kinematic else f", joints {math.degrees(behind):.1f} deg behind targets"))
        if pos_err < pos_tol and ang_err < ang_tol_deg and behind < settled:
            converged = True
            break
        J = arm.get_jacobian_matrices().numpy()[0][jac_row]
        e = np.concatenate([dp, dw])
        dq = J.T @ np.linalg.solve(J @ J.T + damping ** 2 * np.eye(6), e)
        scale = float(np.max(np.abs(dq)))
        if scale > step:
            dq *= step / scale
        if kinematic:
            q_new = np.clip(q + dq, lo + 0.01, hi - 0.01)
            arm.set_dof_positions(q_new[None])
            arm.set_dof_velocities(np.zeros((1, len(q_new))))
            arm.set_dof_position_targets(q_new[None])
            targets = q_new
            for _ in range(frames):
                app.update()
        else:
            targets = q + np.clip(targets + dq - q, -lead, lead)
            targets = np.clip(targets, lo + 0.01, hi - 0.01)
            arm.set_dof_position_targets(targets[None])
            for _ in range(frames):
                app.update()
    now = link_world(link_prim)
    p = now.ExtractTranslation()
    return {
        "converged": converged, "iterations": it + 1,
        "pos_err_m": float(np.linalg.norm([target_pos[i] - p[i] for i in range(3)])),
        "ang_err_deg": math.degrees(float(np.linalg.norm(rot_error(now.ExtractRotationMatrix(), R_target)))),
        "joints": arm.get_dof_positions().numpy()[0].astype(float), "targets": targets,
    }
