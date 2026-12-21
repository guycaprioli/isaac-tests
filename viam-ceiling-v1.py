"""The ceiling in Viam's motion planning (issue #66 layer 2, results/area-4-arm-ceiling.md).

Plans, never executes: every case is the builtin motion service's DoCommand {"plan": <MoveRequest JSON>} (RDK v1.12.0,
services/motion/builtin/builtin.go DoPlan: "generates and returns a Trajectory for a given MoveRequest without executing
it"), against the 850 on UFACTORY's Docker controller simulator. Nothing moves.

Cases (the planner is given flange poses; the configs' "cup" frame hangs a 200 mm capsule off the flange):
- high: three flange poses the controller's own forward kinematics gives for joint sets that lift the wrist (SDK
  get_forward_kinematics on the Docker controller; correction after the run: that FK carries a 200 mm tool although
  the SDK's tcp_offset reads 0, so these are the cup's poses for those joints, given here as flange poses; see
  results/area-4-arm-ceiling.md): flange at 1248 mm
  (above the ceiling), flange at 1112 mm with the tool pointing up (flange under it, the cup over it), flange at 920 mm
  tilted up 20 deg (cup tip about 1108 mm: high but under it). Each with no slab in the WorldState (the control on a
  config without the static ceiling), with the slab in the WorldState (what ViamArm sends with every planned move), and
  with the slab only in the viam-server config (the static "ceiling" frame), as the config under test allows;
  (a first version used tool-down TCP targets at (300, 0, 850..950): the planner found them unreachable with no slab,
  so they showed nothing; logs/viam-ceiling-v1-*-run1.log);
- routine: the sorting loop's transit targets (pile hover, the eight pad hovers, the station hover) and one straight
  150 mm descent under a linear constraint, with the slab: they must still plan.

  ~/env_viam/bin/python viam-ceiling-v1.py <phase>     phase: noslab-config (viam-server on a config without the
  static ceiling) or slab-config (with it). Under scripts/with-controller-lock.sh, viam-server started by viam/run.sh.
"""
import asyncio
import math
import sys
import time

from google.protobuf.json_format import MessageToJson
from viam.proto.common import PoseInFrame, WorldState, GeometriesInFrame
from viam.proto.service.motion import Constraints, LinearConstraint, MoveRequest

from cell import geometry as G
from cell.arm import DEFAULT_CEILING_Z_M, tool_down_rpy
from cell.arm_viam import ViamArm

PHASE = sys.argv[1] if len(sys.argv) > 1 else "slab-config"
TOOL_MM = 200.0
# (label, joints the flange pose came from, flange pose [x, y, z, roll, pitch, yaw] mm/deg from the controller's FK)
HIGH = [("flange over the ceiling", [0, 0, -100, 0, 100, 0], (294.3, 0.0, 1248.2, 0.0, 20.0, -180.0)),
        ("tool up, cup over the ceiling", [0, -10, -90, 0, 100, 0], (513.3, 0.0, 1111.8, 0.0, 0.0, -180.0)),
        ("high but under the ceiling", [0, -20, -80, 0, 100, 0], (676.5, 0.0, 919.9, 0.0, -20.0, 180.0))]
HOVER_Z = 300.0


def say(msg):
    print(msg, flush=True)


def ws_without_ceiling(varm):
    return WorldState(obstacles=[GeometriesInFrame(reference_frame="world",
                                                   geometries=[g for g in varm._static_geometries() if g.label != "ceiling"])])


def flange_pose(vals):
    from viam.components.arm import Pose
    from cell.arm_viam import rpy_to_orientation_vector
    ov = rpy_to_orientation_vector(vals[3], vals[4], vals[5])
    return Pose(x=vals[0], y=vals[1], z=vals[2], o_x=ov.o_x, o_y=ov.o_y, o_z=ov.o_z, theta=math.degrees(ov.theta))


def plan(varm, tcp, ws, linear=False, flange=False):
    """(ok, n waypoints or error text, ms) for a plan to the TCP pose (flange=True: the flange pose), from the arm's
    present joints."""
    pose = flange_pose(tcp) if flange else varm._pose_from_tcp(list(tcp))
    c = None
    if linear:
        c = Constraints(linear_constraint=[LinearConstraint(line_tolerance_mm=varm.LINE_TOLERANCE_MM,
                                                            orientation_tolerance_degs=varm.LINE_ORIENTATION_TOLERANCE_DEG)])
    req = MoveRequest(name="builtin", component_name=varm.arm_name, destination=PoseInFrame(reference_frame="world", pose=pose),
                      world_state=ws, constraints=c)
    t0 = time.perf_counter()
    try:
        resp = varm._run(varm._motion.do_command({"plan": MessageToJson(req)}), 120.0)
        traj = resp.get("plan") or []
        return True, len(traj), 1000 * (time.perf_counter() - t0)
    except Exception as exc:
        msg = " ".join(str(exc).split())
        return False, msg[:300], 1000 * (time.perf_counter() - t0)


def report(label, tcp, res, flange=False):
    ok, info, ms = res
    if flange:
        where = f"flange ({tcp[0]:.0f}, {tcp[1]:.0f}, {tcp[2]:.0f}) rpy ({tcp[3]:.0f}, {tcp[4]:.0f}, {tcp[5]:.0f})"
    else:
        where = f"TCP ({tcp[0]:.0f}, {tcp[1]:.0f}, {tcp[2]:.0f}) flange z {tcp[2] + TOOL_MM:.0f}"
    if ok:
        say(f"RESULT viam plan {PHASE} {label}: {where}: PLANNED, {info} waypoints, {ms:.0f} ms")
    else:
        say(f"RESULT viam plan {PHASE} {label}: {where}: REFUSED in {ms:.0f} ms: {info}")
    return ok


def main():
    varm = ViamArm(tool_length_mm=TOOL_MM, sim=True)
    varm.connect()
    assert varm._motion is not None, "no motion service"
    names = [str(n.name) for n in varm._robot.resource_names]
    say(f"RESULT viam-ceiling-v1 {PHASE}: resources {sorted(set(names))}; ceiling {DEFAULT_CEILING_Z_M * 1000:.0f} mm "
        f"(static frame in this config: {'yes' if 'ceiling' in names else 'no'})")
    c, q = varm.get_servo_angle()
    c2, p = varm.get_position()
    say(f"RESULT start state: joints {[round(v, 1) for v in q]} TCP {[round(v, 1) for v in p]} (codes {c}, {c2})")
    with_slab = varm.world_state()
    no_slab = ws_without_ceiling(varm)
    say(f"RESULT WorldState: {len(with_slab.obstacles[0].geometries)} obstacles with the slab, "
        f"{len(no_slab.obstacles[0].geometries)} without")
    counts = {"routine_ok": 0, "routine_n": 0}
    for label, q, fl in HIGH:
        report(f"high ({label}; joints {q}), no slab in WorldState", fl, plan(varm, fl, no_slab, flange=True), flange=True)
        report(f"high ({label}; joints {q}), slab in WorldState", fl, plan(varm, fl, with_slab, flange=True), flange=True)
        tcp = varm._tool_shift(*fl, sign=+1.0) + tuple(fl[3:])            # the same pose as a TCP target, 200 mm cup
        code = varm.check_ceiling_poses([list(tcp)], "set_position")       # layer 1 on the same target
        say(f"RESULT layer 1 on the same target (TCP z {tcp[2]:.0f}, flange z {fl[2]:.0f}): ViamArm.check_ceiling_poses -> {code}")
    targets = [("pile hover", (G.PILE_CENTRE[0] * 1000, G.PILE_CENTRE[1] * 1000, HOVER_Z, *tool_down_rpy(0.0)))]
    for name, (x, y, yaw) in G.drop_zones().items():
        targets.append((f"pad {name} hover", (x * 1000, y * 1000, HOVER_Z, *tool_down_rpy(yaw))))
    sx, sy, sz = G.station_hover()
    targets.append(("station hover", (sx * 1000, sy * 1000, sz * 1000, *tool_down_rpy(0.0))))
    for ws_label, ws in (("slab in WorldState", with_slab), ("no slab in WorldState", no_slab)):
        if PHASE == "noslab-config" and ws is no_slab:
            continue                                                       # nothing to show: no ceiling anywhere
        for name, tcp in targets:
            counts["routine_n"] += 1
            counts["routine_ok"] += report(f"routine {name}, {ws_label}", tcp, plan(varm, tcp, ws))
        if c2 == 0 and p:
            tcp = (p[0], p[1], p[2] - 150.0, p[3], p[4], p[5])
            counts["routine_n"] += 1
            counts["routine_ok"] += report(f"routine straight 150 mm descent from the start, {ws_label}", tcp, plan(varm, tcp, ws, linear=True))
    say(f"RESULT viam-ceiling-v1 {PHASE} routine: {counts['routine_ok']}/{counts['routine_n']} planned")
    say(f"RESULT {varm.motion_summary()} (do_command plans are not counted: nothing was executed)")
    varm.disconnect()
    say("RESULT done.")


if __name__ == "__main__":
    main()
