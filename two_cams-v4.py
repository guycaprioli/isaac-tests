import os
from isaacsim import SimulationApp

# HEADLESS=1 runs with no window and exits when done (for unattended runs).
# PHONE=phone2 picks which phone the wrist camera is moved over (default phone3).
HEADLESS = os.environ.get("HEADLESS") == "1"
app = SimulationApp({"headless": HEADLESS,
    "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import math
import numpy as np
import omni.timeline, omni.usd
import omni.replicator.core as rep
from pxr import Usd, UsdGeom, UsdLux, Gf
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.prims import Articulation
from isaacsim.storage.native import get_assets_root_path

OUT = os.path.dirname(os.path.abspath(__file__))
TAG = "v4"
RES = (1280, 720)
OVERVIEW_HEIGHT_M = 1.6            # overview camera height above the tabletop
WRIST_OFFSET_M = (0.06, 0.0, 0.0)  # wrist camera position relative to the arm's end link
EVEN_LIGHT = True                  # True: soft light from all sides. False: the scene's own lamp.
SETTLE_FRAMES = 200                # frames to let the arm settle before placing the wrist camera

TARGET_PHONE = os.environ.get("PHONE", "phone3")
CAMERA_HEIGHT_M = 0.25             # wrist camera height above the table top when over the phone
IK_ITERS = 400                     # most IK updates
IK_FRAMES = 6                      # simulation frames between IK updates
IK_STEP_RAD = 0.12                 # largest joint change per IK update
IK_LEAD_RAD = 0.05                 # a target may run at most this far ahead of its joint
IK_SETTLED_RAD = 0.01              # converged only when every joint is this close to its target
IK_DAMPING = 0.05                  # damped least squares factor
POS_TOL_M = 0.002                  # stop when the link is within this of its target...
ANG_TOL_DEG = 0.5                  # ...and within this angle

# Change from v3: after the wrist camera is levelled, the arm is driven so the
# camera sits CAMERA_HEIGHT_M above the chosen phone, still looking straight
# down. The joints are found by a closed-loop damped-least-squares IK that uses
# the physics Jacobian of link6 and keeps the link's settled orientation (that
# is the orientation in which the camera looks straight down). The joint drives
# in this asset are slow (joint 4 turns at about 6 deg/s), so the targets are
# kept within IK_LEAD_RAD of the measured joint angles, and the loop only
# counts as converged once the joints have caught up with their targets.
# Without both, a target runs ahead, the joint keeps turning after the pose is
# reached and the camera tilts again (seen in the first v4 runs: 5 to 12 deg).

root = get_assets_root_path()
stage_utils.add_reference_to_stage(
    usd_path=root + "/Isaac/Environments/Grid/default_environment.usd",
    path="/World/ground")
stage_utils.add_reference_to_stage(
    usd_path=root + "/Isaac/Robots/Ufactory/lite6/lite6.usd",
    path="/World/lite6")
stage = omni.usd.get_context().get_stage()

# Lighting: hide the scene's own lamps and use one soft light from all directions.
if EVEN_LIGHT:
    lamps = [p for p in stage.Traverse() if str(p.GetTypeName()).endswith("Light")]
    for p in lamps:
        UsdGeom.Imageable(p).MakeInvisible()
    UsdLux.DomeLight.Define(stage, "/World/even_light").CreateIntensityAttr(1000.0)
    print(f"RESULT even light on, lamps hidden: {[str(p.GetPath()) for p in lamps]}",
          flush=True)


def box(path, size, pos, color, yaw=0.0):
    """Plain coloured box: size and pos in metres, yaw in degrees."""
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(cube.GetPrim())
    xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
    xf.AddRotateZOp().Set(float(yaw))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])


def lens(cam):
    """About a 70 degree view, close to a RealSense colour sensor."""
    cam.CreateFocalLengthAttr(15.0)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100.0))


# Table surface: 1.2 m square, top at z = 0.005 m.
TABLE_TOP_Z = 0.005
box("/World/table", (1.2, 1.2, 0.01), (0, 0, 0), (0.76, 0.60, 0.42))

# Phone-sized boxes: 150 x 75 x 8 mm. The last one lies on top of another.
PHONE = (0.15, 0.075, 0.008)
z = 0.009
PHONES = {  # name: (x, y, z, colour, yaw)
    "phone1": (0.15, 0.00, z, (0.05, 0.05, 0.06), 0),
    "phone2": (0.30, -0.12, z, (0.10, 0.10, 0.35), 0),
    "phone3": (0.30, 0.12, z, (0.60, 0.60, 0.62), 0),
    "phone4": (0.22, 0.20, z, (0.35, 0.05, 0.05), 40),
    "phone5": (0.30, -0.12, z + 0.008, (0.05, 0.30, 0.10), 25),
}
for name, (px, py, pz, colour, yaw) in PHONES.items():
    box(f"/World/{name}", PHONE, (px, py, pz), colour, yaw=yaw)

# Overview camera: fixed above the table, looking straight down.
overview = "/World/overview_cam"
cam = UsdGeom.Camera.Define(stage, overview)
lens(cam)
UsdGeom.Xformable(cam.GetPrim()).AddTranslateOp().Set(
    Gf.Vec3d(0.25, 0.0, OVERVIEW_HEIGHT_M))

# The arm as an articulation (six revolute joints, fixed base, end link link6).
arm = Articulation("/World/lite6")
link6 = stage.GetPrimAtPath("/World/lite6/link6")
eef = stage.GetPrimAtPath("/World/lite6/link6/link_eef")
if not eef:
    eef = link6


def link_world_now(prim=eef):
    """A link's world transform as USD reports it right now."""
    return UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())


def level_local(link_world):
    """Camera transform in the link's frame that puts it at link + offset,
    looking straight down with the same 'up' as the overview camera."""
    want_world = Gf.Matrix4d(1.0).SetTranslate(
        link_world.ExtractTranslation() + Gf.Vec3d(*WRIST_OFFSET_M))
    return want_world * link_world.GetInverse()


# Wrist camera: fixed to the arm's end link, first placed from the start pose.
link_world = link_world_now()
link_pos = link_world.ExtractTranslation()
wrist = str(eef.GetPath()) + "/wrist_cam"
cam = UsdGeom.Camera.Define(stage, wrist)
lens(cam)
wrist_op = UsdGeom.Xformable(cam.GetPrim()).AddTransformOp()
wrist_op.Set(level_local(link_world))
print(f"RESULT wrist camera on {eef.GetPath()}, link at start "
      f"({link_pos[0]:.3f}, {link_pos[1]:.3f}, {link_pos[2]:.3f}) m", flush=True)

views = {}
for name, path in (("overview", overview), ("wrist", wrist)):
    rp = rep.create.render_product(path, RES)
    rgb = rep.AnnotatorRegistry.get_annotator("rgb")
    depth = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
    rgb.attach([rp])
    depth.attach([rp])
    pose = rep.AnnotatorRegistry.get_annotator("camera_params")
    pose.attach([rp])
    views[name] = (rgb, depth, pose)


def camera_world(pose):
    """World transform of a camera as the renderer used it (Gf row-vector layout)."""
    view = np.array(pose.get_data()["cameraViewTransform"], dtype=float).reshape(4, 4)
    world = np.linalg.inv(view)
    if np.allclose(world[3, :3], 0) and not np.allclose(world[:3, 3], 0):
        world = world.T
    return Gf.Matrix4d(*world.flatten().tolist())


def describe(world):
    at = world.ExtractTranslation()
    look = -Gf.Vec3d(world[2][0], world[2][1], world[2][2]).GetNormalized()
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, -look[2]))))
    return (f"at ({at[0]:.3f}, {at[1]:.3f}, {at[2]:.3f}) m, "
            f"looking ({look[0]:.2f}, {look[1]:.2f}, {look[2]:.2f}), "
            f"{tilt:.1f} deg off straight down")


omni.timeline.get_timeline_interface().play()
for _ in range(SETTLE_FRAMES):
    app.update()

# Level the wrist camera from where the renderer says it really is (as in v3).
cam_world = camera_world(views["wrist"][2])
print(f"RESULT wrist: settled, before levelling camera {describe(cam_world)}", flush=True)
wrist_op.Set(level_local(wrist_op.Get().GetInverse() * cam_world))
for _ in range(10):
    app.update()
print(f"RESULT wrist: after levelling, camera "
      f"{describe(camera_world(views['wrist'][2]))}", flush=True)

# ---- Move the arm so the camera sits over the chosen phone -------------------
px, py = PHONES[TARGET_PHONE][:2]
cam_target = Gf.Vec3d(px, py, TABLE_TOP_Z + CAMERA_HEIGHT_M)
# Keep the link's current orientation (camera level) and put the link where the
# camera offset lands the camera on the target.
R_target = link_world_now(link6).ExtractRotationMatrix()
link_target = cam_target - Gf.Vec3d(*WRIST_OFFSET_M)
print(f"RESULT target: {TARGET_PHONE} at ({px:.3f}, {py:.3f}); camera goal "
      f"({cam_target[0]:.3f}, {cam_target[1]:.3f}, {cam_target[2]:.3f}) m, "
      f"link6 goal ({link_target[0]:.3f}, {link_target[1]:.3f}, {link_target[2]:.3f}) m",
      flush=True)

lo, hi = (a.numpy()[0] for a in arm.get_dof_limits())
jac_row = arm.link_names.index("link6") - 1   # fixed base: root link has no row
targets = arm.get_dof_position_targets().numpy()[0].astype(float)
print(f"RESULT arm dofs {arm.dof_names}, start targets (deg) "
      f"{np.round(np.degrees(targets), 1).tolist()}", flush=True)
print(f"RESULT arm reported max joint speeds (rad/s) "
      f"{np.round(arm.get_dof_max_velocities().numpy()[0], 2).tolist()}", flush=True)


def rot_error(R_now, R_goal):
    """World-frame rotation vector (rad) that turns R_now into R_goal."""
    d = (R_now.GetInverse() * R_goal).ExtractRotation()
    axis, ang = d.GetAxis(), math.radians(d.GetAngle())
    return np.array([axis[0], axis[1], axis[2]]) * ang


converged = False
for it in range(IK_ITERS):
    now = link_world_now(link6)
    p_now = now.ExtractTranslation()
    dp = np.array([link_target[i] - p_now[i] for i in range(3)])
    dw = rot_error(now.ExtractRotationMatrix(), R_target)
    pos_err, ang_err = float(np.linalg.norm(dp)), math.degrees(float(np.linalg.norm(dw)))
    q_now = arm.get_dof_positions().numpy()[0].astype(float)
    lead = float(np.max(np.abs(targets - q_now)))
    if it % 25 == 0:
        print(f"RESULT ik {it:3d}: position error {pos_err * 1000:.1f} mm, "
              f"angle error {ang_err:.2f} deg, joints {math.degrees(lead):.1f} deg behind targets",
              flush=True)
    if pos_err < POS_TOL_M and ang_err < ANG_TOL_DEG and lead < IK_SETTLED_RAD:
        converged = True
        print(f"RESULT ik {it:3d}: converged, position error {pos_err * 1000:.1f} mm, "
              f"angle error {ang_err:.2f} deg", flush=True)
        break
    J = arm.get_jacobian_matrices().numpy()[0][jac_row]      # (6, dofs): linear, angular
    e = np.concatenate([dp, dw])
    dq = J.T @ np.linalg.solve(J @ J.T + IK_DAMPING ** 2 * np.eye(6), e)
    scale = np.max(np.abs(dq))
    if scale > IK_STEP_RAD:
        dq *= IK_STEP_RAD / scale
    targets = q_now + np.clip(targets + dq - q_now, -IK_LEAD_RAD, IK_LEAD_RAD)
    targets = np.clip(targets, lo + 0.01, hi - 0.01)
    arm.set_dof_position_targets(targets[None])
    for _ in range(IK_FRAMES):
        app.update()

if not converged:
    print(f"RESULT ik: did not converge within {IK_ITERS} updates", flush=True)
for _ in range(60):   # let the drives settle before the pictures
    app.update()
now = link_world_now(link6)
p_now = now.ExtractTranslation()
print(f"RESULT ik: after settling, link6 is "
      f"{np.linalg.norm([link_target[i] - p_now[i] for i in range(3)]) * 1000:.1f} mm and "
      f"{math.degrees(np.linalg.norm(rot_error(now.ExtractRotationMatrix(), R_target))):.2f} deg "
      f"from its goal", flush=True)
q = arm.get_dof_positions().numpy()[0]
print(f"RESULT arm joints (deg) {np.round(np.degrees(q), 1).tolist()}", flush=True)
print(f"RESULT arm targets (deg) {np.round(np.degrees(targets), 1).tolist()}", flush=True)

for name, (rgb, depth, pose) in views.items():
    img = np.asarray(rgb.get_data())
    d = np.asarray(depth.get_data())
    if img.size == 0:
        print(f"RESULT {name}: no image data yet", flush=True)
        continue
    try:
        from PIL import Image
        target = os.path.join(OUT, f"{name}-{TAG}.png")
        Image.fromarray(img[:, :, :3]).save(target)
    except Exception as exc:
        target = os.path.join(OUT, f"{name}-{TAG}.npy")
        np.save(target, img)
        print(f"RESULT PNG save failed ({exc}), raw array saved", flush=True)
    near = d[np.isfinite(d)]
    span = f"{near.min():.3f} to {near.max():.3f} m" if near.size else "none"
    print(f"RESULT {name}: saved {target}, depth range {span}", flush=True)
    world = camera_world(pose)
    print(f"RESULT {name}: camera {describe(world)}", flush=True)
    if name == "wrist":
        at = world.ExtractTranslation()
        print(f"RESULT wrist: camera is ({(at[0] - px) * 1000:+.1f}, {(at[1] - py) * 1000:+.1f}) mm "
              f"from {TARGET_PHONE}'s centre, {at[2] - TABLE_TOP_Z:.3f} m above the table", flush=True)

if HEADLESS:
    print("RESULT done.", flush=True)
else:
    print("RESULT done. Close the window to exit.", flush=True)
    while app.is_running():
        app.update()
app.close()
