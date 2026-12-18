"""Calibration in the simulator, pass 4: the wrist camera. The board lies on the table; the
wrist D405 (60 mm off the tool axis, looking along it) images it from tool-down poses over it;
solve_wrist_camera gives camera-to-flange, compared with the stage truth.

Mounts the printed page (calib-v1-board.png) on the flange at the nominal
offset, drives the 850 through the planned flange-up poses (calib-v1-poses.json)
with joint-space moves from the controller's IK, captures the overhead camera
at each, detects the board, solves camera-to-base and board-to-flange, and
compares both with the stage's truth. Needs the uf_software container.
HEADLESS=1; saves calib-v2-<n>.png for the first captures.
"""
import os, json
from isaacsim import SimulationApp

HEADLESS = os.environ.get("HEADLESS") == "1"
app = SimulationApp({"headless": HEADLESS, "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import math
import numpy as np
import cv2
import omni.timeline, omni.usd
from pxr import Usd, UsdGeom, UsdShade, Sdf, Gf, Vt
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.prims import Articulation
from isaacsim.storage.native import get_assets_root_path
from cell import geometry as G
from cell import build as B
from cell import calibration as C
from cell.arm import nearest_branch
from cell.arm_sim import SimArm

OUT = os.path.dirname(os.path.abspath(__file__))
TAG = "v4"
poses = json.load(open(os.path.join(OUT, "calib-v1-poses.json")))
spec = C.make_charuco_board()
board_png = os.path.join(OUT, "calib-v1-board.png")
if not os.path.exists(board_png):
    spec.save_png(board_png)

stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
B.ensure_physics_scene(stage)
root = get_assets_root_path()
stage_utils.add_reference_to_stage(usd_path=root + "/Isaac/Robots/Ufactory/uf850/uf850.usd", path="/World/uf850")
arm = Articulation("/World/uf850")
link6 = stage.GetPrimAtPath("/World/uf850/link6")
sim = SimArm(app, stage, arm, link6, tool_length=0.20, gripper=False, tool_visual=True)   # the real stalk is in the wrist view

# The page flat on the table, printed face up, at a known place in front of the arm.
BOARD_XY = (0.45, 0.15)
T_fb = C.matrix_from_xarm_pose(poses["board_on_flange_nominal"])   # unused here, kept for the import pattern
# OpenCV board frame: x along the page, z into the page; after Rx(180) the board y runs toward -y,
# so the origin sits at the board corner with the larger y for the centre to land on BOARD_XY.
T_base_board_true = C.compose(C.transform(t=[BOARD_XY[0] - 0.2, BOARD_XY[1] + 0.14, 0.004]), C.transform(R=C.rot_x(180)))
Hinv = np.linalg.inv(spec.H_px_from_board)
Hpx, Wpx = spec.image.shape[:2]
page_px = np.array([[0, 0, 1], [Wpx, 0, 1], [Wpx, Hpx, 1], [0, Hpx, 1]], dtype=float)
page_b = (Hinv @ page_px.T).T
page_b = page_b[:, :2] / page_b[:, 2:3]
xf = UsdGeom.Xform.Define(stage, "/World/calib_board")
UsdGeom.Xformable(xf.GetPrim()).AddTransformOp().Set(Gf.Matrix4d(*T_base_board_true.T.flatten().tolist()))
mesh = UsdGeom.Mesh.Define(stage, "/World/calib_board/page")
mesh.CreatePointsAttr([Gf.Vec3f(float(x), float(y), 0.0) for x, y in page_b])
mesh.CreateFaceVertexCountsAttr([4])
mesh.CreateFaceVertexIndicesAttr([0, 3, 2, 1])
mesh.CreateNormalsAttr([Gf.Vec3f(0, 0, -1)] * 4)
mesh.CreateDoubleSidedAttr(True)
st = UsdGeom.PrimvarsAPI(mesh.GetPrim()).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying)
st.Set(Vt.Vec2fArray([Gf.Vec2f(0, 1), Gf.Vec2f(0, 0), Gf.Vec2f(1, 0), Gf.Vec2f(1, 1)]))
mat = UsdShade.Material.Define(stage, "/World/Looks/calib_board")
sh = UsdShade.Shader.Define(stage, "/World/Looks/calib_board/Shader")
sh.CreateIdAttr("UsdPreviewSurface")
sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.9)
sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
tex = UsdShade.Shader.Define(stage, "/World/Looks/calib_board/Tex")
tex.CreateIdAttr("UsdUVTexture")
tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(board_png)
tex.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("clamp")
tex.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("clamp")
rd = UsdShade.Shader.Define(stage, "/World/Looks/calib_board/Reader")
rd.CreateIdAttr("UsdPrimvarReader_float2")
rd.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(rd.ConnectableAPI(), "result")
sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), "rgb")
mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)

omni.timeline.get_timeline_interface().play()
app.update(); app.update()
for _ in range(60):
    app.update()
B.build_cell(stage, collide=False)
cx, cy, cz = G.OVERHEAD_CAMERAS["cam1"]
B.camera(stage, "/World/cam1", G.D435_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(cx, cy, cz)))
WRIST = sim.wrist_camera_path()
rig = B.CameraRig({"wrist": WRIST}, annotators=("rgb",))
sim.connect(); sim.motion_enable(True); sim.set_mode(0); sim.set_state(0)
if not sim.attach_ik_oracle():
    print("RESULT no controller at 127.0.0.1: cannot solve the planned poses", flush=True)
    app.close(); raise SystemExit
K, dist = C.camera_matrix_from_fov(G.CAMERA_RES[0], G.CAMERA_RES[1], G.D405_HFOV_DEG)


def go(pose):
    """Joint-space move to an xArm flange pose through the controller's IK."""
    code, angles = sim.oracle.get_inverse_kinematics(list(pose), input_is_radian=False, return_is_radian=False)
    if code != 0:
        print(f"RESULT   IK refused {[round(v, 1) for v in pose]}: code {code}", flush=True)
        return code
    target = nearest_branch(angles[:6], np.degrees(sim._q()))
    code = sim.set_servo_angle(angle=[float(v) for v in target], speed=60.0, mvacc=600.0, wait=True)
    if code != 0:
        print(f"RESULT   move refused: IK {[round(v, 1) for v in angles[:6]]} -> branch {[round(float(v), 1) for v in target]}: code {code}", flush=True)
    return code


def plan_poses(n_want=16, seed=1):
    """Tool-down poses over the board (camera 0.25 to 0.5 m up, tilted up to 25 deg, any yaw)
    that the controller solves inside the joint limits. The poses are TCP poses (tool 0.20 m)."""
    from cell.arm import JOINT_LIMITS_850_DEG
    rng = np.random.default_rng(seed)
    keep, tries = [], 0
    while len(keep) < n_want and tries < 800:
        tries += 1
        x = BOARD_XY[0] + rng.uniform(-0.18, 0.18); y = BOARD_XY[1] + rng.uniform(-0.15, 0.15)
        z = rng.uniform(0.25, 0.50)
        roll = 180 + rng.uniform(-25, 25); pitch = rng.uniform(-25, 25); yaw = rng.uniform(-180, 180)
        pose = [x * 1000, y * 1000, z * 1000, roll, pitch, yaw]
        code, ang = sim.oracle.get_inverse_kinematics(pose, input_is_radian=False, return_is_radian=False)
        if code != 0:
            continue
        q = nearest_branch(ang[:6], np.degrees(sim._q()))
        if not all(lo + 2 <= a <= hi - 2 for a, (lo, hi) in zip(q, JOINT_LIMITS_850_DEG)):
            continue
        if any(np.hypot(x - k[0] / 1000, y - k[1] / 1000) < 0.06 and abs(roll - k[3]) + abs(pitch - k[4]) < 12 for k in keep):
            continue
        keep.append(pose)
    print(f"RESULT planned {len(keep)} reachable tool-down poses from {tries} candidates", flush=True)
    return keep


def usd_to_col(M):
    return np.array([[M[j][i] for j in range(4)] for i in range(4)])


def flange_cam_truth():
    T_bw = usd_to_col(UsdGeom.Xformable(stage.GetPrimAtPath(WRIST)).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
    T_bf = usd_to_col(UsdGeom.Xformable(link6).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
    return C.invert(T_bf) @ T_bw @ C.T_USD_FROM_CV


print(f"RESULT board: {spec.describe()}", flush=True)
print(f"RESULT truth: board at {BOARD_XY} on the table; wrist camera on the flange at "
      f"{np.round(flange_cam_truth()[:3, 3] * 1000, 1).tolist()} mm (OpenCV frame)", flush=True)

flange_T, board_T, used = [], [], 0
dets = []
for i, pose in enumerate(plan_poses()):
    code = go(pose)
    if code != 0:
        print(f"RESULT pose {i}: unreachable or refused (code {code}), skipped", flush=True)
        continue
    sim.run(0.3)
    c, actual = sim.get_position()
    # the flange pose: the TCP pose moved back along the tool axis by the tool length
    T_tcp = C.matrix_from_xarm_pose(actual)
    T_flange = T_tcp @ C.transform(t=[0, 0, -sim.tool_length])
    img = np.asarray(rig.capture(sim._step, ["wrist"], warmup=10)["wrist"]["rgb"])[:, :, :3]
    grey = cv2.cvtColor(np.ascontiguousarray(img), cv2.COLOR_RGB2GRAY)
    if i < 3:
        cv2.imwrite(os.path.join(OUT, f"calib-{TAG}-{i}.png"), cv2.cvtColor(np.ascontiguousarray(img), cv2.COLOR_RGB2BGR))
    det = C.detect_board(grey, K, dist, spec)
    if not det.ok:
        print(f"RESULT pose {i}: board not detected ({len(det.ids) if det.ids is not None else 0} corners)", flush=True)
        continue
    flange_T.append(T_flange)
    board_T.append(det.T_cam_board)
    dets.append(det)
    used += 1
    print(f"RESULT pose {i}: flange at {[round(v, 1) for v in actual[:3]]} mm, {len(det.ids)} corners, reproj {det.reproj_rms_px:.2f} px, "
          f"board {np.linalg.norm(det.T_cam_board[:3, 3]):.3f} m from the camera", flush=True)

if used >= 3:
    res = C.solve_wrist_camera(flange_T, board_T)
    X_true = flange_cam_truth()
    dt, dr = C.pose_error(res.X, X_true)
    print(f"RESULT solve ({used} poses, {res.method}): camera-to-flange error {dt * 1000:.2f} mm, {dr:.3f} deg; "
          f"residual {res.residual_t_rms_m * 1000:.2f} mm, {res.residual_rot_rms_deg:.3f} deg", flush=True)
    dtb, drb = C.pose_error(res.Y, T_base_board_true)
    print(f"RESULT solve: board-in-base against where it was put: {dtb * 1000:.2f} mm, {drb:.3f} deg", flush=True)
    try:
        ref = C.refine_hand_eye("wrist", flange_T, dets, spec, K, dist, res.X, res.Y)
        dt2, dr2 = C.pose_error(ref.X, X_true)
        print(f"RESULT refined: camera-to-flange error {dt2 * 1000:.2f} mm, {dr2:.3f} deg; reproj {ref.reproj_rms_px:.2f} px", flush=True)
    except Exception as exc:
        print(f"RESULT refine skipped: {exc}", flush=True)
    print(f"RESULT solved camera on flange {np.round(res.X[:3, 3] * 1000, 2).tolist()} mm vs truth {np.round(X_true[:3, 3] * 1000, 2).tolist()}", flush=True)
else:
    print(f"RESULT only {used} usable poses, no solve", flush=True)
print("RESULT done.", flush=True)
app.close()
