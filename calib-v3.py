"""Calibration in the simulator, pass 3: poses planned through the controller's IK so each is inside the joint limits.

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
TAG = "v3"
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
sim = SimArm(app, stage, arm, link6, tool_length=0.0, gripper=False, tool_visual=False)   # poses are flange poses

# The page on the flange: a quad in the board frame (z into the page), placed at the nominal
# T_flange_board. The printed face is the -z side of the board frame, which faces the flange's
# +z (the tool direction) after the nominal Rx(180); the camera sees it with the flange pointing up.
T_fb = C.matrix_from_xarm_pose(poses["board_on_flange_nominal"])          # column convention, metres
Hinv = np.linalg.inv(spec.H_px_from_board)
Hpx, Wpx = spec.image.shape[:2]
page_px = np.array([[0, 0, 1], [Wpx, 0, 1], [Wpx, Hpx, 1], [0, Hpx, 1]], dtype=float)
page_b = (Hinv @ page_px.T).T
page_b = page_b[:, :2] / page_b[:, 2:3]                                      # board metres of the page corners
xf = UsdGeom.Xform.Define(stage, "/World/uf850/link6/calib_board")
UsdGeom.Xformable(xf.GetPrim()).AddTransformOp().Set(Gf.Matrix4d(*T_fb.T.flatten().tolist()))
mesh = UsdGeom.Mesh.Define(stage, "/World/uf850/link6/calib_board/page")
mesh.CreatePointsAttr([Gf.Vec3f(float(x), float(y), 0.0) for x, y in page_b])
mesh.CreateFaceVertexCountsAttr([4])
mesh.CreateFaceVertexIndicesAttr([0, 3, 2, 1])            # wound so the normal points to -z (the printed face)
mesh.CreateNormalsAttr([Gf.Vec3f(0, 0, -1)] * 4)
mesh.CreateDoubleSidedAttr(True)
st = UsdGeom.PrimvarsAPI(mesh.GetPrim()).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying)
# pixel (0,0) is the page's top-left; USD st has its origin at the bottom-left of the image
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
# a stiff backing plate so the page is visible from above only where it should be
B.box(stage, "/World/uf850/link6/calib_board/plate", (spec.page_m[0], spec.page_m[1], 0.004),
      (float(page_b[:, 0].mean()), float(page_b[:, 1].mean()), 0.003), (0.3, 0.3, 0.3))

omni.timeline.get_timeline_interface().play()
app.update(); app.update()
for _ in range(60):
    app.update()
B.build_cell(stage, collide=False)
cx, cy, cz = G.OVERHEAD_CAMERAS["cam1"]
B.camera(stage, "/World/cam1", G.D435_HFOV_DEG, Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(cx, cy, cz)))
rig = B.CameraRig({"cam1": "/World/cam1"}, annotators=("rgb",))
sim.connect(); sim.motion_enable(True); sim.set_mode(0); sim.set_state(0)
if not sim.attach_ik_oracle():
    print("RESULT no controller at 127.0.0.1: cannot solve the planned poses", flush=True)
    app.close(); raise SystemExit
K, dist = C.camera_matrix_from_fov(G.CAMERA_RES[0], G.CAMERA_RES[1], G.D435_HFOV_DEG)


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
    """Flange-up poses under cam1 that the controller solves inside the joint limits,
    spread over the camera's footprint with a range of tilts."""
    from cell.arm import JOINT_LIMITS_850_DEG
    rng = np.random.default_rng(seed)
    keep = []
    tries = 0
    while len(keep) < n_want and tries < 600:
        tries += 1
        x = rng.uniform(-0.30, 0.30); y = rng.uniform(0.20, 0.62); z = rng.uniform(0.30, 0.62)
        roll = rng.uniform(-25, 25); pitch = rng.uniform(-25, 25); yaw = rng.uniform(-180, 180)
        pose = [x * 1000, y * 1000, z * 1000, roll, pitch, yaw]
        code, ang = sim.oracle.get_inverse_kinematics(pose, input_is_radian=False, return_is_radian=False)
        if code != 0:
            continue
        q = nearest_branch(ang[:6], np.degrees(sim._q()))
        if not all(lo + 2 <= a <= hi - 2 for a, (lo, hi) in zip(q, JOINT_LIMITS_850_DEG)):
            continue
        # the board must face the camera well enough: its normal (flange +z) within 40 deg of up
        R = C.matrix_from_xarm_pose(pose)[:3, :3]
        if R[2, 2] < math.cos(math.radians(40)):
            continue
        # spread: at least 8 cm or 15 deg from every kept pose
        if any(np.hypot(x - k[0] / 1000, y - k[1] / 1000) < 0.08 and abs(roll - k[3]) + abs(pitch - k[4]) < 15 for k in keep):
            continue
        keep.append(pose)
    print(f"RESULT planned {len(keep)} reachable flange-up poses from {tries} candidates", flush=True)
    return keep


truth_usd = UsdGeom.Xformable(stage.GetPrimAtPath("/World/cam1")).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
T_base_usdcam = np.array([[truth_usd[j][i] for j in range(4)] for i in range(4)])   # to column convention
T_base_cvcam_true = T_base_usdcam @ C.T_USD_FROM_CV
print(f"RESULT board: {spec.describe()}", flush=True)
print(f"RESULT truth: cam1 at {np.round(T_base_cvcam_true[:3, 3], 4).tolist()} m (OpenCV frame)", flush=True)

flange_T, board_T, used = [], [], 0
dets = []
for i, pose in enumerate(plan_poses()):
    code = go(pose)
    if code != 0:
        print(f"RESULT pose {i}: unreachable or refused (code {code}), skipped", flush=True)
        continue
    sim.run(0.3)
    c, actual = sim.get_position()
    img = np.asarray(rig.capture(sim._step, ["cam1"], warmup=10)["cam1"]["rgb"])[:, :, :3]
    grey = cv2.cvtColor(np.ascontiguousarray(img), cv2.COLOR_RGB2GRAY)
    if i < 3:
        cv2.imwrite(os.path.join(OUT, f"calib-{TAG}-{i}.png"), cv2.cvtColor(np.ascontiguousarray(img), cv2.COLOR_RGB2BGR))
    det = C.detect_board(grey, K, dist, spec)
    if not det.ok:
        print(f"RESULT pose {i}: board not detected ({len(det.ids) if det.ids is not None else 0} corners)", flush=True)
        continue
    flange_T.append(C.matrix_from_xarm_pose(actual))
    board_T.append(det.T_cam_board)
    dets.append(det)
    used += 1
    print(f"RESULT pose {i}: flange at {[round(v, 1) for v in actual[:3]]} mm, {len(det.ids)} corners, reproj {det.reproj_rms_px:.2f} px, "
          f"board {np.linalg.norm(det.T_cam_board[:3, 3]):.3f} m from the camera", flush=True)

if used >= 3:
    res = C.solve_overhead_camera(flange_T, board_T)
    dt, dr = C.pose_error(res.X, T_base_cvcam_true)
    print(f"RESULT solve ({used} poses, {res.method}): camera-to-base error {dt * 1000:.1f} mm, {dr:.3f} deg; "
          f"residual {res.residual_t_rms_m * 1000:.2f} mm, {res.residual_rot_rms_deg:.3f} deg", flush=True)
    dtb, drb = C.pose_error(res.Y, T_fb)
    print(f"RESULT solve: board-to-flange against the mounting used: {dtb * 1000:.1f} mm, {drb:.3f} deg", flush=True)
    try:
        ref = C.refine_hand_eye("overhead", flange_T, dets, spec, K, dist, res.X, res.Y)
        if ref is not None:
            dt2, dr2 = C.pose_error(ref.X, T_base_cvcam_true)
            print(f"RESULT refined: camera-to-base error {dt2 * 1000:.2f} mm, {dr2:.3f} deg; reproj {ref.reproj_rms_px:.2f} px", flush=True)
    except Exception as exc:
        print(f"RESULT refine skipped: {exc}", flush=True)
    print(f"RESULT solved camera position {np.round(res.X[:3, 3], 4).tolist()} m vs truth {np.round(T_base_cvcam_true[:3, 3], 4).tolist()}", flush=True)
else:
    print(f"RESULT only {used} usable poses, no solve", flush=True)
print("RESULT done.", flush=True)
app.close()
