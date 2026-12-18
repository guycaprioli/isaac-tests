"""importer-v1: does Isaac Sim's asset converter load, and can it convert a mesh?

Area 9 step 1 (PLAN-v2.md). Headless. Prints RESULT lines:
  RESULT converter_ext    enabled=<0|1> import=<ok|error text>
  RESULT importer_ext     enabled=<0|1> import=<ok|error text>
  RESULT obj_to_usd       <ok|fail> meshes=N points=N faces=N out=<path>
  RESULT urdf_import      <ok|fail> links=N joints=N out=<path>
  RESULT summary          compat=<0|1> converter=<0|1> obj=<0|1> urdf=<0|1>

Run twice to compare:
  HEADLESS=1 python importer-v1.py                                   # stock: expect the libxml2 error
  source scripts/isaac-env.sh; HEADLESS=1 python importer-v1.py      # with the compat libxml2
The OBJ cube and the URDF tool are written by this script into assets/importer-v1/.
"""
import os, sys, time, asyncio, traceback

from isaacsim import SimulationApp
app = SimulationApp({"headless": True})

import omni.kit.app
from pxr import Usd, UsdGeom, UsdPhysics

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "assets", "importer-v1")
os.makedirs(OUT, exist_ok=True)
compat = int(os.environ.get("ISAAC_ENV_LIBXML2", "0"))
print(f"RESULT env compat_libxml2={compat} LD_LIBRARY_PATH={os.environ.get('LD_LIBRARY_PATH', '')}")

mgr = omni.kit.app.get_app().get_extension_manager()
def ext_state(ext_id, module, attr):
    """A failed extension module import leaves a namespace package behind, so a bare
    import still succeeds; test for a real attribute of the module instead."""
    enabled = int(mgr.is_extension_enabled(ext_id))
    try:
        mod = __import__(module, fromlist=[attr])
        imp = "ok" if hasattr(mod, attr) else f"error:namespace package only, no {attr}"
    except Exception as e:  # noqa: BLE001
        imp = f"error:{type(e).__name__}:{str(e)[:90]}"
    return enabled, imp

conv_enabled, conv_import = ext_state("omni.kit.asset_converter", "omni.kit.asset_converter", "get_instance")
print(f"RESULT converter_ext enabled={conv_enabled} import={conv_import}")
imp_enabled, imp_import = ext_state("omni.kit.tool.asset_importer", "omni.kit.tool.asset_importer", "AssetImporterExtension")
print(f"RESULT importer_ext enabled={imp_enabled} import={imp_import}")
converter_ok = conv_import == "ok"

# --- 1. an OBJ cube, 8 vertices, 12 triangles, 40 mm a side -------------------------------
obj_path = os.path.join(OUT, "cube.obj")
s = 0.02
verts = [(x, y, z) for x in (-s, s) for y in (-s, s) for z in (-s, s)]
# index: x*4 + y*2 + z + 1 (OBJ is 1-based)
def vi(x, y, z): return x * 4 + y * 2 + z + 1
faces = []
for axis in range(3):
    for side in range(2):
        # the four corners of the face at coordinate `side` on `axis`, CCW from outside
        quad = []
        for a, b in ((0, 0), (1, 0), (1, 1), (0, 1)):
            c = [0, 0, 0]; c[axis] = side
            o1, o2 = (axis + 1) % 3, (axis + 2) % 3
            c[o1], c[o2] = a, b
            quad.append(vi(*c))
        if side == 0:
            quad.reverse()
        faces.append((quad[0], quad[1], quad[2])); faces.append((quad[0], quad[2], quad[3]))
with open(obj_path, "w") as f:
    f.write("# importer-v1 cube, 40 mm\no cube\n")
    for v in verts: f.write(f"v {v[0]:.4f} {v[1]:.4f} {v[2]:.4f}\n")
    for a, b, c in faces: f.write(f"f {a} {b} {c}\n")

usd_path = os.path.join(OUT, "cube.usd")
obj_ok = False
if converter_ok:
    try:
        import omni.kit.asset_converter as conv
        ctx = conv.AssetConverterContext()
        ctx.ignore_materials = True
        ctx.use_meter_as_world_unit = True
        async def run():
            task = conv.get_instance().create_converter_task(obj_path, usd_path, None, ctx)
            ok = await task.wait_until_finished()
            return ok, task.get_status(), task.get_error_message()
        fut = asyncio.ensure_future(run())
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 120:
            app.update()
        ok, status, err = fut.result()
        if ok and os.path.isfile(usd_path):
            st = Usd.Stage.Open(usd_path)
            meshes = [p for p in st.Traverse() if p.IsA(UsdGeom.Mesh)]
            pts = sum(len(UsdGeom.Mesh(m).GetPointsAttr().Get() or []) for m in meshes)
            nf = sum(len(UsdGeom.Mesh(m).GetFaceVertexCountsAttr().Get() or []) for m in meshes)
            obj_ok = len(meshes) >= 1 and nf >= 6
            print(f"RESULT obj_to_usd {'ok' if obj_ok else 'fail'} meshes={len(meshes)} points={pts} faces={nf} "
                  f"status={status} out={os.path.relpath(usd_path, HERE)} t={time.time()-t0:.1f}s")
        else:
            print(f"RESULT obj_to_usd fail status={status} error={err!r}")
    except Exception:  # noqa: BLE001
        traceback.print_exc()
        print("RESULT obj_to_usd fail exception (see traceback)")
else:
    print("RESULT obj_to_usd skipped (converter not loaded)")

# --- 2. a URDF of a simple tool: box base, cylinder shaft, and the OBJ cube as a mesh tip --
urdf_path = os.path.join(OUT, "tool.urdf")
with open(urdf_path, "w") as f:
    f.write(f"""<?xml version="1.0"?>
<robot name="tool">
  <link name="base">
    <inertial><mass value="0.2"/><inertia ixx="1e-4" iyy="1e-4" izz="1e-4" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><geometry><box size="0.04 0.04 0.02"/></geometry></visual>
    <collision><geometry><box size="0.04 0.04 0.02"/></geometry></collision>
  </link>
  <link name="shaft">
    <inertial><mass value="0.05"/><inertia ixx="1e-5" iyy="1e-5" izz="1e-5" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><origin xyz="0 0 0.03"/><geometry><cylinder radius="0.005" length="0.06"/></geometry></visual>
    <collision><origin xyz="0 0 0.03"/><geometry><cylinder radius="0.005" length="0.06"/></geometry></collision>
  </link>
  <link name="tip">
    <inertial><mass value="0.02"/><inertia ixx="1e-6" iyy="1e-6" izz="1e-6" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><geometry><mesh filename="cube.obj"/></geometry></visual>
    <collision><geometry><mesh filename="cube.obj"/></geometry></collision>
  </link>
  <joint name="base_to_shaft" type="fixed"><parent link="base"/><child link="shaft"/><origin xyz="0 0 0.01"/></joint>
  <joint name="shaft_to_tip" type="revolute"><parent link="shaft"/><child link="tip"/><origin xyz="0 0 0.08"/>
    <axis xyz="0 0 1"/><limit lower="-1.57" upper="1.57" effort="1" velocity="1"/></joint>
</robot>
""")
urdf_ok = False
urdf_out = os.path.join(OUT, "tool_usd")
import shutil
shutil.rmtree(urdf_out, ignore_errors=True)
try:
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
    cfg = URDFImporterConfig()
    cfg.urdf_path = urdf_path
    cfg.usd_path = urdf_out
    cfg.fix_base = True
    imp = URDFImporter()
    imp.config = cfg
    t0 = time.time()
    out = imp.import_urdf()
    st = Usd.Stage.Open(out)
    # The importer writes the joints and bodies under a "Physics" variant set with no default
    # selection (mujoco / none / physics / physx); select physx before counting.
    st.GetDefaultPrim().GetVariantSet("Physics").SetVariantSelection("physx")
    # Meshes are referenced as instanceable prims; a plain Traverse() skips instance
    # prototypes, so traverse with instance proxies to see them.
    prims = list(st.Traverse(Usd.TraverseInstanceProxies()))
    links = [p for p in prims if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    joints = [p for p in prims if p.IsA(UsdPhysics.Joint)]
    meshes = [p for p in prims if p.IsA(UsdGeom.Mesh)]
    mesh_pts = sum(len(UsdGeom.Mesh(m).GetPointsAttr().Get() or []) for m in meshes)
    urdf_ok = len(links) >= 3 and len(joints) >= 2 and len(meshes) >= 1
    print(f"RESULT urdf_import {'ok' if urdf_ok else 'fail'} links={len(links)} joints={len(joints)} "
          f"meshes={len(meshes)} mesh_points={mesh_pts} out={os.path.relpath(out, HERE)} t={time.time()-t0:.1f}s")
except Exception as e:  # noqa: BLE001
    traceback.print_exc()
    print(f"RESULT urdf_import fail {type(e).__name__}: {str(e)[:160]}")

print(f"RESULT summary compat={compat} converter={int(converter_ok)} importer_tool={int(imp_import=='ok')} "
      f"obj={int(obj_ok)} urdf={int(urdf_ok)}")
app.close()
