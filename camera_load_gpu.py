from isaacsim import SimulationApp
app = SimulationApp({"headless": True})

import subprocess, time
import omni.timeline, omni.usd
import omni.replicator.core as rep
from pxr import UsdGeom, Gf
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.storage.native import get_assets_root_path

root = get_assets_root_path()
stage_utils.add_reference_to_stage(
    usd_path=root + "/Isaac/Environments/Grid/default_environment.usd",
    path="/World/ground")
stage_utils.add_reference_to_stage(
    usd_path=root + "/Isaac/Robots/Ufactory/lite6/lite6.usd",
    path="/World/lite6")
stage = omni.usd.get_context().get_stage()
omni.timeline.get_timeline_interface().play()

def gpu_mem():
    out = subprocess.run(["nvidia-smi", "--query-gpu=memory.used",
        "--format=csv,noheader,nounits"], capture_output=True, text=True).stdout
    return out.strip().splitlines()[0]

annots = []
spots = [(0, 0, 1.5), (0.6, 0, 1.5), (-0.6, 0, 1.5), (0, 0.6, 1.5), (0, -0.6, 1.5)]
for i, pos in enumerate(spots, start=1):
    path = f"/World/cam{i}"
    cam = UsdGeom.Camera.Define(stage, path)
    UsdGeom.Xformable(cam.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(*pos))
    rp = rep.create.render_product(path, (1280, 720))
    for name in ("rgb", "distance_to_image_plane"):
        a = rep.AnnotatorRegistry.get_annotator(name, device="cuda")
        a.attach([rp])
        annots.append(a)
    for _ in range(100):
        app.update()
    n, t = 300, time.time()
    for _ in range(n):
        app.update()
        for a in annots:
            a.get_data()
    print(f"RESULT cameras={i} fps={n / (time.time() - t):.1f} "
          f"gpu_mem_mb={gpu_mem()}", flush=True)

app.close()
