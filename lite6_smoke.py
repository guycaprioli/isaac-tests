from isaacsim import SimulationApp
app = SimulationApp({"headless": False,
    "extra_args": ["--/app/window/dpiScaleOverride=2.0"]})

import time
import omni.timeline
import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.storage.native import get_assets_root_path

root = get_assets_root_path()
stage_utils.add_reference_to_stage(
    usd_path=root + "/Isaac/Environments/Grid/default_environment.usd",
    path="/World/ground")
stage_utils.add_reference_to_stage(
    usd_path=root + "/Isaac/Robots/Ufactory/lite6/lite6.usd",
    path="/World/lite6")

omni.timeline.get_timeline_interface().play()
for _ in range(200):
    app.update()
n, t = 600, time.time()
for _ in range(n):
    app.update()
print(f"RESULT mean FPS: {n / (time.time() - t):.1f}")
while app.is_running():
    app.update()
app.close()
