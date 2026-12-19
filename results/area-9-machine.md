# Area 9: machine and environment (the no-sudo steps)

Branch `area-9-machine`, cut from `fix/wrist-cam-tilt`. Written 2026-12-18. Owner's
rules kept: no sudo, no system packages, nothing touched on the kernel, governor, PCIe
or the dock; those were measured and written up only.

## Step 1: libxml2 for the asset converter, fixed in user space

What fails. Every Isaac start logs `Failed to import python module omni.kit.asset_converter
... libxml2.so.2: cannot open shared object file`, then `omni.kit.tool.asset_importer`
fails with `cannot import name 'OmniClientWrapper' from 'omni.kit.asset_converter'`. The
second is a cascade of the first (OmniClientWrapper lives in the converter package).

Who needs the library. Only one binary in the whole Isaac tree asks for `libxml2.so.2`
(checked with `readelf -d` over every `.so`): `libfbxsdk.so`, the Autodesk FBX SDK bundled
in `omni.kit.asset_converter-6.1.0`. The converter's own `libusd_convert_asset.so` links
`libxml2.so.16` and the extension ships that one (`libs/libxml2.so.16.0.5`); FBX SDK was
built against the old ABI and NVIDIA did not bundle it.

ABI check. `nm -D --undefined-only libfbxsdk.so` lists 34 libxml2 symbols, all with
version nodes `LIBXML2_2.4.30` or `LIBXML2_2.6.0`. Ubuntu 26.04's
`/usr/lib/x86_64-linux-gnu/libxml2.so.16` (2.14 line) defines all 34 names but ZERO
version nodes, and `xmlFree` is now a data object with no version. A symlink
`libxml2.so.2 -> libxml2.so.16` does load under dlopen (glibc ignores version requirements
when the providing library has no version table) but is an ABI mismatch and was not used.

What was found on the machine (option a). `find / -name "libxml2.so*"` turned up the
mesa-2404 snap (`/snap/mesa-2404/current/usr/lib/x86_64-linux-gnu/`), which carries Ubuntu
24.04's `libxml2.so.2.9.14` with soname `libxml2.so.2`, all 34 symbols and both version
nodes, plus the `libicuuc.so.74` / `libicudata.so.74` it needs (the system has ICU 78). Its
glibc requirement is 2.38; the system has 2.43. So no download was needed.

The fix.
- `scripts/libxml2-compat-setup.sh`: copies those three files out of the snap into
  `~/opt/libxml2-compat/lib` (34 MB, almost all ICU data) and adds the soname symlinks.
  Copies, not symlinks, so a snap refresh or removal cannot break it. `SOURCE=deb` is the
  fallback (option b): fetches `libxml2_2.9.14+dfsg-1.3ubuntu3.10_amd64.deb` and
  `libicu74_74.2-1ubuntu3_amd64.deb` from archive.ubuntu.com into their own folder and
  `dpkg-deb -x` them, no install; both URLs answer 200 today. Option (c), a source build,
  was not needed.
- `scripts/isaac-env.sh`: opt-in; sourced after the venv activation it prepends that
  folder to `LD_LIBRARY_PATH` and sets `ISAAC_ENV_LIBXML2=1`. The venv activation is not
  changed. Nothing else in the Isaac process looks for `libxml2.so.2` or `libicu*.so.74`
  (kit's hoops converter bundles its own ICU 78 under a different soname), so no other
  library is redirected.

Proof: `importer-v1.py` (headless, 6.6 s wall), run twice under the GPU lock.

    stock (importer-v1-stock.log), 6 [Error] lines:
      RESULT converter_ext enabled=1 import=error:namespace package only, no get_instance
      RESULT importer_ext  enabled=1 import=error:namespace package only, no AssetImporterExtension
      RESULT obj_to_usd    skipped (converter not loaded)
      RESULT urdf_import   ok links=3 joints=3 meshes=2 mesh_points=16 out=assets/importer-v1/tool_usd/tool/tool.usda t=1.3s
      RESULT summary       compat=0 converter=0 importer_tool=0 obj=0 urdf=1
    with `source scripts/isaac-env.sh` (importer-v1.log), 0 [Error] lines, 6.7 s wall:
      RESULT converter_ext enabled=1 import=ok
      RESULT importer_ext  enabled=1 import=ok
      RESULT obj_to_usd    ok meshes=1 points=8 faces=12 status=OmniConverterStatus.OK out=assets/importer-v1/cube.usd t=0.1s
      RESULT urdf_import   ok links=3 joints=3 meshes=2 mesh_points=16 out=assets/importer-v1/tool_usd/tool/tool.usda t=1.4s
      RESULT summary       compat=1 converter=1 importer_tool=1 obj=1 urdf=1

What that shows. With the compat library the converter and the importer tool both load
(0 `[Error]` lines in the whole log, against 6 stock), and the converter turns an OBJ cube
(8 vertices, 12 triangles, written by the script) into `assets/importer-v1/cube.usd` in
0.1 s: 1 mesh, 8 points, 12 faces. A side finding: the URDF importer
(`isaacsim.asset.importer.urdf` 3.11.12) never depended on the converter. The script's
URDF (box base, cylinder shaft, OBJ-mesh tip, one fixed and one revolute joint) imports
in both runs, mesh included, in 1.3 s: 3 rigid bodies, 3 joints (incl. the root joint),
2 mesh instances of 8 points. CLAUDE.md's "URDF import fails" was wrong; only the OBJ/FBX/
glTF converter and the File > Import tool were broken. Two notes for whoever reads the
output: the importer puts joints under a `Physics` variant set with no default selection
(select `physx` before counting them) and references meshes as instanceable prims (traverse
with `Usd.TraverseInstanceProxies()` or they are invisible).

Files: `scripts/libxml2-compat-setup.sh`, `scripts/isaac-env.sh`, `importer-v1.py`,
`logs/importer-v1.log` (compat), `logs/importer-v1-stock.log`, `assets/importer-v1/` (cube.obj,
cube.usd, tool.urdf, the imported `tool_usd/`).

## Step 2: the PCIe Gen2 link, measured and explained (nothing changed)

The answer is in the owner's own notes, `~/egpu-rebuild/README.md` section 4: Gen2 is
deliberate. The dock crashed the box under load ("data fabric sync flood" reset) at Gen4,
and a Gen3 cap still gave Xid 32/154 on the first CUDA transfer; a Gen2 cap applied before
the driver loads has been stable since 2026-10-24 (20 stress cycles, YOLO training, and
every Isaac run in this repository). CLAUDE.md said the reason was unknown; it is now
corrected there.

How the cap is applied (read, not touched): the udev-triggered service
`nvidia-egpu-cap-and-load` writes the kernel PCIe bandwidth controller's thermal cooling
device for the dock's downstream bridge, then loads the driver and pins clocks
(`nvidia-smi -lgc 1500,1500`). Live state this boot:

    /sys/class/thermal/cooling_device40  PCIe_Port_Link_Speed_0000:94:00.0  cur_state=2 max_state=3
    /etc/default/egpu-cap                TARGET_GEN=2
    journalctl -b -t egpu-cap            bwctrl 0000:94:00.0: cur_state 0 -> 2 (port max Gen4, target Gen2)
                                         kernel lockdown active (Secure Boot): HASD bits not set, bwctrl cap only
                                         link now: Gen2 width 4 ... loaded + pinned: P0, 2, 4
    reset reason this boot               0xCF9 (software reboot, not a sync flood); 0 Xid lines

The link chain, from `/sys/bus/pci/devices/*/{current,max}_link_{speed,width}` (`lspci -vv`
without root shows no capability blocks on this kernel, so sysfs is the source):

    00:03.2  AMD Strix Halo GPP bridge (host root port)      16 GT/s x4   max 16 GT/s x4   Gen4 x4
    65:00.0  Intel JHL9580 Barlow Ridge host upstream         16 GT/s x4   max 16 GT/s x4   Gen4 x4
    66:03.0  JHL9580 host downstream (the USB4 tunnel)       2.5 GT/s x4  max 2.5 GT/s x4  nominal; real transport is the USB4 link
    93:00.0  Intel JHL9480 dock upstream (tunnel end)        2.5 GT/s x4  max 2.5 GT/s x4  nominal, same
    94:00.0  JHL9480 dock downstream, slot bridge              5 GT/s x4   max 16 GT/s x4   Gen2 x4: THE CAP (Gen4-capable)
    95:00.0  RTX 5060 Ti                                        5 GT/s x4   max 32 GT/s x16  Gen2 x4 (Gen5 x16-capable card)

    nvidia-smi: PCIe gen current 2, device max 5, host max 4; width current 4 of 16.
    USB4: host router Intel Barlow Ridge (NVM 61.83), dock TBGAA (NVM 62.42), link
    generation 4 at 40 Gb/s x 2 lanes each way; the dock is on host usb4_port3 (a rear TB5
    port). It does not negotiate 80 Gb/s.

What each party claims. The host port and the dock bridge both advertise Gen4 x4
(16 GT/s, about 7.9 GB/s raw). The card advertises Gen5 x16. The cable/USB4 link runs at
2 x 40 Gb/s; PCIe tunnelled over USB4 at that rate tops out around 3 to 3.5 GB/s of
payload in practice. The one thing holding the link at Gen2 is the owner's cap on 94:00.0.

Measured consequence (torch, `env_gputest`, 256 MiB x 8, under the GPU lock, 2026-12-18):
host-to-GPU 1.51 GB/s pageable, 1.52 GB/s pinned; GPU-to-host 1.67 GB/s. Gen2 x4 raw is
2.0 GB/s, so the copy reaches 76 % of line rate; CLAUDE.md's earlier 1.41 GB/s matches.
camera_load.py's 43.4 fps for one 1280x720 colour+depth camera copied to the CPU each frame
moves about 43 x (3.7 MB + 3.7 MB) = 0.32 GB/s, a sixth of the link, so that figure is
render-bound, not link-bound; the link matters for `camera_load_gpu` style bulk copies,
model weight loads and dataset writes.

What Gen3 or Gen4 would change: Gen3 x4 raw 3.9 GB/s (about 2.9 GB/s copy at the same
efficiency, but the USB4 tunnel would cap it around 3 GB/s), Gen4 x4 would be bounded by
the same tunnel, so the realistic ceiling over this dock is about 2x today's copy rate,
not 4x. Against that: Gen3 already failed on this box (Xid 32 on the first transfer).

Experiments that need the owner (none run):
1. `TARGET_GEN=3` in `/etc/default/egpu-cap` and a reboot, repeated now that driver 615 and
   kernel 7.0.0-38 are in place; expected gain if it holds: copy rate 1.5 to ~2.9 GB/s;
   expected risk from the notes: Xid 32 and a dead GPU until reboot. Sudo for the file edit.
2. Secure Boot off so the service can also set the HASD bit via setpci (the community
   recipe says the bridge cap plus HASD is what makes Gen3 stable). Owner decision, BIOS.
3. `thunderbolt.host_reset=0`, and dropping `pcie_ports=native` / `pcie_port_pm=off`
   (both on the README's failure ladder, evidence mixed). Kernel parameters, sudo.
4. A different cable or the other rear TB5 port to see whether the USB4 link comes up at
   80 Gb/s (it reports 40 Gb/s x2 today). Re-plugging the dock, which the README says must
   be done with the driver unloaded (`tools/egpu-safe-unplug.sh`).
Since every Isaac result so far was produced at Gen2 and is render- or CPU-bound, none of
these is urgent for this project.

## Step 3: CPU governor, measured only

    scaling_driver amd-pstate-epp, governor powersave on all 32 CPUs, EPP balance_performance,
    boost 1, prefcore enabled, scaling range 2.0 to 5.19 GHz.

Idle minute (2026-12-18 13:46, load 0.06 to 0.16, sampled every 5 s): mean over all cores
2.4 to 2.6 GHz, busiest core 3.55 to 3.57 GHz. During the compat `importer-v1.py` run
(sampled every 2 s, 4 samples): mean of all cores up to 4.17 GHz, peak single core 5.15 GHz,
which is the advertised maximum. So on this driver "powersave" is the EPP governor's name,
not a frequency cap: cores reach full boost under load.

Estimate of what `performance` would change for the sim: the CPU-bound steps (PhysX step,
the Python IK loop at a few hundred Hz, USD authoring at scene build, dataset writer encode)
would gain only the ramp-up latency from the idle 2.4 GHz to boost, roughly a few
milliseconds at the start of each burst, and the EPP hint would keep more cores at boost
between bursts. For sustained runs (sort-v4 at 13.6 s per pile, training) the difference
should be within a few percent; the GPU render and the Gen2 link dominate those. Not worth
asking for by itself; worth measuring once if a CPU-bound regression appears.

One-line change for the owner, reverts at reboot (the driver does not persist it):

    echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor

or, keeping the governor and only moving the hint:

    echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/energy_performance_preference

Before/after measurement to run if that is done (both need the GPU lock): `HEADLESS=1 N_PHONES=4
MAX_PICKS=6 python sort-v4.py` and `lite6_smoke.py`'s fps, same day, same background load.

## Step 4: Isaac Sim upgrade notes (no upgrade)

Installed: `isaacsim 6.2.0.0` from PyPI (pip, the `isaacsim[all]` family, 24 packages at
6.2.0.0), kit build `6.2.0-rc.14+release.52805.02189a84.gl`, Python 3.12.13 in a uv venv,
torch 2.11.0+cu130, numpy 2.3.1, warp 1.20.1. Release channel: PyPI `isaacsim`
(pypi.nvidia.com mirrors the same list). Versions there: 6.0.0.0 (2026-03-16), 6.0.0.1,
6.0.1.0, 6.1.0.0 (2026-09-09), 6.2.0.0 (2026-10-13), and **6.3.0.0 released today,
2026-12-18** (cp312 manylinux_2_35 x86_64 wheel; requires Python ==3.12.*, kernel pins
numpy 2.4.6). Roughly one minor release every two months.

What an upgrade to 6.3 would touch here:
- The experimental API: `isaacsim.core.experimental.utils.stage` and
  `isaacsim.core.experimental.prims.Articulation` in `cell/arm_sim.py`, `cell/build.py`
  and 20 top-level scripts; `isaacsim.robot.surface_gripper` (`create_surface_gripper`,
  `GripperView`) for the suction pick. "Experimental" means NVIDIA may change signatures
  between minors; this is the first thing to smoke-test.
- Replicator: `rep.create.render_product` (9 call sites) and
  `rep.AnnotatorRegistry.get_annotator` for `rgb`, `distance_to_image_plane`,
  `instance_segmentation`, `semantic_segmentation`, `camera_params` (12 call sites, in
  `cell/perception*.py`, `dataset-v1.py`, the camera scripts). Annotator output dict keys
  (`info/idToLabels` and friends) have changed before between Replicator versions.
- Asset paths: `get_assets_root_path() + "/Isaac/Robots/Ufactory/uf850/uf850.usd"` (and
  `lite6`), `/Isaac/Environments/Grid/default_environment.usd`. The assets root moves with
  every Isaac minor (a new S3/Nucleus version folder), and robot assets get re-exported;
  joint drive gains on the Lite6 asset (the weak 6 deg/s joint 4) could change silently.
- numpy pin 2.4.6 vs the installed 2.3.1 and `env_gputest`'s 2.5.5; torch cu130 stays.
- The libxml2 workaround: still needed if 6.3 ships the same FBX SDK; `importer-v1.py`
  stock vs compat is the check.
- Ubuntu 26.04 stays unsupported; the ROS 2 bridge stays broken.
Procedure when the time comes: new venv (`~/env_isaacsim63`), not an in-place upgrade;
run `scripts/check.sh` then `--smoke`; compare the RESULT lines with RESULTS.md. The
PLAN's `check-isaac-v1.py` (step 4 of Area 9 proper) is the right home for that diff and
is not written yet.

## Step 5: `scripts/check.sh --env`

Prints in 2.5 s, no lock, no tests: Isaac kit version; python/torch/numpy/ultralytics/
mujoco/viam versions per venv (`env_isaacsim`, `env_gputest`, `env_viam`, `env_mujoco`);
driver, kernel, governor and EPP; whether the libxml2 compat folder exists; the two lock
directories with their `owner` files; GPU memory used/total, utilisation, PCIe gen and
width, pstate, process count; branch, hash and changed-file count. Output on 2026-12-18
showed the GPU and controller locks held by the area-5 agent and 2410 MiB of 16311 MiB in use.

## Hand-over

Done: libxml2 is fixed in user space and opt-in (`scripts/libxml2-compat-setup.sh` once,
`source scripts/isaac-env.sh` per run); `importer-v1.py` proves it (converter and importer
tool load with 0 errors, OBJ cube to USD in 0.1 s; URDF import works with or without it).
The PCIe Gen2 link is the owner's deliberate stability cap, now documented with the full
link chain and 1.5 GB/s measured; the governor is powersave in name only (5.15 GHz reached
under load); 6.3.0.0 came out today and the upgrade checklist is above; `check.sh --env`
exists. Not done: nothing in Area 9 needed sudo was run (by design); `check-isaac-v1.py`
(PLAN Area 9 step 4) and `tests/README.md` (step 5) are not started; no before/after
governor measurement because the governor was not changed. Next step starts at
`check-isaac-v1.py`: a runner for lite6_smoke, two_cams-v4 and sort-v4 headless that diffs
RESULT lines against a recorded baseline, to be run before trying 6.3.0.0 in a fresh venv.

## GPU load during the overnight campaign (2026-12-19, 10:10 to 10:40)

nvidia-smi sampled every 15 s while the scenario queue and the view-fusion seeds ran
(scratchpad gpu-sample.log; the per-job rows below are the samples whose lock owner
file named that job).

```
job                                   samples  memory max   utilisation mean / max
scenario-heap_covered (20 phones)         23     5.8 GB        72 % / 99 %
scenario-heap_prescan (20 phones)         51     6.7 GB        79 % / 99 %
scenario-heap_covered@view_three          37     3.9 GB        72 % / 99 %
view-fusion-v1 seeds 13 to 16           2 each   1.9 GB        37 to 69 % (one scene, a minute each)
```

Reading: a sorting scenario takes 4 to 7 GB of the 16 GB and keeps the card about three
quarters busy, so two concurrent jobs would fit in memory but would mostly share the same
compute: perhaps 1.2 to 1.3 times the throughput of one at a time, each job slower. The
lock stays single-slot. The card is the bottleneck of the campaign; the RTX 5090 in
inventory is justified on these numbers whenever its dock can be brought up safely
(~/egpu-rebuild/README.md, Gen2 first, its own USB4 domain), and with 32 GB it would run
three such jobs at once.
