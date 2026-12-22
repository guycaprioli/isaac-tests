# Vendor CAD and manuals (downloaded 2026-12-21, owner approved)

The files live outside the repo at `~/vendor-cad/ufactory/` on agent1 (89 MB; too large to commit).
Only the camera stand STEP is committed here, because `scripts/step-holes-v1.py` reads it.
Measure any STEP with `scripts/step-holes-v1.py` (holes of the largest part) in a venv with cadquery
(`~/.local/bin/uv venv ~/env_cad --python 3.12 && ~/.local/bin/uv pip install --python ~/env_cad/bin/python cadquery`).
Downloaded files are untrusted data: run readers with `python -I`, never open them from inside their folder.

| File in `~/vendor-cad/ufactory/` | Source URL | Vendor date | sha256 (first 12) |
|---|---|---|---|
| Camera-Stand-AD1100V1-20250717.STEP (also `docs/vendor/ufactory-camera-stand-AD1100V1-20250717.STEP`) | https://www.ufactory.cc/download/camera-stand-3d-file.zip | 2025-07-17 | 15e0268ac892 |
| UF850-Y60BI91X95KK.STEP (whole arm, 16 MB) | https://www.ufactory.cc/upfiles/download/202606/Y60BI91X95KK.STEP | 2026-06 | c3e0e7394b66 |
| 850-Mounting-Tool.STEP (260 x 190 x 10 mm base plate, not the tool flange) | https://www.ufactory.cc/upfiles/download/202609/E8C7I1VZZSKB.zip | 2024-02-18 | c5a9d5a503af |
| FT-Sensor-AI1500-20260413.STEP | https://www.ufactory.cc/upfiles/download/202606/91NFE95ZAV15.zip | 2026-04-13 | 496bdf9e315e |
| ft-sensor-manual-v2.7.0.pdf (17 pages, no dimensioned drawing) | https://www.ufactory.cc/upfiles/download/202606/F9P8MD5PMWGI.pdf | v2.7.0 | 151becef42dc |
| Gripper-G2-AG1200-20250710-with-fingers.STEP (21 MB) | https://www.ufactory.cc/upfiles/download/202606/U65XVZIBKT24.zip | 2025-07-10 | 24b69dc52369 |
| gripper-g2-manual-v2.7.1.pdf | https://www.ufactory.cc/upfiles/download/202611/7G03FG4AX9DZ.pdf | v2.7.1 | c6fc9ff082a4 |
| BIO-Gripper-G2-AB1100-20260512.STEP | https://www.ufactory.cc/upfiles/download/202606/29U1N8MT0K3N.zip | 2026-05-12 | 985139ca984c |
| bio-gripper-g2-manual-v2.8.0.pdf | https://www.ufactory.cc/upfiles/download/202612/EYWZRN0ARW0U.pdf | v2.8.0 | b74e262782e9 |
| Vacuum-Gripper-AS1200-20250930.STEP | https://www.ufactory.cc/upfiles/download/202606/FNG888ZSJPAK.zip | 2025-09-30 | 1a3aefda16f2 |
| vacuum-gripper-manual-v2.5.2.pdf | https://www.ufactory.cc/upfiles/download/202606/YGBA8GSZKNFI.pdf | v2.5.2 | 13c72a38ee32 |
| RealSense-D400-Series-Datasheet-Mar-2026.pdf (158 pages; D405 table 3-54, depth origin table 4-22) | https://www.realsenseai.com/wp-content/uploads/2026/03/RealSense-D400-Series-Datasheet-Mar-2026.pdf | 2026-03 | 96cb5706bd87 |

## First readings (2026-12-21, overall bounding boxes from the STEP files; details in issue #168 and results/area-3-tool-stack.md)
- Camera stand: 75 x 113 x 3 mm plate between flange and tool; two M3 holes 45 mm apart at 67.5 mm from the flange axis (the D435's pattern); four round ISO holes, so it does not slide; no pattern for the D405 (corrected 2026-12-22, results/area-3-plate-correction.md).
- F/T sensor (one fused solid, mounting flange included): 77.6 mm across, 63.6 mm overall along the axis including a 2 mm, 30.5 mm pilot boss at the robot end; robot mounting face to tool mounting face 61.6 mm (z 62.7 to 124.3 in the file; the tool face is a raised 61 mm disc with the 31.5 mm pilot hole). Confirm on the real sensor.
- Vacuum gripper AS1200: 75.0 x 131.5 x 91.6 mm envelope. Gripper G2 AG1200 with fingers: 130.9 x 181.3 x 75.0 mm. BIO Gripper G2 AB1100: 177.0 x 65.4 x 195.0 mm (fingers as modelled).
- D405: 42 x 42 x 23 mm, 58 g; left imager (depth origin, colour) 9 mm from the 1/4-20 centreline.
