# Overhead depth camera options at 1.2 to 1.64 m (trade FOV for depth detail)

Footprint = width x height in metres, computed 2 h tan(FOV/2) from the stated FOV; for fixed-focus industrial units, scaled linearly from the maker's stated FOV at a stated distance. "ns" = not stated. Prices: "ns" means no list price found; class in brackets is my estimate, not a source.

| Model | Tech | Depth FOV H x V | Baseline | Working range | Stated depth accuracy (distance) | Depth px | Footprint 1.64 m | Footprint 1.2 m | Price | SDK / ROS 2 | Dark glossy note |
|---|---|---|---|---|---|---|---|---|---|---|---|
| RealSense D435 (baseline) | active stereo, IR dot projector | 87 x 58 | 50 mm | ideal to ~3 m | RMS <= 2% of Z and abs +-2% at <= 2 m | 1280x720 | 3.11 x 1.82 | 2.28 x 1.33 | ns (class $200 to $500 est.) | librealsense, ROS 2, Python | projector helps, but glass/metal gloss gives holes and speckle |
| RealSense D415 | active stereo, rolling shutter | 65 x 40 | 55 mm | to ~3 m | same spec, <= 2% RMS at <= 2 m | 1280x720 | 2.09 x 1.19 | 1.53 x 0.87 | ~$290 to $455 retail listing (Staples/Klarna) | same | projector helps; narrower FOV gives about 1.3x finer lateral and depth sampling |
| RealSense D455 / D456 | active stereo, global shutter | 87 x 58 | 95 mm | 0.6 to 6 m | RMS <= 2% at <= 4 m (so about 2x better than D435 at the same Z) | 1280x720 | 3.11 x 1.82 | 2.28 x 1.33 | ns (D455 about AUD 874 ex GST at RS Online; class $500 to $2k) | same | projector helps; the wide FOV wastes pixels |
| RealSense D405 | passive stereo, no projector | 84 x 58 | 18 mm | short range, spec at <= 0.5 m | RMS <= 1% at <= 0.5 m | 1280x720 | 2.95 x 1.82 | 2.16 x 1.33 | ns | same | built for 7 to 50 cm; at 1.2 m the 18 mm baseline is useless. Wrist camera only |
| Orbbec Gemini 335 / 336 | active stereo | 90 x 65 | 50 mm | 0.10 to 20 m, ideal 0.26 to 3 m | spatial precision <= 1.5% at 2 m | 1280x800 | 3.28 x 2.09 | 2.40 x 1.53 | ns (class under $500 to $2k) | Orbbec SDK, ROS 2 wrapper exists (not on the page I read), Python | projector plus HDR-style exposure; 336 is IR-stable. Same noise class as D435 |
| Orbbec Gemini 2 L | active stereo | 90 x 65 | 100 mm | 0.2 to 10 m | <= 2% at 4 m (datasheet also says <= 2% at 2 m) | 1280x800 | 3.28 x 2.09 | 2.40 x 1.53 | ns (class $500 to $2k) | Orbbec SDK, Python, ROS | projector helps; the 100 mm baseline halves the error at 1.2 m vs D435 |
| Orbbec Femto Bolt / Mega | ToF (Azure Kinect type) | WFOV 120 x 120; NFOV 75 x 65 | n/a | 0.25 to 5.46 m | not listed | 1024x1024 WFOV; 640x576 NFOV | NFOV 2.52 x 2.09 | NFOV 1.84 x 1.53 | ns (class $500 to $2k) | Orbbec SDK, Python, ROS 2 | ToF multipath on gloss; dark glass gives low return and flying pixels |
| Luxonis OAK-D Pro | active stereo (dot projector) | ns (sensor 82 HFOV class) | 75 mm | ns | not found | 1280x800 sensors | ns | ns | $429 (Luxonis shop) | DepthAI Python, ROS 2 | projector helps |
| Luxonis OAK-D LR | passive stereo, 3 cameras | sensor 82 x 56 (stereo overlap ns) | 50 mm and 150 mm pairs | to ~30 m | theory table: <2% error to 5.5 m at 82 HFOV (15 cm pair) | 1280x800 sensors | about 2.85 x 1.74 | about 2.09 x 1.28 | $779 (Luxonis shop) | DepthAI Python, ROS 2 | no projector: poor on texture-less dark glass |
| Stereolabs ZED 2i (4 mm lens) | passive stereo (neural depth) | 72 x 44 | 120 mm | 1.5 to 35 m (4 mm lens) | < 1% to 3 m, < 2% to 10 m (4 mm lens sheet) | up to 2208x1242 | 2.38 x 1.33 | 1.74 x 0.97 (but min range 1.5 m) | US$499 (Stereolabs store) | ZED SDK (needs NVIDIA GPU), ROS 2, Python | passive: needs texture; neural mode fills dark areas but invents surface |
| Stereolabs ZED X (2.2 mm / 4 mm) | passive stereo, GMSL | not found | 120 mm (Mini 50 mm) | 0.3 to 20 m (2.2 mm); 1.0 to 35 m (4 mm) | not found | not found | not found | not found | from $599 (Stereolabs store, one region) | ZED SDK, ROS 2 | as ZED 2i |
| Basler blaze-101 | ToF 940 nm | 67 x 51 | n/a | 0.3 to 10 m | +-5 mm typical (0.5 to 5.5 m) | 640x480 | 2.17 x 1.56 | 1.59 x 1.14 | ns (class $2k to $10k) | pylon/Basler SDK, ROS 2, Python | ToF gloss multipath. +-5 mm is worse than needed |
| Basler blaze-112 | ToF 850 nm | 108 x 77 | n/a | not found | "near millimetre", no number | 640x480 | 4.51 x 2.61 | 3.30 x 1.91 | ns | same | same |
| Zivid 2+ MR60 | structured light (blue) | 570 x 460 mm at 0.6 m | n/a | recommended 0.3 to 1.1 m | point precision 80 um (at focus 0.6 m) | 2.3 MP | out of range | out of range | ns (class over $10k) | Zivid SDK C++/Python, ROS 2 | HDR multi-exposure, built for gloss and dark parts |
| Zivid 2+ MR130 | structured light | 790 x 650 mm at 1.3 m | n/a | recommended 0.8 to 2.7 m, optimal 1.0 to 1.6 | point precision 210 um (at focus 1.3 m) | 2.3 MP, 0.32 mm/px at 1.3 m | 1.00 x 0.82 | 0.73 x 0.60 | EUR 12,500 (Stemmer, M130; over $10k) | same | same |
| Zivid 2+ LR110 | structured light | 1090 x 850 mm at 1.1 m | n/a | recommended 0.7 to 1.7 m, optimal 0.8 to 1.4 | point precision 260 um (at focus 1.1 m) | 2.3 MP, 0.44 mm/px at 1.1 m | 1.63 x 1.27 | 1.19 x 0.93 | ns (over $10k) | same | same |
| Photoneo PhoXi 3D Scanner L | structured light (laser, parallel) | 1082 x 772 mm at 1.239 m | n/a | scanning range 0.87 to 2.15 m | z noise 0.19 mm (1 sigma), calibration accuracy 0.20 mm (at sweet spot) | up to 3.2 M points, 0.52 mm pitch | 1.43 x 1.02 (scaled) | 1.05 x 0.75 (scaled) | ns; PhoXi M Gen3 $34,500 reseller list (over $10k) | PhoXi Control, Python, ROS 2 | scans static scenes only; good on gloss |
| Photoneo MotionCam-3D L | structured light, one-shot (moving scenes) | 1027 x 836 mm at 1.252 m | n/a | 0.78 to 3.03 m | 2020 datasheet: accuracy 0.90 mm, noise 0.10 mm (static); 2023 sheet noise values not read | 1680x1200 | 1.40 x 1.14 (scaled) | 0.98 x 0.80 (scaled) | ns (over $10k) | PhoXi Control, Python, ROS 2 | as PhoXi |
| Mech-Eye PRO M | structured light (blue laser) | 800 x 450 mm at 1.0 m to 1500 x 890 mm at 2.0 m | n/a | 1.0 to 2.0 m | Z repeatability 0.2 mm (at 2 m) | 1920x1200 | 1.25 x 0.73 | 0.94 x 0.54 | ns (class $2k to $10k est.) | Mech-Eye SDK, Python, ROS 2 | made for gloss/dark industrial parts |
| Mech-Eye LSR S | laser structured light | 480 x 360 mm at 0.5 m to 1500 x 1200 mm at 1.5 m | n/a | 0.5 to 1.5 m | Z repeatability 0.2 mm (at 1.5 m) | 2048x1536 | out of range | 1.19 x 0.95 | ns | same | same |
| Mech-Eye LSR L | laser structured light | 1200 x 1000 mm at 1.2 m to 3000 x 2400 mm at 3.0 m | n/a | 1.2 to 3.0 m | Z repeatability 0.5 mm (at 3 m) | 2048x1536 | 1.64 x 1.34 | 1.20 x 1.00 | ns | same | same |
| Mech-Eye DEEP | laser structured light | 1200 x 1000 mm at 1.2 m to 3500 x 2800 mm at 3.5 m | n/a | 1.2 to 3.5 m | Z repeatability 1.0 mm (at 3 m) | 2048x1536 | 1.64 x 1.34 | 1.20 x 1.00 | ns | same | same |
| Mech-Eye NANO | structured light | 220 x 150 mm at 0.3 m | n/a | 0.3 to 0.6 m | 0.1 mm (at 0.5 m) | 1280x1024 | out of range | out of range | ns | same | wrist-mount candidate only |
| IDS Ensenso N36 / N46 | active stereo with projected pattern | lens dependent, FOV not found | ns | up to 3 m (N35/N45 sheet) | not found | 2.3 MP (N36/N46); 1.3 MP (N35/N45) | not found | not found | not found (X series from EUR 9,990) | IDS Ensenso SDK, ROS 2, Python | pattern helps; check sheet |
| Azure Kinect successor | none found; Femto Bolt is the Orbbec-built successor, see above | | | | | | | | | | |

Correction 2026-12-20: the RealSense D455 list price is $419 (D456 $469) on the maker's compare page
(https://www.realsenseai.com/compare-all-cameras/), not the "$500 to $2k" class guessed above; the Orbbec Gemini 335L
(95 mm baseline, global-shutter colour) lists at $359. Neither 95 mm camera has been run in the view-fusion sim; the
quad decision (results/area-3-view-fusion-v2.md) rests on D435 optics only. Owner, 2026-12-20: the overhead camera choice
is to be made on merit, not on what is in inventory.

## Findings that change the question

1. The cell's quoted D435 footprint (2.27 x 1.28 m at 1.64 m) matches the D435 colour FOV (69 x 42), not its depth FOV. The datasheet depth FOV is 87 x 58, which gives 3.11 x 1.82 m at 1.64 m. If the sim uses 69 x 42 for depth, it understates the real camera's coverage and overstates its pixel density. Worth checking before comparing. Source: RealSense D400 datasheet Mar 2026 (below).
2. D435 spec noise is "RMS <= 2% of distance at <= 2 m", about 24 mm at 1.2 m and 33 mm at 1.64 m. The cell measured about 11 mm at 1.64 m, better than spec. Error grows with the square of distance, so the cell's 11 mm scales to about 5.9 mm at 1.2 m. Ratios below use both.
3. Cheap stereo (D415, Gemini 335/336, D455, Gemini 2 L, OAK-D, ZED) cannot get near the 7 to 10 mm phone step at 1.2 m. Their best case is a few mm of noise (D455 at about 2 times better than D435, from the 95 mm baseline) and any one of them also gives holes on dark glass. Only structured-light industrial units reach sub-mm.
4. Almost no industrial unit covers 1.1 m in both axes at 1.2 m: the sensor frame is 4:3 and the height is the limit.

## Which three for a camera at 1.2 m over a 0.5 m pile that spills to ~1.1 m

Coverage test: both footprint dimensions at least 1.1 m.

| Rank | Camera and mount height | Footprint | Stated error | Times smaller than D435 at same Z |
|---|---|---|---|---|
| 1 | Zivid 2+ LR110 at about 1.45 m (footprint scales to 1.44 x 1.12 m; at 1.2 m only 1.19 x 0.93 m, which covers the 0.5 m core but not the full spill) | 1.44 x 1.12 at 1.45 m | point precision 260 um (at focus 1.1 m; grows with distance, not stated) | about 23x vs the cell's scaled 5.9 mm; about 90x vs the spec 24 mm |
| 2 | Mech-Eye LSR L at 1.4 m (its minimum is 1.2 m, where it is 1.20 x 1.00) | 1.40 x 1.16 at 1.4 m | Z repeatability 0.5 mm (stated at 3 m; at 1.4 m expected smaller, not stated) | at least 12x vs 5.9 mm; at least 48x vs 24 mm |
| 3 | Zivid 2+ MR130 at 1.2 m (core only) or Photoneo PhoXi L (core and a wider ring) | MR130 0.73 x 0.60 m; PhoXi L 1.05 x 0.75 m | MR130 210 um; PhoXi L z noise 0.19 mm | MR130 about 28x vs 5.9 mm (about 115x vs spec); PhoXi L about 31x vs 5.9 mm. Cover the core only; spilled phones at the edge would be missed, so a second pass or the arm's wrist camera would have to handle them |

Honest caveats: (a) the "x smaller" figures compare stated repeatability or point precision (best case, ceramic plate or flat target, at the maker's focus distance) with the D435's spec or measured RMS noise, so real gain on a heap of dark phones will be smaller, probably 5 to 20x; (b) none of the industrial cameras was found with a USD list price, so cost class is an estimate. Zivid is the only one with a reseller price (EUR 12,500, M130) and Photoneo the only other (PhoXi M Gen3, $34,500).

Cheapest sensible path for testing grippers: keep the D435 for coarse pile detection, fit a D405 or an industrial small-FOV unit (Mech-Eye PRO S / Zivid MR60 class, 0.5 to 1.1 m) on the wrist for fine depth of the chosen phone. That sidesteps the overhead FOV trade entirely.

## Sources

- RealSense D400 datasheet (baseline, FOV, depth quality table 4-15): https://www.realsenseai.com/wp-content/uploads/2026/03/RealSense-D400-Series-Datasheet-Mar-2026.pdf
- D415 price listings: https://www.staples.com/intel-realsense-d415-2mp-depth-camera-82635asrcdvkhv/product_IM12GW461 and https://www.klarna.com/us/shopping/pl/cl49/4819453/Webcams/Intel-Realsense-Depth-Camera-D415/ (unverified retail)
- D455 AUD price: https://au.rs-online.com/web/b/realsense
- Orbbec comparison table: https://www.orbbec.com/compare-products-spec/ ; Gemini 335: https://www.orbbec.com/products/stereo-vision-camera/gemini-335/ ; Gemini 2 L datasheet: https://www.orbbec.com/wp-content/uploads/2023/07/ORBBEC_Datasheet_Gemini-2L.pdf
- Luxonis OAK-D LR docs: https://docs.luxonis.com/hardware/products/OAK-D%20LR.md ; shop prices via https://shop.luxonis.com/products/oak-d-lr and https://shop.luxonis.com/products/oak-d-pro ; OAK-D Pro spec sheet https://cdn.shopify.com/s/files/1/0630/8950/8583/files/OAK-D-PRO_Spec_Sheet.pdf
- Stereolabs: https://www.stereolabs.com/en-sg/store/products/zed-2i ; https://www.stereolabs.com/en-in/products/zed-x ; ZED 2i datasheet https://robu.in/wp-content/uploads/2024/06/ZED_2i_Datasheet.pdf
- Basler: https://docs.baslerweb.com/blaze-112 ; https://www.baslerweb.com/en-in/shop/blaze-101/ ; https://zh.docs.baslerweb.com/blaze-101
- Zivid compare page: https://www.zivid.com/compare-and-select-3d ; Stemmer M130 (EUR 12,500): https://www.stemmer-imaging.com/en/zivid-2plus-m130
- Photoneo: https://www.photoneo.com/products/phoxi-scan-l ; MotionCam-3D L datasheet https://photoneo.com/files/dw/dw/devices/datasheet/MotionCam-3D-L-Datasheet-12-2023.pdf ; PhoXi M price https://www.roboticscenter.ai/pt/store/product/photoneo-phoxi-m-gen3
- Mech-Mind: https://www.mech-mind.com/products/mech-eye-industrial-3d-camera.html
- IDS Ensenso: https://en.ids-imaging.com/ensenso-3d-camera-n-series.html ; https://en.ids-imaging.com/news-article/price-adjustment-ensenso-x-camera-system.html

## Not found
Intel and Orbbec USD list prices; Zivid/Mech-Mind/IDS/Basler prices; OAK-D Pro depth FOV and accuracy; ZED X FOV; Femto accuracy; Ensenso FOV and accuracy; Mech-Eye and Zivid claims for HDR on dark glass beyond marketing (not verified against a source); PhoXi M/MotionCam current noise values.
