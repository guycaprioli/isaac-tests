2026-12-18T22:18:10Z [1,561ms] [Error] [omni.ext._impl._internal] Failed to import python module omni.kit.asset_converter from /home/guy/env_isaacsim/lib/python3.12/site-packages/isaacsim/extscache/omni.kit.asset_converter-6.1.0+110.1.1.lx64.r.cp312.u7f4. Error: libxml2.so.2: cannot open shared object file: No such file or directory. Traceback:
Traceback (most recent call last):
OSError: libxml2.so.2: cannot open shared object file: No such file or directory
2026-12-18T22:18:10Z [1,561ms] [Error] [carb.scripting-python.plugin] Exception: Extension python module: 'omni.kit.asset_converter' in '/home/guy/env_isaacsim/lib/python3.12/site-packages/isaacsim/extscache/omni.kit.asset_converter-6.1.0+110.1.1.lx64.r.cp312.u7f4' failed to load.
2026-12-18T22:18:10Z [1,561ms] [Error] [omni.ext.plugin] [ext: omni.kit.asset_converter-6.1.0] Failed to startup python extension.
2026-12-18T22:18:12Z [3,801ms] [Error] [omni.ext._impl.custom_importer] Failed to import python module omni.kit.tool.asset_importer. Error: cannot import name 'OmniClientWrapper' from 'omni.kit.asset_converter' (unknown location). Traceback:
Traceback (most recent call last):
ImportError: cannot import name 'OmniClientWrapper' from 'omni.kit.asset_converter' (unknown location)
2026-12-18T22:18:12Z [3,801ms] [Error] [carb.scripting-python.plugin] Exception: Extension python module: 'omni.kit.tool.asset_importer' in '/home/guy/env_isaacsim/lib/python3.12/site-packages/isaacsim/extscache/omni.kit.tool.asset_importer-6.0.4+110.1.1' failed to load.
2026-12-18T22:18:12Z [3,801ms] [Error] [omni.ext.plugin] [ext: omni.kit.tool.asset_importer-6.0.4] Failed to startup python extension.
RESULT drop injection: rate 0.5
RESULT IK oracle: attached
RESULT speeds: transit 250 mm/s, approach 80 mm/s, joint transit 60 deg/s; approach one slow line, lift slow
RESULT layout: zones brand ['apple', 'samsung', 'google', 'motorola', 'other', 'unknown']; phones catalogue (20 models); threshold 0.950; perception detector: detector ../../../runs/phone-detector-v2/weights/best.pt conf 0.25 on cpu; depth noise D435 overhead, D405 wrist (overhead mask box, policy locate); wrist split on; station on, rule fused; classifier /home/guy/code/isaac-tests/runs/classify-v2 classes ['apple', 'samsung', 'google', 'motorola', 'other', 'screen'], temperature 0.53
RESULT seeds: layouts 1 x 6 phones, seeds 3 to 3; tag classify-v2-station-noise-seed3
RESULT first frame: 5 detections for 6 phones, 5 within 50 mm of a phone; centre 4.3 mm mean (max 9.4), top height 4.1 mm, yaw 20.7 deg; 9 of 11 boxes on noisy depth; detector 37 ms  [layout 0]
RESULT   drop injected: phone_05 at (-298, 551, 137) mm during joint-space carry to (-655, -176, 147); came to rest at (-345, 533, 6) mm
RESULT   dropped in transit after pad transit: ?, clean-up at the end  [layout 0]
RESULT pick 1: cam1:box5 (?) -> motorola: DROPPED in transit after pad transit, 10.3 s  [layout 0]
RESULT   drop injected: phone_03 at (57, -397, 277) mm during joint-space carry to (-286, -165, 349); came to rest at (27, -405, 5) mm
RESULT   dropped in transit after station transit: ?, clean-up at the end  [layout 0]
RESULT pick 2: cam1:box2 (?) -> unknown: DROPPED in transit after station transit, 11.0 s  [layout 0]
RESULT pick 3: cam1:box1 (?) -> google: OK, 12.4 s, , stack 1  [layout 0]
RESULT   drop injected: phone_04 at (689, 76, 138) mm during joint-space carry to (-480, -480, 147); came to rest at (694, 62, 5) mm
RESULT   dropped in transit after pad transit: ?, clean-up at the end  [layout 0]
RESULT pick 4: cam1:box0 (?) -> other: DROPPED in transit after pad transit, 10.5 s  [layout 0]
RESULT   drop injected: phone_01 at (-395, -104, 332) mm during joint-space carry to (-479, 479, 147); came to rest at (-474, -78, 4) mm
RESULT   dropped in transit after pad transit: ?, clean-up at the end  [layout 0]
RESULT pick 5: cam1:box0 (?) -> samsung: DROPPED in transit after pad transit, 12.2 s  [layout 0]
RESULT pick 6: cam1:box0 (?) -> other: OK, 16.8 s, , stack 1  [layout 0]
RESULT   drop injected: phone_00 at (-361, -15, 318) mm during joint-space carry to (-286, -164, 349); came to rest at (-420, 9, 10) mm
RESULT   dropped in transit after station transit: ?, clean-up at the end  [layout 0]
RESULT pick 7: cam1:box3 (?) -> unknown: DROPPED in transit after station transit, 11.2 s  [layout 0]
RESULT clean-up: starting, 5 dropped phone(s), 2 set-downs recorded  [layout 0]
RESULT   clean-up: pose 1 (-546, -546, 350): 2 detection(s)  [layout 0]
RESULT   clean-up: pose 2 (-546, -182, 350): 6 detection(s)  [layout 0]
RESULT   clean-up: pose 3 (-546, 182, 350): 5 detection(s)  [layout 0]
RESULT   clean-up: wrist frame at (-546, 546) failed (attempt to get argmin of an empty sequence)  [layout 0]
RESULT   clean-up: pose 5 (-189, 546, 350): 0 detection(s)  [layout 0]
RESULT   clean-up: pose 6 (-189, 182, 350): 4 detection(s)  [layout 0]
RESULT   clean-up: pose 7 (-189, -182, 350): 3 detection(s)  [layout 0]
RESULT   clean-up: pose 8 (-189, -546, 350): 1 detection(s)  [layout 0]
RESULT   clean-up: pose 9 (169, -546, 350): 1 detection(s)  [layout 0]
RESULT   clean-up: pose 10 (169, -182, 350): 1 detection(s)  [layout 0]
RESULT   clean-up: pose 11 (169, 182, 350): 0 detection(s)  [layout 0]
RESULT   clean-up: pose 12 (169, 546, 350): 0 detection(s)  [layout 0]
RESULT   clean-up: pose 13 (526, 546, 350): 0 detection(s)  [layout 0]
RESULT   clean-up: pose 14 (526, -182, 350): 0 detection(s)  [layout 0]
RESULT   clean-up: pose 15 (526, -546, 350): 0 detection(s)  [layout 0]
RESULT clean-up: 23 wrist detections in 14 frames, 10 overhead, 17 after merging (11 seen by the wrist, 6 by the overhead only), 3 are placements, 14 strays  [layout 0]
RESULT   stray: wrist:box0 at (0.027, -0.405) top 10 mm, seen by wrist, brand screen  [layout 0]
RESULT   stray: wrist:box0 at (-0.477, -0.057) top 8 mm, seen by wrist, brand None  [layout 0]
RESULT   stray: wrist:box1 at (-0.420, 0.010) top 16 mm, seen by wrist, brand other  [layout 0]
RESULT   stray: wrist:box2 at (-0.047, -0.050) top 10 mm, seen by wrist, brand None  [layout 0]
RESULT   stray: wrist:box3 at (0.023, 0.062) top 10 mm, seen by wrist, brand None  [layout 0]
RESULT   stray: wrist:box3 at (-0.287, -0.065) top 49 mm, seen by wrist, brand None  [layout 0]
RESULT   stray: wrist:box10 at (-0.044, 0.054) top 10 mm, seen by wrist, brand None  [layout 0]
RESULT   stray: wrist:box13 at (-0.665, 0.102) top 8 mm, seen by wrist, brand None  [layout 0]
RESULT   stray: cam1:box4 at (-0.345, 0.532) top 6 mm, seen by overhead, brand motorola  [layout 0]
RESULT   stray: cam1:box5 at (-0.175, 0.656) top -1 mm, seen by overhead, brand screen  [layout 0]
RESULT   stray: cam1:box6 at (-0.667, -0.117) top 0 mm, seen by overhead, brand None  [layout 0]
RESULT   stray: cam1:box7 at (-0.490, 0.479) top -2 mm, seen by overhead, brand screen  [layout 0]
RESULT   stray: cam1:box8 at (-0.089, -0.120) top -4 mm, seen by overhead, brand None  [layout 0]
RESULT   stray: cam1:box9 at (-0.371, -0.159) top 10 mm, seen by overhead, brand None  [layout 0]
RESULT clean-up: re-picking ? / None at (-0.667, -0.117)  [layout 0]
RESULT clean-up try 8: cam1:box6 (None -> unknown) at (-0.667, -0.117) top 0.4 mm (max 28.5), yaw 179, tilt 0 deg, face ?, 14 candidates  [layout 0]
RESULT pick 8: cam1:box6 (None) -> unknown: SKIPPED at the hover, 5.8 s, no detection at the hover (2 looks)  [layout 0]
RESULT clean-up: re-picking ? / None at (-0.665, 0.102)  [layout 0]
RESULT clean-up try 9: wrist:box13 (None -> unknown) at (-0.665, 0.102) top 7.9 mm (max 10.1), yaw 168, tilt 4 deg, face ?, 14 candidates  [layout 0]
RESULT   drop injected: phone_02 at (-448, -113, 317) mm during joint-space carry to (-287, -165, 350); came to rest at (-473, -89, 12) mm
RESULT   dropped in transit after station transit: ?, clean-up at the end  [layout 0]
RESULT pick 9: wrist:box13 (?) -> unknown: DROPPED in transit after station transit, 9.7 s  [layout 0]
RESULT clean-up: re-picking ? / screen at (-0.490, 0.479)  [layout 0]
RESULT clean-up try 10: cam1:box7 (None -> unknown) at (-0.490, 0.479) top -1.9 mm (max 27.9), yaw 89, tilt 0 deg, face ?, 14 candidates  [layout 0]
RESULT pick 10: cam1:box7 (None) -> unknown: SKIPPED at the hover, 4.5 s, no detection at the hover (2 looks)  [layout 0]
RESULT clean-up: re-picking ? / None at (-0.477, -0.057)  [layout 0]
RESULT clean-up try 11: wrist:box0 (None -> unknown) at (-0.477, -0.057) top 8.0 mm (max 10.2), yaw 105, tilt 0 deg, face ?, 14 candidates  [layout 0]
RESULT   drop injected: phone_02 at (-467, -149, 12) mm during joint-space carry to (-286, -165, 349); came to rest at (-467, -149, 12) mm
RESULT   dropped in transit after station transit: ?, clean-up at the end  [layout 0]
RESULT pick 11: wrist:box0 (?) -> unknown: DROPPED in transit after station transit, 8.6 s  [layout 0]
RESULT clean-up: re-picking ? / other at (-0.420, 0.010)  [layout 0]
RESULT clean-up try 12: wrist:box1 (None -> other) at (-0.420, 0.010) top 15.6 mm (max 21.3), yaw 153, tilt 8 deg, face ?, 14 candidates  [layout 0]
RESULT   dropped in transit after pad transit: ?, clean-up at the end  [layout 0]
RESULT pick 12: wrist:box1 (?) -> other: DROPPED in transit after pad transit, 6.7 s  [layout 0]
RESULT clean-up: re-picking ? / None at (-0.371, -0.159)  [layout 0]
RESULT clean-up try 13: cam1:box9 (None -> unknown) at (-0.371, -0.159) top 9.6 mm (max 75.6), yaw 171, tilt 0 deg, face ?, 14 candidates  [layout 0]
RESULT pick 13: cam1:box9 (None) -> unknown: SKIPPED at the hover, 4.3 s, no detection at the hover (2 looks)  [layout 0]
RESULT clean-up: re-picking ? / motorola at (-0.345, 0.532)  [layout 0]
RESULT clean-up try 14: cam1:box4 (None -> unknown) at (-0.345, 0.532) top 5.9 mm (max 37.7), yaw 83, tilt 0 deg, face ?, 14 candidates  [layout 0]
RESULT pick 14: cam1:box4 (?) -> motorola: OK, 11.3 s, , stack 1  [layout 0]
RESULT clean-up: re-picking ? / None at (-0.287, -0.065)  [layout 0]
RESULT clean-up try 15: wrist:box3 (None -> unknown) at (-0.287, -0.065) top 49.3 mm (max 86.8), yaw 0, tilt 90 deg, face ?, 14 candidates  [layout 0]
RESULT pick 15: wrist:box3 (?) -> unknown: FAILED, 5.5 s, cup closed on /World/station/wall_n; moves (code, mm, deg) [(0, None, None), (0, 0.4463182832453895, 0.0), (0, 0.44759656848099977, 0.0), (0, 0.41030392638206714, 0.0)], stack 0  [layout 0]
RESULT clean-up: re-picking ? / screen at (-0.175, 0.656)  [layout 0]
RESULT clean-up try 16: cam1:box5 (None -> unknown) at (-0.175, 0.656) top -1.0 mm (max 28.3), yaw 0, tilt 0 deg, face ?, 14 candidates  [layout 0]
RESULT pick 16: cam1:box5 (None) -> unknown: SKIPPED at the hover, 3.7 s, no detection at the hover (2 looks)  [layout 0]
RESULT clean-up: re-picking ? / None at (-0.089, -0.120)  [layout 0]
RESULT clean-up try 17: cam1:box8 (None -> unknown) at (-0.089, -0.120) top -3.9 mm (max 25.8), yaw 91, tilt 0 deg, face ?, 14 candidates  [layout 0]
RESULT pick 17: cam1:box8 (None) -> unknown: SKIPPED at the hover, 2.7 s, no detection at the hover (2 looks)  [layout 0]
RESULT clean-up: re-picking ? / screen at (0.027, -0.405)  [layout 0]
RESULT clean-up try 18: wrist:box0 (None -> unknown) at (0.027, -0.405) top 9.6 mm (max 11.9), yaw 70, tilt 0 deg, face ?, 14 candidates  [layout 0]
RESULT pick 18: wrist:box0 (?) -> motorola: OK, 10.9 s, station detour 1.6 s, , stack 2  [layout 0]
RESULT clean-up: 15 poses planned, 15 flown (0 refused), 14 frames, 23 wrist and 10 overhead detections, 14 strays, 2 re-sorted; scan 31 s, clean-up 106 s  [layout 0]
RESULT operator: 12 phone(s) to collect by hand: (-667, -117) mm not picked up: no detection at the hover (2 looks); (-662, 171) mm not picked up: dropped in transit; (-490, 479) mm not picked up: no detection at the hover (2 looks); (-473, -87) mm not picked up: dropped in transit; (-420, 10) mm not picked up: dropped in transit; (-371, -159) mm not picked up: no detection at the hover (2 looks); (-276, -65) mm not picked up: cup closed on /World/station/wall_n; moves (code, mm, deg) [(0, None, None), (0, 0.4463182832453895, 0.0), (0, 0.44759656848099977, 0.0), (0, 0.41030392638206714, 0.0)]; (-175, 656) mm not picked up: no detection at the hover (2 looks); (-89, -120) mm not picked up: no detection at the hover (2 looks); (-47, -50) mm out of reach (69 mm from the base); (-44, 54) mm out of reach (70 mm from the base); (23, 62) mm out of reach (66 mm from the base)  [layout 0]
RESULT phases layout 0: descend 1.80 s (13); lift 1.82 s (12); setdown 1.75 s (4); transit pad 2.82 s (8); transit pile 2.24 s (18)
RESULT seals layout 0: grips 14: sealed 14, timed out 0, overhang 0, on other 2; releases 14, empty 8
RESULT record: layout 0 pick 1: moto_g motorola face down; views - -> ? ?; detour no; pad motorola: right; FAILED other 10.3 s
RESULT record: layout 0 pick 2: moto_g_power motorola face up; views - -> ? ?; detour no; pad unknown: unknown; FAILED other 11.0 s
RESULT record: layout 0 pick 3: pixel google face down; views cam1+wrist -> google 1.00; detour no; pad google: right; OK 12.4 s
RESULT record: layout 0 pick 4: lg_g4 other face down; views - -> ? ?; detour no; pad other: right; FAILED other 10.5 s
RESULT record: layout 0 pick 5: galaxy_s8 samsung face up; views - -> ? ?; detour no; pad samsung: right; FAILED other 12.2 s
RESULT record: layout 0 pick 6: lg_g4 other face down; views cam1+wrist -> other 1.00; detour no; pad other: right; OK 16.8 s
RESULT record: layout 0 pick 7: lumia_920 other face up; views - -> ? ?; detour no; pad unknown: unknown; FAILED other 11.2 s
RESULT record: layout 0 pick 8: ? ? face ?; views - -> ? ?; detour no; pad unknown: skipped; FAILED skipped: not seen 5.8 s
RESULT record: layout 0 pick 9: pixel google face down; views - -> ? ?; detour no; pad unknown: unknown; FAILED other 9.7 s
RESULT record: layout 0 pick 10: ? ? face ?; views cam1 -> screen 0.21; detour no; pad unknown: skipped; FAILED skipped: not seen 4.5 s
RESULT record: layout 0 pick 11: pixel google face down; views - -> ? ?; detour no; pad unknown: unknown; FAILED other 8.6 s
RESULT record: layout 0 pick 12: lumia_920 other face up; views - -> ? ?; detour no; pad other: right; FAILED other 6.7 s
RESULT record: layout 0 pick 13: ? ? face ?; views - -> ? ?; detour no; pad unknown: skipped; FAILED skipped: not seen 4.3 s
RESULT record: layout 0 pick 14: moto_g motorola face down; views cam1+wrist -> motorola 1.00; detour no; pad motorola: right; OK 11.3 s
RESULT record: layout 0 pick 15: ? ? face ?; views - -> ? ?; detour no; pad unknown: unknown; FAILED wrong object 5.5 s
RESULT record: layout 0 pick 16: ? ? face ?; views cam1 -> screen 0.23; detour no; pad unknown: skipped; FAILED skipped: not seen 3.7 s
RESULT record: layout 0 pick 17: ? ? face ?; views - -> ? ?; detour no; pad unknown: skipped; FAILED skipped: not seen 2.7 s
RESULT record: layout 0 pick 18: moto_g_power motorola face up; views wrist+wrist+station -> motorola 1.00; detour yes 1.6 s; pad motorola: right; OK 10.9 s
RESULT drops layout 0: injected 7, detected 8, strays found 14, re-sorted 2, operator items 12, clean-up {'poses': 15, 'flown': 15, 'refused': 0, 'frames': 14, 'wrist_detections': 23, 'overhead_detections': 10, 'merged': 17, 'strays': 14, 'sorted': 2, 'operator': 12, 'scan_s': 30.71666666666492, 'total_s': 105.88333333338593}
RESULT layout 0: 4 of 13 picks succeeded; mean cycle 12.9 s (min 10.9, max 16.8), 280 phones/hour; station detours 1, mean 1.6 s; 5 skipped at the hover (21.1 s); dropped 8; 0 left in the pile; 193 s simulated; pads: 3 placed, 0 unknown [], 0 wrong []
RESULT overall: 1 layouts x 6 phones: 4 of 13 picks succeeded; mean cycle 12.9 s (min 10.9, max 16.8), 280 phones/hour; station detours 1, mean 1.6 s; 5 skipped at the hover (21.1 s); dropped 8; 3.7 min wall
RESULT cycle: with detour 10.9 s (1 picks), without 13.5 s (3 picks)
RESULT perception: 29 overhead frames, 44 detector calls at 28 ms, 256 boxes on noisy depth, 192 detections dropped outside the pile; wrist captures 64, split looks 25 (3 applied, 36 ms each); events {'wrist_looks': 25, 'not_seen': 10, 'moved': 3, 'wrist_covered': 0, 'wrong_phone': 0, 'identify_far': 0, 'hang_unseen': 0, 'wrist_split': 3, 'seam_straddle': 0, 'scan_frames': 14}
RESULT picks: 4 of 13 succeeded, 5 skipped at the hover; 12 picks matched to a phone
RESULT pads: chosen {'google': 1, 'motorola': 2, 'other': 1}; by truth 3 placed on a pad, 0 on unknown [], 0 on a wrong pad []
RESULT brand samsung: 1 picks (1 face up); unknown 0 (0%), wrong pad 0 (0%), detours 0
RESULT brand google: 3 picks (0 face up); unknown 2 (67%), wrong pad 0 (0%), detours 0
RESULT brand motorola: 4 picks (2 face up); unknown 1 (25%), wrong pad 0 (0%), detours 1
RESULT brand other: 4 picks (2 face up); unknown 1 (25%), wrong pad 0 (0%), detours 0
RESULT detours face up: 1 of 5 picks (20%), unknown 2, wrong 0
RESULT detours face down: 0 of 7 picks (0%), unknown 2, wrong 0
RESULT detours: 1 of 13 picks, mean 1.6 s (1.6 to 1.6)
RESULT cycle: all 12.9 s over 4 good picks; with detour 10.9 s (1), without 13.5 s (3)
RESULT failures: 9 of 13 picks: 0 set-down (after the grip, Area 4), 9 other [('other', 'moto_g', 'motorola'), ('other', 'moto_g_power', 'unknown'), ('other', 'lg_g4', 'other'), ('other', 'galaxy_s8', 'samsung'), ('other', 'lumia_920', 'unknown'), ('other', 'pixel', 'unknown'), ('other', 'pixel', 'unknown'), ('other', 'lumia_920', 'other'), ('wrong object', None, 'unknown')]
RESULT failure: layout 0 pick 1: moto_g (motorola, face down) -> motorola: other; dropped in transit
RESULT failure: layout 0 pick 2: moto_g_power (motorola, face up) -> unknown: other; dropped in transit
RESULT failure: layout 0 pick 4: lg_g4 (other, face down) -> other: other; dropped in transit
RESULT failure: layout 0 pick 5: galaxy_s8 (samsung, face up) -> samsung: other; dropped in transit
RESULT failure: layout 0 pick 7: lumia_920 (other, face up) -> unknown: other; dropped in transit
RESULT failure: layout 0 pick 9: pixel (google, face down) -> unknown: other; dropped in transit
RESULT failure: layout 0 pick 11: pixel (google, face down) -> unknown: other; dropped in transit
RESULT failure: layout 0 pick 12: lumia_920 (other, face up) -> other: other; dropped in transit
RESULT failure: layout 0 pick 15: None (None, face None) -> unknown: wrong object; cup closed on /World/station/wall_n; moves (code, mm, deg) [(0, None, None), (0, 0.4463182832453895, 0.0), (0, 0.44759656848099977, 0.0), (0, 0.4103039263820671
RESULT views per pick: {'': 9, 'cam1+wrist': 3, 'wrist+wrist+station': 1}
RESULT failure: cam1:box5 (? -> motorola): dropped in transit
RESULT failure: cam1:box2 (? -> unknown): dropped in transit
RESULT failure: cam1:box0 (? -> other): dropped in transit
RESULT failure: cam1:box0 (? -> samsung): dropped in transit
RESULT failure: cam1:box3 (? -> unknown): dropped in transit
RESULT failure: cam1:box6 (? -> unknown): skipped: no detection at the hover (2 looks)
RESULT failure: wrist:box13 (? -> unknown): dropped in transit
RESULT failure: cam1:box7 (? -> unknown): skipped: no detection at the hover (2 looks)
RESULT failure: wrist:box0 (? -> unknown): dropped in transit
RESULT failure: wrist:box1 (? -> other): dropped in transit
RESULT failure: cam1:box9 (? -> unknown): skipped: no detection at the hover (2 looks)
RESULT failure: wrist:box3 (? -> unknown): cup closed on /World/station/wall_n; moves (code, mm, deg) [(0, None, None), (0, 0.4463182832453895, 0.0), (0, 0.44759656848099977, 0.0), (0, 0.41030392638206714, 0.0)]
RESULT failure: cam1:box5 (? -> unknown): skipped: no detection at the hover (2 looks)
RESULT failure: cam1:box8 (? -> unknown): skipped: no detection at the hover (2 looks)
RESULT done.
2026-12-18T22:18:15Z [6,402ms] [Warning] [cell.arm_sim] tune_drives skipped (AttributeError: 'SimArm' object has no attribute 'arm'); joint drives stay at the asset's defaults
