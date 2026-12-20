# Failure-mode review of the phone-sorting cell (FMEA-style), 2026-12-20

Written on `fix/wrist-cam-tilt` at bc7c6ce, before the bench day (week of 2026-12-22). Branch `fmea-review`.

Why this exists. The owner asked why the key challenge points of this well-known application class (suction
pick-and-place of flat objects from a pile, a cobot cell with people nearby) were being discovered one at a time in
simulation trials instead of being mapped in advance. The honest answer is that nobody ran such a review: PLAN.md is
a build plan by phases, each session built the next deliverable, and the external review of 2026-12-19 found seven
textbook sequencing gaps in a day (grip verification before the next motion, destination before the lift, refusals
treated as refusals, guarded contact, capacity, adapters, site review; fixed as #70 to #75, merged 2026-12-20). This
document is the map that should have come first. It is written from general knowledge of mature cells of this kind
and then cross-referenced against this tree, so that every row says what the cell does today, with the file, the
test and the number, or says plainly that nothing does.

How to read it. Sections: (1) the one-page summary of what matters before the bench day and before the first real
pick; (2) the map, one table per stage; (3) what the bench day must prove; (4) owner decisions, one question each,
in priority order; (5) the proposed working rule for CLAUDE.md; (6) the issues filed from this review.

Columns of the map. **Sev**: S safety (a person), D damage (phone, tool, arm, fixture), W wrong sort, T lost
throughput; the first letter is the dominant one. **Mature cell**: how a production cell of this class handles the
row. **This cell needs**: what to detect and what to do, in this cell's own terms. The last four columns are the
cross-reference against the tree at bc7c6ce, filled by a subagent (Opus) and spot-checked: **Handling** (file and
function, or `absent`), **Test** (the test file and name that exercises it, or `none`), **Measured** (the results
file and the number, or `none`), **Status**: `covered` (handled, tested, measured), `partial` (some of the three, or
handled only in the sim), `absent` (nothing in the tree), `open #N` (an open issue already carries it), `sim-only`
(the sim cannot measure it: a bench-day row), `n/a` (not applicable to this cell as decided).

---

## 1. Summary: the gaps that matter most

**Before the bench day** (cameras and the cup, no arm). The bench day exists to replace assumptions with
measurements; the rows below are the ones whose handling in this tree rests on a sim model that cannot be right by
construction:

1. **Depth holes on dark glass and glossy screens** (B2, P2). The sim's D435 model (`cell/depth_noise.py`) adds noise,
   holes along depth edges and 1 % random holes, but no holes that depend on the surface. Real stereo depth on a black
   glossy screen loses pixels over the face itself, and the covered test, the height estimate and the pad-height
   measurement all read depth inside the phone's box; the perception's floor is a pixel count (150 px), not a fraction
   tuned to measured hole rates. Bench A (#12) must record the missing-pixel fraction and height error per surface.
2. **The cup's seal against tilt, cracks, cases and curved backs** (E3, F1, F2, P1). The sim seals at any tilt (the
   stiff-cup limit of 4.8 / 10.4 deg is an assumption) and never leaks on a surface. The surface-aligned pick (#21) and
   its defer threshold are tuned on that assumption. Bench B (#13) waits for the vacuum gripper (#41).
3. **The vacuum held signal** (F2, G1, L7). The sim's held bit is instant and perfect. The real gripper reports a
   binary state from a vacuum switch with an unknown threshold and delay; a weak seal that passes the switch is the
   classic cause of drops in transit. The bench must measure the switch's threshold against the lift force and its
   delay. Nothing in the tree reads a vacuum level.
4. **Frame freshness** (B14, M2). No frame in the loop carries a timestamp that is checked against the end of the
   last motion. The sim renders on demand so this never shows; a real camera pipeline buffers frames. The camera
   bench is where to measure the pipeline's latency and add the gate (#85 asks for fresh frames at readiness only).

**Before the first real pick** (arm day). The software sequencing holds from the review are closed; what remains
are physical and operational rows that no simulation run would have surfaced:

5. **No software floor on the SDK path** (E8). `TCP_LIMITS_850_MM` allows z down to -400 mm; the only ceiling is the
   new one in PR #100. The Viam motion path declares the table tops 15 mm low as obstacles, so planned moves have a
   floor; the SDK path (`RealArm`, `MirrorArm`), which the owner chose for the first real runs, has none. A height
   estimate that fails low, or a wrong TCP offset, sends the tool through the table top at approach speed with nothing
   refusing it. A z floor per region in the wrappers follows #100's pattern.
6. **The hold watch is sim-only and carry-only** (G1, J5). The hold watch stops a carry when the hold is lost, but it is
   wired on `SimArm` and `FakeArm` only; `RealArm`, `MirrorArm` and `ViamArm` carry without watching the vacuum bit, so
   on the real arm a drop in transit would be noticed only at the set-down read. Even in the sim it runs only on
   transits marked as carries, not on the set-down descent or the lift.
7. **The TCP offset, payload and safety settings are logged but never checked** (A2, A8, P11). `real-v1.py` reads
   and logs the TCP offset, load, collision sensitivity and reduced mode, and compares them with nothing; the loop's
   entry scripts do not read them at all. The Docker controller carries a 200 mm offset across sessions, the real one
   will carry whatever Studio last set, and the F/T sensor adds height still unmeasured (`FT_SENSOR_HEIGHT_M`). Every
   descent height depends on it. The comparison with `cell/tools.py` and the refusal are missing.
8. **Start and resume from an unknown pose** (A4, O2). After an e-stop or a stop with the phone on the cup, the arm
   may be inside the pile or over a stack; the loop's first move is a joint-space transit. A mature cell retreats
   vertically to a safe height first. Nothing enforces that here.
9. **What the e-stop and a power loss do to the vacuum** (L5, L6). With the phone on the cup, an e-stop leaves the
   vacuum as the valve's default; a power loss drops the phone wherever the arm is. Whether the valve is normally
   closed, whether there is a reservoir, and where the phone may fall are hardware choices the owner has to make
   before the first loaded carry; the software policy ("stop with the phone on the cup") assumes the vacuum holds.
10. **People in the cell** (L3, N5). The owner will replenish the pile and empty pads while the cell runs. There is
    no pause protocol, no zone, no speed rule for "a person is at the table", and no resume semantics. The 850's
    collision detection and reduced mode are the only protections, and both are controller settings (#37, #76).
11. **Pad reality versus pad count** (I3, I7, J7, O4). Every stack height is a count times a thickness; the pad camera
    measurement exists (`cell/pad_height.py`) but is not wired (#24). The operator emptying a pad, a restart, or a
    phone sliding off after the 10 mm drop all desynchronise the count. The first real set-downs will be onto stacks
    the loop has never looked at.
12. **Cables, cases, lit screens** (B9, B10, B19). A recycling stream has phones with cables plugged in, in wallet
    cases, and phones that wake and light their screen when moved. None of the three exists in the sim. A plugged
    cable is the one that can hurt: it lifts a neighbour or hooks the tool. The clutter scenario covers loose cables
    only.
13. **Fixed hover and carry height, blind retry** (B21, D8, G4, E5). The pick hover and every carry run at an absolute
    150 mm TCP height (`SortSettings.hover_mm`), not relative to the pile top or the stacks: a cap-8 stack is about
    64 mm and a steeply gripped phone hangs up to 56 mm below the estimate, which leaves about 30 mm that nothing
    checks. The in-pick retry after a failed seal goes 1.5 mm lower with no new image, so a phone that slid gets a
    blind second descent.

**Counts.** The map has 167 rows (157 in the first draft, 10 added by the cross-reference for behaviour the tree
has that the draft did not list). 27 have no handling in the tree (`absent`); 54 are `partial` (32 missing a test, a
measurement or a backend, 21 of them also carried by an open issue, plus one of the added rows); 23 are carried by an
open issue with no code yet (`open #N`); 16 can only be settled on the bench (`sim-only`); 47 are `covered`. Issues
filed from this review: 25 (#103, #104, #105, #106, #107, #108, #109, #110, #111, #112, #113, #114, #115, #116, #117, #118, #119, #120, #121, #122, #123, #124, #125, #126, #127; section 6).

---

## 2. The map

### A. Start-up and homing

| ID | Failure mode | Cause | Effect | Sev | Mature cell | This cell needs | Handling | Test | Measured | Status |
|---|---|---|---|---|---|---|---|---|---|---|
| A1 | First motion on stale controller data | SDK getters return cached values with a bad status | Move from a wrong pose | S | Check every status, fresh finite angles, idle state, pose agreement before the first move | As fixed in #70 in real-v1; mirror-v1 and mirror-v2 still call recover() at start (docs/arm-day.md D): the same gate in every entry script | real-v1.py:read_ready; real-v1.py:do_move (real-v1 only, not other entry scripts) | tests/test_real_v1_first_motion.py::test_failed_prerequisite_sends_no_motion; ::test_arm_moved_since_read_sends_nothing | results/area-5-first-motion-guard.md: 0 motion requests in 27 failed-prerequisite mock cases | partial |
| A2 | Wrong TCP offset or payload in the controller | Controller keeps the last Studio value; the F/T sensor adds unmeasured height | Every descent height off by the error; press or miss; speed limits wrong for the load | D | Read back TCP offset and load at start, compare with the tool record, refuse to run on mismatch | Compare the read-back real-v1 already logs with `cell/tools.py` (cup, stalk, F/T height, mass); refuse on mismatch; the same check in the loop's entry scripts | real-v1.py:run_pass reads and logs api.tcp_offset and tcp_load, no compare with cell/tools.py, no refusal | none | results/area-6-hardware.md: Docker controller read back [0,0,200] mm offset, 0.5 kg load (logged only) | partial; filed #103 |
| A3 | Park or home pose not clear of fixtures | Station box, lit cover, camera pipes added after the pose was chosen | Collision at the very first move | D | Home pose verified against the as-built cell | Park pose checked against the declared cell (clearance-v1 logic) whenever geometry changes | clearance-v1.py (frame only); cell/geometry.py:station_hover (park pose) checked by layout tests, not per geometry change | tests/test_geometry.py::test_station_out_of_the_transit_band_and_off_the_base | results/phase-1-cell.md: clearance-v1 (arm vs frame) | partial; filed #121 |
| A4 | Start or resume from an unknown pose (arm left in the pile or over a stack after a stop) | First command is a joint-space transit | Tool sweeps through phones or a stack; phone on the cup knocked off | D | Retreat vertically to a safe height first, then transit | A "retreat first" rule at start and after any stop: read the pose, lift straight up to the carry height, then park | absent (sort_pile park() and transits are joint-space from wherever the arm is) | none | none | absent; filed #104 |
| A5 | Vacuum supply off or weak at start | Compressor off, hose kinked, generator fault | Every grip fails; repeated presses on phones | T | Vacuum self-test at start (free-air and sealed readings against thresholds) | A start-up vacuum check: command on, read the held bit free-air (must be off) and on a test pad (must be on) | absent (docs/arm-day.md §E reads the vacuum bit once by hand) | none | none | absent; filed #105 |
| A6 | Camera missing, wrong serial, or first frame stale | USB enumeration, config by index not serial | Perception on the wrong view or an old frame | W | Readiness check per camera by serial with a fresh calibrated frame | Covered by #85 (camera profile and readiness on fresh frames) | viam/cell-local-cameras-real.json serial_number per camera (wrist serial blank); no readiness check | none | results/area-6-hardware.md: first real D435 by serial, frames over USB 2 | open #85 |
| A7 | Camera moved since calibration | Bump, thermal, re-mount | Systematic pick offset; wrist re-look hides it for the pile, not for the pads | W | Start-of-shift fiducial check: fixed markers on the table seen at expected pixels | Fixed markers on the table (pads, station) checked against calibration at start and after any stop; refuse past a tolerance | absent (calib-table-v1.py calibrates; no start-of-shift fiducial check) | none | none | absent; filed #106 |
| A8 | Controller mode or safety settings differ from the ones the scripts assume | Reduced mode, collision sensitivity, boundary changed in Studio | Speeds or protections differ from the tested ones | S | Read and log the safety configuration at start; refuse on mismatch | real-v1 logs mode, state, collision sensitivity, reduced mode and boundary; compare them with an expected set per backend and refuse on mismatch, in every entry script | real-v1.py:run_pass logs collision_sensitivity, reduced mode, boundary, state; no compare or refusal; docs/arm-day.md §D | none | results/area-6-hardware.md: Docker live reads reduced mode off, boundary +-9999 mm (logged only) | partial; filed #107 |
| A9 | Pads not empty at start | Phones left from the last run or placed by hand | Count-based stack height wrong from the first set-down; pre-existing wrong phone never seen | D | Inventory the pads by camera at start | Pad camera inventory at start (pad_height per pad) seeding the counts; pads_preloaded and wrong_on_pad scenarios | cell/pad_height.py:PadHeightEstimator.measure_all (not wired at start) | tests/test_pad_height.py::test_measure_all_is_fast_and_complete | results/area-11-edge-cases.md: pads_preloaded 9/11, wrong_on_pad 10/11 (post75) | partial, open #24; filed #108 |
| A10 | Table layout differs from `cell/geometry.py` | Pads taped at the wrong place, station moved, seam gap | Set-downs off the pad, station frame empty | W | Fiducials at every pad and the station; layout verified against the drawing | #39 (frame and tables as built) plus pad fiducials | cell/geometry.py:pad_layout (as designed, not as built); no fiducials | tests/test_geometry.py::test_pads_clear_of_the_frame_columns | none | open #39 |
| A11 | E-stop chain untested, nobody at the e-stop | Commissioning gap | No stop when needed | S | E-stop test before power to motion; a named person at the button | docs/arm-day.md section D; owner's answer to "who stands at the e-stop" (cell-decisions 27) | docs/arm-day.md §A-B (e-stop chain wired and tested before motion, e-stop person) | none | none | sim-only |

### B. Scene capture and detection

| ID | Failure mode | Cause | Effect | Sev | Mature cell | This cell needs | Handling | Test | Measured | Status |
|---|---|---|---|---|---|---|---|---|---|---|
| B1 | Glare: specular blow-out on glossy screens | Directional light, lit cover reflections | Missed detection, wrong brand, depth holes | W | Diffuse lighting, exposure control, saturation check per box | Saturation fraction per box; skip or unknown when blown out; the lit cover as decided | cell/sorting.py:brand_zone_of (low confidence to unknown); no saturation check | tests/test_sorting.py::test_brand_zone_of_unsure_brand_goes_to_unknown | results/area-11-edge-cases.md: glare_hard 10/12, 0 wrong pad; glare 10/11, 4 unknown | partial; filed #111 |
| B2 | Depth holes on dark glass and black backs | Stereo depth fails on low-texture dark glossy surfaces | Height and covered test read from holes; phone looks covered or absent | W | Measure hole fraction per surface; fill from the mask's border; fall back to the wrist | A surface-dependent hole model (dark glass, glossy screens) on top of the edge and random holes the sim has; a valid-pixel fraction, not a count, before a height is trusted; bench A | cell/depth_noise.py:realsense_like (edge and random holes, not surface-dependent); DetectorPerception min_pixels and colour fallback; pad_height confidence>=0.5 | tests/test_depth_noise.py::test_edges_get_holes_and_the_wrist_stays_sharp | results/area-11-edge-cases.md: noise_x4 10/12 (post75) | partial, open #12; filed #109 |
| B3 | Missed detection (false negative) | Detector recall, occlusion, dark phone on dark table | Phone left in the pile; run ends "empty" with phones present | T | End-of-batch check from an independent view; residual count | Clean-up scan plus observation health (#81): "verified empty" distinct from "not seen" | cell/sorting.py:_cleanup_pass_body; SortSettings.cleanup_on_shortfall; no verified-empty vs not-seen field | tests/test_cleanup.py::test_cleanup_runs_when_fewer_phones_were_placed_than_expected | results/area-11-edge-cases.md: dumped_spill 31/31, 18 strays found, 9 left | partial, open #81 |
| B4 | False detection (table texture, cable, shadow) | Detector precision | Hover over nothing | T | Wrist confirms before any descent | The "no phone at the hover" handler: re-image once, skip | cell/sorting.py:_pick_and_place (wrist_seen False: SortSettings.reimage then skip) | tests/test_sorting.py::test_nothing_at_the_hover_reimages_once_then_skips | results/area-3-perception.md: sort-v5 not_seen 0 after the arm-pixel fixes | covered |
| B5 | Merged boxes on touching phones | Detector merges two faces | Cup lands on the seam: leak or double pick | W | Instance segmentation or depth split | Depth split, cloud clustering, wrist split at the hover (area 3 step 5) | cell/perception_cloud.py (cloud split); WristDepthRefiner split (SortSettings.wrist_split) | tests/test_perception_vision.py::test_wrist_split_two_touching_phones_under_the_cup_keeps_the_aimed_one; tests/test_perception_cloud.py | results/area-3-perception.md: seed 9 split 10/10, 0 wrong-phone grips (2 without) | covered |
| B6 | Stacked phone read at the lower one's height | D435 cannot resolve 8 mm at 1.2 to 1.6 m | Descent to the wrong height | D | Close-range sensor for height; guarded contact | Wrist refiner height; guarded pick as the backstop | WristDepthRefiner height at the hover; SortSettings.guarded_pick (off by default) | tests/test_perception_vision.py::test_wrist_sees_a_flat_phone_and_reads_its_height; tests/test_guarded.py::test_guarded_pick_stops_on_a_raised_phone_and_grips_there | results/area-3-perception.md: wrist height to the mm under D405 noise (27.7 vs 31.0) | partial |
| B7 | Arm occludes the overhead view at capture time | Frame taken with the arm over the pile | Stale or partial scene; hidden phones | T | Capture only with the arm parked, or mask the arm | Capture only at park or at a pose known clear of the frame; mask the arm's silhouette otherwise | SortSettings.park_mm (park after a skip only); perception_detector arm-box gate (boxes over 8 footprints claim nothing) | tests/test_sorting.py::test_park_after_a_skip_moves_the_arm_clear_of_the_pile; tests/test_perception_detector.py::test_a_box_on_the_arm_does_not_claim_a_phone_s_pixels | results/area-3-perception.md: bogus not-seen skips cascade gone after park | partial |
| B8 | Non-phone object detected as a phone | Chargers, boxes, cases, coins, coils in the stream | Gripped and carried to a brand pad | W | Class check before routing; reject bin | Reject area; held-object check on cameras (#89); clutter scenario | SortSettings.reject_area; cell/sorting.py:_pick_and_place non-phone path; identity from sim gripped_object | tests/test_reject.py::test_a_sound_held_non_phone_is_carried_to_reject_and_set_down_flat | results/area-11-edge-cases.md: clutter 9/9, 2 non-phone rejected | partial, open #89 |
| B9 | Cable plugged into a phone | Recycling stream arrives with chargers attached | Lift drags a neighbour or the charger; cable hooks the tool or a stack | D | Detect attached cables in the crop; refuse or route to manual | Wrist-view cable detection at the hover (a line leaving the box); refuse the pick; operator item | absent | none | none | absent; filed #112 |
| B10 | Phone in a case or wallet cover | Stream reality | Suction fails on leather or textured cases; case logo misleads the classifier | W | Material-aware grip choice; classifier trained on cased phones | Cased phones in the catalogue and training set; seal failure retry policy; fingers as the fallback (area 8) | cell/tools.py fingers spec (fallback, same calls); SortSettings.max_misses; no cased phones in catalogue | tests/test_tools.py::test_fingers_pick_on_fake_arm_opens_closes_and_reads_the_width | results/area-8-tools.md: fingers 24 of 25 in the sim | partial; filed #112 |
| B11 | Cracked or shattered screen | Stream reality | Seal leaks through cracks; glass shards | D | Cup choice and leak tolerance; glass handling rule | Bench B measures seal on cracked glass; a leak retry limit per phone | SortSettings.max_misses (2 per phone) | tests/test_sorting.py::test_sort_pile_drops_a_phone_never_seen_at_the_hover_after_max_misses | none | partial, open #13; filed #112 |
| B12 | Phone standing on an edge or end, or leaning | Dump dynamics | Cup cannot seal; nudge may knock neighbours | D | Skip, or a planned nudge when safe | on_edge and on_end scenarios; last-item nudge rule | SortSettings.defer_tilt_deg, tilt_last_item; cell/sorting.py:nudge_phone | tests/test_sorting.py::test_last_item_on_edge_is_nudged_once | results/area-4-tilt-pick-loop.md: on_edge 10 of 12 aligned vs 6 vertical | covered |
| B13 | Phone outside the camera footprint or the reach | Spill off the patch | Never offered; or offered and unreachable | T | Reach map before the hover; second camera; end scan | reach_edge and off_camera scenarios; reach check; clean-up wrist scan | SortSettings.stray_reach_m; max_misses; cell/sorting.py:_cleanup_pass_body wrist serpentine | tests/test_cleanup.py::test_an_unreachable_stray_goes_to_the_operator | results/area-11-edge-cases.md: reach_edge 8/8, 5 left by design; off_camera 7/8 | covered |
| B14 | Stale frame: the camera delivers a buffered frame from before the last motion | Pipeline latency, frame queue | Pick at a position that no longer holds | D | Every frame carries a timestamp; discard frames older than the last motion end | A frame-age gate in the perception calls (sensor time versus the last motion end); measure pipeline latency on the bench | absent (no frame timestamp or age check in sorting/perception) | none | none | absent; filed #110 |
| B15 | Depth and colour misaligned | Different FOV (87 vs 69 deg), alignment error | Mask on colour reads depth from the wrong pixels | W | Align depth to colour in the driver; verify on a board | Alignment verified on the calibration board at camera day; the 87 vs 69 question in PLAN | viam/cell-local-cameras-real.json align_color_depth true; docs/camera-day.md §6 | none | none | sim-only |
| B16 | Motion blur or rolling shutter during capture | Capture while the arm moves | Smeared boxes | T | Capture only when still | Snapshots after motion settles | SortSettings.scan_settle_s, station_pause_s, drop_locate_settle_s; overhead taken between moves | none | none | partial |
| B17 | Auto-exposure and white-balance drift between frames | Camera defaults | Classifier confidence shifts; detector thresholds drift | W | Fixed manual exposure and gain, logged | Manual exposure in the camera config, recorded with every frame | docs/camera-day.md §5 item 1 (fix exposure and gain); not in viam configs, not recorded per frame | none | none | sim-only; filed #111 |
| B18 | Ambient light change (door, sunlight, a lamp) | Uncontrolled room | B1 and B17 at once | W | Enclosure or shroud; lighting check against a reference patch | A reference grey patch in the overhead view checked per frame | absent | none | results/area-11-edge-cases.md: dim 11/13, glare 10/11 (sim bound only) | absent; filed #111 |
| B19 | Phone wakes and lights its screen when moved | Powered phones in the stream | Bright screen; lock-screen logo read as a brand | W | Power-off rule upstream, or the classifier trained on lit screens | Lit-screen crops in the training set; the screen class already maps to unknown | cell/brand.py:BrandClassifier.decide (screen class to unknown); no lit-screen training crops | tests/test_brand.py::test_decide_maps_screen_to_unknown_without_the_network | results/area-11-edge-cases.md: screens_up 12/14, 0 wrong pad (no lit screens) | partial; filed #112 |
| B20 | Phone size outside the catalogue (flip phone, phablet, tablet) | Stream reality | Cup off-centre, pad too small, classifier out of distribution | W | Size gate: route oversize to reject, undersize to manual | Size limits per pad in the destination check; oversize to the reject area | cell/unit_check.py:unit_trip (catalogue max size, to reject); perception_cloud.PHONE_MAX_LENGTH; no pad-size or undersize gate | tests/test_unit_check.py::test_side_by_side_pair_trips_on_width_even_when_clipped | results/area-11-edge-cases.md: stuck_pair 6/8, 0 wrong pad | partial; filed #113 |
| B21 | Pile top above the wrist's working range or too near the camera | Tall mound | Wrist camera out of range or hover unreachable | T | Hover height adapted to the pile top | Hover height from the overhead pile top (today an absolute 150 mm TCP, `hover_mm`); D405 minimum range respected | cell/topness.py:WristPrescan poses follow the top; pick hover is absolute SortSettings.hover_mm 150 mm | tests/test_prescan.py::test_poses_follow_the_top_and_never_go_below_the_hover | none | partial; filed #114 |
| B22 | Phone lying in the station box or on a pad at the start | Dropped earlier, placed by hand | Station frame shows the wrong phone; pad count off | W | Inventory of station and pads at start | under_station scenario; pad inventory (A9); #55 for drops near the station | none for station or pad inventory at start | none | results/area-11-edge-cases.md: under_station 6/7, 0 wrong pad (post75) | open #55 |

### C. Ranking and target choice

| ID | Failure mode | Cause | Effect | Sev | Mature cell | This cell needs | Handling | Test | Measured | Status |
|---|---|---|---|---|---|---|---|---|---|---|
| C1 | A covered phone chosen while a free one exists | Height-only ranking in a mound | Wasted hovers; neighbour lifted | T | Topness from overlap geometry, pre-scan | under_score, prefer_on_top, triggered pre-scan; measured "picks under another" | cell/perception.py:under_score; SortSettings.prefer_on_top; cell/prescan_plan.py:TriggeredPrescan | tests/test_sorting.py::test_pick_order_puts_a_phone_with_another_over_it_behind_free_looking_ones | results/area-11-edge-cases.md: high40 picks under another 32 of 68 (not shown to help) | covered |
| C2 | Target has a neighbour lying on it | Ranking misses the overlap | Lifting the target lifts or flips the neighbour | D | Covered check before the descent | Wrist covered test at the hover; skip and prefer the neighbour | WristDepthRefiner covered test; cell/sorting.py:PhoneLedger.hold, prefer | tests/test_sorting.py::test_covered_skip_prefers_the_neighbour_on_top_next | results/area-11-edge-cases.md: heap_covered 20/20, 7 covered skips of 27 hovers | covered |
| C3 | Pick pose unreachable (yaw, elbow, wrist limit) | IK branch, joint limit | Arm circles then fails (code 100) | T | Reachability and branch choice before the hover | #57 (pick pose unreachable at the descend) | cell/sorting.py:_pick_and_place unreachable-pose report; cell/tilt_pick.py:plan_tilt IK steps | tests/test_sorting.py::test_unreachable_pick_pose_without_an_angle_figure_is_reported_not_a_crash | none | partial, open #57 |
| C4 | Plan stale after the pile changed | A pick disturbed neighbours | Hover over a moved phone | T | Re-observe after every disturbance | Overhead re-capture per pick; pre-scan triggers on target change | cell/sorting.py:sort_pile overhead per round; cell/prescan_plan.py:TriggeredPrescan triggers | tests/test_prescan_plan.py::test_sort_pile_triggered_rescans_after_a_failed_grip | results/area-3-prescan-adaptive.md: triggered 20.0/16.0 good picks vs every-round 12.7/13.0 | covered |
| C5 | Same phone retried without limit | No per-phone memory | Run never ends | T | Per-item attempt budget | PhoneLedger misses and holds; max tries | cell/sorting.py:PhoneLedger; SortSettings.max_misses, max_picks | tests/test_sorting.py::test_sort_pile_drops_a_phone_never_seen_at_the_hover_after_max_misses | results/area-11-edge-cases.md: tight_stack 1/12 to 12/12 after fix 5 (ledger) | covered |
| C6 | Tilted phone picked as if flat | Ranking ignores tilt | Seal fails or phone carried tilted | D | Tilt-aware approach, defer past a limit | Surface-aligned pick (#21), defer past 28.5 deg, FLAT_ENOUGH ordering | cell/tilt_pick.py:plan_tilt; SortSettings.tilt_approach, defer_tilt_deg | tests/test_sorting.py::test_deferred_phone_is_skipped_without_a_miss_and_picked_after_the_others | results/area-4-tilt-pick-loop.md: carried 10 deg+ lost 0 of 11, 0 of 8, 0 of 19 | covered |
| C7 | Target at the reach boundary or by a frame upright | Reach map not consulted | Refused hover, or a transit near the upright | D | Reach map and clearance before the hover | reach_edge; reach check from the controller IK; clearance to uprights | cell/sorting.py:hover_move candidates (#71 refusals); SortSettings.stray_reach_m; no reach map or upright clearance before the hover | tests/test_sorting_refusals.py::test_refused_candidate_then_the_next_one_succeeds | results/area-11-edge-cases.md: reach_edge 8/8, 5 left by design | partial |
| C8 | Target next to a stack (a dropped phone by the pads) | Clean-up targets near pads | Descent or approach sweeps a stack | D | Approach corridor checked against known stacks | Approach path checked against pad stacks of known height in the clean-up | absent | none | none | absent; filed #114 |

### D. Hover and re-look

| ID | Failure mode | Cause | Effect | Sev | Mature cell | This cell needs | Handling | Test | Measured | Status |
|---|---|---|---|---|---|---|---|---|---|---|
| D1 | Wrist sees no phone at the hover | Detection error, phone moved | Blind descent | D | Confirm before descent | Re-image once, then skip (area 3 step 3) | cell/sorting.py:_pick_and_place (SortSettings.reimage then skip) | tests/test_sorting.py::test_nothing_at_the_hover_reimages_once_then_skips | results/area-3-perception.md: sort-v5 not_seen 0 in all runs | covered |
| D2 | Wrist sees the phone elsewhere | Overhead error, calibration offset | Pick off-centre | W | Bounded correction, else re-plan | Trust the wrist within 15 mm; re-look after every hover change (#75) | SortSettings.moved_mm, relook_bound_mm; cell/sorting.py:second_look | tests/test_capacity_recheck.py::test_second_look_beyond_the_bound_skips_within_it_picks | results/area-4-capacity-recheck.md: 30 fake-arm cases; area-3: moved re-hover about 1 s | covered |
| D3 | Wrist sees the phone covered | Overhead missed the overlap | Lifting the neighbour | D | Skip, pick the neighbour first | Covered skip, prefer_on_top | WristDepthRefiner covered verdict; SortSettings.prefer_on_top | tests/test_sorting.py::test_wrist_covered_skips_without_a_descend | results/area-11-edge-cases.md: heap_covered 20/20, 7 covered skips of 27 | covered |
| D4 | Depth noise makes the face look covered | Noise above the cover threshold | Every phone skipped | T | Threshold scaled to the measured noise | Cover height scaled to the configured noise (area-11 fix 6) | cell/perception_vision.py cover height scaled to the configured noise (fix 6) | tests/test_perception_vision.py::test_cover_height_grows_with_the_depth_noise | results/area-11-edge-cases.md: noise_x4 0/10 to 10/10 | covered |
| D5 | Hover pose refused by the controller | Joint limit, boundary | Descent without a hover | D | Refusal abandons the pick | #71: refused hover abandons before any descent | cell/sorting.py:hover_move, descent_permitted (SortSettings.hover_verify_mm) | tests/test_sorting_refusals.py::test_exhaustion_abandons_before_descent_and_the_loop_goes_on | results/area-4-refusal-policy.md: 37 fake-arm cases | covered |
| D6 | Wrist camera dirty, fogged or dark | Dust, condensation, light failure | Every re-look fails; run skips everything | T | Frame quality metric; alarm | A per-frame quality check (mean, contrast, valid depth fraction) with an operator alarm | absent | none | none | absent; filed #115 |
| D7 | Wrist hand-eye drift | Bump to the bracket | Systematic cup offset the re-look cannot see | W | Periodic hand-eye check on a fixed fiducial | A wrist look at a table fiducial at start and after stops; refuse past a tolerance | absent | none | none | absent; filed #106 |
| D8 | Wrist camera inside its minimum range | Tall pile under a fixed hover height | No depth at the hover | T | Hover height from the pile top | B21 (the hover is an absolute 150 mm today) | absent (pick hover is absolute SortSettings.hover_mm 150 mm, not from the pile top) | none | none | absent; filed #114 |
| D9 | Arm shadow on the target at the hover | Overhead lighting, the arm between | Wrist detector degraded | T | Wrist detector trained with the arm in frame | #32 (detector on wrist frames) | none (detector trained on overhead frames) | none | none | open #32 |

### E. Descent and contact

| ID | Failure mode | Cause | Effect | Sev | Mature cell | This cell needs | Handling | Test | Measured | Status |
|---|---|---|---|---|---|---|---|---|---|---|
| E1 | Descent too deep | Height estimate low, tilt, thin phone | Press into the phone or stack; cracked glass; drive wind-up | D | Guarded contact (force or compliance) stops the descent | Force backstop at the pick (off by default until the F/T sensor is zeroed, owner decision); bellows compliance | SortSettings.guarded_pick (off by default); cell/guarded.py:guarded_descent | tests/test_guarded.py::test_guarded_pick_stops_on_a_raised_phone_and_grips_there | results/area-4-force-setdown.md: set-down peak 81.8 N old vs 9.8 N guarded | partial |
| E2 | Descent too short | Height estimate high | No contact, no seal, retry | T | Compliance covers a few mm | Press of 2 mm under the guard; retry once | SortSettings.approach_mm, retry_lower_mm, guarded_press_mm | tests/test_sorting.py::test_failed_grip_is_reported_not_placed; tests/test_guarded.py::test_press_goes_on_until_the_press_force | results/area-11-edge-cases.md: suction_leak 12/15, 7 leaks injected | covered |
| E3 | Cup rim meets a tilted face on one side | Tilt above the seal limit | Partial seal, drop later | D | Approach along the face normal, or defer | #21 surface-aligned pick; seal limit from bench B | cell/tilt_pick.py:plan_tilt; SortSettings.tilt_approach; seal limits assumed (SEAL_FULL_DEG 4.8, SEAL_NONE_DEG 10.4) | tests/test_sorting.py::test_twenty_degree_face_is_approached_along_its_normal_and_carried_level | results/area-4-tilt-pick-loop.md: high30 aligned 29 vs vertical 4 of 30 | partial, open #13 |
| E4 | Cup lands on a camera bump, button or edge | Cup placed at the box centre | No seal | T | Grip point chosen on the flat area of the face | Grip point from the face mask away from bumps (catalogue camera layout); not only the box centre | absent (pick at the face centre; only WristDepthRefiner seam shift for neighbours) | none | none | absent; filed #116 |
| E5 | Phone slides during the descent | Slippery back, on a tilted neighbour | Miss, phone moved | T | Re-observe before the retry | Re-image at the hover before the in-pick retry (today the retry goes 1.5 mm lower with no new image) | in-pick retry (retry_lower_mm) does not re-image; next attempt re-images; TriggeredPrescan pick_failed local rescan | tests/test_prescan_plan.py::test_pick_failed_is_a_local_rescan_at_the_pick | none | partial; filed #126 |
| E6 | Neighbour in the descent corridor | A tilted neighbour sticking up | Tool body knocks it; phones scatter | D | Corridor clearance from the close-range depth | A clearance check of the tool body along the descent from the wrist depth; tool cap 20 deg | SortSettings.tool_tilt_max_deg (20 deg cap); no corridor clearance check | tests/test_tilt_pick.py::test_plan_capped_at_the_tool_limit | none | partial; filed #117 |
| E7 | Descent refused mid-line | Joint or TCP limit on the line | Partial descent, vacuum state unknown | D | Refusal from below the hover escalates to a stop | #71: refused below the hover escalates; no vacuum without a verified line | cell/motion_outcome.py:check (escalate below the hover); cell/sorting.py:abandon | tests/test_sorting_refusals.py::test_a_refused_descent_abandons_without_vacuum | results/area-4-refusal-policy.md: 37 fake-arm cases | covered |
| E8 | Descent into the table top | Height fails low, wrong TCP offset, empty spot | Tool through the table at approach speed | D | Software floor per region; guarded contact | A z floor (pad or table surface minus margin) in the arm wrappers like the #100 ceiling; the TCP limit today allows -400 mm on the SDK path; the Viam planner has the table tops declared 15 mm low | absent (TCP_LIMITS_850_MM z -400 mm; only ViamArm.world_state table tops for motion-service plans) | none | none | absent; filed #118 |
| E9 | Wrist singularity or flip in the descent | Pose near the singular wrist | Jerk, wrong yaw | D | Family rule, per-pad yaw | Wrist-family rule for lines; per-pad set-down yaw (area 4) | cell/sorting.py:place_yaw_for (wrist_margin_deg); cell/arm.py:nearest_branch, wrist_half_turn | tests/test_sorting.py::test_place_yaw_for_prefers_the_candidate_clear_of_the_wrist_singularity | results/area-4-motion.md: sort-bench 32 of 32 (was 30 of 32) after the fix | covered |

### F. Seal and grip

| ID | Failure mode | Cause | Effect | Sev | Mature cell | This cell needs | Handling | Test | Measured | Status |
|---|---|---|---|---|---|---|---|---|---|---|
| F1 | Leak: no seal | Cracks, cases, dust, curved back, tilt | Miss; retries | T | Retry once, then alternate tool or manual | suction_leak scenario; retry limit; fingers fallback study | SortSettings.retry_lower_mm, max_misses; cell/tools.py fingers fallback | tests/test_tools.py::test_fingers_close_on_nothing_is_a_failed_grip_with_a_retry | results/area-11-edge-cases.md: suction_leak 12/15, 7 leaks injected | covered; filed #126 |
| F2 | Weak seal passes the vacuum switch | Switch threshold low, partial seal | Drop in transit | D | Vacuum level with a margin before the lift; dwell | Read a vacuum level, not only the bit, and require a margin; the bench measures threshold versus lift force | absent (binary vacuum bit only, cell/sorting.py:grip_state) | none | none | absent |
| F3 | Two phones lifted as one (stuck pair, cup bridging) | Thin phones stuck, cup on the seam | Two phones on one pad | W | Unit check after the lift | Unit check (thickness, half turn); stuck_pair scenario; reject | cell/unit_check.py:unit_trip, edge_step_thickness; SortSettings.unit_check; reject route | tests/test_unit_check.py::test_loop_sets_a_pair_back_once_then_sends_it_to_unknown_never_to_its_brand_pad | results/area-11-edge-cases.md: stuck_pair 6/8, 0 wrong pad (baseline 2) | covered |
| F4 | Neighbour hooked and lifted with the target | Case, cable, overlap | Neighbour falls during the carry | D | Unit check plus a size check at the lift | Unit check catches size; hold watcher catches a later fall; #89 cameras-only check | cell/unit_check.py:unit_trip (held_unit co-lift); hold watch (SimArm/FakeArm only) | tests/test_unit_check.py::test_co_lift_trips_whatever_the_extents_say | results/area-11-edge-cases.md: stuck_pair 0 wrong pad | partial, open #89 |
| F5 | Grip state unknown | Read fails | Carry with an unknown load | D | Stop; never assume | #73: unknown after the lift stops with the phone on the cup | cell/sorting.py:grip_state, read_grip, after_carry (UNKNOWN stops held) | tests/test_grip_release.py::test_vacuum_read_fails_at_the_lift_stops_with_the_phone_held | results/area-4-grip-release.md: 32 fake-arm cases | covered |
| F6 | Wrong phone gripped (a neighbour) | Pick offset | Wrong pad | W | Identity check from the cameras | Today the check reads the simulator's object name; #89 and #80 | arm.gripped_object (SimArm truth) in cell/sorting.py:_pick_and_place | tests/test_sorting.py::test_identify_hook_maps_the_held_prim_to_a_detection | none | open #89 |
| F7 | Non-phone gripped | B8 | Carried to a brand pad | W | Reject route | Reject area; #89 | SortSettings.reject_area; cell/sorting.py:_pick_and_place non-phone path (sim identity) | tests/test_reject.py::test_a_sound_held_non_phone_is_carried_to_reject_and_set_down_flat | results/area-11-edge-cases.md: clutter 9/9, 2 non-phone rejected | partial, open #89 |
| F8 | Pile disturbed by the grip | Neighbours shift as the target leaves | Plan stale | T | Re-observe | Overhead re-capture per pick; rescan triggers | cell/sorting.py:sort_pile overhead per round; cell/prescan_plan.py:TriggeredPrescan | tests/test_prescan_plan.py::test_area_changed_when_the_pile_slumps_is_a_full_rescan | results/area-3-prescan-adaptive.md: 36 % fewer hovers per good pick on high40 | covered |
| F9 | Grip succeeds on the controller but the cup holds the phone by a corner | Edge grip | Phone hangs steeply; carry height wrong | D | Measure the hang after the lift | #49 (held tilt after the lift) | none (held hang from WristDepthRefiner.held_phone feeds set-down only) | tests/test_perception_vision.py::test_held_phone_gives_the_top_under_the_cup | results/area-4-force-setdown.md: 4 of 78 hang 25-56 mm below the estimate | open #49 |

### G. Lift and carry

| ID | Failure mode | Cause | Effect | Sev | Mature cell | This cell needs | Handling | Test | Measured | Status |
|---|---|---|---|---|---|---|---|---|---|---|
| G1 | Drop in transit | Seal fails under acceleration or swing | Phone on the table, a stack, the station, the floor | D | Vacuum watched during every carry; stop at loss; record where | The hold watch wired on every backend (today SimArm and FakeArm, carry transits only); drop_seen_at; clean-up | cell/arm_sim.py hold watch step hook; cell/arm_fake.py; SortSettings.hold_watch, locate_drops (SimArm/FakeArm only) | tests/test_hold_watch.py::test_a_drop_in_the_carry_is_recorded_stopped_logged_and_located | results/area-11-edge-cases.md: drop_30 6/13, 5 drops injected | partial; filed #119 |
| G2 | Dropped phone lands off the table or on a person | Carry over the table edge | Floor; injury | S | Carries never leave the table footprint | Carry path kept inside the tables; layout has pads south, pile north | cell/geometry.py:pad_layout (pads south, pile north); no carry-path footprint check | tests/test_geometry.py::test_station_on_one_table_and_out_of_the_carries | results/area-7-layout.md: layout benchmark 8 of 8 | partial |
| G3 | Phone hangs below the carry estimate (steep grip) | Edge grip, tilt | Hits a stack before the set-down height | D | Measure the hang; carry height from it | #49; tilt-aware carry height (area 4) | cell/sorting.py:held_sag_m (tilt residual); WristDepthRefiner.held_phone | tests/test_sorting.py::test_set_down_height_allows_for_a_tilted_carried_phone | results/area-4-force-setdown.md: 4 of 78 set-downs hang 25-56 mm low | partial, open #49 |
| G4 | Carry sweeps a stack or the station at low height | Carry height below the stack top plus hang | Knocks a stack | D | Carry height above every known stack; path check | Carry height versus the highest known stack plus the hang (today a fixed 150 mm TCP against about 64 mm of stack and up to 56 mm of hang); station in the one unswept sector | carry at fixed SortSettings.hover_mm 150 mm; max_stack 8; station out of the transit band; no path check | tests/test_geometry.py::test_station_out_of_the_transit_band_and_off_the_base | none | partial; filed #114 |
| G5 | Unknown grip after the lift | Read fails | Pick continues blind | D | Stop | #73 | cell/sorting.py:after_carry, read_grip | tests/test_grip_release.py::test_vacuum_read_fails_after_the_pad_transit_stops_before_the_set_down | results/area-4-grip-release.md: 32 fake-arm cases | covered |
| G6 | Transit swings a link through the frame or camera pipes | Joint-space transit with no via point | Collision with the frame | D | Planner ceiling and declared obstacles | link_watch ceiling; #66 / PR #100; #76 site review | cell/link_watch.py:CeilingCheck (SimArm only, detection); SortSettings.ceiling_z_m | tests/test_link_watch.py::test_ceiling_check_counts_crossings_and_phases | results/area-3-quad-ceiling.md: 0 of 83 transits cross, 281 mm margin | partial, open #66 |
| G7 | Carry at a speed the seal cannot hold | Acceleration versus seal | G1 | D | Acceleration limit from the measured seal and payload | Speed caps tied to bench B's seal numbers; area 6 step 5 re-measures | SortSettings.fast, slow, transit_deg_s, swept(); ViamArm.MAX_SERVO_DEG_S; not tied to seal | tests/test_sorting.py::test_swept_preset_stays_inside_the_sdk_caps_and_takes_overrides | results/area-4-motion.md: speed sweep 16 of 16 per setting, 0 drops | partial, open #37 |
| G8 | Phone rotates on the cup during the carry | Yaw slip at acceleration | Set-down yaw wrong; overhang | W | Yaw check from the station or pad camera | Pad camera read-back of yaw after set-down; station frame yaw | absent (placement read-back checks xy only) | none | none | absent; filed #120 |
| G9 | Phone flung at speed | Seal breaks at peak acceleration | Projectile | S | Speed caps; guards | Speed sweep caps; the sim saw a 357 mm fling before the guard | speed caps (SortSettings.swept); cell/run_audit.py flung-phone check (after the run) | tests/test_run_audit.py::test_flung_phone | results/area-4-motion.md: speed sweep 0 flings at 150 deg/s | partial |

### H. Station detour and classification

| ID | Failure mode | Cause | Effect | Sev | Mature cell | This cell needs | Handling | Test | Measured | Status |
|---|---|---|---|---|---|---|---|---|---|---|
| H1 | Confident wrong brand | Case logo, worn logo, unseen model | Wrong pad | W | Calibrated confidence; threshold on real data | classify-v2 with the 2 % rule; #19 and #82 on real crops | cell/brand.py:fuse, BrandClassifier.decide; SortSettings.station_threshold 0.826 | tests/test_brand.py::test_fuse_threshold_is_inclusive_and_names_the_argmax | results/area-1-brands.md: threshold 0.81 for under 2 % wrong on held-out sim crops | partial, open #19 |
| H2 | Screen-up phone with no brand cue | Half the phones lie face up | Unknown | T | Second view of the back | Station detour; screen class to unknown | cell/sorting.py:wants_station; station detour; screen class to unknown | tests/test_sorting.py::test_station_detour_reroutes_an_unsure_phone_to_its_brand | results/area-11-edge-cases.md: screens_up 12/14, 0 wrong pad | covered |
| H3 | Station frame shows a stale phone in the box | Earlier drop | Wrong brand from the wrong phone | W | Empty-box reference frame | under_station scenario; a reference frame of the empty box | absent (no empty-box reference frame) | none | results/area-11-edge-cases.md: under_station 6/7, 0 wrong pad | absent; filed #127 |
| H4 | Phone dropped onto or into the station | Drop over the detour | Camera blocked | T | Detect and clear | #55 | none | none | none | open #55 |
| H5 | Station light or exposure wrong | Lamp failure, drift | Every detour unknown | T | Frame brightness check | Station frame quality check with an operator alarm | absent | none | none | absent; filed #115 |
| H6 | Held phone at the wrong height over the station | Hang, tilt | Crop scale off | W | Scale from the measured hang | #49 feeds the station hover | station hover fixed (cell/geometry.py:station_hover) | none | none | open #49 |
| H7 | Detour cost | Every face-up phone detours | Cycle time | T | Only when needed | Measured 3.0 to 3.8 s per detour, fires on face-up phones only | cell/sorting.py:wants_station (station_rule fused) | tests/test_sorting.py::test_station_off_or_sure_phone_means_no_detour | results/area-3-perception.md: detour +3.0 to 3.8 s, fires on 4 of 10 picks | covered |
| H8 | Confidence not calibrated on real crops | Sim calibration | Threshold wrong either way | W | Calibrate on held-out real devices | #19; #82 split by device | brand-calibration.json (sim crops) | none | results/area-1-brands.md: temperature 1.02 on held-out sim crops | open #19 |
| H9 | Three views disagree | Different faces, glare | Tie | W | Fusion rule with unknown as the tie | fuse maps conflicts to unknown | cell/brand.py:fuse (conflicts to unknown) | tests/test_brand.py::test_fuse_disagreeing_sure_views_cancel_to_unknown | results/area-11-edge-cases.md: dark_backs 8/8 to unknown, 0 wrong pad | covered |
| H10 | Non-phone at the station | B8 | Classified as a brand | W | Class gate | #89 | none (identity from the sim) | none | none | open #89 |

### I. Destination and capacity

| ID | Failure mode | Cause | Effect | Sev | Mature cell | This cell needs | Handling | Test | Measured | Status |
|---|---|---|---|---|---|---|---|---|---|---|
| I1 | Brand's pads full at pick time | Lot larger than capacity | Nowhere to put the phone | T | Stop for the operator or divert by policy | #98 / PR #99: stop before the pick (at HEAD the phone is left as an operator item and the run continues) | cell/capacity.py:destination_for (phone left, operator "pad full", run continues) | tests/test_capacity_recheck.py::test_every_pad_and_unknown_full_means_no_pick_and_a_pad_full_record | results/area-11-edge-cases.md: pads_full 23/24 (post75) | partial, open #98 |
| I2 | Reclassified after the lift to a full pad | Station changes the brand | Overfill | W | Fallback reserved before the lift | #75 reservations; `destination_for` never returns a full pad | cell/capacity.py:reserve, destination_for | tests/test_capacity_recheck.py::test_station_reclassification_to_a_full_brand_goes_to_the_reserved_fallback | results/area-4-capacity-recheck.md: 30 fake-arm cases | covered |
| I3 | Pad count differs from reality | Drops onto pads, unconfirmed releases, hand changes | Stack height wrong | D | Stack height from a sensor, not a count | pad_height wired into the set-down (#24); pads_uncertain counted (known gap) | SortSettings.stack_top_fn; cell/pad_height.py:stack_top_fn (not wired); SortResults.pads_uncertain | tests/test_pad_height.py::test_stack_top_fn_hook | results/area-3-pad-height.md: top error p99 8.2 mm at 1.64 m vs 15.8 mm count | partial, open #24 |
| I4 | Capacity policy conflict (layout, cap, lot size) | 24 per brand versus lots of 40 | Run stops often or overflows | T | Layout and lot sized together | #79 | SortSettings.max_stack 8, 3 pads per brand | tests/test_reject.py::test_the_default_stack_cap_is_8_per_pad_and_24_per_brand | results/area-11-edge-cases.md: sixty_cap8 45/52, 16 operator items | open #79 |
| I5 | Reject area full | Many non-phones | No destination | T | Stop | -914 no destination stop; owner decision | cell/sorting.py:no_destination stop (-914); G.REJECT_CAPACITY | tests/test_capacity_recheck.py::test_held_phone_with_no_destination_stops_with_the_vacuum_on_over_the_pick | results/area-4-capacity-recheck.md: 30 fake-arm cases | covered |
| I6 | Phone larger than the pad | Phablet, tablet | Overhang, stack topple | D | Size gate to reject | B20 | cell/unit_check.py:unit_trip (catalogue max size); no pad-size check | tests/test_unit_check.py::test_end_to_end_pair_trips_on_length | none | partial; filed #113 |
| I7 | Operator empties or adds to a pad mid-run | Normal operation | Count wrong; set-down from height or into a phone | D | Pad sensor before each set-down; a pause protocol | #24 plus a pause-and-recount protocol (N4) | SortSettings.stack_top_fn (not wired); no pause protocol | tests/test_guarded.py::test_stack_top_fn_is_the_planned_top | none | open #24 |

### J. Set-down and release

| ID | Failure mode | Cause | Effect | Sev | Mature cell | This cell needs | Handling | Test | Measured | Status |
|---|---|---|---|---|---|---|---|---|---|---|
| J1 | Stack height error | Count times thickness versus tilt, cases, thin phones | Press (81.8 N seen) or a drop from height | D | Measured top plus a short planned drop; guarded contact | pad_height (#24), 10 mm release drop, force backstop (off by default) | SortSettings.release_drop_mm, stack_top_fn, guarded_setdown (off by default) | tests/test_guarded.py::test_guarded_setdown_trips_early_and_records_the_contact | results/area-4-force-setdown.md: 3 of 32 pressed old vs 0 of 34 guarded | partial, open #24 |
| J2 | Stack leans or topples | Offsets accumulate; cap too high | Phones slide to the table | D | Low cap, flat pads | Cap 8 (no topple at 24 phones on one pad; 12 toppled) | SortSettings.max_stack 8; cell/run_audit.py toppled-stack check | tests/test_reject.py::test_the_default_stack_cap_is_8_per_pad_and_24_per_brand; tests/test_run_audit.py::test_toppled_stack | results/area-11-edge-cases.md: pads_full no topple at 24 phones on one pad | covered |
| J3 | Set-down xy error | Calibration, yaw | Stack lean | W | Per-pad place yaw; read-back | Per-pad yaw; landing within 1 mm in the sim; real number from arm day | cell/sorting.py:place_yaw_for; SortSettings.land_tolerance_mm | tests/test_sorting.py::test_pick_and_place_sets_down_at_the_chosen_yaw | results/area-4-motion.md: sort-bench 32 of 32 (sim only) | partial; filed #120 |
| J4 | Release sticks (phone stays on the cup after vacuum off) | Residual vacuum, static, soft case | Phone carried away or dropped later | D | Blow-off pulse; dwell; read-back | #73: lift 20 mm and stop; no blow-off in the tool (owner decision) | cell/sorting.py:release_checked; SortSettings.release_stuck_lift_mm (no blow-off) | tests/test_grip_release.py::test_vacuum_off_ok_but_read_back_still_holding_lifts_and_stops | results/area-4-grip-release.md: 32 fake-arm cases | covered |
| J5 | Early release during the final descent | Seal lost just above the stack | Drop from the carry height | D | Hold watched to the end | The hold watch on the set-down descent and the lift, not only the carry transits (missing in the sim too) | absent (hold watch only on carry transits; put_down descent not watched) | none | none | absent; filed #119 |
| J6 | Release at an unverified set-down | Timeout, refused line, no position read | Phone released in the air | D | No release without a verified arrival | #73 and #72: no vacuum-off without a verified set-down | cell/sorting.py:setdown_arrived, unverified_setdown; cell/guarded.py Outcome | tests/test_grip_release.py::test_set_down_that_times_out_off_target_leaves_the_vacuum_on; tests/test_sorting_refusals.py::test_unguarded_rejected_setdown | results/area-4-guarded-arrival.md: 31 fake-arm cases | covered |
| J7 | Phone bounces or slides off the pad after the drop | Tilted stack, slick surface | Stray by the pads; count wrong | W | Read-back of every set-down from the pad camera | Read-back today only for pads in the pile camera's view; cam2 read-back for the south pads | SortSettings.verify_view_margin_m (cam1 read-back only); no cam2 read-back | tests/test_sorting.py::test_placement_read_back_is_skipped_for_a_pad_outside_the_pile_cameras_view | results/area-11-edge-cases.md: fix 2, heap_covered 19/19 to 20/20 | partial; filed #120 |
| J8 | Set-down onto an unexpected object on the pad | Dropped phone, hand-placed phone | Press | D | Pad camera before the set-down | #24 | SortSettings.stack_top_fn (not wired); guarded_setdown off | tests/test_guarded.py::test_old_setdown_presses_into_a_messy_stack | none | open #24 |
| J9 | Set-down pose unreachable at the top of a stack | z reach at the outer arc | Refusal with the phone on the cup | T | Capacity sized to reach | pads_full scenario; refusal escalates to a stop | cell/motion_outcome.py:check (escalate, phone on the cup); place yaw retry | tests/test_sorting_refusals.py::test_refused_carry_tries_the_other_yaw_then_stops_holding | results/area-11-edge-cases.md: pads_full 23/23, 12-high stack reached | covered |
| J10 | Release read-back unknown | Vacuum read fails | Placed or not? | W | Mark the pad uncertain; look | #73 plus #97 wrist look; pad planned one higher | cell/sorting.py:_pick_and_place release_uncertain, SortResults.pads_uncertain (plan one higher) | tests/test_grip_release.py::test_unconfirmed_pad_plans_one_phone_higher_without_a_camera | results/area-4-grip-release.md: 32 fake-arm cases | partial, open #97 |
| J11 | Uncertain pads not counted toward the cap | Design choice | One over cap on a read fault | D | Count uncertain as occupied | Known gap in results/area-4-grip-release.md; decide | absent (pads_uncertain not counted against max_stack) | none | none | absent |

### K. Clean-up

| ID | Failure mode | Cause | Effect | Sev | Mature cell | This cell needs | Handling | Test | Measured | Status |
|---|---|---|---|---|---|---|---|---|---|---|
| K1 | Stray not found | Off the table, under the station, behind a stack | Phone lost | T | Full scan plus operator list | Wrist serpentine plus overhead; operator items; measured 1 to 5 left per run | cell/sorting.py:_cleanup_pass_body; cell/cleanup.py:scan_poses, strays_of | tests/test_cleanup.py::test_cleanup_finds_the_dropped_phone_and_sorts_it | results/area-11-edge-cases.md: dumped_spill 18 strays found, 7 re-sorted | covered |
| K2 | Placed phone taken for a stray, or a stray on a pad taken for placed | Position-only matching within 60 mm | Re-sort of a good phone, or a wrong phone counted as sorted | W | Pad camera inventory with brand check | Pad read-back by rectangle and height (area-11 fix 2); a brand check of pad phones | cell/cleanup.py:is_placement, on_pad_of (rectangle and height); no brand check | tests/test_cleanup.py::test_a_phone_on_a_pad_with_a_setdown_is_a_placement_wherever_on_the_pad_it_lies | results/area-11-edge-cases.md: fix 2, drop_30 clean-up stopped counting pad phones | partial; filed #108 |
| K3 | Clean-up continues after a controller fault | Old move helper | Many refused moves | D | First fault stops everything | #71 | cell/sorting.py:_cleanup_pass_body via check_move (#71) | tests/test_sorting_refusals.py::test_cleanup_stops_on_controller_error | results/area-4-refusal-policy.md: 37 fake-arm cases | covered |
| K4 | Scan path over the pads at a height below a full stack | Fixed scan height | Wrist camera hits a stack | D | Scan height above the highest known stack | Scan height tied to the tallest known stack plus margin (today a fixed 0.55 m camera height, ample at cap 8) | cell/cleanup.py:SCAN_CAMERA_HEIGHT_M 0.55 m fixed (far above a cap-8 stack), not tied to stack height | tests/test_cleanup.py::test_scan_poses_tile_the_work_area | none | partial; filed #114 |
| K5 | Operator list over-counts or double-counts | Accounting bugs | Operator trust lost | T | One inventory from one source | #81 | cell/sorting.py:_accounting | tests/test_cleanup.py::test_accounting_reconciles_to_the_expected_phones | results/area-11-edge-cases.md: clutter accounting OVER by 4 | open #81 |
| K6 | Clean-up with failed cameras reports a clean table | Frame failures silent | False "done" | W | Observation health in the result | #81 | cell/sorting.py:_cleanup_pass_body logs "overhead frame failed" only | none | none | open #81 |

### L. Envelope and safety

| ID | Failure mode | Cause | Effect | Sev | Mature cell | This cell needs | Handling | Test | Measured | Status |
|---|---|---|---|---|---|---|---|---|---|---|
| L1 | Arm or tool reaches the camera quad at 1.2 m | Transit poses, recovery moves | Camera destroyed | D | Planner ceiling plus controller boundary plus as-built check | #66 (three layers), PR #100, #76 | cell/link_watch.py:CeilingCheck (SimArm only, detection); docs/arm-day.md §D reduced boundary | tests/test_link_watch.py::test_ceiling_raises_when_asked | results/area-3-quad-ceiling.md: high40 peak 0.903 m, 0 of 179 cross | partial, open #66 |
| L2 | Arm hits the station box, cover or lights | Fixtures added after the clearance study | Collision | D | Every fixture declared to the planner and clearance study | Station and cover in the clearance check and the Viam world state | ViamArm.world_state (tables, frame pipes; no station); cell/obstacles.py live boxes; clearance-v1.py (frame) | tests/test_arm_viam.py::test_world_state_merges_live_boxes | results/area-5-viam.md: undeclared box cleared, planned 8 of 8 at 40 deg/s | partial; filed #121 |
| L3 | Person reaches into the cell during a run | Replenishing the pile, emptying pads | Contact with a moving arm or a flung phone | S | Zones, speed and separation per ISO/TS 15066, a pause button, light curtain or scanner | A pause protocol and a person-present rule (speed, zone); collision sensitivity and reduced mode (#37); owner decision | absent (docs/arm-day.md §D collision sensitivity, reduced mode) | none | none | open #37; filed #122 |
| L4 | Pinch between tool and stack or table | Set-down near a hand | Minor injury | S | Pause protocol | L3 | absent | none | none | absent; filed #122 |
| L5 | E-stop with the phone on the cup | Stop mid-carry | Vacuum valve default decides whether the phone falls | S | Normally-closed valve or policy; defined release | Owner decision on the valve and the policy; the software stop assumes the vacuum holds | cell/arm.py:emergency_stop (vacuum left as is); valve default is a hardware decision | tests/test_arm.py::test_emergency_stop_halts_and_needs_re_enable | none | sim-only |
| L6 | Power loss mid-grip | Supply failure | Phone drops wherever the arm is; brakes hold | D | Reservoir and check valve, or accept the drop and define where | Owner decision | absent (hardware decision) | none | none | sim-only |
| L7 | Vacuum supply lost mid-run | Compressor, hose | Every grip fails; held phone drops | D | Vacuum level sensor; stop on loss | A supply-level reading in the arm interface; stop with a reason | absent (no supply-level read in cell/arm.py) | none | none | absent; filed #105 |
| L8 | Controller collision detection trips | Contact, speed fault | Error standing | S | Stop, a person clears | #71 fault policy; auto_recover forced off on real arms | cell/motion_outcome.py:check; Arm.auto_recover_allowed False on RealArm/ViamArm/MirrorArm | tests/test_sorting.py::test_real_arm_never_auto_recovers_even_when_asked | results/area-11-edge-cases.md: controller_error loop stopped on error 31 | covered |
| L9 | Which layer refused a request is unknown | Local limits before the controller | False assurance about the controller's boundary | S | Record the refusing layer; manufacturer's procedure | #76 | none (client refusals in cell/arm.py not tagged by layer) | tests/test_arm.py::test_real_refuses_bad_units_before_sending | none | open #76 |
| L10 | Speed near people above the cobot limit | Payload, speed settings | Injury energy | S | Reduced mode, force limits | #37 stage 1 reduced mode; #76 | docs/arm-day.md §D (reduced max TCP 200 mm/s, joint 60 deg/s) | none | none | open #37 |
| L11 | Cable or hose wraps around joint 6 | Cumulative yaw turns | Camera cable or hose torn | D | Joint-6 range limited; unwind rule | Yaw short-way rule exists per move; a cumulative wrap limit on joint 6 | cell/arm.py:nearest_branch, wrist_half_turn (per move); no cumulative joint-6 limit | tests/test_arm.py::test_wrist_half_turn_flags_joint_4_or_6_turning_more_than_a_quarter | results/area-11-edge-cases.md: extreme_yaw 9/10 | partial; filed #123 |
| L12 | Phone falls off the table to the floor | Drop near the edge | Operator item; a foot | S | Carries inside the footprint; floor check | G2; operator item for off-table | cell/geometry.py:pad_layout; operator item for off-table strays | tests/test_cleanup.py::test_an_unreachable_stray_goes_to_the_operator | results/area-11-edge-cases.md: dumped_spill 1 off the table reported | partial |

### M. Sensors and feedback

| ID | Failure mode | Cause | Effect | Sev | Mature cell | This cell needs | Handling | Test | Measured | Status |
|---|---|---|---|---|---|---|---|---|---|---|
| M1 | Vacuum-lost event missed | Polling period, bit latency | Drop noticed late | D | Fast polling or an interrupt | HoldWatcher rate on the real arm measured against the SDK report rate | cell/arm.py:HoldWatcher (thread, not wired on real backends) | tests/test_hold_watch.py::test_hold_watcher_thread_fires_once_when_the_held_state_turns_false | none | sim-only (model in cell/arm.py:HoldWatcher); filed #119 |
| M2 | Stale frame | B14 | Pick at an old position | D | Timestamp gate | B14 | absent | none | none | absent; filed #110 |
| M3 | Overhead calibration drift | Bump, thermal | Systematic offset | W | Fiducial check | calib_off scenario (the wrist corrects the pile); A7 for the pads | WristDepthRefiner re-centre at the hover (pile only); no pad fiducial check | tests/test_sorting.py::test_moved_phone_is_trusted_to_the_wrist_and_rehovered | results/area-11-edge-cases.md: calib_off 12/14, 0 wrong pad (post75) | partial; filed #106 |
| M4 | F/T sensor drift or a frozen value | Zero offset, a stuck sample | False trip or a missed contact | D | Zero at start; sample counter check | Zeroing at every descent exists; staleness by sample presence only (known gap); a frozen-value check from the sensor's counter, measured on the bench | cell/guarded.py:guarded_descent zero each descent, stale_s staleness by sample presence; no counter check | tests/test_guarded_outcomes.py::test_a_dropout_shorter_than_the_staleness_window_is_tolerated | results/area-4-guarded-arrival.md: 31 fake-arm cases | partial; filed #124 |
| M5 | Camera disconnects mid-run | USB | Frames fail | W | Stop with observation health | #81; today "overhead frame failed" is logged | cell/sorting.py logs "overhead frame failed"; no health field | none | none | partial, open #81 |
| M6 | Controller disconnects | Network | Commands fail | S | Fault stops | #71 | cell/motion_outcome.py:check (disconnect is a fault, run stops) | tests/test_sorting_refusals.py::test_disconnect_on_the_hover_stops | results/area-4-refusal-policy.md: 37 fake-arm cases | covered |
| M7 | Position report lag | SDK report rate | Arrival checks mis-timed | D | Live reads with tolerance | Guarded arrival on live reads; latency probe | cell/guarded.py:_run live position reads; cell/sorting.py:read_tcp, at_mm | tests/test_guarded_outcomes.py::test_arrival_is_verified_by_a_live_position_read | results/area-4-guarded-arrival.md: 31 fake-arm cases | covered |
| M8 | Detector worker dies or times out | Process fault | Empty table reported | W | Health distinct from "no detections" | #81 | none (DetectorLoop worker failure not distinct from no detections) | tests/test_perception_detector.py::test_worker_stdout_guard_keeps_protocol_clean | none | open #81 |
| M9 | Time bases differ between camera and controller | Separate clocks | Freshness checks wrong | D | One clock, offsets measured | B14's gate uses one monotonic clock | absent | none | none | absent; filed #110 |
| M10 | Sim runs out of GPU memory in long runs | Renderer growth | Run dies | T | n/a to the real cell | #67 | cell/memwatch.py; cell/build.py:CameraRig mode auto (workaround) | tests/test_memwatch.py::test_running_switch_threshold_from_fraction | results/area-9-gpu-leak.md: high40 40 of 42 in 28.2 min, 8790 MiB flat | partial, open #67 |

### N. Operator interaction

| ID | Failure mode | Cause | Effect | Sev | Mature cell | This cell needs | Handling | Test | Measured | Status |
|---|---|---|---|---|---|---|---|---|---|---|
| N1 | Stop reason not actionable | A code, no instruction | Wrong recovery | S | Stop reason with the recovery step | #81; stop_reason text names the action | SortResults.stop_reason; cell/motion_outcome.py:ControllerError.stop_reason | tests/test_sorting_refusals.py::test_fault_mid_carry_stops_with_the_phone_held | results/area-4-refusal-policy.md: 37 fake-arm cases | partial, open #81 |
| N2 | Operator items inaccurate | Double counts | Trust lost | T | One inventory | #81 | cell/sorting.py:_accounting | tests/test_cleanup.py::test_accounting_counts_a_phone_never_seen_as_operator_not_seen | results/area-11-edge-cases.md: clutter accounting OVER by 4 | open #81 |
| N3 | Restart after a stop with the phone on the cup | Operator removes the phone by hand | Loop state wrong (reservation, count) | D | Defined recovery: remove, confirm, retreat, resume | A resume protocol: confirm the cup is empty by read and look, release reservations, retreat first | absent (reservations released on stop only within the process) | tests/test_capacity_recheck.py::test_reservation_released_on_stop | none | absent; filed #104 |
| N4 | Pad emptied mid-run | Normal operation | I7 | D | Pause, recount | I7 and L3 | absent | none | none | absent; filed #122 |
| N5 | Pile replenished mid-run | Normal operation | Scene changes under a moving arm; a hand in the pile | S | Pause protocol | L3; rescan triggers cover the scene, not the hand | cell/prescan_plan.py:TriggeredPrescan (scene only); no pause or hand rule | none | none | absent; filed #122 |
| N6 | Operator moves phones in the pile | Helping | Stale plan | T | Re-observe | Rescan triggers | cell/sorting.py:sort_pile overhead per round; cell/prescan_plan.py:TriggeredPrescan | tests/test_prescan_plan.py::test_target_changed_when_a_phone_lands_on_the_target | results/area-3-prescan-adaptive.md: triggered 20.0/16.0 good picks | covered |
| N7 | Wrong phone on a pad at the start | Hand sorting | Never seen | W | Pad inventory with brand | A9, K2 | absent (no pad inventory with brand) | none | results/area-11-edge-cases.md: wrong_on_pad 10/11, wrong phone seen only by truth | absent; filed #108 |

### O. Start, pause, resume and recovery

| ID | Failure mode | Cause | Effect | Sev | Mature cell | This cell needs | Handling | Test | Measured | Status |
|---|---|---|---|---|---|---|---|---|---|---|
| O1 | Pause mid-carry then resume | State 3 from Studio or a script | Move resumes with the hold unknown | D | Resume re-reads the hold and the pose first | Guarded descent treats paused as INTERRUPTED; a carry pause rule | cell/guarded.py (paused state is INTERRUPTED, guarded only); no carry pause rule | tests/test_guarded_outcomes.py::test_setdown_with_a_paused_controller_does_not_move_again | results/area-4-guarded-arrival.md: 31 fake-arm cases | partial; filed #122 |
| O2 | Resume from inside the pile or over a stack | After e-stop or stop | A4 | D | Retreat first | A4 | absent | none | none | absent; filed #104 |
| O3 | State lost across a stop (reservation, counts, uncertain pads) | Process restart | Overfill or press on restart | D | Persist pending state; reconcile on restart | #81 (interrupted run) plus persisted pad state | none (state in memory only) | none | none | open #81; filed #104 |
| O4 | Restart with pads holding phones but counts at zero | Process restart | Set-down into a stack | D | Pad camera inventory | A9, #24 | cell/pad_height.py (not wired at start) | none | results/area-11-edge-cases.md: pads_preloaded 9/11 | open #24; filed #108 |
| O5 | Automatic error recovery on the real arm | Development convenience | Arm re-enables after a collision | S | Never on hardware | auto_recover forced off on real backends | cell/sorting.py:will_auto_recover; RealArm.auto_recover_allowed False; ViamArm/MirrorArm unless sim | tests/test_sorting.py::test_backend_flags_for_auto_recovery | results/area-11-edge-cases.md: controller_error stopped on error 31, left standing | covered |
| O6 | Run budget or timeout cuts a pick mid-carry | Scenario wall budget, SIGTERM | Phone on the cup at exit | D | Finish the pick, then stop | Budget checked only between picks (true for the wall budget; the SIGTERM handler raises wherever the arm is) | scenario-v1.py WallBudget on "RESULT pick" log lines (between picks); signal handler can also raise it | none | results/area-11-edge-cases.md: high40@prescan CUT SHORT at 1380 s | partial; filed #125 |

### P. Sim-to-real gap, by stage

| ID | Failure mode | Cause | Effect | Sev | Mature cell | This cell needs | Handling | Test | Measured | Status |
|---|---|---|---|---|---|---|---|---|---|---|
| P1 | Seal physics: the sim seals on any surface, any tilt within an assumed limit | Surface-gripper model | Grip rates and the defer threshold unvalidated | D | Measure seal versus tilt and surface | Bench B (#13), then set the seal model from it | cell/tilt_pick.py:seal_fraction (assumed 4.8/10.4 deg); cell/arm_sim.py seal_fail_rate | tests/test_tilt_pick.py::test_seal_model | results/area-4-tilt-pick.md: stiff-cup seal limits assumed, not measured | sim-only (model in cell/tilt_pick.py) |
| P2 | Depth: Gaussian noise on perfect depth, no holes | Noise model | Covered test, heights and pad tops untested on real depth | W | Measure holes and bias | Bench A (#12), #11 noise fit, #20 rerun | cell/depth_noise.py:realsense_like (Gaussian plus edge and random holes) | tests/test_depth_noise.py::test_noise_statistics_on_a_flat_table | results/area-2-data.md: RealSense-like D435/D405 profiles | sim-only (model in cell/depth_noise.py); filed #109 |
| P3 | Frames on demand with no latency | Renderer | Freshness never tested | D | Measure latency | B14 | absent (frames rendered on demand, no latency model) | none | none | sim-only |
| P4 | Vacuum bit instant and exact | SimArm | Weak seals never modelled | D | Measure switch threshold and delay | F2 | cell/arm_sim.py:get_vacuum_gripper (instant bit) | tests/test_grip_release.py::test_grip_state_from_the_vacuum_reading | none | sim-only (model in cell/arm_sim.py) |
| P5 | Controller timing and limits differ (servo enable, C60, stop latency) | Docker simulator | Caps and timings may not hold | D | Re-measure on the real controller | #37, #38; area 6 step 5 | Docker controller via cell/arm_mirror.py; docs/arm-day.md §I re-measure | none | results/area-4-motion.md: C60 near 1000 mm/s on the Docker controller | sim-only |
| P6 | Phones are rigid boxes | Stand-ins | Cables, cases, cracks, lit screens absent | W | Real lots | B9 to B11, B19; #33 | cell/scenarios.py clutter, thin, stuck_pair (rigid boxes) | tests/test_scenarios.py::test_clutter_layout_has_one_of_each_and_they_do_not_overlap | none | sim-only (model in cell/scenarios.py) |
| P7 | Table flat, level, seamless | Model | Sag and seam change heights | D | Measure as built | #39 | cell/geometry.py flat tables; ViamArm TABLE_TOP_MARGIN_MM | none | none | sim-only |
| P8 | Lighting as modelled | Canopy light model | Glare and exposure differ | W | Real frames under the real cover | Camera day; glare scenarios as the sim bound | cell/scenarios.py glare, glare_hard, dim lamps | tests/test_scenarios.py::test_lamp_is_one_directional_light_leaning_off_vertical | results/area-11-edge-cases.md: glare_hard 8/12 (post75) | sim-only (model in cell/scenarios.py) |
| P9 | Identity and counts from the simulator | Scorer truth in the loop | Behaviour the real cell cannot reproduce | W | Deployable inputs only | #80, #89 | cell/loop_detector.py:DetectorLoop.identify; arm.gripped_object (sim truth) | tests/test_sorting.py::test_identify_hook_maps_the_held_prim_to_a_detection | none | open #80 |
| P10 | F/T sensor noiseless and instant | Sensor model | Trip thresholds untested | D | Measure noise and latency | Bench with the sensor zeroed; #38 | cell/arm_sim.py:get_ft_sensor_data (no noise, no filter) | tests/test_force_sim.py::test_static_load_reads_its_weight_within_the_resolution | results/area-4-force-setdown.md: sim sensor only | sim-only (model in cell/arm_sim.py); filed #124 |
| P11 | Tool dimensions assumed (F/T height, stalk) | Not measured | Every height off | D | Measure on arrival | FT_SENSOR_HEIGHT_M on arrival; A2 | cell/tools.py:FT_SENSOR_HEIGHT_M = None; tool length assumed 95 mm | tests/test_tools.py::test_four_bench_tools_and_the_default_cup | none | sim-only (model in cell/tools.py); filed #103 |

### Q. Handled in the tree but not in the first draft of the map

Found by the cross-reference; listed so the map holds every behaviour the loop has.

| ID | Failure mode | Cause | Effect | Sev | Mature cell | This cell needs | Handling | Test | Measured | Status |
|---|---|---|---|---|---|---|---|---|---|---|
| Q1 | Motion adapter changes the target or masks a failure | Relative moves adding the pose twice; a False response read as success | Wrong target, false success | D | Validate the resolved target; propagate failure | As fixed in #74 | cell/arm_real.py, cell/arm_viam.py, cell/arm_mirror_viam.py relative moves (omitted fields zero, finite check, resolved target, explicit False as error) | tests/test_arm_adapters_relative.py | results/area-5-adapter-contract.md: reviewer cases 18 failed/8 passed to 15/11, 28 new offline cases | covered |
| Q2 | Bad units or non-finite values sent to the controller | Radians, NaN | Unpredictable motion | D | Client-side refusal before dispatch | Contract-level checks | cell/arm.py:check_pose_args, check_joint_args (units, finiteness, JOINT_LIMITS_850_DEG, TCP_LIMITS_850_MM) | tests/test_arm.py::test_real_refuses_bad_units_before_sending | results/phase-2-sorting.md (contract tests against the Docker controller) | covered |
| Q3 | Servo-mode Cartesian speed fault (C60) through Viam | Module streams at the asked joint speed | Transit aborted mid-move | T | Cap below the measured limit | Cap at 60 deg/s | cell/arm_viam.py:ViamArm.MAX_SERVO_DEG_S 60; ViamMirrorArm.MAX_TRANSIT_DEG_S | tests/test_arm_viam.py | results/area-4-motion.md: 60 deg/s never tripped in 72 legs, 70 once, 80 and up as a rule | covered |
| Q4 | Implausible F/T trip overwrites the pad record | Glitch or over-range sample | Stack height corrupted | D | Plausibility bound on trips | Keep the record on an implausible trip | SortSettings.implausible_trip_mm, ft_capacity_n; cell/sorting.py:put_down trip handling | tests/test_guarded.py::test_implausible_trip_keeps_the_record | results/area-4-force-setdown.md (trips logged, record kept) | covered |
| Q5 | Undeclared object in the cell (a box, a hand) on a planned path | Scene differs from the drawing | Collision | S | Live obstacles to the planner | Live obstacles from the overhead cloud (Viam path only) | cell/obstacles.py; cell/arm_viam.py:ViamArm.refresh_live_obstacles (Viam planner only, not the SDK path) | tests/test_obstacles.py | results/area-5-viam.md: undeclared box found within 1 mm and routed over; 47 to 50 ms a refresh; 8 of 8 at 40 deg/s | partial |
| Q6 | Wrist estimate or region outside the image | Phone at the view edge | Crash | T | Skip and count | Skip and count (area-11 fix 1) | cell/perception_vision.py wrist estimate outside the image skipped and counted | tests/test_perception_vision.py::test_wrist_estimate_outside_the_image_is_skipped_and_counted | results/area-11-edge-cases.md fix 1: reach_edge 8/8, dumped_spill 24/25 after the fix (both crashed before) | covered |
| Q7 | Damage goes unnoticed in long runs (penetration, press, topple, fling) | No post-run check | Wrong numbers trusted | D | Automatic post-run audit | Auditor flags to issues | cell/run_audit.py (AUDIT=1): penetration, displacement, topples, force, press, release impact, ceiling, controller faults | tests/test_run_audit.py | results/area-10-run-audit.md: one deduplicated run-audit issue per flagged run | covered |
| Q8 | Two jobs drive the arm, the camera or the GPU at once | Parallel sessions | Collisions, corrupt timings | D | Resource locks | Lock scripts with fair queueing | cell/locks.py; scripts/with-gpu-lock.sh, with-camera-lock.sh, with-controller-lock.sh | tests/test_locks.py | results/area-10-hygiene.md (protocol); CLAUDE.md lock rules | covered |
| Q9 | Set-down wait times out with the TCP already there | Sim settle on a stack | False failure, no release | T | Arrival by position, not by the wait | Arrived within 5 mm on timeout | SortSettings.setdown_arrived_mm 5 mm; cell/sorting.py:setdown_arrived | tests/test_grip_release.py | results/area-4-motion.md: 32 of 32 with the arrived-on-timeout rule (2 of 32 failed before) | covered |
| Q10 | Marginal thickness refusal at the unit check | Thickness within 1 mm of the limit | A good phone rejected | W | One set-back, then reject | One set-back first | cell/unit_check.py:marginal; cell/sorting.py unit route | tests/test_reject.py::test_a_marginal_thickness_refusal_gets_one_set_back_first_then_reject | results/area-11-edge-cases.md Reject area: stuck_pair 6/6, both pairs in reject | covered |

---

## 3. What the bench day must prove

Rows whose handling cannot be known from the sim. The bench day is the cameras and the cup; the arm rows wait for arm
day but are listed so the measurement plan is complete.

| Row(s) | What to measure on the bench | What it decides |
|---|---|---|
| B2, P2 | D435 depth on a flat board, 10 phones, dark glossy screens and black backs: missing-pixel fraction inside the phone's box, height error and edge bias per surface, at 1.2 and 1.64 m (bench A, #12) | The hole model in the depth noise; the minimum valid-pixel fraction for the covered test and pad_height; the mounting height (#43) |
| B14, M2, P3 | Camera pipeline latency: frame timestamp against wall time through the RealSense module and Viam; frames per second at 1280x720 | The frame-age gate's threshold |
| B1, B17, B18 | Saturation fraction on glossy screens under the lit cover with fixed exposure; a grey reference patch across an hour | Exposure settings; the per-frame light check |
| B15 | Depth-to-colour alignment on the calibration board | The 87 versus 69 deg question |
| A7, D7, M3 | Fiducial repeatability: the same markers across re-mounts and an hour of warm-up | The start-of-shift tolerance |
| E3, F1, F2, P1, P4 | DP-30 seal against tilt (0 to 20 deg), on glass, cracked glass, a case, a curved back, with the held bit's threshold and delay against lift force (bench B, #13; needs the gripper, #41) | The seal model, the defer threshold, the vacuum margin rule, the carry acceleration cap |
| J4 | Release behaviour: does the phone leave the cup within the dwell on vacuum off, on glass and on a case | Whether a blow-off valve is needed |
| A2, P11 | F/T sensor and tool heights with a caliper | FT_SENSOR_HEIGHT_M and the TCP record |
| M4, P10 | F/T sensor noise and sample counter at rest and under a known load (arm day) | Trip thresholds; the staleness check |
| A8, L9, L10, P5 | Controller safety settings read back; which layer refuses a boundary request; stop latency on set_state(4) (#38); reduced-mode speeds (#37) (arm day) | The envelope rows and the force-guard timing |
| M1, G1 | SDK report rate for the vacuum bit and the hold watcher's loop period on the real arm (arm day) | Drop detection latency |

---

## 4. Owner decisions

One question each, in priority order, each with its options. These are management choices, not engineering work.

1. **People in the cell (L3, N4, N5).** How do people and the cell share the table while it runs? Options: (a) the
   cell runs only with nobody at the table, and a pause button stops the arm before anyone reaches in (pile and pads
   serviced only in pause); (b) the cell keeps running at reduced cobot speed with the 850's collision detection as the
   protection, and people may reach in; (c) a light curtain or area scanner on the operator side that pauses the arm.
   The answer sets the speed caps, the pause protocol and whether rows L3 to L5 need hardware.
2. **E-stop and power loss with a phone on the cup (L5, L6).** Which vacuum valve behaviour? Options: (a) normally
   closed, the phone stays on the cup until a person releases it; (b) the phone drops on stop, and the carry path is
   kept over the table only; (c) a reservoir and check valve that hold the vacuum for a defined time. The software stop
   policy assumes (a) today.
3. **A software floor (E8).** Add a z floor per region (table top and pad surface minus a margin) in the arm wrappers
   alongside the #100 ceiling, so a low height estimate is refused before the controller sees it? Options: yes before
   arm day; or rely on the controller's boundary plus the force guard.
4. **The vacuum signal (F2).** Does the tool get a vacuum level reading (analog sensor or the gripper's own level if
   it reports one) in addition to the held bit? Options: yes, and the lift requires a margin; or the bit alone, with
   the carry acceleration capped to what bench B shows the weakest passing seal survives.
5. **Blow-off (J4).** If bench B shows phones sticking to the cup after vacuum off, add a blow-off valve to the tool?
   Options: yes; or keep the #73 behaviour (lift 20 mm and stop for a person).
6. **Pad reality (I3, I7, J7, O4).** Before the first real set-down, is the pad camera measurement (#24) required for
   every set-down, or may the count-times-thickness estimate with the force guard carry the first lots? Options: #24
   first; or the force guard on and #24 after.
7. **Cables, cases and powered phones (B9, B10, B19).** Does the upstream process remove cables and power phones off
   before the pile reaches the cell? Options: yes, and the cell only has to detect and refuse the stragglers; or no,
   and the cell needs cable detection, cased-phone training data and lit-screen crops before the mixed lot.
8. **Resume protocol (N3, O2, O3).** After a stop with the phone on the cup, what does the operator do and how does
   the loop learn it? Options: (a) the operator removes the phone by hand, presses resume, the loop confirms an empty
   cup by read and wrist look, retreats vertically, releases the reservation and continues; (b) the operator releases
   the phone through the console over a pad and the loop counts it; (c) every stop ends the batch and the next run
   starts from a pad inventory.
9. **Uncertain pads and the cap (J11).** Count an unconfirmed release toward the pad's cap (a pad may stop one phone
   early on a read fault) or not (a pad may hold one over the cap)? The tree does not count it.
10. **Oversize objects (B20, I6).** Phones longer than the pad (0.17 m) or wider than the cup can handle: reject area,
    or a separate oversize pad?
11. **Clean-up brand check (K2).** May the clean-up re-sort a phone found on a pad whose brand does not match the pad,
    or only report it? Re-sorting needs the pad camera to classify; reporting is what the loop does today.

---

## 5. Proposed working rule for CLAUDE.md

Add under "Working rules":

> **Failure-mode map (added 2026-12-20).** `docs/fmea-review-2026-12-20.md` is the map of what can go wrong at each
> stage of the loop and what the cell does about it. No new loop behaviour (a new handler, policy, stop reason,
> retry, guard, default change or recovery path in `cell/sorting.py`, `cell/cleanup.py`, `cell/guarded.py`,
> `cell/capacity.py`, `cell/motion_outcome.py` or the arm wrappers) is written without its row in the map: find the
> row, or add one with stage, failure mode, cause, effect, severity, mature-cell handling and what this cell needs,
> then fill the handling, test and measured columns when the change lands. A PR that changes loop behaviour names
> its row IDs in the description. A results file that measures a row cites the row ID. When a scenario or a real run
> shows a failure with no row, the row is added before the fix, so the map stays the place where challenges are
> listed before they are met. The map is reviewed against the tree before every hardware day.

Also proposed (not made here): PLAN.md's "Decisions needed" list gains the eleven questions of section 4, and
docs/bench-day.md (#10) takes section 3 as its measurement list.

---

## 6. Issues filed from this review

| Issue | Rows | Title | Labels |
|---|---|---|---|
| #103 | A2, P11 | area-5: start-up read-back of the TCP offset and payload against cell/tools.py; refuse to run on mismatch | area-5 area-6 agent-ok |
| #104 | A4, O2, N3, O3 | area-4: retreat first at start and after any stop: read the pose, lift straight up to the carry height, then transit; resume protocol after a stop with the phone on the cup | area-4 |
| #105 | A5, L7 | area-8: vacuum self-test at start: held bit must read off in free air and on when sealed on a test pad; stop with a reason otherwise | area-8 area-6 needs-bench |
| #106 | A7, D7, M3 | area-3: fixed fiducials on the table checked against the calibration at start and after every stop (overhead and wrist); refuse past a tolerance | area-3 area-6 needs-bench |
| #107 | A8 | area-5: start-up read-back of the controller's safety configuration (mode, collision sensitivity, reduced mode, boundary) against docs/arm-day.md section D; refuse on mismatch | area-5 area-6 needs-bench |
| #108 | A9, O4, N7, K2 | area-3: pad inventory at start from the pad camera: seed the stack counts, flag pre-existing phones and brand mismatches, instead of starting every pad at zero | area-3 area-4 needs-gpu |
| #109 | B2, P2 | area-2: a hole model in the depth noise (missing pixels on dark glossy surfaces) and a minimum valid-pixel fraction before any height, covered test or pad top is trusted | area-2 area-3 agent-ok |
| #110 | B14, M2, M9 | area-3: a frame-age gate in the perception calls: every frame carries a sensor time, and a frame older than the end of the last motion is discarded and re-captured | area-3 area-5 agent-ok |
| #111 | B1, B17, B18 | area-6: fixed manual exposure and gain in the camera configs, recorded with every frame, plus a per-frame light check (saturation fraction per box, a grey reference patch) | area-6 area-3 needs-bench |
| #112 | B9, B10, B11, B19 | area-2: cased phones, cracked screens, plugged cables and lit screens as stand-ins in the catalogue, the writer and the scenarios; cable detection at the wrist | area-2 area-1 area-3 needs-gpu |
| #113 | B20, I6 | area-4: a size gate in the destination check: objects longer than the pad or wider than the cup can hold go to the reject area, never to a brand pad | area-4 agent-ok |
| #114 | B21, D8, G4, C8, K4 | area-4: hover, carry, approach and clean-up scan heights from the pile top and the tallest known stack plus the held phone's hang, instead of the fixed 150 mm hover_mm | area-4 needs-gpu |
| #115 | D6, H5 | area-3: a per-frame quality check for the wrist and station cameras (mean, contrast, valid-depth fraction) with an operator alarm, so a dirty or dark camera does not skip every pick silently | area-3 agent-ok |
| #116 | E4 | area-3: choose the grip point on the flat part of the face, away from the camera bump, buttons and the edge, instead of the box centre | area-3 area-8 needs-gpu |
| #117 | E6 | area-4: a clearance check of the tool body along the descent from the wrist depth, so a neighbour sticking up next to the target is seen before the tool hits it | area-4 area-3 needs-gpu |
| #118 | E8 | area-4: a software z floor per region (table top and pad surface minus a margin) in the arm wrappers, alongside the #100 ceiling; the TCP limit today allows -400 mm | area-4 area-5 agent-ok |
| #119 | G1, J5, M1 | area-5: wire HoldWatcher on RealArm, ViamArm and MirrorArm (the vacuum held bit during every carry) and on the set-down descent; measure the loop period against the SDK report rate | area-5 area-4 agent-ok |
| #120 | J7, G8, J3 | area-3: read back every set-down from the pad camera (cam2): phone on the pad, yaw, stack top; today only pads in the pile camera's view are read back | area-3 area-4 needs-gpu |
| #121 | A3, L2 | area-7: the station box and the lit cover in the clearance study and in the Viam world state, with every fixture added since clearance-v1 | area-7 area-5 needs-gpu |
| #122 | L3, L4, N4, N5, O1 | area-4: a pause protocol and a person-present rule: pause before anyone reaches in, resume re-reads the hold and the pose, speed cap while a person is at the table | area-4 area-6 |
| #123 | L11 | area-4: a cumulative wrap limit on joint 6 so the wrist camera cable and the vacuum hose cannot wind up over many yaw turns | area-4 agent-ok |
| #124 | M4, P10 | area-4: F/T sensor staleness by sample counter, not sample presence; zero at start with a plausibility check | area-4 needs-bench |
| #125 | O6 | area-11: a run budget or external stop request ends the run between picks only; a pick in flight is finished (set-down or stop with the phone on the cup), never cut mid-carry | area-11 agent-ok |
| #126 | E5, F1 | area-4: re-image at the hover before the in-pick retry; today the retry descends 1.5 mm lower with no new look | area-4 agent-ok |
| #127 | H3 | area-1: an empty-box reference frame for the station so a phone lying in the box is not read as the carried one | area-1 agent-ok |

Rows already carried by an open issue are cited in the map and got no new issue: #85 (A6), #39 (A10), #89 (B8, F6,
F7, H10), #57 (C3), #32 (D9), #49 (F9, G3, H6), #66 and PR #100 (G6, L1), #76 (L9, L10), #55 (H4), #98 and PR #99
(I1), #79 (I4), #24 (I3, J1, J8, O4), #81 (K5, K6, M5, M8, N1, N2, O3), #37 (L10, P5), #38 (P5, P10), #19 and #82
(H1, H8), #80 (P9), #12 (B2, P2), #13 (E3, F1, P1), #33 (P6), #67 (M10), #11 and #20 (P2).
