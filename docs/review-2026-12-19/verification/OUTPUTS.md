# Outputs on e19d334, 2026-12-20T00:02Z

## pytest cases
24 failed, 2 passed, 1 warning in 0.26s

## clearance-check-v1.py
Clear scene phone present (fixture) False pick_order calls 2
   returns, successes, cleanup, operator list, accounting = (0, 0, False, [], {})
   RESULT stop: perception offers 0 phones, 0 out of tries, 0 held as covered, 0 in a zone
Phone undetected twice phone present (fixture) True pick_order calls 2
   returns, successes, cleanup, operator list, accounting = (0, 0, False, [], {})
   RESULT stop: perception offers 0 phones, 0 out of tries, 0 held as covered, 0 in a zone
Phone offered but wrist says covered phone present (fixture) True pick_order calls 2
   returns, successes, cleanup, operator list, accounting = (1, 0, False, [], {})
   RESULT stop: perception offers 1 phones, 0 out of tries, 1 held as covered, 0 in a zone
Undetected with expected count set to one phone present (fixture) True pick_order calls 2
   returns, successes, cleanup, operator list, accounting = (0, 0, True, ['not seen'], {'N': 1, 'placed': 0, 'operator': 1, 'unaccounted': 0, 'over': 0, 'operator_not_seen': 1})
   RESULT accounting: N 1 = placed 0 + operator 1 (not seen 1) + unaccounted 0; reconciles
No offers and forced cleanup with failed cameras phone present (fixture) True pick_order calls 2
   returns, successes, cleanup, operator list, accounting = (0, 0, True, [], {})
   RESULT clean-up: 16 poses planned, 16 flown (0 refused), 0 frames, 0 wrist and 0 overhead detections, 0 strays, 0 re-sorted, 0 false detections; scan 0 s, clean-up 0 s
   scan frames received 0 of 16
The loop returned in all five cases. None of these outputs certifies clearance.

## identity-check-v1.py
Intended candidate    ok=True
Z 150 mm -> Z 10 mm -> vacuum on -> Z 150 mm -> Z 150 mm -> Z 12 mm -> vacuum off -> Z 150 mm
Simulator identity hook    ok=True
Z 150 mm -> Z 10 mm -> vacuum on -> vacuum off -> Z 8.5 mm -> vacuum on -> Z 150 mm -> Z 150 mm -> Z 12 mm -> vacuum off -> Z 150 mm

## saved_runs.py
Station study, 5 x 10 simulated phones per condition, existing pad criterion
nostation correct by seed {300: 5, 301: 8, 302: 6, 303: 5, 304: 2} total 26 unknown 24 wrong 0 off pad 0
station correct by seed {300: 9, 301: 9, 302: 10, 303: 10, 304: 9} total 47 unknown 2 wrong 0 off pad 1
Saved sixty-phone scenarios from different revisions. Descriptive comparison only.
sixty a86035f input 60 OKs 63 distinct held IDs 59 repeated IDs {'/World/phones/phone_05': 2, '/World/phones/phone_36': 2, '/World/phones/phone_01': 2, '/World/phones/phone_53': 2} matching zone 41 unknown 9 including correct other 10 stray 9 left 1 operator items from final states 19
sixty_cap8 b2565fa input 60 OKs 45 distinct held IDs 45 repeated IDs {} matching zone 37 unknown 9 including correct other 8 stray 0 left 14 operator items from final states 23
Additional mixed-feed and spill cases, one saved run each
clutter b5043b0 N 10 matching zone 6 unknown 0 wrong 0 left 4 fell 0 re-sorted 1 non-phones 5 non-phone grips {'/World/clutter/phone_case': 2, '/World/clutter/cable_coil': 1, '/World/clutter/flat_box': 3, '/World/clutter/charger': 1} distinct non-phones gripped 4
dumped_spill 44b3d02 N 40 matching zone 29 unknown 1 wrong 0 left 9 fell 1 re-sorted 7 non-phones 0 non-phone grips {} distinct non-phones gripped 0

## high40_audit_v1.py
off seed OK pad unknown wrong correct rows lines omitted set_backs covered_saved covered_log lines/OK
100 14 14 2 0 12 58 59 1 1 0 44 4.214285714285714
101 17 17 3 0 14 47 50 3 3 0 30 2.9411764705882355
102 19 19 1 0 18 37 39 2 2 0 18 2.0526315789473686
mean 16.667 16.667 2 0 14.667 47.333 49.333 2 2 0 30.667 3.069
total 50 50 6 0 44 142 148 6 6 0 92
every seed OK pad unknown wrong correct rows lines omitted set_backs covered_saved covered_log lines/OK
100 16 17 2 0 15 25 28 3 3 0 8 1.75
101 10 10 0 0 10 27 29 2 2 0 17 2.9
102 14 14 2 0 12 20 21 1 1 0 6 1.5
mean 13.333 13.667 1.333 0 12.333 24 26 2 2 0 10.333 2.05
total 40 41 4 0 37 72 78 6 6 0 31
trig seed OK pad unknown wrong correct rows lines omitted set_backs covered_saved covered_log lines/OK
100 15 16 3 0 13 40 43 3 3 0 23 2.8666666666666667
101 16 16 2 0 14 33 37 4 4 0 17 2.3125
102 17 17 0 0 17 33 37 4 4 0 16 2.176470588235294
mean 16 16.333 1.667 0 14.667 35.333 39 3.667 3.667 0 18.667 2.452
total 48 49 5 0 44 106 117 11 11 0 56

## test_viam_frame_consistency.py (Viam review, 03faae7)
=========================== short test summary info ============================
FAILED docs/review-2026-12-19/verification/test_viam_frame_consistency.py::test_combined_vision_response_uses_one_frame
1 failed, 1 warning in 0.32s
