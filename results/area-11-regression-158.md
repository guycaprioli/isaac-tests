# Issue #158: per-pick log diff, a39abbe against 62a1eda, high40 and heap_covered, pre-scan off, seeds 101 to 103

CPU only. No GPU, camera or arm run, no scenario run: the logs of the two cloud-lane queues, read from the main checkout's
`logs/`, and the JSON next to them in `results/scenarios/`. Script: `logdiff-v1.py` (root; there is no `experiments/` yet).
Commands that produced every number below:

```
python3 logdiff-v1.py --batch /home/guy/code/isaac-tests/logs --names a39abbe,62a1eda            # all six pairs, summed
python3 logdiff-v1.py A.log B.log --names a39abbe,62a1eda --table                                # one pair, per-pick table
```

Logs compared (a39abbe side, then 62a1eda side), all under `logs/`:
`scenario-{high40,heap_covered}@hs-canada-1-10{1,2,3}.log` and
`scenario-{high40,heap_covered}@off@t62a1eda-3300@hs-canada-1-10{1,2,3}.log`. Run JSON: `results/scenarios/<same tag>.json`.

## What the two sides are (three corrections to the brief)

1. **Not the same pad layout.** The a39abbe logs print `zones brand ['apple', 'samsung', 'google', 'motorola', 'other',
   'unknown']`: one pad per brand on one arc (radius 0.65 m), no reject area, no stack cap. The 62a1eda logs print 18 brand
   pads plus `reject`: three pads per brand, the first pad of each brand on an inner arc at 0.46 m from the base, stack cap 8
   (`cell/geometry.py` at 62a1eda: `INNER_PAD_RADIUS = 0.46`, `OUTER_PAD_RADIUS = 0.70`; at a39abbe `pad_layout()` gives
   radius 0.65 for every pad). So the comparison spans merge #2 in full.
2. **One baseline run is not on a39abbe.** `results/scenarios/heap_covered@hs-canada-1-101.json` has `git: 6ff0b5a` (the
   later rerun of that seed, 20 commits of code after a39abbe, still before the reject area); the other five baseline runs
   say `a39abbe`.
3. **The summary column "operator items" is a count of end states, not of the loop's operator list.** `summarize_outcome` in
   `cell/scenarios.py` sums phones on an unknown pad + strays + held + left + loose clutter + lone phones in the reject area.
   On a39abbe it is therefore the phones sorted to the single unknown pad (10 over six runs); on 62a1eda that term is 5 and
   three other terms appear. The `RESULT operator:` list (clean-up and loop failures, 22 items in seed 103) is a different count.

Per-pick comparison is by position, not by phone: the pile at the start is identical (same seed, same first-frame
detections: seed 103 both 21 detections, 19 within 50 mm, 24 boxes), but the detection ids (`cam1:boxN`) differ from the
first pick on, so no row is "the same phone".

## End state per run

| scene, seed | tree | picks ok/attempted | skipped | placed | left | strays | unknown | lone in reject | operator |
|---|---|---|---|---|---|---|---|---|---|
| high40 101 | a39abbe | 41/41 | 50 | 40 | 0 | 0 | 2 | 0 | 2 |
| high40 101 | 62a1eda | 33/41 | 56 | 30 | 0 | 8 | 1 | 2 | 11 |
| high40 102 | a39abbe | 42/45 | 21 | 40 | 0 | 0 | 1 | 0 | 1 |
| high40 102 | 62a1eda | 35/43 | 39 | 29 | 4 | 3 | 0 | 4 | 11 |
| high40 103 | a39abbe | 38/44 | 16 | 40 | 0 | 0 | 4 | 0 | 4 |
| high40 103 | 62a1eda | 17/25 | 88 | 17 | 21 | 0 | 1 | 2 | 24 |
| heap_covered 101 | 6ff0b5a | 20/22 | 9 | 20 | 0 | 0 | 0 | 0 | 0 |
| heap_covered 101 | 62a1eda | 18/20 | 20 | 19 | 0 | 0 | 1 | 1 | 2 |
| heap_covered 102 | a39abbe | 20/22 | 6 | 20 | 0 | 0 | 1 | 0 | 1 |
| heap_covered 102 | 62a1eda | 16/23 | 11 | 16 | 2 | 2 | 1 | 0 | 5 |
| heap_covered 103 | a39abbe | 20/21 | 13 | 20 | 0 | 0 | 2 | 0 | 2 |
| heap_covered 103 | 62a1eda | 19/23 | 14 | 18 | 0 | 0 | 1 | 2 | 3 |

Extra operator items, 56 against 10 over the six pairs, by end state: **left 27** (0 before), **strays 13** (0 before),
**lone phone in the reject area 11** (0 before: the area did not exist), unknown pad 5 (10 before). High40 alone: 46 =
left 25 + strays 11 + lone in reject 8 + unknown 2.

Outcome strings (`.` ok, `R` reject, `c` covered skip, `m` moved at the second look, `n` not seen, `d` tilt deferred, `s`
set back, `D` dropped, `G` descent gate closed, `r`/`g`/`f` reach, no grip, other), loop then clean-up:

```
high40 101 a39abbe  loop[......c.ccs.cc..c..cc.c..s.c.cs.c.c.cc.cc.ccs.cc.cccc.ccc.ccc.cc.ccc.cc.cccc.ccc.c.s..] clean-up[c.c....nn.]
high40 101 62a1eda  loop[..cm.mccDRmc.ccD.Dccmc.mcc.c...cc.c.m.cc.c.ccmRccD.ccc.Gcc..cc.cc.c.cccDc..cc.mmm.....] clean-up[nmm.nnDcmDc]
high40 103 a39abbe  loop[ccc.ccccc.cccs.cs..fcc.c..ssr...............c...............] clean-up[]
high40 103 62a1eda  loop[ccmn.GnGmccDccdmccm.cGdcDmcmcmc.c.m..ccc.mmcc.mmmmcccccmccmcccDmRcc.ccmcc.cc.ccccccc.m] clean-up[n..cRcmcccmmcmGcccccmmccc.D]
heap_covered 101 6ff0b5a loop[.cc.ccc.s.......c.cc.c...s.....] clean-up[]
heap_covered 101 62a1eda loop[.c.cc.cc.cm.mc.cmcc.cc.f...D.m.mmm.m] clean-up[....]
```

Summed over the six pairs (all picks, loop and clean-up; `logdiff-v1.py --batch`):

| outcome class | a39abbe side | 62a1eda |
|---|---|---|
| ok | 181 | 128 |
| ok-reject | 0 | 10 |
| skip, covered at the hover | 113 | 152 |
| skip, second look moved or another phone | **0** | **64** |
| skip, not seen at the hover | 2 | 8 |
| skip, tilt deferred | 0 | 4 |
| set back in the pile (not one phone) | 17 | 1 |
| dropped in transit (pad transit / after lift) | **0** | **25 / 2** |
| descent gate closed | **0** | **6** |
| other failures (no grip, reach, other) | 2 | 3 |

## (a) Where the runs first diverge

| pair | first pick whose outcome class differs | a39abbe | 62a1eda |
|---|---|---|---|
| high40 101 | pick 3 | `cam1:box13 -> apple` ok | `cam1:box13 -> apple-1` skipped, covered at the hover |
| high40 103 | pick 3 (targets differ from pick 1) | `cam1:box17` skipped, covered | `cam1:box18` skipped at the re-hover: the second look 42 mm from the overhead's estimate sees a phone 37 mm from the target (bound 15 mm) |
| heap_covered 101 | pick 3 | `cam1:box3` skipped, covered | `cam1:box1 -> motorola-1` ok |

In high40 101 picks 1 and 2 are the same two phones in both trees; the 62a1eda run then shows its first skip at the second
look at pick 4, a first drop at pick 9 (`cam1:box6 -> motorola-1`, "dropped in transit after pad transit", 9.9 s), and the
first reject-area pick at pick 10. In high40 103 the first 62a1eda attempt that reaches the descent and is stopped is pick 6
(descent gate closed), pick 8 again, then a drop at pick 12 (`cam1:box24 -> motorola-1`, 15.9 s); the a39abbe run has no
second look, no gate and no drop in 60 loop picks. The divergence is early (pick 3 to 4) and the first non-ok outcomes on
62a1eda are classes that do not exist on a39abbe: a second-look skip, a gate closure, a drop.

## (b) Which failure reasons grew

Counts per reason, all six pairs (table above) and the seed-103 pair on its own:

| reason (log text) | a39abbe, six runs | 62a1eda, six runs | a39abbe, high40 103 | 62a1eda, high40 103 |
|---|---|---|---|---|
| covered (wrist view at the hover) | 113 | 152 | 16 | 58 |
| second look at the re-hover sees a phone beyond the bound | 0 | 64 | 0 | 25 |
| dropped in transit | 0 | 27 | 0 | 4 |
| descent gate closed | 0 | 6 | 0 | 4 |
| no detection at the hover | 2 | 8 | 0 | 3 |
| tilt over the reach, deferred | 0 | 4 | 0 | 2 |
| not one phone, set back in the pile | 17 | 1 | 4 | 0 |

The wrist events on the same lines (`RESULT perception ... events`, summed over the six runs): wrist looks 396 against 576,
re-hovers after a "moved" verdict 112 against 204, covered verdicts 160 against 270, **wrong_phone 28 against 8**, not seen 4
against 16. Seed by seed the covered share of looks is 55%, 36%, 33% on a39abbe and 43%, 38%, **66%** on 62a1eda: only seed
103 is out of line; seeds 101 and 102 are not.

## (c) Where the extra operator items come from

Searching all twelve logs for the texts of the refusal and stop paths of #71 to #75 (`every hover candidate refused`, `no hover
candidate reached`, `no destination`, `grip state unknown`, `release not confirmed`, `pads full`, `no slot could be
reserved`, `re-hover over the wrist's centre refused`, `STOP`, `STOPPED`, `refused (code`, `tilted descent refused`,
`reservation`, `release failed`, `implausible`): **0 hits on either tree.** None of the extra operator items is a refused-hover
exhaustion, a no-destination, a grip-unknown, a capacity or a stop-reason item. They come from four other places:

| end state | items | mechanism in the logs | emitting code (62a1eda) and blame |
|---|---|---|---|
| left in the pile | 27 (21 high40 103, 4 high40 102, 2 heap_covered 102) | high40 103: the loop stopped at **86 picks = `max_picks = 2 * N + 6`** with 21 phones in the pile (no `RESULT stop` line; the a39abbe seed 103 loop ended by "perception offers 0 phones" after 60 picks). 67 of the 86 loop picks were skips (covered 44, second look 19, not seen 2, tilt deferred 2) and 3 gate closures. high40 102: `RESULT stop: perception offers 3 phones, 2 out of tries, 2 held as covered`. heap_covered 102: stop with "perception offers 0 phones" and 2 phones left, not explained by the log | `while len(results) < s.max_picks` `cell/sorting.py:2275` (a91d85bf, 2026-12-17, old); cap `scenario-v1.py:251` (5bfa3ef5, old). A skip is a pick row, so skips spend the budget: the change is the skip volume, not the cap |
| strays | 13 | phones lost on a carry: 27 `DROPPED in transit` picks (25 after the pad transit, 2 after the lift), 10 of them still lying on the table at the end (`drops` in the summary), the clean-up re-sorts the rest (high40 101: 7 drops, 11 strays found, 1 re-sorted). a39abbe: 0 drops and 0 strays in all six runs | detection `cell/sorting.py:2102` (66f2f76f, 2026-12-18, old); per-step hold watch `:1020`/`SortSettings.hold_watch` (086f1cad, #2); grip read after the carry `after_carry("pad transit")` (86c403e5, #73). The detection is old; what is new is that phones fall |
| lone phone in the reject area | 11 | by design of #2: a phone the one-phone test refuses, or a coplanar neighbour that came up with it, goes to `reject` and counts as one item (`lone phone in reject` in the summary line). On a39abbe the same event was a "set back in the pile" (17 times) and the phone was picked again | `cell/scenarios.py:972` (0df4fd0b, #2); routing 2723c531 (#2) |
| unknown pad | 5 (10 before) | smaller than before | n/a |

So of the 46 extra items: 11 are by design (#2), 13 are phones that fell, 27 are phones the loop never got to, minus 5 fewer
on the unknown pad. The design items are not the problem; the fallen phones and the unreached phones are.

**The drops are not spread evenly.** Picks that reached a pad, by destination (direct = no station detour; ok / dropped):

| destination | a39abbe direct | 62a1eda direct | 62a1eda via the station detour |
|---|---|---|---|
| motorola(-1) | 17 / 0 | **7 / 16** | 5 / 0 |
| google(-1) | 19 / 0 | 13 / 4 | 10 / 0 |
| other(-1) | 21 / 0 | 12 / 3 | 17 / 0 |
| reject | n/a | 10 / 4 | 0 / 0 |
| apple(-1) | 19 / 0 | 15 / 0 | 17 / 0 |
| samsung(-1) | 9 / 0 | 6 / 0 | 21 / 0 |

All 27 drops are on direct carries (0 of 75 station-detour carries, 27 of 90 direct carries; the share of picks that were
tilted is the same, 53 of 75 and 64 of 90), 23 of them to motorola-1, google-1 and other-1, the inner pads at (0.27, -0.37),
(-0.27, -0.37) and (0.39, -0.24) m; none to apple-1 and samsung-1 at (-0.46, -0.06) and (-0.39, -0.24) m (21 direct carries). The first pad of each brand is the inner pad at 0.46 m (a39abbe: 0.65
m), and with the fill-in-order rule and a cap of 8, a 40-phone run puts every phone on a `-1` pad. By tilt of the pick (the
`tilted pick: tilt X deg` line): under 5 deg 1 of 9 picks dropped, 5 to 10 deg 4 of 42, 10 to 15 deg 6 of 38, 15 to 20 deg 6
of 27, 20 deg and over 2 of 15: a weak gradient (11%, 10%, 16%, 22%, 13%), not a cliff.

**The gate closures** (6): `descent gate closed: the arm does not read at the verified hover None (code 0)`. `hover["at"]`
becomes None only in `hover_move` (`cell/sorting.py:1232`, ecc1c26 = #71) when a hover move is not OK and not refused; the only
caller that does not abandon on that result is the unit-check half-turn at `:1352` (`c_turn, o_turn = hover_move(...)`),
which a39abbe wrote as `c_turn = mv(...); if c_turn == 0:` (turn, else go on from the old hover). So all six come from a
half-turn whose arrival was not verified within `hover_verify_mm = 5` mm: the gate shuts although the arm still stands at the
verified earlier hover, and the pick is lost without a phone moving. Three of the six picks print a pick yaw of 177 to 180
deg. This is a code-reading inference; no log line names the turn.

## (d) Hover skips: the 88 on seed 103

High40 seed 103, 62a1eda: `skipped 88` = 58 covered (44 in the loop, 14 in the clean-up) + 25 second look (19 + 6) + 3 not
seen (2 + 1) + 2 tilt deferred (loop). The a39abbe run: 16, all covered. What each is, by the log text:

- **covered (58)**: `covered (wrist view at the hover)`: the wrist, hovering over the chosen phone, sees another phone on it
  (`cell/sorting.py:1338`, 63a31136, 2026-12-18; old path). Seen on both trees, but 66% of the wrist looks in seed 103 on
  62a1eda against 33% on a39abbe. The log says `picks under another phone 52 of 86 while a free one was there` against 16 of 60.
- **second look (25)**: `the second look at the re-hover over the wrist's centre (N mm from the overhead's estimate) sees
  a phone M mm from the target (bound 15 mm): moved again or another phone; abandoned before the descent, no vacuum`. Added
  by `second_look` at `:1275` to `:1318` (5baafa34 = #75, merge 1a1e615); a39abbe re-hovered over the wrist's centre and went
  on. 25 of the 73 "moved" re-hovers of that run (34%); over the six runs 64 of 204 (31%), while wrong_phone events fell 28
  to 8. The second look swaps some picks of another phone for a skip.
- **not seen (3)**: `no detection at the hover (N looks)` (`:1311`, 63a31136, old path): the wrist finds nothing where the
  overhead pointed, often where a dropped or moved phone was.
- **tilt deferred (2)**: `tilted N deg toward D: the tool reaches R deg, residual ... deferred until the pile changes` (`:1403`,
  c6ca65bb = #21, merge 290c4cd).

Refused skips (`refused`, `every hover candidate refused`): none. The skip count rose because each skip is a pick row and
the loop's budget is 86 rows: in seed 103 the three early 62a1eda failures (gate at picks 6 and 8, drop at pick 12) and the
second-look skips left fewer successful picks to uncover the rest of the mound (17 ok in 113 picks against 38 in 60).

## Ranked list of merges to bisect first

Merges in `git log --merges a39abbe..62a1eda`, ranked by how much of the missing result the log shows each one owning. The
GPU bisect should test the commit before and after each, at seed 101 first, then 103.

1. **#2 reject area, three pads per brand, stack cap 8 (aa6f962; commits 086f1cad, 2723c531, 0df4fd0b).** Owns the layout
   change (first pads move from 0.65 m to 0.46 m), the per-step hold watch, the reject routing and the new "lone phone in
   reject" item (11). The 27 dropped carries (0 before) sit on the inner `-1` pads far from the pile, on direct carries only;
   they produce all 13 strays and feed the clean-up. Test the merge against its first parent f2c7913 first: drops at aa6f962
   and none at f2c7913 puts the cause in #2 (layout or hold watch) and not in #21. A hold watch that stops the carry at the
   step the hold is lost is also a candidate for reading a transient as a drop; the `strays`/`finals` in the JSON show at
   least 10 phones really on the table, so it is not only a read.
2. **#75 capacity recheck and bounded second look (1a1e615; 5baafa34).** 64 second-look skips (0 before), skips spend the
   86-row budget, which is what left 21 phones in the pile in seed 103 (21 of the 46 extra items), and the wrong_phone events
   fall 28 to 8. Test 1a1e615 against e06d5a7 (#73). A cheap variant: the same tree with `relook_bound_mm` raised, or the
   second look not counted in `max_picks`.
3. **#21 surface-aligned tilt pick (290c4cd; c6ca65bb).** Every 62a1eda pick runs the tilt plan (the `tilted pick:` lines),
   4 tilt-deferred skips, a changed pick order (`tilt_ranked_last`: tilted past 28.5 deg goes last, was 10 deg), a stiff-cup
   seal in the sim. The drop rate has only a weak tilt gradient, and 0 of 75 station-detour carries (71% tilted, as on the direct carries) dropped, so it
   is second-order for the drops; test 290c4cd against aa6f962.
4. **#71 refusal policy and descent gate (ecc1c26; 821cdc8e).** 6 gate closures, all from one unverified half-turn (see (c)),
   about 1.5% of picks; a clean one-line fix (restore `hover["at"]` when the turned hover does not arrive) rather than a
   bisect target. Test only if 1 to 3 do not account for the drops.
5. **Neutral on the log evidence, bisect last or not at all:** #73 three-state grip (e06d5a7), #72 guarded arrival (2bdc797),
   #74 adapter contract (c85acd7), #70 first motion (f2c7913), #56 VLM review (4641cee), #4 GPU leak and camera rig auto
   (44d1331), #1 link ceiling (f91040c, 720c4bd), #5 triggered pre-scan (d505b99), #3 force set-down flags (bad1382). None of
   their texts (grip unknown, release not confirmed, guarded descent outcomes, refused, STOP) appears in either set of logs;
   the pre-scan, force and ceiling flags are off by default; `cell/arm_sim.py` (+319 lines at 62a1eda) is also edited by #2 (the per-step hook), #3 (F/T
   sensor, async line, position hold), #1 (d4272e8, the ceiling check) and #21 (stiff seal), so a drop caused by a sim change cannot be
   told from a behaviour change by the logs alone.

## Limits

- Three seeds, one run each: the seed-103 collapse (66% covered, 21 left) is one run. Seeds 101 and 102 do not collapse
  (33/41, 35/43) but still show the drops, the second-look skips and 11 operator items each against 2 and 1.
- No log carries the arm's path or joint speeds, so "the far pads cause the drops" is a pattern in the destinations, not a
  cause. The GPU bisect (or a SimArm run of one carry to `motorola-1` from the pile centre) decides it.
- The a39abbe wall-clock flag `CUT SHORT (wall budget 1380 s used)` on high40 101 does not affect the comparison: that run
  placed 40 of 40.
- Rows from `6ff0b5a` (heap_covered 101) are not on a39abbe; they are still before #2.

## Hand-over

Done: `logdiff-v1.py` parses the `RESULT pick` lines of two runner logs into per-pick tables, first divergence, outcome and
reason histograms, operator items by path, hover skips by kind, and (with `--batch`) all six pairs with the JSON end states.
Numbers: the extra operator items are 56 against 10 over six pairs, made of 27 phones left in the pile (21 in seed 103: the
86-row pick budget ran out under 67 loop skips), 13 strays from 27 carries that dropped the phone (all on direct carries,
23 to motorola-1, google-1 and other-1), 11 by design (#2 lone phones in reject), and 5 fewer on the unknown pad; none
come from the #71 to #75 refusal and stop paths (0 hits for their texts). Not done: the cause of the drops (needs the arm's
path or the GPU bisect), why seed 103's covered share doubled, and a fix (own issue with its FMEA row). Next step starts at
the bisect: aa6f962 against f2c7913 at seed 101 high40, then 1a1e615 against e06d5a7, then 290c4cd against aa6f962.
