# Our two programs, block by block

Written like a Blockly program so you can read the code from top to bottom without reading Python. Taken from the code on
2026-12-23, with pull request 196 (fewer drops in the carry) included. It describes what the code does **today**, faults included.

How to read it:
- One line is one block. Blocks set further in belong to the block above them.
- After `::` is the reason, in plain words.
- A name in square brackets, like `150 mm [hover_mm]`, is a number you can change, under that name. A test
  (`tests/test_code_as_blocks.py`) fails if the number here and the number in the code differ.
- `DO` runs a function: a named group of blocks written out further down.
- `GAP` marks a place where the code is known to be weak. The number is the one in `docs/loop-map-2026-12-22.md`.

## Program 1. One phone

The first program for the real arm. You stand by, you aim, you say go. Numbers are in `profiles/pick-one-v1.toml`; the few
still to be measured on the real cell are not shown here. It has not run on the real arm yet.

### Get ready
Code: `pick-one-v1.py` `session`, `cell/pick_one.py` `confirm_all`, `apply_controller`, `check_suction`, `check_force`
```blocks
ASK you to confirm: arm bolted down, a second person at the stop button, table clear :: Nothing is switched on before you say yes
IF the arm already shows an error
  STOP refuse to start :: You look at it first; this program clears nothing
WORK OUT send the arm its tool length, tool weight, speed limits and work box, then read them back
IF anything reads back different
  STOP refuse to start
SUCTION ON with nothing on the cup
IF the signal does not say "empty"
  STOP refuse to start :: The gripper is probably on the other connection
ASK you to hold a phone to the cup
IF the signal does not say "holding" within 5 s
  STOP refuse to start
SUCTION OFF
WORK OUT set the force sensor to zero, then ask you to push up on the cup
IF it does not feel your push
  STOP refuse to start
WORK OUT read where you parked the arm: the start position
IF the tool is not straight down, or lower than 200 mm [look_z_min_mm] over the table
  STOP refuse to start
```

### Pick, once per try
Code: `cell/pick_one.py` `run`, `one_try`, `touch_down`, `suction_on`, `put_down`
```blocks
REPEAT up to 20 tries, until you close the picture
  LOOK take a picture and save it
  ASK you to click where the cup should land
  WORK OUT turn the click into a place on the table :: Assumes a phone 8 mm [phone_nominal_mm] thick
  IF the place is outside the area you allowed
    SAY so, and go back to the picture
  ASK "Go?" :: Anything but yes ends the session
  MOVE straight across to above the phone, 80 mm/s [move_speed_mm_s]
  MOVE down to 30 mm [slow_from_mm] over the table
  MOVE down slowly, 10 mm/s [touch_speed_mm_s], until it feels 3 N [touch_force_n] :: Touch finds the height. The camera's height is only written down
  IF it reached 2 mm [lowest_mm] and felt nothing, or it touched lower than 4 mm [phone_min_mm]
    MOVE up and back to the start position :: Nothing there, or it was the table. No suction
    SAY what happened, and record it
    LEAVE this try
  IF you pause or stop the arm as it touches
    STOP the arm and end the program :: Your stop is never undone by the program
  IF it does not already feel 10 N [press_max_n]
    MOVE press down 2 mm [press_mm] more, never harder than 10 N [press_max_n] :: Squeezes the cup so it can seal
  SUCTION ON, wait up to 3 s [seal_wait_s] for "holding"
  IF it never says "holding"
    SUCTION OFF
    MOVE up and back to the start position
    SAY "no seal", and record it
    LEAVE this try
  MOVE lift to 100 mm [lift_mm] over the table, 40 mm/s [lift_speed_mm_s] :: The holding signal is watched all the way
  WORK OUT read the phone's weight from the force sensor, for the record
  WAIT 5 s [hold_s] :: You watch for swing
  MOVE carry to the put-down place, if you set one :: Otherwise it goes back where it was
  MOVE lower to 15 mm above the height it touched, then slowly to that height :: The holding signal is watched all the way
  IF the signal does not say "holding"
    SAY "dropped", and record it
    LEAVE this try
  SUCTION OFF, wait 1 s [release_s]
  GAP It does not check that the phone let go. You are watching
  MOVE up and back to the start position
  ASK what you saw, and record the try
```

### At any moment
Code: `cell/pick_one.py` `timed_move`, `_dropped`; `pick-one-v1.py` `session`
```blocks
IF the phone comes off while the arm is lifting, carrying or lowering
  MOVE halt where it is
  SUCTION OFF
  MOVE up and back to the start position
  SAY "dropped", and record it :: Then it asks you for the next try
IF the holding signal cannot be read three times in a row
  STOP the arm and end the program :: Suction stays on and it tells you to treat the phone as held
IF somebody pauses or stops the arm
  STOP the arm and end the program :: Even if it was already at its goal
IF a move takes too long, stops short, or the arm stops answering
  STOP the arm and end the program :: Suction stays on if a phone is held, and it tells you so
IF anything goes wrong, or you press Ctrl-C
  STOP the arm first, then write the record
```

## Program 2. The sorting loop

The big one. It runs in the simulator; it has never run on the real arm. Settings are in `cell/sorting.py`, class
`SortSettings`.

### The main program
Code: `cell/sorting.py` `sort_pile`, lines 2225 to 2750
```blocks
WORK OUT set the lowest height the arm may go to
WORK OUT set the count on every pad to zero, unless told otherwise
REPEAT up to 60 tries [max_picks] :: Skips and failures use up tries too. The 40-phone simulator runs allow 86
  IF the last record could not be saved
    STOP code -919
  WORK OUT measure how tall the pile is from the overhead camera, if that is connected
  IF the height is unknown, or the pile is too tall
    STOP code -916 or -917
  DO Choose the next phone
  IF there is none to choose
    LEAVE the loop
    GAP 12. It also leaves when the phones still there are all marked "covered"
  WORK OUT find the first pad for its brand with fewer than 8 phones [max_stack]
  IF that brand's pads are all full
    STOP code -915
  IF it is an unsure phone and the unknown pads are full
    SAY put it on your list, and go on to the next phone
  WORK OUT measure the pile height once more :: Same stops as above
  WORK OUT hold that pad, and a spare one, for this phone
  DO Go over it and look closely
  DO Come down and grip
  DO Check what the cup is holding
  DO Carry it to the pad
  DO Set it down and let go
  WORK OUT count it, and save the record
GAP 8. If the tries run out, it ends without saying why
IF nothing stopped the run, and a phone fell or phones are missing from your count
  DO Clean-up
SAY the count and your list
GAP 10. The arm stays above the last pad instead of parking
```

### Function: Choose the next phone
Code: `cell/sorting.py` `make_order`, lines 2573 to 2606; `cell/perception.py` `pick_order`
```blocks
LOOK overhead picture: find the phones
WORK OUT cross out phones already on a pad
WORK OUT cross out phones that failed 2 times [max_misses]
WORK OUT cross out phones marked "covered", until another phone has been sorted
WORK OUT put the rest in order: highest first :: Phones lying under another go after those. Very steep ones go last
WORK OUT a phone seen lying on a covered one jumps to the front
IF nothing is left in the order
  IF the last phone on the table is one that was too steep
    WORK OUT take that one
  ELSE
    WORK OUT take the highest covered phone that is not crossed out
```

### Function: Go over it and look closely
Code: `cell/sorting.py` `pick_and_place`, lines 1462 to 1675
```blocks
REPEAT for each way to turn the tool: in line with the phone, then a quarter turn either way
  MOVE swing to 150 mm [hover_mm] above the table, over the phone
  IF it is within 5 mm [hover_verify_mm] of that point
    LEAVE this repeat
IF no way worked
  LEAVE this phone :: Counts as a failure
LOOK wrist camera: is the phone there? :: If the camera gives no answer at all, it goes on with the overhead camera's numbers
IF it is not there
  LOOK once more
  IF still not there
    LEAVE this phone :: Counts as a failure
IF it is more than 15 mm [moved_mm] from where the overhead camera said
  MOVE over to it
  LOOK again, and leave this phone if it is not there
IF something is lying on it
  LEAVE this phone, marked "covered" :: Not a failure. It waits until another phone has been sorted
WORK OUT take the wrist camera's place, height, tilt and brand as the better answer
IF another phone lies right beside it
  MOVE turn the tool half round :: So the wrist camera can see that phone after the lift
  LOOK again, and leave this phone if it is not there
IF the brand changed
  WORK OUT choose the pad again
IF the phone leans more than 3 degrees [tilt_align_min_deg]
  WORK OUT plan to tip the tool to match, up to 20 degrees [tool_tilt_max_deg]
  IF it is still too steep, about 28.5 degrees [defer_tilt_deg] or more
    IF it is the last phone on the table
      MOVE push it over sideways, then look again :: 2 times at most [tilt_max_nudges]
      GAP 4. This push has no force guard
    LEAVE this phone for later :: Not a failure
```

### Function: Come down and grip
Code: `cell/sorting.py` `pick_and_place`, lines 1720 to 1902
```blocks
IF the arm is not standing where it should be above the phone
  LEAVE this phone
IF the phone is tilted
  MOVE down along the tilted tool
  GAP 4. No force guard on this path
ELSE
  IF the force guard is on :: It is off today
    MOVE fast to 20 mm [guarded_approach_mm] above, then 25 mm/s [guarded_speed_mm_s] until it feels 3 N [contact_force_n], then press 2 mm [guarded_press_mm] more
    GAP 5. It still stops at the camera's height if it felt nothing, and carries on
  ELSE
    MOVE down at 80 mm/s [slow] to 2 mm [approach_mm] above the height the camera measured
IF it ended more than 5 mm [approach_guard_mm] off :: Only the simulator checks this
  MOVE back up
  LEAVE this phone :: Counts as a failure
SUCTION ON, wait up to 1.5 s [suction_timeout_s] for "holding"
IF it does not say "holding"
  MOVE 1.5 mm [retry_lower_mm] lower
  GAP 4. No force guard on this second try
  SUCTION ON again, wait again
IF it picked up a different phone
  WORK OUT use that phone's brand and pad instead
  GAP 6. Only the simulator can tell. The real arm assumes it has the phone it aimed at
IF it picked up something that is not a phone
  WORK OUT send it to the reject area :: Also only known in the simulator
MOVE lift to 150 mm [hover_mm], 80 mm/s [slow]
IF it never said "holding"
  SUCTION OFF
  GAP 3. If the grip formed late, the phone is dropped from up here
  LEAVE this phone :: Counts as a failure
```

### Function: Check what the cup is holding
Code: `cell/sorting.py` `pick_and_place`, lines 1863 to 2063
```blocks
LOOK wrist camera measures the phone on the cup: size, thickness, how far it hangs
GAP 1. The D435 will be too close to measure it. Then it assumes one phone, hanging straight
WORK OUT read the holding signal
IF it says "empty"
  DO The phone fell
IF it cannot be read
  STOP code -911
IF it is not one phone
  IF it is only just too thick, and this is the first time
    MOVE set it back down in the pile
    LEAVE this phone :: It is tried again later
  WORK OUT send it to the reject area
ELSE
  IF the station is switched on, and the brand is less sure than 0.826 [station_threshold] :: The station camera is on hold
    MOVE carry it over the camera that looks up
    LOOK one picture from below, and decide the brand again
    IF no pad is left for it
      MOVE back above the pile, still holding
      STOP code -914
```

### Function: Carry it to the pad
Code: `cell/sorting.py` `pick_and_place`, lines 2064 to 2101
```blocks
IF the swing would pass low over the station box
  MOVE go up first, swing across above it, then come down :: Phones used to be knocked off here
MOVE swing to above the pad, 60 degrees/s [transit_deg_s] :: The hold is watched all the way in the simulator
GAP 7. On the real arm nothing watches it during the swing
IF the arm refuses the move
  MOVE try again with the tool turned half round
  IF refused again
    STOP still holding the phone
IF the signal says "empty"
  DO The phone fell
```

### Function: Set it down and let go
Code: `cell/sorting.py` `pick_and_place`, lines 2073 to 2216; `release_checked`, lines 1111 to 1150
```blocks
WORK OUT the stack's height: phones on the pad x their thickness
WORK OUT where to let go: that height, plus this phone, plus 4 mm [place_clearance_m]
MOVE down to there, 80 mm/s [slow]
IF it ended far off, or the arm refused
  MOVE back up, turn half round, try once more
IF it is still not there
  MOVE back up
  STOP code -913, still holding
SUCTION OFF
WAIT 0.3 s
GAP 11. This wait only happens in the simulator
WORK OUT read the holding signal
GAP 2. On the real arm this always reads "empty", even with a phone stuck on
IF it still says "holding"
  SUCTION OFF again
  IF it still says "holding"
    MOVE lift 20 mm [release_stuck_lift_mm]
    STOP code -912
MOVE up to 150 mm [hover_mm]
IF the signal could not be read
  WORK OUT read it again :: Empty: not counted, and the pad goes on your list. Anything else: stop
WORK OUT add one phone to the pad
GAP 13. If one move of this pick reported late, the phone is not counted
```

### Function: The phone fell
Code: `cell/sorting.py` `lost`, lines 1905 to 1928; `locate_drop`, lines 2304 to 2321
```blocks
SUCTION OFF where the arm is
LOOK one wrist picture: where did it land?
WORK OUT write down the place for the clean-up
LEAVE this phone :: The loop goes on with the next one
```

### Function: Clean-up
Code: `cell/sorting.py` `_cleanup_pass_body`, lines 2821 to 3034
```blocks
MOVE to the park position, if one is set
LOOK overhead picture of the whole table
REPEAT for each place where a phone fell
  MOVE above it
  LOOK wrist picture
IF that does not explain every fallen phone and match your count
  REPEAT for each scan position over the table
    MOVE above it
    LOOK wrist picture
GAP 15. A picture that fails counts as "nothing there"
WORK OUT take away the phones it put down itself, and things that are not phones
REPEAT for each phone left over
  IF it is out of reach
    SAY put it on your list
  ELSE
    IF its brand's pads are full
      STOP code -915
    DO the same pick as above: look closely, grip, check, carry, set down
    IF that fails
      SAY put it on your list
SAY put "not seen" on your list for every phone still missing
```

### At any moment
Code: `cell/motion_outcome.py`; `cell/sorting.py` `check_move`
```blocks
IF the arm reports an error
  STOP and leave the error standing :: You clear it. Suction stays as it was. No clean-up runs
IF a camera fails while looking at the pile
  STOP the program
  GAP 9. It ends without the count or your list, and may leave a phone on the cup
GAP 14. A real move has no time limit, so the program can hang
```
