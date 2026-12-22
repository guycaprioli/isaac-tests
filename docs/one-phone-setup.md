# One-phone program: which number does what

Made from `profiles/pick-one-v1.toml` by `python pick-one-v1.py --page`; do not edit this page, edit the file
named in the last column. **MEASURE** means the arm will not move until you fill it in. **first guess** means
it works to start with; change it from what the first tries show. **decided** means leave it.

## What the arm does

1. Asks you the safety questions, before the arm is switched on.
2. Connects, sets tool length, weight, speed cap and work box, and checks the controller kept them.
3. Checks suction (you hold a phone to the cup) and force (you push the cup).
4. Takes the pose you jogged it to as its start pose. It never makes a big first move.
5. Takes a picture; you click where the cup should land.
6. Goes straight across to that spot at the start height.
7. Comes down slowly until it touches. The camera's height is written down, never used.
8. Turns suction on and waits for the holding signal.
9. Lifts, hangs still while you watch for swing.
10. Puts the phone down, lets go, goes back up.
11. Writes one record: picture, heights, forces, and what you saw.

## Measure these first

| Number | Now | Used in step | How to get it | Change it in |
|---|---|---|---|---|
| `arm_ip` | MEASURE | 2 connect | Read the label on the control box; ping it. | `profiles/pick-one-v1.toml` |
| `tcp_length_checked` | MEASURE | 2 connect: a live run refuses until this is true | Set to true once the caliper agrees with tcp_offset_mm within 1 mm (or tcp_offset_mm has been corrected). | `profiles/pick-one-v1.toml` |
| `payload_kg` | MEASURE | 2 connect: sent to the controller and read back | The controller's load identification in Studio, with sensor, plate, camera and gripper mounted. | `profiles/cell-v1.toml, tool.tools.vacuum5.payload_kg` |
| `payload_cog_mm` | MEASURE | 2 connect: sent to the controller and read back | Same load identification: the centre of gravity it reports. | `profiles/cell-v1.toml, tool.tools.vacuum5.payload_cog_mm` |
| `table_z_mm` | MEASURE | 5 aim and 7 come down: every height counts from it | Jog the cup in Studio until its lips just touch the bare table in the pick area; read z. Do it at three spots; they should agree within 1 mm. | `profiles/pick-one-v1.toml` |
| `pick_box_mm` | MEASURE | 5 aim: a click outside it is refused | Jog the cup to two opposite corners of the clear area; read x and y. | `profiles/pick-one-v1.toml` |

## First guesses to adjust

| Number | Now | Used in step | How to get it | Change it in |
|---|---|---|---|---|
| `floor_margin_mm` | 1.0 mm | every move: nothing lower than the table minus this | Raise only if the table is uneven. | `profiles/pick-one-v1.toml` |
| `look_z_min_mm` | 200.0 mm over the table | 4 start pose: the pose you jog to must be at least this high | High enough for the camera to see the whole phone (D435: lens 28 cm or more away). | `profiles/pick-one-v1.toml` |
| `phone_nominal_mm` | 8.0 mm | 5 aim: turns the click into a place on the table | Typical phone thickness. 4 mm wrong moves the aim about 2 mm at most. | `profiles/pick-one-v1.toml` |
| `slow_from_mm` | 30.0 mm over the table | 7 come down: slow from here | Above the thickest phone in its case. | `profiles/pick-one-v1.toml` |
| `lowest_mm` | 2.0 mm over the table | 7 come down: stop here if nothing was touched | Below the thinnest phone, above the table's unevenness. | `profiles/pick-one-v1.toml` |
| `phone_min_mm` | 4.0 mm over the table | 7 come down: a touch lower than this is the table, not a phone | A little under the thinnest phone. | `profiles/pick-one-v1.toml` |
| `touch_speed_mm_s` | 10.0 mm/s | 7 come down | Raise after the first ten tries if the touches are gentle (see peak force in the record). | `profiles/pick-one-v1.toml` |
| `touch_force_n` | 3.0 N | 7 come down: more than this is a touch | Three times the force noise seen while moving in air; the record keeps the trace of every descent. | `profiles/pick-one-v1.toml` |
| `press_mm` | 2.0 mm | 7 come down: squeeze the cup this much after the touch | Raise if the cup touches but does not seal. | `profiles/pick-one-v1.toml` |
| `press_max_n` | 10.0 N | 7 come down: never squeeze harder than this | Lower it if a screen cracks. | `profiles/pick-one-v1.toml` |
| `vacuum_connection` | 1 1 plug, 2 contact | 3 check suction | How the gripper is wired: 1 for its cable plug, 2 for the pins in the flange. | `profiles/pick-one-v1.toml` |
| `seal_wait_s` | 3.0 s | 8 suction: wait this long for the holding signal | Twice the longest time seen in the record. | `profiles/pick-one-v1.toml` |
| `lift_mm` | 100.0 mm over the table | 9 lift | Keep low at first so a dropped phone falls little. | `profiles/pick-one-v1.toml` |
| `lift_speed_mm_s` | 40.0 mm/s | 9 lift | Raise in steps while no phone is dropped. | `profiles/pick-one-v1.toml` |
| `hold_s` | 5.0 s | 9 lift: hang still while you watch for swing | Long enough to see whether it swings. | `profiles/pick-one-v1.toml` |
| `place_mm` | same "same" or [x, y] in mm | 10 put down | "same" puts it back where it was. For a carry, jog to the spot and give its x and y. | `profiles/pick-one-v1.toml` |
| `release_s` | 1.0 s | 10 put down: wait after suction off before lifting | Raise if a phone comes up with the cup. | `profiles/pick-one-v1.toml` |
| `move_speed_mm_s` | 80.0 mm/s | every move without a phone | Raise in steps, up to the controller's cap. | `profiles/pick-one-v1.toml` |
| `move_acc_mm_s2` | 300.0 mm/s2 | every move | Raise only after the holding test (bench B). | `profiles/pick-one-v1.toml` |

## Decided

| Number | Now | Used in step | How to get it | Change it in |
|---|---|---|---|---|
| `tcp_offset_mm` | [0.0, 0.0, 191.1, 0.0, 0.0, 0.0] mm, deg | 2 connect: sent to the controller and read back | Flange to cup lips with a caliper, cup not squeezed. 191.1 mm by the drawings. | `profiles/cell-v1.toml, tool.tools.vacuum5.tcp_offset_mm` |
| `boundary_mm` | [1050.0, -1050.0, 1050.0, -1050.0, 1150.0, -50.0] mm [x max, x min, y max, y min, z max, z min] | 2 connect: the controller refuses to leave this box | Check against the real table and frame before the first move. | `profiles/cell-v1.toml, limits.reduced_tcp_boundary_mm` |
| `speed_cap_mm_s` | 200.0 mm/s | 2 connect: the controller's own speed cap | Leave as is for the first days. | `profiles/cell-v1.toml, limits.reduced_max_tcp_speed_mm_s` |
| `joint_speed_cap_deg_s` | 60.0 deg/s | 2 connect: the controller's own joint speed cap | Leave as is for the first days. | `profiles/cell-v1.toml, limits.reduced_max_joint_speed_deg_s` |
| `ceiling_z_m` | 1.12 m | every move: nothing above it | Below the camera housings by 5 cm; measure the real housings. | `profiles/cell-v1.toml, limits.ceiling_z_m` |
| `touch` | force force or seal | 7 come down: what tells the arm it has touched | "seal" only if the force sensor cannot be fitted (owner, 2026-12-22). | `profiles/pick-one-v1.toml` |

