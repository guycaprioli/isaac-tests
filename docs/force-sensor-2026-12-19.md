# UFACTORY 6-axis force-torque sensor (for the UF850), 2026-12-19

The owner's physical 850 has this sensor as an option (product page:
https://www.ufactory.us/product/6-axis-force-torque-sensor, out of stock on
2026-12-19, list price shown $3,500 but the same figure repeats on other
blocks of the page). The product page carries no specifications; these come
from the accessory manual.

| Item | Value | Source |
|---|---|---|
| Model in the spec table | AI1500 | docs.accessories.ufactory.cc/6_Axis_Force_Torque_Sensor/5.Technical_Specifications.html |
| Load capacity | Fx, Fy, Fz 400 N; Tx, Ty, Tz 20 Nm | same |
| Resolution | 0.4 N; 0.01 Nm | same |
| Hysteresis | 0.5 % FS | same |
| Crosstalk | <= 2 % FS | same |
| Overload | +-150 % (spec table); the Introduction's caution table says +-600 N, +-30 Nm | 5.Technical_Specifications; 1.Introduction |
| Sample rate | 200 Hz (5 Hz for the filtered stream) | 5.Technical_Specifications |
| Mass | 600 g including the adapter | same |
| Mounting | pogo-pin end-flange variant for the UF850 and XX1305 (24 V, GND, R_A, R_B, < 2.5 W); plug-in variant with a signal hub for arms 1304 and below | 2.Installation |
| Ships with | sensor, mounting flange, "1300" mounting flange, cables, signal hub, M6x20 / M6x16 / M4x8 screws | 2.Installation 2.1 |
| Height, flange to flange | not published; measure on arrival and add it to the tool length in `cell/tools.py` | 1.Introduction, 2.Installation |
| Studio force-control limits | -105 to 105 N, -2.8 to 2.8 Nm, duration 0 to 9999 s | 3.Control |

SDK (xarm-python-sdk, present in `~/env_viam` and `~/env_isaacsim`; the installed 1.18 spells them `set_ft_sensor_enable` and `set_ft_sensor_zero`, `cell.arm.Arm` has both spellings): `ft_sensor_enable`,
`ft_sensor_set_zero`, `iden_ft_sensor_load_offset` / `set_ft_sensor_load_offset` (payload
identification, about 5 min, gives mass, centroid and sensor offset), `set_ft_sensor_mode`
(0 off, 1 admittance, 2 force-position hybrid), `get_ft_sensor_data`,
`set_ft_sensor_admittance_parameters`, `set_ft_collision_detection`,
`set_ft_collision_rebound`, `config_force_control`, `set_force_control_pid`, `set_impedance*`.
Without the sensor the controller still reports `get_joints_torque` (current-based).

What it means for the set-down (results/area-4-motion.md, the pressed phones): a phone
weighs 1.0 to 2.3 N, so a contact threshold of about 3 N above the carried load is seven
resolution steps and well inside the sensor's noise; at 200 Hz and a 25 mm/s final descent
the sensor sees a sample every 0.13 mm, so the controller's stop latency, not the sensor,
sets how deep the press goes. Design and numbers: results/area-4-force-setdown.md (branch
`area-4-force-setdown`).
