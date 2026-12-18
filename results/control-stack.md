# Control stack: the xArm SDK against UFACTORY's Docker controller

Moved from RESULTS.md on 2026-12-18 (PLAN-v2 area 10 step 2); text unchanged. The control-stack material that is not Viam: arm-docker-v1. The MirrorArm and latency work is in results/phase-2-sorting.md, the reach map in results/phase-1-cell.md.

## Control stack step 1: the real SDK against UFACTORY's Docker controller

### arm-docker-v1.py (xarm-python-sdk 1.18.16 against the 850 controller simulator)
- Container `uf_software` from `danielwang123321/uf-ubuntu-docker` (the image
  UFACTORY's support article names; 356 MB; created 2024-08-08), ports
  18333 (Studio), 502 to 504 and 30000 to 30003 bound to 127.0.0.1 only.
  `/xarm_scripts/xarm_start.sh 6 12` starts `xarm6-type12-controller`, type
  12 = UFACTORY 850, firmware v2.4.0. The SDK needs
  `XArmAPI(ip, baud_checkset=False, check_joint_limit=False)` against the
  simulator (its serial number is empty and the limit check parses it).
- Zero pose: `get_position()` at all joints zero is [150.0, 0.0, 238.0,
  180, 0, 0]. That is the Isaac model's link6 origin and axes exactly, so
  SimArm's frame correction is identity and its flange offset is zero; the
  [201.5, 0, 140.5] in the SDK source is another model's pose, and the 51.5 /
  97.5 mm offset recorded for cell-v3 and sim-arm-v1 above was wrong (fixed
  in `cell/arm_sim.py`). Tool down is reported as roll -180 (same as 180).
- Controller IK and FK are exposed (`get_inverse_kinematics`,
  `get_forward_kinematics`) and round-trip: [500, 100, 150, 180, 0, 30] ->
  joints [11.3, -46.8, -57.4, 0, -10.6, -18.7] -> the same pose.
- Timing at the sim's speeds: (500, 100, 150) from zero at 250 mm/s 1.9 s;
  90 mm descents at 80 mm/s 1.4 s; a 1.0 m transit at 250 mm/s 4.4 s. All
  arrive 0.0 mm off.
- Near-base tool-down poses that the sim's Jacobian IK could not reach,
  (325, 2, 80), (250, 0, 80) and (200, 0, 80) mm at yaw 157, are all
  reachable for the controller (code 0, 0 mm off); the first took 6.4 s,
  a joint reconfiguration. So the sorting failures were our IK's, not the
  arm's. Consequence: use the controller's IK (or an analytic one) for
  reachability, and mirror the controller in Isaac rather than drive Isaac
  with our own IK.
- Codes: TCP outside the envelope -6, joint limit -7, speed too high -8,
  exactly what `cell/arm.py` and FakeArm assumed. `set_vacuum_gripper` is
  accepted (code 0) but the simulator has no gripper device, state stays -1.

