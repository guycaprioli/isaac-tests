"""PLAN-v2 area 4 step 2, the controller side: does the xArm SDK's blended line (`set_position`
with `radius >= 0`, `wait=False`, MoveArcLine) run into the next line without a stop on this
controller, and what does the descend cost each way?

Through the SDK alone (no Isaac), tool down over the table at (500, 0): from the 150 mm hover
down to 12 mm (a 2 mm approach over a 10 mm phone) three ways, REPEATS times each:
  slow      one line at 80 mm/s, 1000 mm/s^2 (the loop's descend today)
  blend r   fast line (250 mm/s, 2500) to 32 mm with radius r and wait False, then the slow
            line to 12 mm with wait True (the loop's blended approach, r = 0 and 5)
  two-move  the same two lines with wait True on both (a stop at 32 mm), for the cost of the stop
Per descend: the SDK return time of the first call, the wall time from the first send to the
controller reporting still at the target, the codes and any controller error. Then the lift back
to the hover at 80 and at 250 mm/s. Hold the controller lock; viam-server stopped.
"""
import os
import time

from xarm.wrapper import XArmAPI

IP = os.environ.get("ARM_IP", "127.0.0.1")
REPEATS = int(os.environ.get("REPEATS", "3"))
X, Y = 500.0, 0.0
HOVER, VIA, END = 150.0, 32.0, 12.0
SLOW, FAST = (80.0, 1000.0), (250.0, 2500.0)

api = XArmAPI(IP, is_radian=False, baud_checkset=False, check_joint_limit=False)
api.clean_error(); api.clean_warn(); api.motion_enable(True); api.set_mode(0); api.set_state(0)
api.set_tcp_offset([0, 0, 200, 0, 0, 0]); api.set_state(0)
print(f"RESULT controller: err/warn {api.get_err_warn_code()}, state {api.get_state()}, firmware {api.version}", flush=True)


def wait_still(target, t0, timeout=15.0):
    """Wall time until the controller is still within 1 mm of the target (or an error)."""
    time.sleep(0.05)
    while time.time() - t0 < timeout:
        if api.error_code:
            return time.time() - t0, api.error_code
        c, st = api.get_state()
        c2, pos = api.get_position()
        if c == 0 and st != 1 and c2 == 0 and max(abs(pos[i] - target[i]) for i in range(3)) <= 1.0 and not api.get_is_moving():
            return time.time() - t0, 0
        time.sleep(0.01)
    return time.time() - t0, 100


def to_hover(speed=250.0):
    api.set_position(x=X, y=Y, z=HOVER, roll=180, pitch=0, yaw=0, speed=speed, mvacc=2500, wait=True)


def to_hover_joint_space():
    """The first move: wherever the last run left the arm, a straight line to the hover may cross
    the base (controller self-collision error 22), so go in joint space."""
    code, q = api.get_inverse_kinematics([X, Y, HOVER, 180, 0, 0], input_is_radian=False, return_is_radian=False)
    if code != 0:
        print(f"RESULT no IK for the hover: code {code}", flush=True)
        return
    c = api.set_servo_angle(angle=list(q[:6]), speed=60, mvacc=600, wait=True)
    print(f"RESULT joint-space move to the hover: code {c}, err/warn {api.get_err_warn_code()}, tcp {[round(v, 1) for v in api.get_position()[1][:3]]}", flush=True)


to_hover_joint_space()


def descend(way):
    to_hover()
    time.sleep(0.3)
    t0 = time.time()
    if way == "slow":
        c1 = api.set_position(x=X, y=Y, z=END, roll=180, pitch=0, yaw=0, speed=SLOW[0], mvacc=SLOW[1], wait=False)
        t_ret = time.time() - t0
        codes = [c1]
    elif way.startswith("blend"):
        r = float(way.split()[1])
        c1 = api.set_position(x=X, y=Y, z=VIA, roll=180, pitch=0, yaw=0, speed=FAST[0], mvacc=FAST[1], radius=r, wait=False)
        t_ret = time.time() - t0
        c2 = api.set_position(x=X, y=Y, z=END, roll=180, pitch=0, yaw=0, speed=SLOW[0], mvacc=SLOW[1], wait=False)
        codes = [c1, c2]
    else:                                                   # two-move: a stop at the via point
        c1 = api.set_position(x=X, y=Y, z=VIA, roll=180, pitch=0, yaw=0, speed=FAST[0], mvacc=FAST[1], wait=True)
        t_ret = time.time() - t0
        c2 = api.set_position(x=X, y=Y, z=END, roll=180, pitch=0, yaw=0, speed=SLOW[0], mvacc=SLOW[1], wait=False)
        codes = [c1, c2]
    t_done, err = wait_still([X, Y, END], t0)
    c, pos = api.get_position()
    return t_ret, t_done, codes, err, pos[2] if c == 0 else float("nan")


rows = {}
for way in ("slow", "blend 0", "blend 5", "two-move"):
    for i in range(REPEATS):
        if api.get_err_warn_code()[1][0]:
            api.clean_error(); api.motion_enable(True); api.set_mode(0); api.set_state(0)
        t_ret, t_done, codes, err, z = descend(way)
        rows.setdefault(way, []).append(t_done)
        print(f"RESULT descend {way} #{i + 1}: first call returned in {t_ret * 1000:.0f} ms, still at the target after {t_done:.2f} s, "
              f"codes {codes}, controller error {err}, z {z:.1f} mm", flush=True)
for way, ts in rows.items():
    print(f"RESULT descend {way}: mean {sum(ts) / len(ts):.2f} s over {len(ts)} ({min(ts):.2f} to {max(ts):.2f})", flush=True)
for speed, acc in ((80.0, 1000.0), (250.0, 2500.0)):
    ts = []
    for i in range(REPEATS):
        api.set_position(x=X, y=Y, z=END, roll=180, pitch=0, yaw=0, speed=SLOW[0], mvacc=SLOW[1], wait=True)
        time.sleep(0.3)
        t0 = time.time()
        api.set_position(x=X, y=Y, z=HOVER, roll=180, pitch=0, yaw=0, speed=speed, mvacc=acc, wait=False)
        t_done, err = wait_still([X, Y, HOVER], t0)
        ts.append(t_done)
    print(f"RESULT lift at {speed:.0f} mm/s: mean {sum(ts) / len(ts):.2f} s over {len(ts)}; controller error {err}", flush=True)
to_hover()
api.set_position(x=500, y=0, z=250, roll=180, pitch=0, yaw=0, speed=250, mvacc=2500, wait=True)
print(f"RESULT controller at the end: err/warn {api.get_err_warn_code()}, state {api.get_state()}", flush=True)
api.disconnect()
print("RESULT done.", flush=True)
