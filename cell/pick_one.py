"""Pick ONE phone on the real arm (issue #189 step 1; owner 2026-12-22, PLAN.md "One-phone program first").

Small on purpose: it shares no code with cell/sorting.py. A person stands at the stop button, jogs the arm over the
phone, clicks where the cup should land and says yes before every move sequence. Steps, each a function here:

    1 confirm          confirm_all        the person answers the checklist, before the arm is switched on (W13)
    2 connect          apply_controller   tool length, weight, speed cap and boundary set and read back (W2)
    3 check            check_suction      the holding signal reads empty, then holding (W8)
                       check_force        the force sensor zeroes and sees a push (W7)
    4 start pose       look_pose          the pose the person jogged to; the program never makes a big first move (W3)
    5 aim              target_from_click  a click in the picture becomes a place on the table (W10)
    6 go over it       timed_move         straight across at the start height; every move has a time limit (W4)
    7 come down        touch_down         slowly from a fixed height until contact; the camera's height is not used (W5, W6)
    8 suction          suction_on         wait for the holding signal
    9 lift             timed_move         the holding signal watched all the way (W9); unreadable is not "lost" (W14)
    10 put down        put_down           down to the touched height, still watched, held checked, suction off, up
    11 record          one record per try with the picture, heights, forces and what the person saw

Every number comes from profiles/pick-one-v1.toml (class Numbers). Rows W1 to W19 of docs/fmea-review-2026-12-20.md.
Any fault raises PickStop: the arm is stopped, the program ends, no controller error is cleared, nothing is retried.
"""
from __future__ import annotations

import math
import os
import time
import tomllib
from dataclasses import dataclass, field
from typing import Any, Callable, List, Optional

import numpy as np

from cell import cell_profile as CP
from cell import guarded as GD
from cell import motion_outcome as MO
from cell.arm import CODE_OK, STATE_MOVING, STATE_PAUSED, STATE_STOPPED, VACUUM_ON_EMPTY, VACUUM_ON_HOLDING, tool_axis, tool_down_rpy

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_NUMBERS = os.path.join(HERE, "profiles", "pick-one-v1.toml")
FORMAT = "pick-one-v1"
STATUSES = ("measure", "start", "decided")
POLL_S = 0.02
ARRIVE_MM = 2.0

#: What the person confirms: once at the start, and the last one before every try.
CHECKS = (
    "The arm is bolted down and the stop button was tested today.",
    "A second person stands at the stop button, hand on it.",
    "Nobody can be reached by the arm, and the table is clear apart from one phone.",
)
CHECK_EACH = "One phone, flat on the table, not swollen, nobody within reach."

# Not SDK codes; negative so nothing treats them as an error that may be cleared.
CODE_MOVE_TIMEOUT, CODE_MOVE_LOST, CODE_MOVE_CUT, CODE_HOLD_UNREADABLE = -951, -952, -953, -954


class Refused(RuntimeError):
    """A check failed before any motion: the program does not start."""


class PickStop(RuntimeError):
    """A fault during a try: the arm was told to stop and the program ends. `code` goes into the record."""

    def __init__(self, reason: str, code: int = 0):
        super().__init__(reason)
        self.code = int(code)


# ---------------------------------------------------------------------------------------------------------------
# the numbers
# ---------------------------------------------------------------------------------------------------------------

class Numbers:
    """profiles/pick-one-v1.toml: `n.table_z_mm` gives the value. `dry=True` uses the `dry` values of unset numbers."""

    def __init__(self, path: str = DEFAULT_NUMBERS, dry: bool = False, root: str = HERE):
        with open(path, "rb") as fh:
            self.data = tomllib.load(fh)
        if self.data.get("format") != FORMAT:
            raise Refused(f"{path}: format {self.data.get('format')!r}, expected {FORMAT!r}")
        self.path, self.dry, self.root = path, dry, root
        self.cell = CP.load(os.path.join(root, self.data["cell_profile"]), root=root)
        self.table = self.data["numbers"]
        for name, e in self.table.items():
            if sum(k in e for k in ("value", "unset", "from")) != 1:
                raise Refused(f"{path}: {name} needs exactly one of value, unset or from")
            for k in ("unit", "step", "measure", "status"):
                if k not in e:
                    raise Refused(f"{path}: {name} has no {k}")
            if e["status"] not in STATUSES:
                raise Refused(f"{path}: {name}: status {e['status']!r} is not one of {STATUSES}")

    def raw(self, name: str):
        """(value, "") or (None, why it is unset)."""
        e = self.table[name]
        if "value" in e:
            return e["value"], ""
        if "from" in e:
            try:
                return self.cell.get(e["from"]), ""
            except CP.ProfileError as exc:
                return None, str(exc)
        return None, e["unset"]

    def __getattr__(self, name: str):
        if name.startswith("_") or name not in self.__dict__.get("table", {}):
            raise AttributeError(name)
        v, why = self.raw(name)
        if why:
            if self.dry and "dry" in self.table[name]:
                return self.table[name]["dry"]
            raise Refused(f"{name} is not set: {why}")
        return v

    def missing(self) -> List[str]:
        """One line per number a live run still needs."""
        out = []
        for name, e in self.table.items():
            _, why = self.raw(name)
            if why:
                out.append(f"{name}: {e['measure']} (set it in {self.where(name)})")
        if not self.missing_value("tcp_length_checked") and self.tcp_length_checked is not True:
            out.append(f"tcp_length_checked: {self.table['tcp_length_checked']['measure']}")
        return out

    def missing_value(self, name: str) -> bool:
        return bool(self.raw(name)[1])

    def where(self, name: str) -> str:
        e = self.table[name]
        return f"{self.data['cell_profile']}, {e['from']}" if "from" in e else os.path.relpath(self.path, self.root)

    def record(self) -> dict:
        """Every value in use, for the manifest."""
        out = {}
        for name in self.table:
            try:
                out[name] = getattr(self, name)
            except Refused as exc:
                out[name] = {"unset": str(exc)}
        return out

    def page(self) -> str:
        """The setup page (docs/one-phone-setup.md): each step, its numbers, how to measure them, where to change them."""
        names = {"measure": "MEASURE", "start": "first guess", "decided": "decided"}
        lines = ["# One-phone program: which number does what", "",
                 "Made from `profiles/pick-one-v1.toml` by `python pick-one-v1.py --page`; do not edit this page, edit the file",
                 "named in the last column. **MEASURE** means the arm will not move until you fill it in. **first guess** means",
                 "it works to start with; change it from what the first tries show. **decided** means leave it.", "",
                 "## What the arm does", "",
                 "1. Asks you the safety questions, before the arm is switched on.",
                 "2. Connects, sets tool length, weight, speed cap and work box, and checks the controller kept them.",
                 "3. Checks suction (you hold a phone to the cup) and force (you push the cup).",
                 "4. Takes the pose you jogged it to as its start pose. It never makes a big first move.",
                 "5. Takes a picture; you click where the cup should land.",
                 "6. Goes straight across to that spot at the start height.",
                 "7. Comes down slowly until it touches. The camera's height is written down, never used.",
                 "8. Turns suction on and waits for the holding signal.",
                 "9. Lifts, hangs still while you watch for swing.",
                 "10. Puts the phone down, lets go, goes back up.",
                 "11. Writes one record: picture, heights, forces, and what you saw.", ""]
        for want, title in (("measure", "## Measure these first"), ("start", "## First guesses to adjust"), ("decided", "## Decided")):
            lines += [title, "", "| Number | Now | Used in step | How to get it | Change it in |", "|---|---|---|---|---|"]
            for name, e in self.table.items():
                if e["status"] != want:
                    continue
                v, why = self.raw(name)
                now = names["measure"] if why else f"{v} {e['unit']}".strip()
                lines.append("| " + " | ".join(str(c).replace("|", "/") for c in (f"`{name}`", now, e["step"], e["measure"], f"`{self.where(name)}`")) + " |")
            lines.append("")
        return "\n".join(lines)


# ---------------------------------------------------------------------------------------------------------------
# 2 and 3: the controller, the suction and the force sensor
# ---------------------------------------------------------------------------------------------------------------

def _close(a, b, tol) -> bool:
    try:
        x, y = np.asarray(a, dtype=float).ravel(), np.asarray(b, dtype=float).ravel()
    except (TypeError, ValueError):
        return False
    return x.shape == y.shape and bool(np.all(np.abs(x - y) <= tol))


def apply_controller(arm, n: Numbers, api=None, wait_s: float = 2.0) -> dict:
    """Send tool length, weight, speed caps and boundary to the controller, enable it, read all of it back and refuse on
    any difference (W2). `api` is the SDK object (arm.api); a dry run has none and returns {}. Nothing is saved to the
    controller's permanent settings."""
    api = api if api is not None else getattr(arm, "api", None)
    ec, ew = arm.get_err_warn_code()
    if ec != CODE_OK or ew[0] != 0:
        raise Refused(f"the controller reports error {ew[0] if ec == CODE_OK else '?'}: look at it in Studio first, this program clears nothing")

    def ok(what, code):
        if code != CODE_OK:
            raise Refused(f"the controller refused {what} (code {code})")
    if api is not None:
        ok("the tool length", api.set_tcp_offset(list(n.tcp_offset_mm)))
        ok("the tool weight", api.set_tcp_load(n.payload_kg, list(n.payload_cog_mm)))
        ok("the speed cap", api.set_reduced_max_tcp_speed(n.speed_cap_mm_s))
        ok("the joint speed cap", api.set_reduced_max_joint_speed(n.joint_speed_cap_deg_s))
        ok("the work boundary", api.set_reduced_tcp_boundary([int(v) for v in n.boundary_mm]))
        ok("reduced mode", api.set_reduced_mode(True))
        ok("the boundary switch", api.set_fence_mode(True))
        # after a software stop the phone stays on the cup until the person takes it off (W11): the tool outputs, suction
        # among them, must not be reset by the stop
        ok("keeping suction on at a stop", api.config_tgpio_reset_when_stop(False))
    ok("motion enable", arm.motion_enable(True))
    ok("position mode", arm.set_mode(0))
    ok("ready state", arm.set_state(0))
    if api is None:
        return {}
    time.sleep(wait_s)                       # tcp_offset and tcp_load come from the report stream, about a second behind
    code, red = api.get_reduced_states()
    if code != CODE_OK or len(red) < 6:
        raise Refused(f"the controller's speed cap and boundary cannot be read back (code {code}, {red!r})")
    load = api.tcp_load
    got = {"tcp_offset_mm": list(api.tcp_offset), "payload_kg": load[0], "payload_cog_mm": list(load[1]),
           "reduced_on": bool(red[0]), "boundary_mm": list(red[1]), "speed_cap_mm_s": red[2], "joint_speed_cap_deg_s": red[3],
           "boundary_on": bool(red[5]), "suction_kept_at_stop": not api.gpio_reset_config[1]}
    bad = [f"{k} reads {got[k]}, set {w}" for k, w, tol in (
        ("tcp_offset_mm", n.tcp_offset_mm, 0.1), ("payload_kg", n.payload_kg, 0.02), ("payload_cog_mm", n.payload_cog_mm, 1.0),
        ("boundary_mm", n.boundary_mm, 1.0), ("speed_cap_mm_s", n.speed_cap_mm_s, 1.0),
        ("joint_speed_cap_deg_s", n.joint_speed_cap_deg_s, 1.0)) if not _close(got[k], w, tol)]
    bad += [f"{k} is off" for k in ("reduced_on", "boundary_on", "suction_kept_at_stop") if not got[k]]
    if bad:
        raise Refused("the controller did not keep the settings: " + "; ".join(bad))
    return got


def holding(arm, n: Numbers) -> Optional[int]:
    """The gripper's signal: VACUUM_ON_HOLDING, VACUUM_ON_EMPTY, VACUUM_OFF, or None when it cannot be read."""
    try:
        c, v = arm.get_vacuum_gripper(hardware_version=n.vacuum_connection)
    except Exception:
        return None
    return v if c == CODE_OK else None


GONE, UNREADABLE = "the phone came off", "the holding signal cannot be read"


class HoldWatch:
    """What the holding signal says over several reads: "" (held, or not decided yet), GONE after two reads of empty or
    off (W9), UNREADABLE after three failed ones in a row (W14, `blind`). A read of holding starts both counts again. The
    two are never the same answer: after GONE suction may go off, after UNREADABLE the phone is treated as held."""

    def __init__(self, arm, n: Numbers):
        self.arm, self.n = arm, n
        self.empty = self.failed = 0
        self.last = None
        self.said = ""

    def look(self) -> str:
        self.last = v = holding(self.arm, self.n)
        if v == VACUUM_ON_HOLDING:
            self.empty = self.failed = 0
        elif v is None:
            self.failed += 1
        else:
            self.empty, self.failed = self.empty + 1, 0
        self.said = UNREADABLE if self.blind else GONE if self.empty >= 2 else ""
        return self.said

    @property
    def blind(self) -> bool:
        return self.failed >= 3

    def decide(self) -> str:
        """Read until the answer is held (""), GONE or UNREADABLE: at most six reads."""
        while not self.look() and self.last != VACUUM_ON_HOLDING:
            GD.tick(self.arm, POLL_S)
        return self.said


def _unreadable(what: str, stopped: str = "") -> PickStop:
    return PickStop(f"{what}: {UNREADABLE}{stopped}. Suction is left on: a phone may be on the cup, treat it as held",
                    CODE_HOLD_UNREADABLE)


def _free(arm, what: str) -> None:
    """Refuse to go on when somebody paused or stopped the arm. The SDK would hold the next command without a time limit
    and run it the moment the pause ends (W4)."""
    if GD._state(arm) in GD.HELD_STATES:
        raise PickStop(f"{what}: the arm is paused or stopped by somebody else; nothing was sent", CODE_MOVE_CUT)


def _suction(arm, n: Numbers, on: bool):
    c = arm.set_vacuum_gripper(on, wait=False, sync=False, hardware_version=n.vacuum_connection)
    if c != CODE_OK:
        raise PickStop(f"suction {'on' if on else 'off'} failed (code {c})", c)


def _wait(arm, seconds: float, until: Callable[[], bool] = lambda: False, poll_s: float = POLL_S) -> bool:
    """Let time pass until `until()` is true; False when the time ran out."""
    t_end = GD.clock(arm) + seconds
    for _ in range(max(1, int(math.ceil(seconds / poll_s)))):
        if until():
            return True
        GD.tick(arm, poll_s)
        if GD.clock(arm) >= t_end:
            break
    return until()


def check_suction(arm, n: Numbers, ui) -> None:
    """The signal must read empty with nothing on the cup and holding with a phone held to it (W8)."""
    ui.confirm("Suction check. Nothing touches the cup.")
    _suction(arm, n, True)
    try:
        _wait(arm, 1.0)
        if holding(arm, n) != VACUUM_ON_EMPTY:
            raise Refused(f"suction is on with nothing on the cup, but the signal reads {holding(arm, n)}, not empty (0)")
        ui.confirm("Now hold a phone flat against the cup and keep a hand under it.")
        if not _wait(arm, 5.0, lambda: holding(arm, n) == VACUUM_ON_HOLDING):
            raise Refused("a phone was held to the cup but the holding signal never came on")
    finally:
        _suction(arm, n, False)
    ui.confirm("Suction is off. Take the phone away.")


def check_force(arm, n: Numbers, ui, zero_tol_n: float = 1.0, push_n: float = 5.0) -> float:
    """The sensor must answer, read near zero after its zero, and see the person push the cup (W7). Returns the push."""
    c = arm.set_ft_sensor_enable(1)
    if c != CODE_OK:
        raise Refused(f"the force sensor cannot be switched on (code {c})")
    ui.confirm("Force check. Nothing touches the cup.")
    c = arm.set_ft_sensor_zero()
    _wait(arm, 0.3)
    f = GD.fz(arm)
    if c != CODE_OK or f is None:
        raise Refused(f"the force sensor does not answer (zero code {c}, reading {f})")
    if abs(f) > zero_tol_n:
        raise Refused(f"the force sensor reads {f:.1f} N right after its zero")
    ui.say(f"Push up on the cup with a finger, firmly, within 15 seconds (more than {push_n:.0f} N).")
    peak = [0.0]

    def pushed():
        v = GD.fz(arm)
        peak[0] = max(peak[0], abs(v)) if v is not None else peak[0]
        return peak[0] >= push_n
    if not _wait(arm, 15.0, pushed):
        raise Refused(f"the force sensor saw only {peak[0]:.1f} N of the push")
    ui.confirm(f"The sensor saw {peak[0]:.1f} N. Take your hand away.")
    return peak[0]


# ---------------------------------------------------------------------------------------------------------------
# 1, 4 and 5: checklist, start pose, aim
# ---------------------------------------------------------------------------------------------------------------

@dataclass
class Look:
    x: float
    y: float
    z: float
    yaw: float


def look_pose(arm, n: Numbers, tilt_deg: float = 2.0) -> Look:
    """The pose the person jogged to: tool straight down and high enough, else refused (W3)."""
    c, p = arm.get_position()
    if c != CODE_OK:
        raise Refused(f"the arm's position cannot be read (code {c})")
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, -tool_axis(*p[3:6])[2]))))
    if tilt > tilt_deg:
        raise Refused(f"the tool is {tilt:.1f} degrees off straight down: jog it to roll 180, pitch 0")
    low = n.table_z_mm + n.look_z_min_mm
    if p[2] < low:
        raise Refused(f"the cup is at z {p[2]:.0f} mm, too low: jog it to {low:.0f} mm or higher")
    return Look(p[0], p[1], p[2], p[5])


def confirm_all(ui, checks=CHECKS) -> None:
    for c in checks:
        ui.confirm(c)


@dataclass
class Target:
    x: float
    y: float
    pixel: tuple
    camera_height_mm: Optional[float] = None     # the camera's idea of the face's height over the table: recorded only (W5)
    depth_valid: float = 0.0


def target_from_click(n: Numbers, model, depth_m, pixel, patch: int = 12) -> Target:
    """The click's line of sight cut with a level plane one phone thickness over the table (mm, base frame). The depth
    image is not used for the target; what it says is recorded. Refuses outside the pick box (W10)."""
    u, v = float(pixel[0]), float(pixel[1])
    eye = np.asarray(model.position(), dtype=float)
    ray = np.asarray(model.pixels_to_world(u, v, 1.0), dtype=float) - eye
    z = (n.table_z_mm + n.phone_nominal_mm) / 1000.0
    if ray[2] > -0.1:
        raise Refused("the camera does not look down at that point: check its position file")
    p = eye + ray * ((z - eye[2]) / ray[2])
    x, y = float(p[0]) * 1000.0, float(p[1]) * 1000.0
    x0, x1, y0, y1 = n.pick_box_mm
    if not (x0 <= x <= x1 and y0 <= y <= y1):
        raise Refused(f"that point is at ({x:.0f}, {y:.0f}) mm, outside the pick box {list(n.pick_box_mm)}")
    t = Target(x, y, (u, v))
    if depth_m is not None:
        i, j = int(round(v)), int(round(u))
        d = np.asarray(depth_m)[max(0, i - patch):i + patch + 1, max(0, j - patch):j + patch + 1]
        good = d[np.isfinite(d) & (d > 0)]
        t.depth_valid = round(good.size / d.size, 3) if d.size else 0.0
        if good.size:
            t.camera_height_mm = round(float(model.pixels_to_world(u, v, float(np.median(good)))[2]) * 1000.0 - n.table_z_mm, 1)
    return t


# ---------------------------------------------------------------------------------------------------------------
# 6 to 10: the moves
# ---------------------------------------------------------------------------------------------------------------

def timed_move(arm, n: Numbers, x, y, z, yaw, speed, what: str, watch: bool = False) -> bool:
    """One straight tool-down move, polled to its end with a time limit (W4). `watch`: read the holding signal on the
    way; a lost phone stops the arm and returns False (W9), an unreadable signal stops it and raises with suction left on
    (W14). Arrived means: seen moving (or 0.5 s after the command), idle for 50 ms, at the goal. A paused or stopped arm has not
    arrived. Anything else than a clean arrival raises PickStop after the arm was told to stop."""
    p0 = GD._xyz(arm)
    if p0 is None:
        raise PickStop(f"{what}: the arm's position cannot be read", CODE_MOVE_LOST)
    _free(arm, what)
    goal = (float(x), float(y), float(z))
    r, p, w = tool_down_rpy(yaw)
    code = arm.set_position(x=goal[0], y=goal[1], z=goal[2], roll=r, pitch=p, yaw=w, speed=speed, mvacc=n.move_acc_mm_s2, wait=False)
    if MO.classify(code) != MO.OK:
        raise PickStop(f"{what}: move refused (code {code}, controller error {MO.err_code(arm)})", code)

    def stop():
        return GD.stop_arm(arm, seen, GD.stop_drift_mm(speed))

    def cut(why, c):
        raise PickStop(f"{what}: {why}; {stop().words}", c)
    t0 = GD.clock(arm)
    limit = 2.0 * math.dist(p0, goal) / max(speed, 1e-3) + 3.0
    hold = HoldWatch(arm, n) if watch else None
    started, last, idle_t = False, p0, None
    while True:
        GD.tick(arm, POLL_S)
        t = GD.clock(arm) - t0
        lost = hold.look() if hold else ""
        pos = GD._xyz(arm)
        st = GD._state(arm)                          # last, so that nothing is read between it and a stop
        last = pos if pos is not None else last
        seen = (st, last)
        if st is None or pos is None:
            cut("lost contact with the controller", CODE_MOVE_LOST)
        if st in GD.HELD_STATES:
            cut(f"{'paused' if st == STATE_PAUSED else 'stopped'} {math.dist(pos, goal):.0f} mm from the end (controller error "
                f"{MO.err_code(arm)})", CODE_MOVE_CUT)
        if lost:
            s = stop()
            if lost == UNREADABLE:
                raise _unreadable(what, "; " + s.words)
            if not s.verified or s.held:
                raise PickStop(f"{what}: the phone came off; {s.words}", CODE_MOVE_CUT)
            return False
        idle_t = None if st == STATE_MOVING else t if idle_t is None else idle_t
        if st == STATE_MOVING:
            started = True
        elif (started or t > 0.5) and t - idle_t >= GD.REST_S - 1e-9:
            if math.dist(pos, goal) <= ARRIVE_MM:
                return True
            if t > 0.5:
                cut(f"ended {math.dist(pos, goal):.0f} mm short (state {st}, controller error {MO.err_code(arm)})", CODE_MOVE_CUT)
        if t > limit:
            cut(f"not finished after {limit:.0f} s", CODE_MOVE_TIMEOUT)


@dataclass
class Touch:
    kind: str                               # "phone", "nothing" or "table"
    z_mm: Optional[float] = None            # TCP z where it touched
    height_mm: Optional[float] = None       # the same over the table: the phone's thickness if it lies flat
    peak_n: float = 0.0
    press_mm: float = 0.0
    trace: list = field(default_factory=list)      # (z mm, force N), the last 60 samples


def _guard(arm, n: Numbers, x, y, z_end, yaw, press, what, hold: Optional[HoldWatch] = None) -> GD.GuardResult:
    """The guarded descent; raises PickStop on anything but a good end. With `hold` the holding signal is watched on the
    way, and a lost phone comes back as outcome LOAD_LOST with the arm verified at rest."""
    g = GD.guarded_descent(arm, x, y, z_end, yaw, speed=n.touch_speed_mm_s, acc=n.move_acc_mm_s2, threshold_n=n.touch_force_n,
                           press_mm=press, press_max_n=n.press_max_n, arrive_tol_mm=0.5, trace=True,
                           watch=hold.look if hold is not None else None)
    if g.ok:
        return g
    words = "stop verified"
    if not g.stop_ok:                                # never stopped, or not verified: once more, and still say so
        s = GD.stop_arm(arm)
        words = (s if g.stop_ok is None else GD.Stop(False, s.held)).words
    if g.outcome == GD.Outcome.LOAD_LOST:
        if hold.said == UNREADABLE:
            raise _unreadable(what, "; " + words)
        if g.stop_ok:
            return g
    raise PickStop(f"{what}: {g.outcome} ({g.note}); {words}", g.guard_code)


def _creep_to_seal(arm, n: Numbers, x, y, z_end, yaw) -> Optional[float]:
    """The fallback without a force sensor (W12): suction on, creep down, stop when the holding signal comes on.
    Returns the TCP z where it sealed, or None at the lower limit. The signal is the only thing that ends the descent on
    a phone, so there is no descent without it, nor without a position to start from."""
    what = "creep down"
    last = GD._xyz(arm)
    if last is None:
        raise PickStop(f"{what}: the arm's position cannot be read", CODE_MOVE_LOST)
    _free(arm, what)
    _suction(arm, n, True)
    hold = HoldWatch(arm, n)
    if hold.decide() == UNREADABLE:
        raise _unreadable(what)
    r, p, w = tool_down_rpy(yaw)
    code = arm.set_position(x=x, y=y, z=z_end, roll=r, pitch=p, yaw=w, speed=n.touch_speed_mm_s, mvacc=n.move_acc_mm_s2, wait=False)
    if MO.classify(code) != MO.OK:
        raise PickStop(f"{what} refused (code {code})", code)
    t0, limit = GD.clock(arm), 2.0 * abs(last[2] - z_end) / n.touch_speed_mm_s + 3.0
    started, idle_t = False, None
    while True:
        GD.tick(arm, 0.005)
        hold.look()
        pos = GD._xyz(arm)
        st = GD._state(arm)
        last = pos if pos is not None else last
        t = GD.clock(arm) - t0
        started = started or st == STATE_MOVING
        idle_t = None if st == STATE_MOVING else t if idle_t is None else idle_t
        ended = idle_t is not None and (started or t > 0.5) and t - idle_t >= GD.REST_S - 1e-9
        if st is None or pos is None or st in GD.HELD_STATES or t > limit or (ended and abs(pos[2] - z_end) > 0.5):
            raise PickStop(f"{what} did not finish (state {st}); {GD.stop_arm(arm, (st, last)).words}", CODE_MOVE_CUT)
        if hold.last == VACUUM_ON_HOLDING:
            s = GD.stop_arm(arm, (st, last))
            if not s.verified or s.held:
                raise PickStop(f"{what}: sealed; {s.words}", CODE_MOVE_CUT)
            return GD._z(arm)
        if hold.blind:                               # empty is the normal answer here, only blindness matters
            raise _unreadable(what, "; " + GD.stop_arm(arm, (st, last)).words)
        if ended:
            return None


def touch_down(arm, n: Numbers, t: Target, look: Look) -> Touch:
    """Down to `slow_from_mm`, then slowly until contact or `lowest_mm`. The heights are fixed over the table; the
    camera's height is not an input (W5). A touch under `phone_min_mm` is the table (W6)."""
    timed_move(arm, n, t.x, t.y, n.table_z_mm + n.slow_from_mm, look.yaw, n.move_speed_mm_s, "going down to the slow height")
    z_end = n.table_z_mm + n.lowest_mm
    if n.touch == "seal":
        z, g = _creep_to_seal(arm, n, t.x, t.y, z_end, look.yaw), None
    else:
        g = _guard(arm, n, t.x, t.y, z_end, look.yaw, n.press_mm, "coming down")
        z = g.z_contact_mm if g.tripped else None
    if z is None:
        return Touch("nothing", trace=g.trace[-60:] if g else [])
    h = z - n.table_z_mm
    return Touch("phone" if h >= n.phone_min_mm else "table", round(z, 2), round(h, 2), round(g.peak_n, 2) if g else 0.0,
                 round(g.press_mm, 2) if g else 0.0, g.trace[-60:] if g else [])


def suction_on(arm, n: Numbers) -> Optional[float]:
    """Suction on; seconds until the holding signal came, or None when it did not within `seal_wait_s`. A signal that
    cannot be read at the end of the wait is not "no seal": PickStop, suction left on (W14)."""
    _free(arm, "suction on")
    _suction(arm, n, True)
    t0 = GD.clock(arm)
    if not _wait(arm, n.seal_wait_s, lambda: holding(arm, n) == VACUUM_ON_HOLDING):
        said = HoldWatch(arm, n).decide()
        if said == UNREADABLE:
            raise _unreadable("waiting for the seal")
        if said == GONE:
            return None
    return round(GD.clock(arm) - t0, 3)


def put_down(arm, n: Numbers, x, y, yaw, z_touch: float) -> bool:
    """From the lift height: down to where the cup was when it touched the phone on the table, suction off, wait. The
    holding signal is watched to the end and read once more before suction goes off (W9). False when the phone came off
    on the way down; PickStop with suction on when nobody can say (W14)."""
    if not timed_move(arm, n, x, y, z_touch + 15.0, yaw, n.lift_speed_mm_s, "lowering the phone", watch=True):
        return False
    what = "setting the phone down"
    hold = HoldWatch(arm, n)
    if n.touch == "seal":
        if not timed_move(arm, n, x, y, z_touch, yaw, n.touch_speed_mm_s, what, watch=True):
            return False
    elif not _guard(arm, n, x, y, z_touch, yaw, 0.0, what, hold).ok:
        return False
    said = hold.decide()
    if said == UNREADABLE:
        raise _unreadable(what)
    if said == GONE:
        return False
    _free(arm, what)
    _suction(arm, n, False)
    _wait(arm, n.release_s)
    return True


# ---------------------------------------------------------------------------------------------------------------
# one try, and the session
# ---------------------------------------------------------------------------------------------------------------

@dataclass
class Try:
    """One try as the record keeps it."""
    outcome: str = ""
    target_mm: Optional[tuple] = None
    pixel: Optional[tuple] = None
    camera_height_mm: Optional[float] = None
    depth_valid: Optional[float] = None
    touch: Optional[Touch] = None
    seal_s: Optional[float] = None
    held_weight_n: Optional[float] = None
    placed_mm: Optional[tuple] = None
    seen: str = ""


def one_try(arm, n: Numbers, look: Look, t: Target, ui, res: Optional[Try] = None) -> Try:
    """Steps 6 to 10. Always ends over the start pose with suction off, or raises PickStop."""
    res = res if res is not None else Try()
    res.target_mm, res.pixel = (round(t.x, 1), round(t.y, 1)), t.pixel
    res.camera_height_mm, res.depth_valid = t.camera_height_mm, t.depth_valid

    def home(x, y):
        timed_move(arm, n, x, y, look.z, look.yaw, n.move_speed_mm_s, "going up")
        timed_move(arm, n, look.x, look.y, look.z, look.yaw, n.move_speed_mm_s, "going back to the start pose")

    timed_move(arm, n, t.x, t.y, look.z, look.yaw, n.move_speed_mm_s, "going over the phone")
    res.touch = tc = touch_down(arm, n, t, look)
    if tc.kind != "phone":
        if n.touch == "seal":
            _suction(arm, n, False)
        res.outcome = "nothing touched" if tc.kind == "nothing" else "touched the table"
        home(t.x, t.y)
        return res
    cam = "no reading" if t.camera_height_mm is None else f"{t.camera_height_mm:.1f} mm"
    ui.say(f"Touched at {tc.height_mm:.1f} mm over the table (the camera said {cam}), peak {tc.peak_n:.1f} N.")
    res.seal_s = suction_on(arm, n)
    if res.seal_s is None:
        _suction(arm, n, False)
        res.outcome = "no seal"
        _wait(arm, n.release_s)
        home(t.x, t.y)
        return res
    z_lift = n.table_z_mm + n.lift_mm
    if not timed_move(arm, n, t.x, t.y, z_lift, look.yaw, n.lift_speed_mm_s, "lifting", watch=True):
        return _dropped(arm, n, res, "dropped in the lift", home)
    if n.touch != "seal":
        f = GD.fz(arm)
        res.held_weight_n = None if f is None else round(abs(f), 2)
    ui.say("Holding still. Watch for swing.")
    hold = HoldWatch(arm, n)
    if _wait(arm, n.hold_s, lambda: bool(hold.look())):
        if hold.said == UNREADABLE:
            raise _unreadable("holding still")
        return _dropped(arm, n, res, "dropped while hanging", home)
    x, y = (t.x, t.y) if n.place_mm == "same" else (float(n.place_mm[0]), float(n.place_mm[1]))
    if (x, y) != (t.x, t.y) and not timed_move(arm, n, x, y, z_lift, look.yaw, n.lift_speed_mm_s, "carrying", watch=True):
        return _dropped(arm, n, res, "dropped in the carry", home)
    if not put_down(arm, n, x, y, look.yaw, tc.z_mm):
        return _dropped(arm, n, res, "dropped while lowering", home)
    res.placed_mm, res.outcome = (round(x, 1), round(y, 1)), "picked and put down"
    home(x, y)
    return res


def _dropped(arm, n: Numbers, res: Try, outcome: str, home) -> Try:
    """The holding signal was read as empty (GONE, never UNREADABLE): suction off, back to the start pose."""
    p = GD._xyz(arm)
    if p is None:
        raise PickStop(f"{outcome}, and the arm's position cannot be read", CODE_MOVE_LOST)
    _suction(arm, n, False)
    res.outcome = outcome
    home(p[0], p[1])
    return res


def run(arm, frames, n: Numbers, rec, ui, max_tries: int = 20) -> List[Try]:
    """The session after the checks: aim, try, record, ask again. `frames` is a frame source (cell.frames_real.RealFrames
    or a stand-in) with motion_started and motion_ended; `rec` a cell.recorder.Recorder of kind "one-phone"."""
    look = look_pose(arm, n)
    ui.say(f"Start pose: ({look.x:.0f}, {look.y:.0f}, {look.z:.0f}) mm.")
    out: List[Try] = []
    frames.motion_ended(time.time_ns())
    while len(out) < max_tries and not rec.failed:
        rgb, depth_m, model, cam = frames()
        saved = rec.frame(rgb, depth_m, cam, getattr(frames, "last_meta", None))
        if rec.failed:
            break
        pixel = ui.click(os.path.join(rec.folder, saved["colour"]), rgb)
        if pixel is None:
            break
        try:
            t = target_from_click(n, model, depth_m, pixel)
        except Refused as exc:
            ui.say(str(exc))
            continue
        ui.say(f"The cup will come down at ({t.x:.0f}, {t.y:.0f}) mm.")
        if not ui.ask_yes(CHECK_EACH + " Go?"):
            break
        res = Try()
        rec.begin_pick({"x_mm": t.x, "y_mm": t.y, "pixel": list(t.pixel)}, zone="one-phone")
        frames.motion_started()
        try:
            one_try(arm, n, look, t, ui, res)
        except BaseException as exc:
            try:
                arm.set_state(STATE_STOPPED)             # before the record: a file can take long to write (W19)
            except Exception:
                pass                                     # the session's emergency stop follows
            res.outcome = "stopped"
            res.seen = f"{type(exc).__name__}: {exc}"
            rec.record_pick(res, outcome=res.outcome)
            raise
        frames.motion_ended(time.time_ns())
        res.seen = ui.ask(f"{res.outcome}. What did you see (swing, slip, sound, marks)? ")
        pid = rec.record_pick(res, outcome=res.outcome)
        ui.say(f"Recorded as {pid}.")
        out.append(res)
    return out
