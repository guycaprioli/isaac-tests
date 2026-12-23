"""Pick ONE phone on the real arm, slowly, with a person at the stop button (issue #189 step 1).

    python pick-one-v1.py                 dry run: no arm, no camera, a pretend phone; shows every step
    python pick-one-v1.py --missing       what still has to be measured before a live run
    python pick-one-v1.py --page          the setup page (docs/one-phone-setup.md) from the numbers file
    LIVE=1 python pick-one-v1.py          the real arm and camera

Run it in ~/env_viam (it has the camera driver and the arm SDK). Numbers: profiles/pick-one-v1.toml. Each try is
recorded under data/real/<date>/<batch>/. Ctrl-C stops the arm at once; the stop button is the one to trust.
A live run takes the controller and camera locks. FMEA section W (docs/fmea-review-2026-12-20.md).
"""
import os
import signal
import sys
import threading
import time

import numpy as np

from cell import guarded as GD
from cell import locks
from cell import pick_one as P
from cell import recorder as REC
from cell.arm import VACUUM_OFF, VACUUM_ON_EMPTY, VACUUM_ON_HOLDING, tool_down_rpy
from cell.arm_fake import FakeArm
from cell.arm_real import RealArm
from cell.perception_vision import CameraModel

LIVE = os.environ.get("LIVE") == "1"


def say(msg):
    print("RESULT " + msg, flush=True)


class Person:
    """The person at the keyboard. Only a typed "yes" is a yes."""

    def say(self, text):
        print(text, flush=True)

    def ask(self, text):
        return input(text).strip()

    def ask_yes(self, text):
        return self.ask(f"{text} [type yes] ").lower() == "yes"

    def confirm(self, text):
        if not self.ask_yes(text):
            raise P.Refused(f"not confirmed: {text}")

    def click(self, path, rgb):
        """A window with the picture; a click returns its pixel, closing the window returns None (done)."""
        import tkinter as tk
        from PIL import Image, ImageTk
        img = Image.fromarray(np.asarray(rgb)[..., :3].astype(np.uint8))
        root = tk.Tk()
        k = min(1.0, (root.winfo_screenwidth() - 80) / img.width, (root.winfo_screenheight() - 160) / img.height)
        root.title("Click where the cup should land: flat, away from the camera bump. Close the window to finish.")
        photo = ImageTk.PhotoImage(img.resize((int(img.width * k), int(img.height * k))))
        got = []
        label = tk.Label(root, image=photo, cursor="crosshair")
        label.pack()
        label.bind("<Button-1>", lambda e: (got.append((e.x / k, e.y / k)), root.destroy()))
        root.mainloop()
        print(f"picture: {path}", flush=True)
        return got[0] if got else None


class PretendPerson(Person):
    """Dry run and tests: says yes, clicks once per entry of `clicks`, moves a pretend phone or hand when told to."""

    def __init__(self, arm, clicks, quiet=False, no_to=None):
        self.arm, self.clicks, self.quiet, self.no_to, self.heard = arm, list(clicks), quiet, no_to, []

    def say(self, text):
        self.heard.append(text)
        if not self.quiet:
            print(text, flush=True)
        if text.startswith("Push up"):
            self.arm.push_n = 12.0

    def ask(self, text):
        self.say(text)
        self.arm.push_n = 0.0
        if "hold a phone flat" in text:
            self.arm.hand_phone = True
        elif "Take the phone away" in text:
            self.arm.hand_phone = False
        return "no" if self.no_to and self.no_to in text else "yes"

    def click(self, path, rgb):
        return self.clicks.pop(0) if self.clicks else None


class PretendArm(FakeArm):
    """A FakeArm with one phone lying on the table: contact force, suction and the held phone's weight."""

    def __init__(self, n, xy_mm=(400.0, 0.0), thick_mm=9.0, weight_n=2.0, **kw):
        super().__init__(**kw)
        self.table, self.xy, self.thick, self.weight = float(n.table_z_mm), xy_mm, thick_mm, weight_n
        self.present, self.held, self.hand_phone, self.push_n, self.sealing = True, False, False, 0.0, True
        self.drop_above_mm = None                 # the phone comes off once the cup is this high over the table
        self.ft_fn = lambda arm: arm.force()
        self.set_floor(None)
        self.ceiling_z_m = None

    def _over_phone(self):
        p = self._position
        return self.present and abs(p[0] - self.xy[0]) < 35 and abs(p[1] - self.xy[1]) < 35

    def _under_mm(self):
        """How far the cup is pressed into whatever is under it (mm)."""
        top = self.table + (self.thick if self._over_phone() or self.held else 0.0)
        return max(0.0, top - self._position[2])

    def force(self):
        self._update()
        return [0.0, 0.0, 3.0 + 4.0 * self._under_mm() + self.push_n - (self.weight if self.held else 0.0), 0.0, 0.0, 0.0]

    def _update(self):
        if self.held and (not self._vacuum_on or (self.drop_above_mm is not None and self._position[2] - self.table > self.drop_above_mm)):
            self.held = False
            self.xy = (self._position[0], self._position[1])
        elif not self.held and self._vacuum_on and self.sealing and self._over_phone() and self._under_mm() > 0.05 and self.drop_above_mm != 0:
            self.held = True

    def set_vacuum_gripper(self, on, **kw):
        self._settle()
        c = super().set_vacuum_gripper(on, **{**kw, "wait": False})
        self._update()
        return c

    def get_vacuum_gripper(self, hardware_version=1):
        self._settle()
        self._update()
        if not self._vacuum_on:
            return 0, VACUUM_OFF
        return 0, VACUUM_ON_HOLDING if (self.held or self.hand_phone) else VACUUM_ON_EMPTY


class PretendFrames:
    """One made-up picture from straight above the start pose; same call as cell.frames_real.RealFrames."""
    last_meta = {"source": "pretend"}

    def __init__(self, look_xyz_mm, camera_says_mm=9.0, table_mm=0.0, size=(640, 360)):
        x, y, z = (v / 1000.0 for v in look_xyz_mm)
        M = np.eye(4)
        M[3, :3] = (x, y, z + 0.1)
        self.model = CameraModel.from_intrinsics(450.0, 450.0, size[0] / 2, size[1] / 2, M, size)
        self.depth = np.full((size[1], size[0]), z + 0.1 - (table_mm + camera_says_mm) / 1000.0, dtype=np.float32)
        self.moving = True

    def motion_started(self):
        self.moving = True

    def motion_ended(self, t_ns=None):
        self.moving = False

    def __call__(self):
        assert not self.moving, "a picture was asked for while the arm moves"
        return np.full(self.depth.shape + (3,), 90, dtype=np.uint8), self.depth, self.model, "wrist"

    def pixel_of(self, x_mm, y_mm, z_mm):
        u, v, _ = self.model.world_to_pixel((x_mm / 1000.0, y_mm / 1000.0, z_mm / 1000.0))
        return u, v

    def close(self):
        pass


def session(arm, open_frames, n, rec, ui, api=None):
    """The checks, then the tries. The arm is stopped and the record closed however it ends."""
    exc_seen = None
    frames = None
    try:
        P.confirm_all(ui)
        arm.ceiling_z_m = n.ceiling_z_m
        arm.set_floor((n.table_z_mm - n.floor_margin_mm) / 1000.0, ())
        rec.manifest["extra"]["controller"] = P.apply_controller(arm, n, api)
        P.check_suction(arm, n, ui)
        if n.touch != "seal":
            rec.manifest["extra"]["push_seen_n"] = P.check_force(arm, n, ui)
        frames = open_frames()
        tries = P.run(arm, frames, n, rec, ui)
        say(f"{len(tries)} tries: " + ("; ".join(t.outcome for t in tries) or "none"))
        return tries
    except BaseException as exc:
        exc_seen = exc
        arm.emergency_stop()
        reads = P.holding(arm, n)
        held = None if reads is None else reads == VACUUM_ON_HOLDING       # None: nobody can say, so the person is told
        say(f"STOPPED: {type(exc).__name__}: {exc}")
        if held:
            say("A phone is still on the cup and suction is on: hold it, then switch suction off in Studio.")
        elif held is None:
            say("The holding signal cannot be read. Treat the phone as held: put a hand under it, then switch suction off in Studio.")
        rec.manifest["extra"]["phone_on_cup_at_stop"] = held
        raise
    finally:
        if frames is not None:
            frames.close()
        rec.finish(None, exception=exc_seen)


def open_record(n, root, arm, live):
    return REC.Recorder.open(root, input_count=0, kind="one-phone", arm=arm, settings=n.record(), log=lambda m: print(m, flush=True),
                             extra={"script": "pick-one-v1.py", "live": live})


def dry(record_root):
    n = P.Numbers(dry=True)
    for line in n.missing():
        say("still to do before a live run: " + line)
    arm = RealArm("dry-run", dry_run=True, tool_length_mm=n.tcp_offset_mm[2])
    arm._shadow = fake = PretendArm(n)
    fake.connect(); fake.motion_enable(True); fake.set_mode(0); fake.set_state(0)
    look = (400.0, 0.0, n.table_z_mm + 300.0)
    r, p, w = tool_down_rpy(0.0)
    fake.set_position(*look, r, p, w, wait=True)             # the person's jog
    frames = PretendFrames(look, camera_says_mm=16.5, table_mm=n.table_z_mm)
    ui = PretendPerson(fake, [frames.pixel_of(*fake.xy, n.table_z_mm + n.phone_nominal_mm)])
    return session(arm, lambda: frames, n, open_record(n, record_root, arm, False), ui)


class CtrlC:
    """Ctrl-C with the arm live (FMEA W11). The SDK holds one plain lock round every controller call and swallows whatever
    is raised inside it, so a handler that runs in the middle of a call can neither send the stop itself (it would wait
    for its own lock) nor raise. The stop goes out from another thread, as soon as the running call has its answer;
    KeyboardInterrupt is raised at once outside a call, else when the call returns. It is raised once: a second Ctrl-C
    during the clean-up only stops the arm again."""

    def __init__(self, arm):
        self.arm, self.send = arm, arm._send
        self.inside, self.pending, self.raised = 0, False, False
        arm._send = self._send

    def _raise(self):
        self.pending, self.raised = False, True
        raise KeyboardInterrupt("Ctrl-C")

    @staticmethod
    def _in_sdk(frame) -> bool:
        while frame is not None:
            if "/xarm/" in frame.f_code.co_filename.replace(os.sep, "/"):
                return True
            frame = frame.f_back
        return False

    def __call__(self, signum, frame):
        threading.Thread(target=self.arm.emergency_stop, name="ctrl-c stop", daemon=True).start()
        if self.raised:
            return
        if self.inside or self._in_sdk(frame):
            self.pending = True
        else:
            self._raise()

    def _send(self, name, *args, **kwargs):
        if threading.current_thread() is not threading.main_thread():
            return self.send(name, *args, **kwargs)
        self.inside += 1
        try:
            return self.send(name, *args, **kwargs)
        finally:
            self.inside -= 1
            if self.pending and not self.inside:
                self._raise()


def live():
    n = P.Numbers()
    todo = n.missing()
    if todo:
        say(f"no live run: {len(todo)} numbers are still missing")
        for line in todo:
            say("  " + line)
        return 1
    from cell import frames_real as FR
    ui = Person()
    with locks.hold("controller", "pick-one-v1", timeout_s=20), locks.hold("camera", "pick-one-v1", timeout_s=20):
        arm = RealArm(n.arm_ip, tool_length_mm=n.tcp_offset_mm[2])
        signal.signal(signal.SIGINT, CtrlC(arm))
        T_tcp = FR.flange_from_xarm_pose(n.tcp_offset_mm)

        def flange_pose():
            c, p = arm.get_position()
            if c != 0:
                raise P.PickStop(f"the arm's position cannot be read for the picture (code {c})", c)
            return FR.flange_from_xarm_pose(p) @ np.linalg.inv(T_tcp)

        def open_frames():
            return FR.open_cameras(os.path.join(P.HERE, n.data["cameras"]), names=[n.data["camera"]], flange_pose=flange_pose)[n.data["camera"]]
        try:
            session(arm, open_frames, n, open_record(n, REC.DEFAULT_ROOT, arm, True), ui)
        finally:
            arm.disconnect()
    return 0


def main(argv):
    if "--page" in argv:
        print(P.Numbers().page())
        return 0
    if "--missing" in argv:
        todo = P.Numbers().missing()
        say(f"{len(todo)} numbers to measure before a live run")
        for line in todo:
            say("  " + line)
        return 0
    if LIVE:
        try:
            return live()
        except (P.Refused, P.PickStop, KeyboardInterrupt) as exc:
            say(f"ended: {exc}")
            return 1
    import tempfile
    root = tempfile.mkdtemp(prefix="pick-one-dry-")
    dry(root)
    say(f"dry run only, nothing was sent to an arm; its record is in {root}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
