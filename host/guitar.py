"""Settings, pick gestures, demos and MIDI input."""

import math
import queue
import threading
import time
from pathlib import Path

import yaml

from link import Link, RobotError

HERE = Path(__file__).resolve().parent
CONFIG = HERE / "config.yaml"
CALIBRATION = HERE / "calibration.yaml"


# ---------------------------------------------------------------- settings
def load():
    cfg = yaml.safe_load(CONFIG.read_text()) or {}
    cal = yaml.safe_load(CALIBRATION.read_text()) if CALIBRATION.exists() else None
    return cfg, cal or {}


def save_calibration(cal):
    CALIBRATION.write_text("# Written by the GUI. Overrides config.yaml\n" + yaml.safe_dump(cal, sort_keys=False))


def merged(cfg, cal, key):
    """A section from config.yaml with any calibrated values on top."""
    base = cfg.get(key, {})
    over = cal.get(key)
    if isinstance(base, dict):
        return {**base, **(over or {})}
    return base if over is None else over


def connect(port, cfg, cal, recorder=None):
    link = Link(port, recorder)
    apply(link, cfg, cal)
    return link


def apply(link, cfg, cal):
    lim = merged(cfg, cal, "limits")
    link.cmd("LIMITS", lim["vx"], lim["ax"], lim["vphi"], lim["aphi"])
    link.cmd("SIGNS", *merged(cfg, cal, "signs"))
    link.cmd("TRAVEL", merged(cfg, cal, "travel"))
    u = merged(cfg, cal, "uart")
    link.cmd("UARTCFG", u["baud_a"], u["addr_a"], u["baud_b"], u["addr_b"])
    link.cmd("STREAM", 50)
    link.status()


# ---------------------------------------------------------------- gestures
class Guitar:
    def __init__(self, link, cfg, cal):
        g = merged(cfg, cal, "gestures")
        self.link = link
        self.clear = float(g["clear_angle"])
        self.strum_tilt = float(g["strum_angle"])
        self.margin = float(g["string_margin"])
        self.end_zone = float(g["end_zone"])
        self.radius = float(g.get("tip_radius", 25))
        self.shape = str(g.get("pluck_shape", "u")).lower()
        self.width = float(g.get("pluck_width", 0.6))
        self.depth = float(g.get("pluck_depth", 0))
        self.dip = float(g.get("pluck_dip", 3))
        self.pluck_time = float(g.get("pluck_time", 0.12))
        self.ready_wait = float(g.get("ready_wait", 1.0))
        self.strings = {int(k): float(v) for k, v in (cal.get("strings") or {}).items()}
        if len(self.strings) < 6:  # guess the rest from the spacing
            mid = link.travel / 2
            for n in range(1, 7):
                self.strings.setdefault(n, mid + (n - 3.5) * float(g["string_spacing"]))
        self.side = 1     # which way the pick leans while lifted
        self.tip = None   # tip x where the last gesture ended

    def lean(self):
        """Lift side that keeps the carriage inside its travel for every string. 1 or -1."""
        xs = sorted(self.strings.values())
        a = self.width * self.spacing() / 2
        lo, hi = xs[0] - max(a, self.margin), xs[-1] + max(a, self.margin)
        lim_lo, lim_hi = 5.0, self.link.travel - 5.0  # firmware keeps 5 mm clear of each end

        def overflow(side):
            off = self.radius * math.sin(math.radians(side * self.clear))
            return max(0, lim_lo - (lo - off)) + max(0, (hi - off) - lim_hi)
        return min((1, -1), key=lambda sd: (overflow(sd), sd != self.side))

    def ready(self, pause=True):
        """Lift in place, travel lifted to just past the highest string, and pause."""
        self.side = self.lean()
        up = self.side * self.clear
        x, phi = self.link.pose
        here = self.tip_x(x, phi)
        park = max(self.strings.values()) + self.margin
        self.link.wait_idle()
        self.link.note(ev="ready", side=self.side, park=park)
        self.link.move(self.carriage_x(here, up), up)
        self.link.move(self.carriage_x(park, up), up)
        if pause:
            time.sleep(self.ready_wait)
        self.tip = park

    def spacing(self):
        xs = sorted(self.strings.values())
        gaps = sorted(b - a for a, b in zip(xs, xs[1:]))
        return gaps[len(gaps) // 2] if gaps else 10.0

    def tip_x(self, x, phi):
        return x + self.radius * math.sin(math.radians(phi))

    def carriage_x(self, tip, phi):
        return tip - self.radius * math.sin(math.radians(phi))

    def _path(self, pts, speeds, wait):
        """Move the tip through (tip x, angle) points."""
        for i, ((t, phi), sp) in enumerate(zip(pts, speeds)):
            self.link.move(self.carriage_x(t, phi), phi, speed=sp, wait=wait and i == len(pts) - 1)

    @staticmethod
    def _leg(a, b, n):
        return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n + 1)]

    def pluck_path(self, string):
        """Tip points for one pluck and the sweep direction. Approaches from the near side."""
        xs = self.strings[string]
        cur = self.tip if self.tip is not None else self.tip_x(*self.link.pose)
        d = 1 if xs >= cur else -1
        a = self.width * self.spacing() / 2
        up, low = self.side * self.clear, self.side * self.depth
        start, end = (xs - d * a, up), (xs + d * a, up)
        if self.shape == "v":
            body = self._leg(start, (xs, low), 3) + self._leg((xs, low), end, 3)
        elif self.shape == "square":
            body = self._leg(start, (start[0], low), 3) + [(end[0], low)] + self._leg((end[0], low), end, 3)
        else:
            body = []
            for k in range(1, 9):
                th = math.pi * k / 8
                body.append((xs - d * a * math.cos(th), low + (up - low) * (1 - math.sin(th))))
        return [start] + body, d

    def x_range(self):
        """Carriage range where a tilted pick can't reach the frame."""
        return self.end_zone, self.link.travel - self.end_zone

    def _phi_at(self, h):
        """Pick angle that puts the tip h mm above its lowest point."""
        return self.side * math.degrees(math.acos(min(max(1 - h / self.radius, -1), 1)))

    def pluck_smooth(self, string, speed=1.0):
        """One continuous U streamed as live targets. Dip is set in mm below the lifted height."""
        xs = self.strings[string]
        cur = self.tip if self.tip is not None else self.tip_x(*self.link.pose)
        d = 1 if xs >= cur else -1
        a = self.width * self.spacing() / 2
        lift = self.radius * (1 - math.cos(math.radians(self.clear)))
        up = self.side * self.clear
        self.link.wait_idle()
        self.link.move(self.carriage_x(xs - d * a, up), up)
        T = max(self.pluck_time / max(speed, 0.05), 0.03)
        t0 = time.time()
        while True:
            u = min((time.time() - t0) / T, 1.0)
            th = math.pi * (1 - math.cos(math.pi * u)) / 2  # eases in and out
            phi = self._phi_at(lift - self.dip * math.sin(th))
            self.link.target(self.carriage_x(xs - d * a * math.cos(th), phi), phi)
            if u >= 1:
                break
            time.sleep(0.005)
        self.tip = xs + d * a
        time.sleep(0.03)  # let the chase land

    def pluck(self, string, speed=1.0, wait=False):
        """Travel lifted beside the string, dip under it in a U, square U or V, and lift past it."""
        if self.tip is None:
            self.ready()
        self.link.note(ev="pluck", string=string, x=self.strings[string], shape=self.shape, speed=round(speed, 3),
                       side=self.side, tip=self.tip, radius=self.radius, width=self.width, clear=self.clear,
                       depth=self.depth, dip=self.dip)
        if self.shape == "smooth":
            return self.pluck_smooth(string, speed)
        pts, d = self.pluck_path(string)
        lifted = [abs(phi) >= self.clear - 0.5 for _, phi in pts]
        speeds = [1.0 if up else speed for up in lifted]
        self._path(pts, speeds, wait)
        self.tip = pts[-1][0]

    def strum(self, down=True, speed=1.0, wait=False):
        """Lower to strum depth outside the strings, drag across all six, then lift."""
        self.link.note(ev="strum", down=down, speed=round(speed, 3), tilt=self.strum_tilt)
        xs = sorted(self.strings.values())
        lo, hi = xs[0] - self.margin, xs[-1] + self.margin  # tip positions
        start, end = (lo, hi) if down else (hi, lo)
        tilt = -math.copysign(self.strum_tilt, end - start)  # tip trails the motion
        self.side = self.lean()
        lifted = self.side * self.clear  # flips through zero only past the outer strings
        cx = self.carriage_x
        self.link.move(cx(start, lifted), lifted, wait=False)
        self.link.move(cx(start, tilt), tilt, wait=False)
        self.link.move(cx(end, tilt), tilt, speed=speed, wait=False)
        self.link.move(cx(end, lifted), lifted, wait=wait)
        self.tip = end


# ---------------------------------------------------------------- demos
class Demos:
    NAMES = ("sweep", "wiggle", "pluck", "random", "arpeggio", "strum", "weave")

    def __init__(self, link, cfg, cal, cancel, scale=1.0, log=print):
        self.link, self.cancel, self.scale, self.log = link, cancel, scale, log
        self.g = Guitar(link, cfg, cal)
        self.lim = merged(cfg, cal, "limits")

    def _check(self):
        if self.cancel.is_set():
            raise RobotError("stopped")

    def run(self, name):
        if not (self.link.homed and self.link.zeroed):
            raise RobotError("home the carriage and zero the pick first")
        getattr(self, name)()
        if name in ("pluck", "random", "arpeggio", "strum"):  # lift clear of the strings before straightening
            g = self.g
            g.ready(pause=False)
            g._path(g._leg((g.tip, g.side * g.clear), (g.tip, 0), 4), [1.0] * 4, True)
        else:
            lo, hi = self.g.x_range()
            self.link.move((lo + hi) / 2, 0)

    def sweep(self):
        """Carriage end to end with the pick upright."""
        lo, hi = self.g.x_range()
        for _ in range(3):
            for x in (lo, hi):
                self._check()
                self.link.move(x, 0)

    def wiggle(self):
        """Pick swings both ways with the carriage still."""
        lo, hi = self.g.x_range()
        self.link.move((lo + hi) / 2, 0)
        for _ in range(4):
            for phi in (-self.g.clear, self.g.clear):
                self._check()
                self.link.move((lo + hi) / 2, phi)

    def pluck(self):
        """Every string, low to high and back."""
        for n in (6, 5, 4, 3, 2, 1, 2, 3, 4, 5):
            self._check()
            self.g.pluck(n, wait=True)

    def random(self, count=16):
        """Strings in a shuffled order, never the same one twice in a row."""
        import random
        last = None
        for _ in range(count):
            self._check()
            n = random.choice([s for s in range(1, 7) if s != last])
            last = n
            self.g.pluck(n, wait=True)

    def arpeggio(self):
        """Fingerpicking style patterns that jump across the strings."""
        for pattern in ((6, 3, 2, 1, 2, 3), (5, 3, 2, 1, 2, 3), (4, 2, 3, 1, 3, 2), (6, 4, 1, 3, 2, 5)):
            for n in pattern:
                self._check()
                self.g.pluck(n, wait=True)

    def strum(self):
        for down in (True, False, True, False):
            self._check()
            self.g.strum(down, wait=True)

    def weave(self, cycles=3):
        """Carriage and pick together in a figure eight, streamed as live targets."""
        lo, hi = self.g.x_range()
        mid, ax, ap = (lo + hi) / 2, (hi - lo) / 2 * 0.9, self.g.clear
        k, lim = self.scale, self.lim
        # fastest loop that stays well inside the speed and acceleration limits. The pick runs twice as fast
        w = min(0.7 * k * lim["vx"] / ax, math.sqrt(0.5 * k * k * lim["ax"] / ax),
                0.7 * k * lim["vphi"] / (2 * ap), math.sqrt(0.5 * k * k * lim["aphi"] / ap) / 2)
        period = max(2 * math.pi / w, 0.8)
        self.link.move(mid, 0)
        t0 = time.time()
        while (t := (time.time() - t0) / period * 2 * math.pi) < cycles * 2 * math.pi:
            self._check()
            self.link.target(mid + ax * math.sin(t), ap * math.sin(2 * t))
            time.sleep(0.01)


# ---------------------------------------------------------------- MIDI
def midi_inputs():
    import mido
    return mido.get_input_names()


class MidiIn:
    """Plays notes from a MIDI input, such as a loopMIDI port that Ableton sends to.

    Mapped notes pluck their string. Strum notes strum. Plucks queue on the robot, so if notes
    arrive faster than it can play, new ones are dropped instead of falling further behind.
    """

    def __init__(self, link, cfg, cal, log=print, can_play=lambda: True):
        m = merged(cfg, cal, "midi")
        self.link, self.log, self.can_play = link, log, can_play
        self.cfg, self.cal = cfg, cal
        self.notes = {int(k): int(v) for k, v in m["notes"].items()}
        self.nearest = bool(m.get("nearest", True))
        self.channel = m.get("channel")
        self.strum_down, self.strum_up = m.get("strum_down"), m.get("strum_up")
        self.max_queued = int(m.get("max_queued", 6))
        self.port = None
        self.jobs = queue.Queue()
        self.alive = True
        self.last = ""
        threading.Thread(target=self._play, daemon=True).start()

    def open(self, name):
        import mido
        self.close()
        self.port = mido.open_input(name, callback=self._on_msg)

    def close(self):
        if self.port:
            self.port.close()
            self.port = None

    def _on_msg(self, msg):
        if msg.type != "note_on" or msg.velocity == 0:
            return
        if self.channel and msg.channel + 1 != int(self.channel):
            return
        self.last = f"note {msg.note} vel {msg.velocity}"
        self.jobs.put((msg.note, msg.velocity))

    def action(self, note):
        """('strum', down) or ('pluck', string) or None."""
        if note == self.strum_down:
            return "strum", True
        if note == self.strum_up:
            return "strum", False
        if note in self.notes:
            return "pluck", self.notes[note]
        if self.nearest and self.notes:
            return "pluck", self.notes[min(self.notes, key=lambda n: abs(n - note))]
        return None

    def _play(self):
        side, tip = 1, None
        while self.alive:
            note, vel = self.jobs.get()
            act = self.action(note)
            lk = self.link
            if lk is None or not act or not self.can_play() or not (lk.homed and lk.zeroed and lk.enabled):
                continue
            if lk.pending > 10 * self.max_queued:  # about ten moves a note
                self.log(f"note {note} dropped, robot behind")
                continue
            guitar = Guitar(lk, self.cfg, self.cal)  # rebuilt each time so newly taught strings apply
            guitar.side, guitar.tip = side, tip
            speed = 0.3 + 0.7 * vel / 127
            try:
                if act[0] == "pluck":
                    guitar.pluck(act[1], speed=speed)
                else:
                    guitar.strum(act[1], speed=speed)
            except RobotError as e:
                self.log(f"MIDI note {note}: {e}")
            side, tip = guitar.side, guitar.tip
