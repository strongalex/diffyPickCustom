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
MM_PER_DEG = 90 / 360  # belt per degree of pick
MARGIN = 0.9           # share of each limit that planned motion uses
PHI_MAX = 40.0  # most tilt any gesture asks for, inside the firmware's 42


def gestures(cfg, cal):
    """Gesture settings with calibration on top. Older calibrations stored Clear and Strum as angles."""
    base, over = dict(cfg.get("gestures") or {}), dict(cal.get("gestures") or {})
    R = float(over.get("tip_radius", base.get("tip_radius", 51.6)))
    for mm, deg in (("lift_mm", "clear_angle"), ("strum_mm", "strum_angle")):
        if mm not in over and deg in over:
            over[mm] = round(R * (1 - math.cos(math.radians(float(over[deg])))), 2)
        over.pop(deg, None)
        base.pop(deg, None)
    if over.get("pluck_shape") in ("smooth", "v"):
        over["pluck_shape"] = "u"
    for old in ("pluck_depth", "pluck_dip"):
        over.pop(old, None)
    return {**base, **over}


class Guitar:
    """Tip kinematics and gestures.

    Heights are mm above the lowest point the tip can reach, which is the pick straight down. A tilt of
    phi puts the tip R(1 - cos phi) above that and R sin(phi) to the side of the pulley, so the carriage
    moves to keep the tip where it should be. Anything that changes the tilt near the strings is streamed
    as live targets with the tip held on its path, never as separate moves.
    """

    def __init__(self, link, cfg, cal, log=None, cancel=None):
        g = gestures(cfg, cal)
        self.link, self.log, self.cancel = link, log, cancel
        self.R = float(g.get("tip_radius", 51.6))
        hmax = self.R * (1 - math.cos(math.radians(PHI_MAX)))
        self.lift = min(max(float(g.get("lift_mm", 2.5)), 0.2), hmax)
        self.floor = min(max(float(g.get("pluck_floor", 0)), 0.0), self.lift - 0.2)
        self.strum_h = min(max(float(g.get("strum_mm", 0.3)), 0.0), self.lift - 0.1)
        self.up = self.deg(self.lift)  # lifted tilt
        self.margin = float(g["string_margin"])
        self.end_zone = float(g["end_zone"])
        self.shape = str(g.get("pluck_shape", "u")).lower()
        self.width = float(g.get("pluck_width", 0.6))
        self.pluck_time = float(g.get("pluck_time", 0))
        self.ready_wait = float(g.get("ready_wait", 1.0))
        self.lean_mode = str(g.get("pluck_lean", "lead")).lower()  # lead, trail or fixed
        self.lim = merged(cfg, cal, "limits")
        self.strings = {int(k): float(v) for k, v in (cal.get("strings") or {}).items()}
        if len(self.strings) < 6:  # guess the rest from the spacing
            mid = link.travel / 2
            for n in range(1, 7):
                self.strings.setdefault(n, mid + (n - 3.5) * float(g["string_spacing"]))
        self.side = 1     # which way the pick leans while lifted
        self.tip = None   # tip x where the last gesture ended, lifted
        self.warned = set()

    # ------------------------------------------------------------ geometry
    def deg(self, h):
        """Tilt that puts the tip h mm above its lowest point."""
        return math.degrees(math.acos(min(max(1 - h / self.R, -1.0), 1.0)))

    def height(self, phi):
        return self.R * (1 - math.cos(math.radians(phi)))

    def tip_x(self, x, phi):
        return x + self.R * math.sin(math.radians(phi))

    def carriage_x(self, tip, phi):
        return tip - self.R * math.sin(math.radians(phi))

    def spacing(self):
        xs = sorted(self.strings.values())
        gaps = sorted(b - a for a, b in zip(xs, xs[1:]))
        return gaps[len(gaps) // 2] if gaps else 10.0

    def x_range(self):
        """Carriage range where a tilted pick can't reach the frame."""
        return self.end_zone, self.link.travel - self.end_zone

    def lean(self):
        """Lift side that keeps the carriage inside its travel for every string. 1 or -1."""
        xs = sorted(self.strings.values())
        a = self.width * self.spacing() / 2
        lo, hi = xs[0] - max(a, self.margin), xs[-1] + max(a, self.margin)
        lim_lo, lim_hi = 5.0, self.link.travel - 5.0

        def overflow(side):
            off = self.R * math.sin(math.radians(side * self.up))
            return max(0, lim_lo - (lo - off)) + max(0, (hi - off) - lim_hi)
        return min((1, -1), key=lambda sd: (overflow(sd), sd != self.side))

    def _cx(self, tip, phi):
        """Carriage x for a tip position, with a warning when the firmware would clamp it."""
        x = self.carriage_x(tip, phi)
        if self.link.homed and not 4.7 <= x <= self.link.travel - 4.7:
            self._warn(f"tip at {tip:.1f} mm needs the carriage at {x:.1f} mm, past its travel. Tip will be off")
        return x

    def _warn(self, msg):
        if msg not in self.warned:
            self.warned.add(msg)
            self.link.note(ev="warn", m=msg)
            if self.log:
                self.log(msg)

    # ------------------------------------------------------------ motion
    def _check(self):
        if self.cancel is not None and self.cancel.is_set():
            raise RobotError("stopped")

    def _duration(self, at):
        """Shortest time for at(e) that stays inside the speed and acceleration limits, the speed slider,
        and what the drivers can follow (vbelt, mm/s of belt)."""
        k = max(float(getattr(self.link, "speed", 1.0)), 0.05)
        lim, n, m = self.lim, 80, MARGIN
        pts = []
        for i in range(n + 1):
            tip, phi = at((1 - math.cos(math.pi * i / n)) / 2)
            pts.append((self.carriage_x(tip, phi), phi))
        v = [((b[0] - a[0]) * n, (b[1] - a[1]) * n) for a, b in zip(pts, pts[1:])]
        acc = [((b[0] - a[0]) * n, (b[1] - a[1]) * n) for a, b in zip(v, v[1:])]
        vb = max(max(abs(x - MM_PER_DEG * p), abs(x + MM_PER_DEG * p)) for x, p in v)
        return max(max(abs(x) for x, _ in v) / (m * k * lim["vx"]),
                   max(abs(p) for _, p in v) / (m * k * lim["vphi"]),
                   vb / (m * k * float(lim.get("vbelt", 250))),
                   math.sqrt(max(abs(x) for x, _ in acc) / (m * k * k * lim["ax"])),
                   math.sqrt(max(abs(p) for _, p in acc) / (m * k * k * lim["aphi"])), 0.02)

    def _stream(self, at, target=0.0, slow=1.0):
        """Follow at(e) for e from 0 to 1, easing in and out, as live targets."""
        T = max(target, self._duration(at)) * slow
        for e in (0.5, 1.0):
            self._cx(*at(e))
        t0 = time.time()
        while True:
            self._check()
            u = min((time.time() - t0) / T, 1.0)
            tip, phi = at((1 - math.cos(math.pi * u)) / 2)
            self.link.target(self.carriage_x(tip, phi), phi)
            if u >= 1:
                break
            time.sleep(0.005)
        return T

    def _k(self, speed=1.0):
        """Move speed scale that keeps a carriage move under vbelt. Faster and the drivers fall behind,
        each by a different amount, which wobbles the tilt and the tip height."""
        slider = max(float(getattr(self.link, "speed", 1.0)), 0.05)
        cap = MARGIN * float(self.lim.get("vbelt", 250)) / (float(self.lim["vx"]) * slider)
        return min(max(speed, 0.1), 1.0, cap)

    def _move_lifted(self, tip, speed=1.0):
        """Carriage move with the tilt held at the lifted angle. The tip stays at lift height."""
        self._check()
        phi = self.side * self.up
        self.link.move(self._cx(tip, phi), phi, speed=self._k(speed))

    def _travel(self, tip):
        """Lifted travel that puts the tip at tip. Streamed, so it runs straight into the next motion with no
        round trip to the firmware in between."""
        if self.tip is None:
            self._move_lifted(tip)
            self.tip = tip
            return
        start, phi = self.tip, self.side * self.up
        if abs(tip - start) > 0.01:
            self._check()
            self.link.wait_idle()
            self._stream(lambda e: (start + (tip - start) * e, phi))
        self.tip = tip

    def lift_here(self):
        """Raise the tip to lift height where it is now, keeping the side it already leans."""
        self.link.wait_idle()
        time.sleep(0.05)  # let any live chase land before reading the pose
        x, phi = self.link.pose
        here = self.tip_x(x, phi)
        if abs(phi) > 1:
            self.side = 1 if phi > 0 else -1
        else:  # straight down, so either side works. Take one the carriage can reach
            fits = [sd for sd in (self.side, -self.side)
                    if 5.0 <= self.carriage_x(here, sd * self.up) <= self.link.travel - 5.0]
            self.side = fits[0] if fits else self.side
        up = self.side * self.up
        if abs(phi - up) > 0.2:
            self._stream(lambda e: (here, phi + (up - phi) * e))
        self.tip = here

    def flip(self, at_x, want):
        """Change the lean side with the tip held at at_x, which must be clear of the strings."""
        if want == self.side:
            return
        self._travel(at_x)
        old, new = self.side * self.up, want * self.up
        self._stream(lambda e: (at_x, old + (new - old) * e))
        self.side, self.tip = want, at_x

    def ready(self, pause=True):
        """Lift, travel to just past the highest string, take the first pluck's lean, and pause."""
        self.lift_here()
        park = max(self.strings.values()) + self.margin
        self.link.note(ev="ready", park=park)
        self._travel(park)
        if self.lean_mode in ("lead", "trail"):
            want = -1 if self.lean_mode == "lead" else 1  # the first pluck heads left
        else:
            self.side = -1  # hop and fixed keep one side all the way. Left leaning unless the carriage can't
            want = self.lean()
        self.flip(park, want)
        if pause:
            time.sleep(self.ready_wait)
        self.tip = park

    def hover(self, string):
        """Tip over a string at lift height."""
        if self.tip is None:
            self.lift_here()
        self._travel(self.strings[string])

    def straighten(self):
        """Park past the highest string and bring the pick straight down there."""
        self.ready(pause=False)
        tip, up = self.tip, self.side * self.up
        self._stream(lambda e: (tip, up * (1 - e)))
        self.tip = None  # no longer lifted

    # ------------------------------------------------------------ gestures
    def _set_lean(self, xs, d):
        """Lead tilts the tip toward the sweep, trail away. The flip happens in the gap on the approach
        side of the string, where the tip passes straight down without touching anything."""
        if self.lean_mode not in ("lead", "trail"):
            return
        want = d if self.lean_mode == "lead" else -d
        if want == self.side:
            return
        others = [v for v in self.strings.values() if (v - xs) * d < 0]
        if others:
            gap = (xs + min(others, key=lambda v: abs(v - xs))) / 2
        else:  # outside the outer string, pulled in if the carriage can't reach both tilts there
            reach = self.R * math.sin(math.radians(self.up)) + 5.0
            gap = min(max(xs - d * self.margin, reach), self.link.travel - reach)
            if abs(gap - xs) < 3:
                gap = xs - d * self.margin
        self.flip(gap, want)

    def segments(self, xs, d):
        """The pluck as (tip, tilt) curves. u is one curve. square stops at its corners, beside the string."""
        a = self.width * self.spacing() / 2
        pu, pf, s = self.up, self.deg(self.floor), self.side
        if self.shape == "square":
            legs = [((xs - d * a, pu), (xs - d * a, pf)), ((xs - d * a, pf), (xs + d * a, pf)),
                    ((xs + d * a, pf), (xs + d * a, pu))]
        else:
            return [lambda e: (xs - d * a * math.cos(math.pi * e), s * (pf + (pu - pf) * (1 - math.sin(math.pi * e))))]
        return [lambda e, p=p, q=q: (p[0] + (q[0] - p[0]) * e, s * (p[1] + (q[1] - p[1]) * e)) for p, q in legs]

    def string_speed(self):
        """How fast the tip crosses the string at full velocity, mm/s, and the whole pluck time, s."""
        best, total = 0.0, 0.0
        for seg in self.segments(0.0, 1):
            T = max(self.pluck_time / len(self.segments(0.0, 1)), self._duration(seg))
            total += T
            n = 400
            tips = [seg((1 - math.cos(math.pi * i / n)) / 2)[0] for i in range(n + 1)]
            for a, b in zip(tips, tips[1:]):
                if a <= 0.0 <= b and b > a:
                    best = max(best, (b - a) * n / T)
        return best, total

    def pluck(self, string, speed=1.0, wait=True):
        """Travel lifted to the near side of the string, pass under it, and lift on the far side."""
        if self.tip is None:
            self.ready()
        xs = self.strings[string]
        if self.lean_mode == "hop":
            d = self.side  # always sweep the way the tip leans, crossing over the string lifted if needed
        else:
            d = 1 if xs >= self.tip else -1
            self._set_lean(xs, d)
        a = self.width * self.spacing() / 2
        self.link.note(ev="pluck", string=string, x=xs, shape=self.shape, speed=round(speed, 3), side=self.side,
                       tip=self.tip, lift=self.lift, floor=self.floor, width=self.width, radius=self.R)
        self._travel(xs - d * a)
        segs = self.segments(xs, d)
        target, slow = self.pluck_time / len(segs), 1 / min(max(speed, 0.1), 1.0)
        T = sum(self._stream(seg, target, slow) for seg in segs)
        self.link.note(ev="pluck_time", string=string, s=round(T, 3))
        self.tip = xs + d * a

    def strum(self, down=True, speed=1.0, wait=True):
        """Lower outside the strings, drag across all six with the tip trailing, lift outside the other side.
        A down strum goes from string 6 to string 1."""
        self.link.note(ev="strum", down=down, speed=round(speed, 3), height=self.strum_h)
        if self.tip is None:
            self.lift_here()
        s6, s1 = self.strings[6], self.strings[1]
        out = math.copysign(self.margin, s6 - s1)
        start, end = (s6 + out, s1 - out) if down else (s1 - out, s6 + out)
        tilt = -math.copysign(self.deg(self.strum_h), end - start)  # tip trails the motion
        self._travel(start)
        self.side = self.lean()
        up = self.side * self.up
        self.flip(start, self.side)
        self._stream(lambda e: (start, up + (tilt - up) * e))
        self.link.move(self._cx(end, tilt), tilt, speed=self._k(speed))
        self._stream(lambda e: (end, tilt + (up - tilt) * e))
        self.tip = end


# ---------------------------------------------------------------- demos
class Demos:
    NAMES = ("sweep", "wiggle", "pluck", "random", "arpeggio", "strum", "combo", "weave")

    def __init__(self, link, cfg, cal, cancel, scale=1.0, log=print):
        self.link, self.cancel, self.scale, self.log = link, cancel, scale, log
        self.g = Guitar(link, cfg, cal, log=log, cancel=cancel)
        self.lim = merged(cfg, cal, "limits")

    def _check(self):
        if self.cancel.is_set():
            raise RobotError("stopped")

    def run(self, name):
        if not (self.link.homed and self.link.zeroed):
            raise RobotError("home the carriage and zero the pick first")
        getattr(self, name)()
        self.g.straighten()  # every demo ends straight down just past the highest string

    def sweep(self):
        """Carriage end to end with the pick lifted, clear of the strings."""
        g = self.g
        g.lift_here()
        lo, hi = g.x_range()
        for _ in range(3):
            for x in (lo, hi):
                self._check()
                self.link.move(x, g.side * g.up)

    def wiggle(self):
        """Carriage still in the middle while the pick swings side to side, a fast strum over a few strings."""
        g = self.g
        g.lift_here()
        lo, hi = g.x_range()
        mid = (lo + hi) / 2
        g._move_lifted(g.tip_x(mid, g.side * g.up))
        for _ in range(4):
            for s in (-g.side, g.side):
                self._check()
                self.link.move(mid, s * g.up)
        g.tip = g.tip_x(mid, g.side * g.up)

    def pluck(self):
        """Every string one way, then every string back, so both directions hit all six."""
        for n in (6, 5, 4, 3, 2, 1, 1, 2, 3, 4, 5, 6):
            self._check()
            self.g.pluck(n)

    def random(self, count=16):
        """Strings in a shuffled order, never the same one twice in a row."""
        import random
        last = None
        for _ in range(count):
            self._check()
            n = random.choice([s for s in range(1, 7) if s != last])
            last = n
            self.g.pluck(n)

    def arpeggio(self):
        """Fingerpicking style patterns that jump across the strings."""
        for pattern in ((6, 3, 2, 1, 2, 3), (5, 3, 2, 1, 2, 3), (4, 2, 3, 1, 3, 2), (6, 4, 1, 3, 2, 5)):
            for n in pattern:
                self._check()
                self.g.pluck(n)

    def strum(self):
        for down in (True, False, True, False):
            self._check()
            self.g.strum(down)

    def combo(self):
        """Bass notes with strums and plucks between them, like a fingerstyle accompaniment."""
        bars = ((6, "down", 3, 2, "up", 3), (5, "down", 3, 2, "up", 3), (4, "down", 2, 1, "up", 2),
                (5, "down", 3, "up", 4, "down"), (6, "down", "up", "down"))
        for bar in bars:
            for step in bar:
                self._check()
                if step in ("down", "up"):
                    self.g.strum(step == "down")
                else:
                    self.g.pluck(step)

    def weave(self, cycles=3):
        """Carriage in long sweeps while the pick rocks between lifted and fully tilted. Never below lift height."""
        g = self.g
        g.lift_here()
        lo, hi = g.x_range()
        mid, ax = (lo + hi) / 2, (hi - lo) / 2 * 0.9
        p0 = g.up
        ap = (min(PHI_MAX, p0 + 20) - p0) / 2
        k, lim = self.scale, self.lim
        # fastest loop that stays well inside the speed and acceleration limits. The pick runs twice as fast
        w = min(0.7 * k * lim["vx"] / ax, math.sqrt(0.5 * k * k * lim["ax"] / ax),
                0.7 * k * lim["vphi"] / (2 * ap), math.sqrt(0.5 * k * k * lim["aphi"] / ap) / 2)
        period = max(2 * math.pi / w, 0.8)
        s = g.side
        self.link.move(mid, s * (p0 + ap))
        t0 = time.time()
        while (t := (time.time() - t0) / period * 2 * math.pi) < cycles * 2 * math.pi:
            self._check()
            self.link.target(mid + ax * math.sin(t), s * (p0 + ap + ap * math.sin(2 * t)))
            time.sleep(0.01)
        self.link.move(mid, s * p0)
        g.tip = g.tip_x(mid, s * p0)


# ---------------------------------------------------------------- MIDI
def midi_inputs():
    import mido
    return mido.get_input_names()


class MidiIn:
    """Plays notes from a MIDI input, such as a loopMIDI port that Ableton sends to.

    Mapped notes pluck their string. Strum notes strum. Notes play one at a time, and when more than
    max_queued are waiting, new ones are dropped instead of falling further behind.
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
            if self.jobs.qsize() >= self.max_queued:
                self.log(f"note {note} dropped, robot behind")
                continue
            guitar = Guitar(lk, self.cfg, self.cal, log=self.log)  # rebuilt each time so new settings apply
            guitar.side, guitar.tip = side, tip
            guitar.ready_wait = 0  # no pause before the first note
            speed = 0.5 + 0.5 * vel / 127  # soft notes pluck up to twice as slow
            try:
                if act[0] == "pluck":
                    guitar.pluck(act[1], speed=speed)
                else:
                    guitar.strum(act[1], speed=speed)
            except RobotError as e:
                self.log(f"MIDI note {note}: {e}")
            side, tip = guitar.side, guitar.tip
