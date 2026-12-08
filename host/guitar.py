"""Settings, pick gestures, demos and MIDI input."""

import math
import queue
import re
import sys
import threading
import time
from pathlib import Path

import yaml

from link import Link, RobotError

HERE = Path(__file__).resolve().parent
CONFIG = HERE / "config.yaml"
CALIBRATION = HERE / "calibration.yaml"
SONGS = HERE / "songs"

if sys.platform == "win32":  # Windows sleeps in 15.6 ms steps unless asked for 1 ms
    try:
        import ctypes
        ctypes.windll.winmm.timeBeginPeriod(1)
    except Exception:
        pass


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
MARGIN = 0.9           # share of each speed limit that planned motion uses
A_MARGIN = 0.8         # share of each acceleration limit, lower so the firmware can keep up on curves
PHI_MAX = 40.0  # most tilt any gesture asks for, inside the firmware's 42


def gestures(cfg, cal):
    """Gesture settings with calibration on top. Older calibrations stored heights as angles, then as
    heights above the lowest tip point. Both become clearance and dig relative to the string tops."""
    base, over = dict(cfg.get("gestures") or {}), dict(cal.get("gestures") or {})
    R = float(over.get("tip_radius", base.get("tip_radius", 51.6)))
    for mm, deg in (("lift_mm", "clear_angle"), ("strum_mm", "strum_angle")):
        if mm not in over and deg in over:
            over[mm] = round(R * (1 - math.cos(math.radians(float(over[deg])))), 2)
        over.pop(deg, None)
        base.pop(deg, None)
    h0 = float(over.get("string_height", base.get("string_height", 1.3)))
    for old, new, rel in (("lift_mm", "clear_mm", lambda v: max(v - h0, 0.2)),
                          ("pluck_floor", "dig_mm", lambda v: max(h0 - v, 0.0)),
                          ("strum_mm", "strum_dig_mm", lambda v: max(h0 - v, 0.0))):
        if old in over and new not in over:
            over[new] = round(rel(float(over[old])), 2)
        over.pop(old, None)
        base.pop(old, None)
    if over.get("pluck_shape") in ("smooth", "v"):
        over["pluck_shape"] = "u"
    for old in ("pluck_depth", "pluck_dip"):
        over.pop(old, None)
    return {**base, **over}


class Tops(dict):
    """Open string tops, lowered live by however far the fret carriage pulls each string down."""

    def __init__(self, base, drop):
        super().__init__(base)
        self.drop = drop

    def __getitem__(self, n):
        return super().__getitem__(n) - self.drop(n)

    def values(self):
        return [self[n] for n in self]

    def items(self):
        return [(n, self[n]) for n in self]

    def get(self, n, default=None):
        return self[n] if n in self else default


class Guitar:
    """Tip kinematics and gestures.

    Heights are mm above the lowest point the tip can reach, which is the pick straight down. A tilt of
    phi puts the tip R(1 - cos phi) above that and R sin(phi) to the side of the pulley, so the carriage
    moves to keep the tip where it should be. Anything that changes the tilt near the strings is streamed
    as live targets with the tip held on its path, never as separate moves.
    """

    def __init__(self, link, cfg, cal, log=None, cancel=None, drop=None):
        g = gestures(cfg, cal)
        self.link, self.log, self.cancel = link, log, cancel
        self.R = float(g.get("tip_radius", 51.6))
        hmax = self.R * (1 - math.cos(math.radians(PHI_MAX)))
        self.clear = max(float(g.get("clear_mm", 1.2)), 0.2)
        self.dig = max(float(g.get("dig_mm", 1.3)), 0.0)
        self.strum_dig = max(float(g.get("strum_dig_mm", 1.0)), 0.0)
        h0 = float(g.get("string_height", 1.3))
        hs = {int(k): float(v) for k, v in (cal.get("string_heights") or {}).items()}
        self.measured = set(hs)
        self.heights = {n: hs.get(n, h0) for n in range(1, 7)}  # string tops, mm above the lowest tip point
        if drop:
            self.heights = Tops(self.heights, drop)
        self.open_heights = {n: hs.get(n, h0) for n in range(1, 7)}
        self.lift = min(max(self.open_heights.values()) + self.clear, hmax)  # open heights, so it stays put
        self.up = self.deg(self.lift)  # lifted tilt
        self.string_h = sorted(self.heights.values())[2]  # a middle string, for the diagram
        self.floor = self.floor_at(self.string_h)
        self.strum_h = self.strum_at(self.string_h)
        self.margin = float(g["string_margin"])
        self.end_zone = float(g["end_zone"])
        self.shape = str(g.get("pluck_shape", "u")).lower()
        self.width = float(g.get("pluck_width", 0.6))
        self.pluck_time = float(g.get("pluck_time", 0))
        self.ready_wait = float(g.get("ready_wait", 1.0))
        self.tilt_trim = float(g.get("tilt_trim", 0.4))
        self.lean_mode = str(g.get("pluck_lean", "lead")).lower()  # lead, trail or fixed
        self.lim = merged(cfg, cal, "limits")
        self.strings = {int(k): float(v) for k, v in (cal.get("strings") or {}).items()}
        if len(self.strings) < 6:  # guess the rest from the spacing
            mid = link.travel / 2
            for n in range(1, 7):
                self.strings.setdefault(n, mid + (n - 3.5) * float(g["string_spacing"]))
        self.side = 1     # which way the pick leans while lifted
        self.tip = None   # tip x where the last gesture ended
        self.tip_h = None  # tip height there after a low pluck, None when lifted
        self.warned = set()

    # ------------------------------------------------------------ geometry
    def deg(self, h):
        """Tilt that puts the tip h mm above its lowest point."""
        return math.degrees(math.acos(min(max(1 - h / self.R, -1.0), 1.0)))

    def height(self, phi):
        return self.R * (1 - math.cos(math.radians(phi)))

    def floor_at(self, h):
        """Bottom of a pluck on a string whose top is h."""
        return min(max(h - self.dig, 0.0), self.lift - 0.2)

    def strum_at(self, h):
        return min(max(h - self.strum_dig, 0.0), self.lift - 0.1)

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

    def _fits(self, tip, phi):
        """Whether the carriage can put the tip at tip with the pick at phi."""
        return 5.0 <= self.carriage_x(tip, phi) <= self.link.travel - 5.0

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

    def _profile(self, at, n=160):
        """Fastest way along at(e) that keeps the carriage, the pick and both belts inside their limits.
        A forward pass speeds up as hard as allowed, a backward pass makes sure it can still stop in time.
        Returns the time at each of n+1 evenly spaced e, and the speed along the path (de/dt) there."""
        k = max(float(getattr(self.link, "speed", 1.0)), 0.05)  # the slider, as the firmware applies it
        lim = self.lim
        vl = (MARGIN * k * lim["vx"], MARGIN * k * lim["vphi"]) + (MARGIN * k * float(lim.get("vbelt", 250)),) * 2
        al = (A_MARGIN * k * k * lim["ax"], A_MARGIN * k * k * lim["aphi"])
        q = []
        for i in range(n + 1):
            tip, phi = at(i / n)
            x = self.carriage_x(tip, phi)
            q.append((x, phi, x - MM_PER_DEG * phi, x + MM_PER_DEG * phi))  # carriage, pick, belt A, belt B
        h = 1.0 / n
        d1 = [[(q[min(i + 1, n)][j] - q[max(i - 1, 0)][j]) / ((min(i + 1, n) - max(i - 1, 0)) * h) for j in range(4)]
              for i in range(n + 1)]
        d2 = [[(q[i + 1][j] - 2 * q[i][j] + q[i - 1][j]) / (h * h) if 0 < i < n else 0.0 for j in range(2)]
              for i in range(n + 1)]
        top = []  # most (de/dt)^2 allowed at each sample
        for i in range(n + 1):
            c = [(vl[j] / abs(d1[i][j])) ** 2 for j in range(4) if abs(d1[i][j]) > 1e-9]
            # on a curve each axis needs some acceleration just to keep to the path, so speed is capped there too
            moving = [j for j in range(2) if abs(d1[i][j]) > 1e-9]
            c += [al[j] / abs(d2[i][j]) for j in range(2) if j not in moving and abs(d2[i][j]) > 1e-9]
            if len(moving) == 2:
                gap = abs(d2[i][0] / d1[i][0] - d2[i][1] / d1[i][1])
                if gap > 1e-9:
                    c.append((al[0] / abs(d1[i][0]) + al[1] / abs(d1[i][1])) / gap)
            top.append(min(c, default=1e12))

        def accel(i, u, hi):
            """Most (hi) or least path acceleration the axis acceleration limits allow at speed^2 u."""
            lo_b, hi_b = -1e12, 1e12
            for j in range(2):
                a, b = d1[i][j], d2[i][j] * u
                if abs(a) > 1e-9:
                    r1, r2 = (-al[j] - b) / a, (al[j] - b) / a
                    lo_b, hi_b = max(lo_b, min(r1, r2)), min(hi_b, max(r1, r2))
            if lo_b > hi_b:
                return 0.0
            return hi_b if hi else lo_b

        u = [0.0] * (n + 1)
        for i in range(n):
            u[i + 1] = min(top[i + 1], max(0.0, u[i] + 2 * h * accel(i, u[i], True)))
        u[n] = 0.0
        for i in range(n, 0, -1):
            u[i - 1] = min(u[i - 1], max(0.0, u[i] - 2 * h * accel(i, u[i], False)))
        t = [0.0]
        for i in range(n):
            t.append(t[-1] + h / max((math.sqrt(u[i]) + math.sqrt(u[i + 1])) / 2, 1e-6))
        return t, [math.sqrt(v) for v in u], [r[:2] for r in d1]

    def _duration(self, at):
        return max(self._profile(at)[0][-1], 0.02)

    def _stream(self, at, target=0.0, slow=1.0):
        """Follow at(e) for e from 0 to 1 on its fastest profile, stretched to target and slowed by slow,
        sent as live targets every 5 ms."""
        t, v, d1 = self._profile(at)
        T0 = max(t[-1], 0.02)
        scale = max(target, T0) / T0 * slow
        k = max(float(getattr(self.link, "speed", 1.0)), 0.05)
        acc = (k * k * self.lim["ax"], k * k * self.lim["aphi"])
        for e in (0.5, 1.0):
            self._cx(*at(e))
        n = len(t) - 1
        t0, i = time.time(), 0
        while True:
            self._check()
            now = (time.time() - t0) / scale
            while i < n and t[i + 1] <= now:
                i += 1
            if i >= n:
                tip, phi = at(1.0)
                self.link.target(self.carriage_x(tip, phi), phi)
                break
            f = min(max((now - t[i]) / max(t[i + 1] - t[i], 1e-9), 0.0), 1.0)
            tip, phi = at((i + f) / n)
            ed = (v[i] + f * (v[i + 1] - v[i])) / scale
            # the firmware brakes as if each target were standing still, so it trails a moving one by v^2/2a
            lead = []
            for j in range(2):
                w = (d1[i][j] + f * (d1[i + 1][j] - d1[i][j])) * ed
                lead.append(w * abs(w) / (2 * acc[j]))
            lead.append(d1[i][0] + f * (d1[i + 1][0] - d1[i][0]))
            lead[2] *= ed
            # one driver trails the other by about 2 ms, which tips the pick with carriage speed
            trim = -self.tilt_trim * lead[2] / 100.0 if len(lead) > 2 else 0.0
            self.link.target(self.carriage_x(tip, phi) + lead[0], phi + lead[1] + trim)
            time.sleep(0.005)
        return T0 * scale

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
        if self.tip_h is not None:
            self._raise()
        start, phi = self.tip, self.side * self.up
        if abs(tip - start) > 0.01:
            self._check()
            self.link.wait_idle()
            self._stream(lambda e: (start + (tip - start) * e, phi))
        self.tip = tip

    def _raise(self):
        """Lift the tip straight up where a low pluck left it, in its gap."""
        tip, lo, up = self.tip, self.side * self.deg(self.tip_h), self.side * self.up
        self._stream(lambda e: (tip, lo + (up - lo) * e))
        self.tip_h = None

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
        if abs(phi - up) > 0.2 and not self._fits(here, up):
            # too near the end of travel to lift all the way on this side. Lift as far as the carriage allows,
            # then finish lifting while the tip moves away from the end, if that first lift clears the strings
            lim = 5.0 if self.side > 0 else self.link.travel - 5.0
            room = (here - lim) * self.side / self.R
            part = self.side * math.degrees(math.asin(min(max(room, 0.0), 1.0)))
            away = lim + self.side * self.R * math.sin(math.radians(self.up))
            lo, hi = sorted((here, away))
            near = [self.heights[k] for k, xk in self.strings.items() if lo - 1.0 <= xk <= hi + 1.0]
            if self.height(part) >= max(near, default=0.0) + 0.3:
                if abs(part) > abs(phi):
                    self._stream(lambda e: (here, phi + (part - phi) * e))
                    phi = part
                self._stream(lambda e, p=phi: (here + (away - here) * e, p + (up - p) * e))
                self.tip, self.tip_h = away, None
                return
        if abs(phi - up) > 0.2:
            self._stream(lambda e: (here, phi + (up - phi) * e))
        self.tip, self.tip_h = here, None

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
        if self.lean_mode in ("lead", "trail"):
            want = -1 if self.lean_mode == "lead" else 1  # the first pluck heads left
        else:
            want = self.play_side()
        ends = [max(self.strings.values()) + self.margin, min(self.strings.values()) - self.margin]
        both = [p for p in ends if self._fits(p, want * self.up) and self._fits(p, self.side * self.up)]
        park = (both or [p for p in ends if self._fits(p, want * self.up)] or ends)[0]  # past the strings, in reach
        self.link.note(ev="ready", park=park)
        self._travel(park)
        self.flip(park, want)
        if pause:
            time.sleep(self.ready_wait)
        self.tip = park

    def play_side(self):
        """The lean hop and fixed play with. Left leaning unless the carriage can't."""
        now, self.side = self.side, -1
        want = self.lean()
        self.side = now
        return want

    def hover(self, string):
        """Tip resting right on top of a string, at the height Set recorded, to check where it is. Uses the
        lean the robot plays with, so a small pick zero error cancels between setting and playing."""
        if self.tip is None:
            self.lift_here()
        xs = self.strings[string]
        want = self.play_side()
        if not self._fits(xs, want * self.up):
            want = -want
        if want != self.side:
            self.flip(self._flip_spot(xs), want)  # change lean in a gap, clear of the strings
        self._travel(xs)
        up, on = self.side * self.up, self.side * self.deg(self.heights[string])
        self._stream(lambda e: (xs, up + (on - up) * e))
        self.tip_h = self.heights[string]

    def _flip_spot(self, near):
        """A spot clear of the strings where the pick can lean either way, nearest near."""
        xs = sorted(self.strings.values())
        spots = [(a + b) / 2 for a, b in zip(xs, xs[1:])] + [xs[0] - self.margin, xs[-1] + self.margin]
        ok = [p for p in spots if self._fits(p, self.up) and self._fits(p, -self.up)] or spots
        return min(ok, key=lambda p: abs(p - near))

    def straighten(self):
        """Park past the highest string and bring the pick straight down there."""
        self.ready(pause=False)
        tip, up = self.tip, self.side * self.up
        self._stream(lambda e: (tip, up * (1 - e)))
        self.tip = self.tip_h = None  # no longer lifted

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

    def segments(self, xs, d, floor=None, shape=None):
        """The pluck as (tip, tilt) curves. u is one curve. square stops at its corners, beside the string."""
        shape = shape or self.shape
        a = self.width * self.spacing() / 2
        pu, pf, s = self.up, self.deg(self.floor if floor is None else floor), self.side
        if shape == "low":  # from the gap before the string, along under it
            sp = self.spacing()
            return [lambda e: (xs - d * (sp - a) + d * sp * e, s * pf)]
        if shape == "square":
            legs = [((xs - d * a, pu), (xs - d * a, pf)), ((xs - d * a, pf), (xs + d * a, pf)),
                    ((xs + d * a, pf), (xs + d * a, pu))]
        else:
            return [lambda e: (xs - d * a * math.cos(math.pi * e), s * (pf + (pu - pf) * (1 - math.sin(math.pi * e))))]
        return [lambda e, p=p, q=q: (p[0] + (q[0] - p[0]) * e, s * (p[1] + (q[1] - p[1]) * e)) for p, q in legs]

    def string_speed(self):
        """How fast the tip crosses the string at full velocity, mm/s, and the whole pluck time, s."""
        best, total = 0.0, 0.0
        segs = self.segments(0.0, 1)
        for seg in segs:
            t, v, _ = self._profile(seg)
            T0 = max(t[-1], 0.02)
            scale = max(self.pluck_time / len(segs), T0) / T0
            total += T0 * scale
            n = len(t) - 1
            tips = [seg(i / n)[0] for i in range(n + 1)]
            for i in range(n):
                if tips[i] <= 0.0 <= tips[i + 1] and tips[i + 1] > tips[i]:
                    best = max(best, (tips[i + 1] - tips[i]) * n * v[i] / scale)
        return best, total

    def _between(self, xs, string):
        """Strings the tip would pass on its way to xs, other than the one it is going to play."""
        return [k for k, xk in self.strings.items() if k != string and (xk - self.tip) * (xs - xk) > 0]

    def _low_path(self, string, d, w=3.0):
        """From where the tip is to just past the string in direction d. The tip passes over every string
        on the way, clear of its top, and under this one. In the gaps it stays as low as it can, so the
        next string the same way is a plain slide. Returns the path, where it ends, the height there,
        and the share of the path where the tip reaches the string."""
        a = self.width * self.spacing() / 2
        x0 = self.tip
        h0 = self.lift if self.tip_h is None else self.tip_h
        xs = self.strings[string]
        x1 = xs + d * a
        fl = self.floor_at(self.heights[string])
        pts = [(x0, h0)]
        for k, xk in sorted(self.strings.items(), key=lambda kv: kv[1] * d):
            if k != string and (xk - x0) * d > 0 and (xs - xk) * d > 0:
                over = min(self.heights[k] + self.clear, self.lift)
                pts += [(xk - d * w, over), (xk + d * w, over)]
        pts += [(xs - d * w, fl), (x1, fl)]
        pts = [p for i, p in enumerate(pts) if i == 0 or (p[0] - pts[i - 1][0]) * d > 1e-6]

        def height(x):
            for (xa, ha), (xb, hb) in zip(pts, pts[1:]):
                if (x - xb) * d <= 0:
                    u = min(max((x - xa) / (xb - xa), 0.0), 1.0)
                    return ha + (hb - ha) * u * u * (3 - 2 * u)
            return pts[-1][1]

        side = self.side
        at = lambda e: (x0 + (x1 - x0) * e, side * self.deg(height(x0 + (x1 - x0) * e)))  # noqa: E731
        return at, x1, fl, (xs - x0) / (x1 - x0)

    def pluck(self, string, speed=1.0, wait=True):
        """Travel lifted to the near side of the string, pass under it, and lift on the far side."""
        if self.tip is None:
            self.ready()
        xs = self.strings[string]
        if self.lean_mode == "hop" and self.shape != "low":
            d = self.side  # always sweep the way the tip leans, crossing over the string lifted if needed
        else:  # the low path passes over strings by itself, so it always heads straight for the string
            d = 1 if xs >= self.tip else -1
            self._set_lean(xs, d)
        slow = 1 / min(max(speed, 0.1), 1.0)
        if self.shape == "low" and not self._between(xs, string):
            at, x1, fl, _ = self._low_path(string, d)
            self.link.note(ev="pluck", string=string, x=xs, shape="low", speed=round(speed, 3), side=self.side,
                           tip=self.tip, top=self.heights[string], floor=round(fl, 3), width=self.width)
            T = self._stream(at, self.pluck_time, slow)
            self.link.note(ev="pluck_time", string=string, s=round(T, 3))
            self.tip, self.tip_h = x1, fl
            return
        a = self.width * self.spacing() / 2
        floor = self.floor_at(self.heights[string])
        self.link.note(ev="pluck", string=string, x=xs, shape=self.shape, speed=round(speed, 3), side=self.side,
                       tip=self.tip, lift=round(self.lift, 3), top=self.heights[string], floor=round(floor, 3),
                       width=self.width, radius=self.R)
        self._travel(xs - d * a)
        segs = self.segments(xs, d, floor, "u" if self.shape == "low" else None)  # low lifts over strings like u
        target = self.pluck_time / len(segs)
        T = sum(self._stream(seg, target, slow) for seg in segs)
        self.link.note(ev="pluck_time", string=string, s=round(T, 3))
        self.tip = xs + d * a

    def beyond(self, n, d):
        """Halfway from string n to its neighbour in direction d (+1 is higher x), or past it if none."""
        xs = self.strings[n]
        nxt = [x for x in self.strings.values() if (x - xs) * d > 0.5]
        return (xs + min(nxt, key=lambda x: abs(x - xs))) / 2 if nxt else xs + d * self.margin

    def strum(self, down=True, speed=1.0, wait=True, first=None, last=None):
        """Lower just outside the first string, drag to the last with the tip trailing, and lift just past it.
        A down strum goes from string 6 toward string 1. Without first and last it covers all six."""
        if first is None:
            first, last = (6, 1) if down else (1, 6)
        self.link.note(ev="strum", down=first > last, first=first, last=last, speed=round(speed, 3),
                       dig=self.strum_dig)
        if self.tip is None:
            self.lift_here()
        xa, xb = self.strings[first], self.strings[last]
        d = 1 if xb > xa else -1
        start, end = self.beyond(first, -d), self.beyond(last, d)
        pts = sorted((self.strings[n], self.strum_at(self.heights[n])) for n in range(1, 7))

        def size(x):
            """Strum tilt, following the string tops, flat past the outer strings."""
            if x <= pts[0][0]:
                return self.deg(pts[0][1])
            for (xa, ha), (xb, hb) in zip(pts, pts[1:]):
                if x <= xb:
                    return self.deg(ha + (hb - ha) * (x - xa) / max(xb - xa, 1e-9))
            return self.deg(pts[-1][1])

        sign = -math.copysign(1.0, end - start)  # tip trails the motion, unless the carriage can't reach that way
        if not all(self._fits(x, sign * size(x)) for x in (start, end)):
            cs = [self.carriage_x(x, sign * size(x)) for x in (start, end)]
            need = max(5.0 - min(cs), max(cs) - (self.link.travel - 5.0))
            way = "right" if sign > 0 else "left"
            self._warn(f"strum {'down' if first > last else 'up'} can't trail, so the pick leads and catches. "
                       f"Move the strings about {need:.0f} mm {way} along the rail")
            sign = -sign

        def tilt(x):
            return sign * size(x)

        self._travel(start)
        fits = [sd for sd in (self.side, -self.side) if all(self._fits(x, sd * self.up) for x in (start, end))]
        self.side = fits[0] if fits else self.lean()
        up = self.side * self.up
        self.flip(start, self.side)
        t0, t1 = tilt(start), tilt(end)
        self._stream(lambda e: (start, up + (t0 - up) * e))
        drag = lambda e: (start + (end - start) * e, tilt(start + (end - start) * e))  # noqa: E731
        self._stream(drag, slow=1 / min(max(speed, 0.1), 1.0))
        self._stream(lambda e: (end, t1 + (up - t1) * e))
        self.tip = end

    def lead(self, kind, a, b=None):
        """Roughly how long after a gesture starts its first string sounds, s. Travel, then half the pluck,
        or the lowering and the start of the drag for a strum. Lean flips are not counted."""
        if self.tip is None:
            return 0.0
        if kind == "pluck" and self.shape == "low" and not self._between(self.strings[a], a):
            xs = self.strings[a]
            d = 1 if xs >= self.tip else -1
            if d != self.side and self.lean_mode in ("lead", "trail"):
                return 0.15  # a lean flip comes first, which this does not count
            at, _, _, ec = self._low_path(a, d)
            t, _, _ = self._profile(at)
            n = len(t) - 1
            i = min(int(ec * n), n - 1)
            return t[i] + (t[i + 1] - t[i]) * (ec * n - i)
        if kind == "pluck":
            xs = self.strings[a]
            low = self.shape == "low"
            d = self.side if self.lean_mode == "hop" and not low else (1 if xs >= self.tip else -1)
            start = xs - d * self.width * self.spacing() / 2
            segs = self.segments(xs, d, self.floor_at(self.heights[a]), "u" if low else None)
            t = sum(max(self._duration(seg), self.pluck_time / len(segs)) for seg in segs) / 2
        else:
            xa, xb = self.strings[a], self.strings[b]
            start = self.beyond(a, -1 if xb > xa else 1)
            t = 0.15
        tip, phi = self.tip, self.side * self.up
        if self.tip_h is not None:  # rises out of a low pluck first
            lo = self.side * self.deg(self.tip_h)
            t += self._duration(lambda e: (tip, lo + (phi - lo) * e))
        if abs(start - tip) > 0.05:
            t += self._duration(lambda e: (tip + (start - tip) * e, phi))
        return t


# ---------------------------------------------------------------- songs
NOTE_NAMES = ("C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B")
STANDARD = "E2 A2 D3 G3 B3 E4"


def song_files():
    if not SONGS.exists():
        return []
    return sorted(p for p in SONGS.iterdir() if p.suffix.lower() in (".txt", ".mid", ".midi"))


def note_name(n):
    return f"{NOTE_NAMES[n % 12]}{n // 12 - 1}"


def note_number(name):
    """C4 is 60. Sharps with # and flats with b."""
    m = re.fullmatch(r"([A-Ga-g])([#b]?)(-?\d)", name.strip())
    if not m:
        raise ValueError(f"{name} is not a note like E2 or C#4")
    n = NOTE_NAMES.index(m.group(1).upper()) + (m.group(2) == "#") - (m.group(2) == "b")
    return n + 12 * (int(m.group(3)) + 1)


def parse_tuning(text):
    """Six notes from the low string up, like E2 A2 D3 G3 B3 E4. Returns the notes of strings 1 to 6."""
    notes = [note_number(t) for t in (text or STANDARD).split()]
    if len(notes) != 6:
        raise ValueError("a tuning needs six notes, low string first")
    return notes[::-1]


def string_for(note, tuning):
    """The string to play a note on, and how well it fits. Exact pitch first, then the same note an
    octave away, then the nearest note."""
    for s, p in enumerate(tuning, 1):
        if p == note:
            return s, "exact"
    same = [(abs(p - note), s) for s, p in enumerate(tuning, 1) if (p - note) % 12 == 0]
    if same:
        return min(same)[1], "octave"
    return min((abs(p - note), s) for s, p in enumerate(tuning, 1))[1], "nearest"


def parse_song(text):
    """Reads a simple tab. Returns (bpm or None, events). Each event is (kind, first, last, beats, speed).

    Bar lines look like "Bar 1: 4(D) - 3(G) - Strum 4-3-2 (2 beats)". A number alone plucks that string.
    "Strum a-b" strums from string a to string b, and "Slow" in front slows it down. "(rest)" waits.
    Beats default to 1.
    A section header like "[Main Motif - x2]" repeats its bars. Anything else is ignored."""
    m = re.search(r"(\d+(?:\.\d+)?)\s*BPM", text, re.I)
    bpm = float(m.group(1)) if m else None
    sections, reps = [], 1
    for line in text.splitlines():
        if line.strip().startswith("["):
            r = re.search(r"x\s*(\d+)", line, re.I)
            reps = int(r.group(1)) if r else 1
            sections.append((reps, []))
            continue
        b = re.match(r"\s*Bar\s*\d+\s*:\s*(.*)", line, re.I)
        if not b:
            continue
        if not sections:
            sections.append((1, []))
        bar = []
        for tok in re.split(r"\s+-\s+", b.group(1).strip()):
            low = tok.lower()
            n = re.search(r"\((\d+(?:\.\d+)?)\s*beats?\)", low)
            beats = float(n.group(1)) if n else (4.0 if "ring" in low else 1.0)
            if "rest" in low and "strum" not in low:
                bar.append(("rest", None, None, beats, 1.0))
            elif "strum" in low:
                nums = [int(v) for v in re.findall(r"(?<![\d.])([1-6])(?![\d.])", low.split("strum", 1)[1].split("(")[0])]
                if nums:
                    bar.append(("strum", nums[0], nums[-1], beats, 0.35 if "slow" in low else 1.0))
            else:
                p = re.match(r"\s*([1-6])\b", tok)
                if p:
                    bar.append(("pluck", int(p.group(1)), None, beats, 1.0))
        sections[-1][1].append(bar)
    events = [e for reps, bars in sections for _ in range(reps) for bar in bars for e in bar]
    return bpm, events


def midi_notes(path):
    """Note starts as (seconds, [notes]), with notes within 30 ms of each other as one chord, and the
    file's first tempo in BPM. Drums on channel 10 are left out."""
    import mido
    mf = mido.MidiFile(str(path))
    bpm = next((mido.tempo2bpm(m.tempo) for tr in mf.tracks for m in tr if m.type == "set_tempo"), 120.0)
    t, groups = 0.0, []
    for msg in mf:
        t += msg.time
        if msg.type == "note_on" and msg.velocity > 0 and msg.channel != 9:
            if groups and t - groups[-1][0] < 0.03:
                groups[-1][1].append(msg.note)
            else:
                groups.append((t, [msg.note]))
    return groups, bpm


def song_bpm(path):
    if path.suffix.lower() == ".txt":
        return parse_song(path.read_text(encoding="utf-8"))[0]
    return round(midi_notes(path)[1], 1)


def fret_choices(note, tun, frets):
    """(score, string, fret) for every way to play a note. 0 exact, 1 an octave off, else 2 + semitones off.
    A string with a carriage only plays its taught frets. One without plays open."""
    out = []
    for s, p in enumerate(tun, 1):
        for f in (frets[s] if s in frets else {0: None}):  # a carriage with nothing taught can't play
            d = p + f - note
            out.append((0 if d == 0 else 1 if d % 12 == 0 else 2 + abs(d), s, f))
    return out


def assign_frets(groups, tun, frets, strings, speed, ring=0.0, beam=64):
    """Picks a string and fret for every note, looking ahead with a beam search over whole songs.
    Exact pitch matters most, then not cutting a ringing note short or arriving late, then moving less.
    A carriage leaves `ring` seconds after its string's last note. Returns [(t, {string: fret})] and fit counts."""
    ss = sorted(frets)
    idx = {s: i for i, s in enumerate(ss)}

    def options(n):
        c = sorted(fret_choices(n, tun, frets))
        if not c:
            return []
        top = c[0][0]
        return [x for x in c if x[0] == top][:6] if top <= 1 else c[:3]

    # state: (cost, pos, free, parent, used, scores)
    states = [(0.0, (None,) * len(ss), (-1e9,) * 7, None, None, ())]
    for t, notes in groups:
        opts = [options(n) for n in sorted(notes)]
        grown = {}
        for st in states:
            cost0, pos, free = st[0], st[1], st[2]

            def walk(k, used, cost, scores, out):
                if len(out) > 60:
                    return
                if k == len(opts):
                    out.append((cost, dict(used), scores))
                    return
                for score, s, f in opts[k]:
                    if s in used:
                        continue
                    move = hold = 0.0
                    if s in idx and pos[idx[s]] is not None and f != pos[idx[s]]:
                        move = abs(frets[s][f] - frets[s][pos[idx[s]]]) / speed
                        hold = ring
                    late = max(hold + move + 0.05 - (t - free[s]), 0.0)
                    c = 100.0 * score + (20.0 + 50.0 * late if late > 0 else 0.0) + move
                    used[s] = f
                    walk(k + 1, used, cost + c, scores + (score,), out)
                    del used[s]
                if not any(s not in used for _, s, _ in opts[k]):
                    walk(k + 1, used, cost + 1000.0, scores, out)  # nowhere to put this note

            out = []
            walk(0, {}, cost0, (), out)
            for cost, used, scores in out:
                p, fr = list(pos), list(free)
                for s, f in used.items():
                    fr[s] = t
                    if s in idx:
                        p[idx[s]] = f
                key = (tuple(p), tuple(round(x, 1) for x in fr))
                if key not in grown or cost < grown[key][0]:
                    grown[key] = (cost, tuple(p), tuple(fr), st, used, scores)
        states = sorted(grown.values(), key=lambda x: x[0])[:beam] or states
    best = states[0]
    chain = []
    while best[3] is not None:
        chain.append(best)
        best = best[3]
    chain.reverse()
    out, fit = [], {"exact": 0, "octave": 0, "nearest": 0}
    for (t, _), st in zip(groups, chain):
        out.append((t, st[4]))
        for sc in st[5]:
            fit["exact" if sc == 0 else "octave" if sc == 1 else "nearest"] += 1
    return out, fit


def load_song(path, bpm=None, tuning=STANDARD, chords="strum", frets=None, fret_speed=90.0, fret_ring=0.0):
    """Timed events (seconds, kind, first, last, speed) and a line describing the fit.
    Tabs give strings directly. MIDI notes go to the string tuned closest to them. A chord strums from
    its lowest string to its highest. With chords="roll", a chord whose strings are not side by side
    plucks just its own strings low to high one after another instead, so the strings between them stay
    quiet. For a roll, first is the list of strings."""
    if path.suffix.lower() == ".txt":
        file_bpm, steps = parse_song(path.read_text(encoding="utf-8"))
        beat, t, events = 60.0 / (bpm or file_bpm or 90.0), 0.0, []
        for kind, a, b, beats, speed in steps:
            if kind != "rest":
                events.append((t, kind, a, b, speed))
            t += beats * beat
        return events, f"{len(events)} gestures"
    groups, file_bpm = midi_notes(path)
    scale = file_bpm / bpm if bpm else 1.0
    tun = parse_tuning(tuning)
    if frets:
        return _fretted_events(groups, scale, tun, frets, fret_speed, chords, fret_ring)
    events, fit, rolls = [], {"exact": 0, "octave": 0, "nearest": 0}, 0
    for t, notes in groups:
        strs = set()
        for n in notes:
            s, how = string_for(n, tun)
            fit[how] += 1
            strs.add(s)
        lo, hi = max(strs), min(strs)
        if lo == hi:
            events.append((t * scale, "pluck", lo, None, 1.0))
        elif chords != "roll" or len(strs) == lo - hi + 1:
            events.append((t * scale, "chord", lo, hi, 1.0))
        else:
            events.append((t * scale, "roll", sorted(strs, reverse=True), None, 1.0))
            rolls += 1
    total = sum(fit.values())
    msg = f"{total} notes, {fit['exact']} on their own string, {fit['octave']} an octave off, {fit['nearest']} on a neighbour"
    strums = sum(e[1] == "chord" for e in events)
    if strums:
        msg += f". {strums} chords strum"
    if rolls:
        msg += f". {rolls} chords roll"
    return events, msg


def _fretted_events(groups, scale, tun, frets, speed, chords, ring=0.0):
    """Events like load_song's, each with a sixth item, {string: fret} for the carriages it needs.
    frets maps a string to {fret: steps}. speed is steps/s."""
    timed = [(t * scale, notes) for t, notes in groups]
    picks, fit = assign_frets(timed, tun, frets, None, speed, ring)
    events = []
    for t, used in picks:
        strs = sorted(used, reverse=True)
        need = {s: f for s, f in used.items() if s in frets}
        if len(strs) == 1:
            events.append((t, "pluck", strs[0], None, 1.0, need))
        elif chords != "roll" or len(strs) == strs[0] - strs[-1] + 1:
            events.append((t, "chord", strs[0], strs[-1], 1.0, need))
        else:
            events.append((t, "roll", strs, None, 1.0, need))
    total = sum(fit.values())
    dropped = sum(len(n) for _, n in groups) - total
    return events, (f"{total} notes with frets, {fit['exact']} at their own pitch, {fit['octave']} an octave off, "
                    f"{fit['nearest']} near" + (f". {dropped} chord notes had no free string" if dropped else ""))


def play_song(g, events, log=print, frets=None):
    """Starts each gesture early enough that its first string sounds on time. A gesture that cannot
    start in time starts as soon as it can. With frets (an object with move(string, fret) and
    there(string, fret)), each carriage heads to its next fret as soon as its string has sounded."""
    if not events:
        return
    g.ready()
    nxt = {}  # string -> (song time, fret) it needs next, filled from the back
    upcoming = []
    for e in reversed(events):
        need = e[5] if len(e) > 5 else {}
        upcoming.append(dict(nxt))
        nxt.update({s: (e[0], f) for s, f in need.items()})
    upcoming.reverse()
    if frets:
        for s, (_, f) in nxt.items():
            frets.move(s, f)
    fret_late = 0
    fret_waited = 0.0
    busy = []  # seconds the pick spent on each gesture
    queued = []  # (wall time, string, fret) moves held back while a string rings

    def service():
        for q in [q for q in queued if q[0] <= time.time()]:
            queued.remove(q)
            frets.move(q[1], q[2])
    def lead(kind, a, b):
        return g.lead("pluck", a[0]) if kind == "roll" else g.lead("strum" if kind == "chord" else kind, a, b)

    t0 = time.time() + 0.1 + lead(*events[0][1:4]) - events[0][0]
    late = []
    for i, (t, kind, a, b, speed, *rest) in enumerate(events):
        need = rest[0] if rest else {}
        if kind == "chord" and (g.strings[b] - g.strings[a]) * g.side > 0:
            a, b = b, a  # strum the way the pick already trails, so it never has to flip its lean
        start = t0 + t - lead(kind, a, b)
        while time.time() < start:
            g._check()
            if frets:
                service()
            time.sleep(min(0.01, max(start - time.time(), 0)))
        if frets and need:
            for q in [q for q in queued if q[1] in need]:
                queued.remove(q)
                frets.move(q[1], q[2])  # needed now, ringing or not
            w0 = time.time()
            end = w0 + 1.0
            waited = False
            while not all(frets.there(s, f) for s, f in need.items()) and time.time() < end:
                waited = True
                g._check()
                service()
                time.sleep(0.005)
            if time.time() >= end:
                fret_late += 1
            else:  # settle only what's left since the carriage stopped
                rest = frets.settle - min((frets.since(s) for s in need), default=frets.settle)
                if rest > 0:
                    time.sleep(rest)
            if waited:
                fret_waited += time.time() - w0
                g.link.note(ev="fret_wait", strings=sorted(need), s=round(time.time() - w0, 3))
        lag = time.time() - start
        if lag > 0.03:
            late.append(lag)
        g0 = time.time()
        if kind == "pluck":
            g.pluck(a, speed)
        elif kind == "roll":
            for n in a:
                g.pluck(n, speed)
        else:
            g.strum(first=a, last=b, speed=speed)
        busy.append(time.time() - g0)
        if frets:
            now = time.time()
            for s in need:
                if s in upcoming[i]:
                    tn, f = upcoming[i][s]
                    latest = t0 + tn - lead("pluck", s, None) - frets.eta(s, f) - 0.05
                    when = now + frets.ring if frets.strict else max(min(now + frets.ring, latest), now)
                    queued.append((when, s, f))  # let it ring first
            service()
    msg = "song done"
    if late:
        msg += f". {len(late)} of {len(events)} sounded late, worst {max(late) * 1000:.0f} ms"
    if fret_late:
        msg += f". {fret_late} waited over 1 s for a carriage"
    if fret_waited > 0.5:
        msg += f". Waiting for carriages cost {fret_waited:.1f} s"
    if len(events) > 1 and busy:
        need_s = (events[-1][0] - events[0][0]) / (len(events) - 1)
        took = sum(busy) / len(busy)
        if took > need_s:
            msg += (f". The pick takes {took:.2f} s a note but the song gives {need_s:.2f} s, "
                    f"so it keeps up at about {100 * need_s / took:.0f}% of this tempo")
    lows = [n for n, h in g.open_heights.items() if h - g.dig < 0]
    if lows:
        many = len(lows) > 1
        msg += (f". String{'s' if many else ''} {', '.join(map(str, sorted(lows)))} sit{'' if many else 's'} "
                f"less than the dig above the lowest tip point, so the pick can't dig in fully. Raise the guitar")
    log(msg)


# ---------------------------------------------------------------- demos
class Demos:
    NAMES = ("sweep", "wiggle", "pluck", "random", "arpeggio", "strum", "combo", "weave")

    def __init__(self, link, cfg, cal, cancel, scale=1.0, log=print, drop=None):
        self.link, self.cancel, self.scale, self.log = link, cancel, scale, log
        self.g = Guitar(link, cfg, cal, log=log, cancel=cancel, drop=drop)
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

    Mapped notes pluck their string (moving a homed fret carriage first when available).
    Strum notes strum. Notes play one at a time, and when more than max_queued are waiting,
    new ones are dropped instead of falling further behind.
    """

    def __init__(self, link, cfg, cal, log=print, can_play=lambda: True, drop=None,
                 fret_map=None, fret_player=None):
        m = merged(cfg, cal, "midi")
        self.link, self.log, self.can_play, self.drop = link, log, can_play, drop
        self.fret_map, self.fret_player = fret_map, fret_player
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

    def _pick_fret(self, note, fm, fp):
        """Pick (string, fret_or_None) minimizing pitch error first, then carriage travel time."""
        tun = parse_tuning(merged(self.cfg, self.cal, "tuning") or STANDARD)
        choices = fret_choices(note, tun, fm)
        if not choices:
            return None
        _, s, f = min(choices, key=lambda c: (c[0], fp.eta(c[1], c[2]) if c[1] in fm else 0.0))
        return s, (f if s in fm else None)

    def _move_fret(self, s, f, fp, timeout=1.0):
        """Command carriage on string s to fret f and wait for arrival + settle."""
        if fp.there(s, f):
            return True
        fp.move(s, f)
        end = time.time() + timeout
        while self.alive and not fp.there(s, f) and time.time() < end:
            time.sleep(0.005)
        if not fp.there(s, f):
            self.log(f"MIDI fret timeout: string {s} fret {f}")
            return False
        if fp.settle > 0:
            time.sleep(fp.settle)
        return True

    def _play(self):
        side, tip, tip_h = 1, None, None
        while self.alive:
            note, vel = self.jobs.get()
            lk = self.link
            if lk is None or not self.can_play() or not (lk.homed and lk.zeroed and lk.enabled):
                continue
            if self.jobs.qsize() >= self.max_queued:
                self.log(f"note {note} dropped, robot behind")
                continue

            act = None
            fret_target = None
            fm = self.fret_map() if self.fret_map else None
            fp = self.fret_player() if (fm and any(fm.values()) and self.fret_player) else None

            if note == self.strum_down:
                act = ("strum", True)
            elif note == self.strum_up:
                act = ("strum", False)
            elif fp:
                picked = self._pick_fret(note, fm, fp)
                if picked:
                    s, f = picked
                    act = ("pluck", s)
                    fret_target = f
                    self.last = f"{note_name(note)} -> s{s}" + (f" f{f}" if f is not None else " open")
            else:
                act = self.action(note)

            if not act:
                continue

            if fret_target is not None:
                try:
                    self._move_fret(act[1], fret_target, fp)
                except Exception as e:
                    self.log(f"MIDI fret {note}: {e}")
                    continue

            guitar = Guitar(lk, self.cfg, self.cal, log=self.log, drop=self.drop)  # rebuilt after fret arrives
            guitar.side, guitar.tip, guitar.tip_h = side, tip, tip_h
            guitar.ready_wait = 0  # no pause before the first note
            speed = 0.5 + 0.5 * vel / 127  # soft notes pluck up to twice as slow
            try:
                if act[0] == "pluck":
                    guitar.pluck(act[1], speed=speed)
                else:
                    guitar.strum(act[1], speed=speed)
            except RobotError as e:
                self.log(f"MIDI note {note}: {e}")
            side, tip, tip_h = guitar.side, guitar.tip, guitar.tip_h
