"""Zeroing the pick without lining it up by eye.

Find hard stops swings the pick slowly into each hard stop, watching the encoders for the moment the
motors stop turning, and zeros halfway between the two.

Teach encoders records each driver's single turn encoder angle with the pick at a known angle. That
angle survives a power cycle. One motor turn is 90 mm of belt, and over the pick's whole range the
difference between the belts stays inside one turn, so two encoder reads give the pick angle from then
on. Every Hold uses it.

The belts' sum gives x modulo 90 mm. After homing that checks that no belt skipped a tooth.
"""

import time

from link import RobotError

SPR = 1600         # steps per motor turn
MM_PER_REV = 90.0  # belt per motor turn
MM_PER_DEG = MM_PER_REV / 360
SPM = SPR / MM_PER_REV
SCALES = (4096, 16384, 65536)  # counts per turn the single turn read might use
STOP_SPAN, STOP_TOL = 90.0, 12.0
SKIP_MM = 0.75     # half a belt tooth


def _wrap(v, period):
    return (v + period / 2) % period - period / 2


def _signs(link):
    st = link.status()
    return int(st["sa"]), int(st["sb"]), int(st["sp"])


def _require(link):
    if not link.uart_ok:
        raise RobotError("needs a passing UART test")
    if not link.enabled:
        raise RobotError("press Hold first")


def _settle(link, t=0.3):
    link.wait_idle()
    time.sleep(t)


def encabs(link):
    """Both drivers' single turn encoder angles. Needs the newer firmware and the robot at rest."""
    try:
        a, b = (int(v) for v in link.cmd("ENCABS", timeout=4).split()[1:3])
    except RobotError as e:
        if "unknown" in str(e):
            raise RobotError("the firmware is too old for this. Flash the new firmware") from None
        raise
    if a < 0 or b < 0:
        raise RobotError("a driver did not answer the encoder read. Check UART and keep the robot still")
    return a, b


# ---------------------------------------------------------------- hard stops
def _phi_of(err, signs):
    """Pick angle change for motor step changes (a, b)."""
    sa, sb, sp = signs
    return sp * (sb * err[1] - sa * err[0]) / (2 * SPM * MM_PER_DEG)


def _fresh(link, t=0.15):
    time.sleep(t)
    return link.pose, link.steps, link.enc


def _glide(link, x, phi_to, rate, cancel=None):
    """Stream the pick to phi_to at rate deg/s with the carriage still."""
    phi0 = link.pose[1]
    t0, T = time.time(), abs(phi_to - phi0) / rate
    while True:
        if cancel is not None and cancel.is_set():
            raise RobotError("stopped")
        u = min((time.time() - t0) / max(T, 1e-3), 1.0)
        link.target(x, phi0 + (phi_to - phi0) * u)
        if u >= 1:
            break
        time.sleep(0.01)
    time.sleep(0.3)


def _search(link, d, rate, cancel, signs, sign=None, window=0.2, slow=0.5, too_far=80):
    """Swing toward one stop until the encoders stop following the motors. The motors always trail a
    little, and against a stop they keep creeping as the belts stretch, so a stop is the encoders
    turning at under half the commanded speed. That is only judged once they have started to follow,
    because after a stop the motors first unwind before the pick moves. Returns the encoder counts at
    the stop and each encoder's direction against the steps."""
    (x0, p0), s0, e0 = _fresh(link)
    sign = list(sign) if sign else [None, None]
    hist, started = [], False
    t0 = time.time()
    while True:
        if cancel is not None and cancel.is_set():
            link.target(*link.pose)
            raise RobotError("stopped")
        now = time.time()
        cmd = p0 + d * rate * (now - t0)
        if abs(cmd - p0) > 150:
            link.target(*link.pose)
            raise RobotError("swung 150 degrees without finding a stop. Check UART and the encoders")
        link.target(x0, cmd)
        time.sleep(0.01)
        s, e = link.steps, link.enc
        if s is None or e is None:
            continue
        ds = [s[m] - s0[m] for m in (0, 1)]
        de = [(e[m] - e0[m]) * SPR / 65536 for m in (0, 1)]
        for m in (0, 1):
            if sign[m] is None and abs(ds[m]) > 20 and abs(de[m]) > 0.4 * abs(ds[m]):
                sign[m] = 1 if de[m] * ds[m] > 0 else -1
        hist.append((now, ds, de))
        if not started:
            started = None not in sign and all(sign[m] * de[m] * d * (1 if ds[m] * d > 0 else -1) > 10
                                               for m in (0, 1))
            if not started and abs(cmd - p0) > 15:
                break  # driven 15 degrees and the encoders never followed, so it started against the stop
            continue
        old = next((h for h in reversed(hist) if now - h[0] >= window), None)
        if old is None:
            continue
        moved = [abs(ds[m] - old[1][m]) for m in (0, 1)]
        went = [sign[m] * (de[m] - old[2][m]) * (1 if ds[m] > old[1][m] else -1) for m in (0, 1)]
        if min(moved) >= 8 and max(w / mv for w, mv in zip(went, moved)) < slow:
            break
        if max(abs(ds[m] - sign[m] * de[m]) for m in (0, 1)) > too_far:
            break
    link.target(*link.pose)  # stop driving further in
    (x, p), s, e = _fresh(link, 0.3)
    sign = [v if v is not None else -1 for v in sign]  # what these drivers report, if it never moved
    err = [(s[m] - s0[m]) - sign[m] * (e[m] - e0[m]) * SPR / 65536 for m in (0, 1)]
    actual = p - _phi_of(err, signs)  # where the pick really is, which the motors are pushing past
    _glide(link, x, actual - d * 8, rate, cancel)  # back off from there, so they stop pushing
    return e, sign


def _enc_phi(e, e0, sign, signs):
    """Pick angle change the encoders saw between counts e0 and e."""
    return _phi_of([sign[m] * (e[m] - e0[m]) * SPR / 65536 for m in (0, 1)], signs)


def find_stops(link, log=print, cancel=None, rate=15.0):
    """Zero the pick halfway between its hard stops. Returns the span between them in degrees.
    Both stops are measured with the encoders, so steps lost against a stop do not matter."""
    _require(link)
    if link.enc is None:
        raise RobotError("no encoder readings. Run the UART test")
    signs = _signs(link)
    try:
        link.cmd("UNZERO")  # its soft limits sit inside the stops
    except RobotError as e:
        if "unknown" in str(e):
            raise RobotError("the firmware is too old for this. Flash the new firmware") from None
        raise
    link.zeroed = False
    link.cmd("STREAM", 10)
    try:
        _settle(link)
        _, _, e0 = _fresh(link)
        e_lo, sign = _search(link, -1, rate, cancel, signs)
        e_hi, sign = _search(link, 1, rate, cancel, signs, sign)
        lo, hi = _enc_phi(e_lo, e0, sign, signs), _enc_phi(e_hi, e0, sign, signs)
        span = hi - lo
        log(f"pick stops at {lo:+.1f} and {hi:+.1f} deg from where it started")
        if abs(span - STOP_SPAN) > STOP_TOL:
            raise RobotError(f"the stops are {span:.1f} degrees apart, expected about {STOP_SPAN:.0f}. "
                             "Something got in the way, or a motor stalled early")
        for _ in range(3):  # aim for the middle by the encoders, which a slipped step cannot fool
            _, _, e = _fresh(link)
            off = (lo + hi) / 2 - _enc_phi(e, e0, sign, signs)
            if abs(off) < 0.05:
                break
            _glide(link, link.pose[0], link.pose[1] + off, rate, cancel)
        link.cmd("ZERO")
        link.zeroed = True
        log(f"pick zeroed halfway between its stops, {span:.1f} degrees apart")
        return span
    finally:
        link.cmd("STREAM", 50)


# ---------------------------------------------------------------- encoders
def teach(link, cal, nudge=10.0):
    """Record the encoders with the pick zeroed, then tilt it a few degrees and back. The single turn
    reading's scale comes from comparing it with the running shaft angle, which is 65536 counts a turn,
    and its direction from the steps. Stores cal["enc_ref"]."""
    _require(link)
    if not link.zeroed:
        raise RobotError("zero the pick first")
    signs = _signs(link)
    _settle(link, 0.6)
    (x0, p0), s0, r0 = link.pose, link.steps, link.enc
    c0 = encabs(link)
    link.move(x0, p0 + nudge, speed=0.3)
    _settle(link, 0.6)
    s1, r1 = link.steps, link.enc
    c1 = encabs(link)
    link.move(x0, p0, speed=0.3)
    if r0 is None or r1 is None:
        raise RobotError("no encoder readings. Run the UART test")
    dirs, scales = [], []
    for m in (0, 1):
        ds, dr = s1[m] - s0[m], (r1[m] - r0[m]) / 65536  # turns, by the running shaft angle
        if abs(ds) < 20 or abs(dr) * SPR < 10:
            raise RobotError(f"motor {'AB'[m]} did not turn during the nudge")
        best = min(SCALES, key=lambda cpr: abs(abs(_wrap(c1[m] - c0[m], cpr)) / cpr / abs(dr) - 1))
        dc = _wrap(c1[m] - c0[m], best)
        if abs(abs(dc) / best / abs(dr) - 1) > 0.1:
            raise RobotError(f"motor {'AB'[m]} single turn encoder moved {abs(dc)} counts for "
                             f"{abs(dr) * 360:.1f} degrees of shaft, which matches no known scale")
        dirs.append(1 if dc * ds > 0 else -1)
        scales.append(best)
    if scales[0] != scales[1]:
        raise RobotError("the two encoders report different scales")
    ref = {"counts": list(c0), "dir": dirs, "cpr": scales[0], "phi": round(p0, 3), "signs": list(signs)}
    if link.homed:
        ref["x"] = round(x0, 3)
    cal["enc_ref"] = ref
    return ref


def read(link, cal):
    """Pick angle from the encoders, and x modulo 90 mm if it was taught while homed."""
    ref = cal.get("enc_ref")
    if not ref:
        raise RobotError("teach the encoders first")
    signs = _signs(link)
    if list(ref["signs"]) != list(signs):
        raise RobotError("the motor or pick signs changed since the encoders were taught. Teach them again")
    counts = encabs(link)
    sa, sb, sp = signs
    a, b = ((sg * ref["dir"][m] * _wrap(counts[m] - ref["counts"][m], ref["cpr"]) * SPR / ref["cpr"]) / SPM
            for m, sg in ((0, sa), (1, sb)))  # belt travel since teaching, mm, modulo one turn
    d = _wrap(b - a, MM_PER_REV)  # unique while the pick stays within 90 degrees of where it was taught
    phi = ref["phi"] + sp * 0.5 * d / MM_PER_DEG
    x_mod = (ref["x"] + a + d / 2) % MM_PER_REV if "x" in ref else None
    return phi, x_mod, a + d / 2


def zero_from_encoders(link, cal):
    """Call the pick's current angle from the encoders. Works before homing."""
    _require(link)
    _settle(link, 0.4)
    phi = read(link, cal)[0]
    link.cmd("ZERO", f"{phi:.3f}")
    link.zeroed = True
    return phi


def after_home(link, cal):
    """Check the belts against the encoders once homed. Returns the x error in mm, or None when this
    homing taught the x reference instead."""
    ref = cal["enc_ref"]
    _settle(link)
    _, x_mod, rel = read(link, cal)
    x = link.pose[0]
    if x_mod is None:
        ref["x"] = round((x - rel) % MM_PER_REV, 3)
        return None
    return _wrap(x - x_mod, MM_PER_REV)
