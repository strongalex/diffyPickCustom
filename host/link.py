"""Serial link to the robot. See firmware/src/robot.h for the protocol."""

import json
import queue
import threading
import time
from pathlib import Path

import serial


class RobotError(RuntimeError):
    pass


class Recorder:
    """One JSON object per line. k is pose, tx, rx, note or start. t is seconds since start."""

    def __init__(self, folder, meta):
        folder = Path(folder)
        folder.mkdir(exist_ok=True)
        self.path = folder / time.strftime("%Y%m%d-%H%M%S.jsonl")
        self.f = open(self.path, "w", buffering=1)
        self.t0 = time.time()
        self.lock = threading.Lock()
        self.rec("start", **meta)

    def rec(self, k, **kv):
        with self.lock:
            if self.f:
                self.f.write(json.dumps({"t": round(time.time() - self.t0, 4), "k": k, **kv}) + "\n")

    def close(self):
        with self.lock:
            if self.f:
                self.f.close()
                self.f = None


class Link:
    def __init__(self, port, recorder=None):
        self.ser = serial.Serial(port, 115200, timeout=0.05)
        self.replies = queue.Queue()
        self.cmd_lock = threading.Lock()   # one command waiting for its reply at a time
        self.write_lock = threading.Lock()  # overlapping writes fail on Windows
        self.listeners = []                # called with every line
        self.pending = 0                   # queued moves not yet DONE
        self.done = threading.Condition()
        self.events = queue.Queue()        # HOMED and FAULT lines
        self.pose = None                   # (x, phi)
        self.sw = self.enabled = self.homed = self.zeroed = False
        self.steps = self.enc = None
        self.uart_ok = False
        self.travel = 125.0
        self.speed = 1.0                   # the SPEED slider, which scales every limit
        self.alive = True
        self.recorder = recorder
        self.ready = threading.Event()
        threading.Thread(target=self._read, daemon=True).start()
        self.ready.wait(4)  # the Mega resets when the port opens
        self.cmd("PING")

    def close(self):
        self.alive = False
        try:
            self.ser.close()
        except serial.SerialException:
            pass

    # ------------------------------------------------------------ plumbing
    def _read(self):
        buf = b""
        while self.alive:
            try:
                buf += self.ser.read(256)
            except (serial.SerialException, TypeError, AttributeError):
                break
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode(errors="replace").strip()
                if line:
                    try:
                        self._handle(line)
                    except Exception as e:  # noqa: BLE001  a garbled line must not stop the reader
                        self.note(ev="bad_line", m=line[:80], error=repr(e))

    def note(self, **kv):
        if self.recorder:
            self.recorder.rec("note", **kv)

    def _handle(self, line):
        head = line.split()[0]
        rec = self.recorder
        if head == "POSE":
            p = line.split()
            self.pose = (float(p[1]), float(p[2]))
            self.sw, self.enabled, self.homed, self.zeroed = (v == "1" for v in p[3:7])
            self.steps = (int(p[7]), int(p[8]))
            self.enc = None if "-" in p[9:11] else (int(p[9]), int(p[10]))
            if rec:
                rec.rec("pose", x=self.pose[0], phi=self.pose[1], sw=self.sw, en=self.enabled, homed=self.homed,
                        zeroed=self.zeroed, steps=self.steps, enc=self.enc, pending=self.pending)
        elif rec:
            rec.rec("rx", m=line)
        if head in ("OK", "ERR"):
            self.replies.put(line)
        elif head == "DONE":
            with self.done:
                self.pending = max(0, self.pending - 1)
                self.done.notify_all()
        elif head == "READY":
            self.ready.set()
        elif head in ("HOMED", "FAULT"):
            if head == "FAULT":
                self.homed = False
                with self.done:
                    self.pending = 0
                    self.done.notify_all()
            self.events.put(line)
        for f in list(self.listeners):
            f(line)

    def write(self, line):
        with self.write_lock:
            self.ser.write((line + "\n").encode())
        if self.recorder:
            self.recorder.rec("tx", m=line)

    def cmd(self, *parts, timeout=3.0):
        """Send a command and return the text after OK. Raises RobotError on ERR or no reply."""
        line = " ".join(str(p) for p in parts)
        with self.cmd_lock:
            while not self.replies.empty():
                self.replies.get_nowait()
            self.write(line)
            try:
                r = self.replies.get(timeout=timeout)
            except queue.Empty:
                raise RobotError(f"no reply to {parts[0]}") from None
        if r.startswith("ERR"):
            raise RobotError(f"{parts[0]}: {r[4:]}")
        if parts[0] == "SPEED":
            self.speed = float(parts[1])
        return r[3:]

    # ------------------------------------------------------------ commands
    def status(self):
        st = dict(kv.split("=") for kv in self.cmd("STATUS").split())
        self.uart_ok = st["ua"] == "1"
        self.travel = float(st["travel"])
        return st

    def enable(self, on):
        self.cmd("EN", int(on))
        self.enabled = bool(on)
        if not on:
            self.homed = self.zeroed = False

    def move(self, x, phi, speed=1.0, wait=True, timeout=30):
        with self.done:
            self.pending += 1
        try:
            self.cmd("MOVE", f"{x:.3f}", f"{phi:.3f}", f"{speed:.3f}")
        except RobotError:
            with self.done:
                self.pending -= 1
            raise
        if wait:
            self.wait_idle(timeout)

    def wait_idle(self, timeout=30):
        with self.done:
            if not self.done.wait_for(lambda: self.pending == 0, timeout):
                raise RobotError("move timed out")

    def target(self, x, phi):
        self.write(f"TARGET {x:.3f} {phi:.3f}")

    def stop(self):
        self.cmd("STOP")
        with self.done:
            self.pending = 0
            self.done.notify_all()

    def estop(self):
        try:
            self.cmd("ESTOP", timeout=1)
        finally:
            with self.done:
                self.pending = 0
                self.done.notify_all()

    def home(self, timeout=90):
        while not self.events.empty():
            self.events.get_nowait()
        self.cmd("HOME")
        t0 = time.time()
        while time.time() - t0 < timeout:
            try:
                ev = self.events.get(timeout=0.5)
            except queue.Empty:
                continue
            if ev.startswith("HOMED"):
                self.homed = True
                return
            raise RobotError(ev)
        raise RobotError("homing timed out")

    def uart_test(self):
        """Returns (passed, report lines)."""
        lines = []

        def grab(ln):
            if ln.startswith("UARTTEST"):
                lines.append(ln)

        self.listeners.append(grab)
        try:
            ok = self.cmd("UARTTEST", timeout=5) == "PASS"
        finally:
            self.listeners.remove(grab)
        self.uart_ok = ok
        return ok, lines

    def uart_scan(self, motor):
        """Returns [(baud, addr)] the driver answered at."""
        found = []

        def grab(ln):
            if ln.startswith(f"UARTSCAN {motor}"):
                kv = dict(p.split("=") for p in ln.split()[2:])
                found.append((int(kv["baud"]), kv["addr"]))

        self.listeners.append(grab)
        try:
            self.cmd("UARTSCAN", motor, timeout=10)
        finally:
            self.listeners.remove(grab)
        self.uart_ok = False
        return found
