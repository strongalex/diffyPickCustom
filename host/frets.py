"""Fret carriages on the Uno. Each carriage rides one string and always presses it."""
import math
import threading
import time

import serial

STEPS_MM = 200 * 8 / 75.0  # 1/8 step (MS1, MS2 low), 15T HTD5 pulley


def fret_mm(n, scale=648.0):
    return scale * (1 - 2 ** (-n / 12))


class FretLink:
    def __init__(self, port):
        self.ser = serial.Serial(port, 115200, timeout=0.1, write_timeout=0.5)
        self.pos, self.homed, self.switches = [0] * 6, 0, 0
        self.last = time.time()
        self.problem = ""
        self.alive = True
        time.sleep(2)  # the Uno resets on connect
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        while self.alive:
            try:
                raw = self.ser.readline().decode(errors="ignore").strip()
            except Exception as e:  # noqa: BLE001
                self.problem = f"read failed: {e}"
                time.sleep(0.1)
                continue
            s = raw.split()
            if len(s) == 9 and s[0] == "F":
                try:
                    self.pos, self.homed, self.switches = [int(v) for v in s[1:7]], int(s[7]), int(s[8])
                except ValueError:
                    self.problem = f"bad line: {raw[:60]}"
                    continue
                self.last = time.time()
            elif raw and raw not in ("OK", "ERR"):
                self.problem = f"unexpected line: {raw[:60]}"

    def send(self, *parts):
        self.ser.write((" ".join(str(p) for p in parts) + "\n").encode())

    def close(self):
        self.alive = False
        self.ser.close()


class FretMap:
    """cal["frets"] holds string -> carriage and the taught steps for each fret."""

    def __init__(self, cal, cfg):
        f = cal.setdefault("frets", {})
        cm = cfg.get("frets", {}).get("carriage") or {1: 0, 2: 1, 3: 2, 4: 3, 5: 4}
        f["carriage"] = {int(k): int(v) for k, v in cm.items()}  # config.yaml decides the wiring
        f.setdefault("taught", {})
        self.f = f

    def carriage(self, string):
        c = self.f["carriage"]
        return c.get(string, c.get(str(string)))

    def taught(self, string):
        t = self.f["taught"].get(string, self.f["taught"].get(str(string), {}))
        return {int(k): v for k, v in t.items()}

    def teach(self, string, fret, steps):
        self.f["taught"].setdefault(str(string), {})[str(fret)] = int(steps)

    def unteach(self, string, fret):
        t = self.f["taught"].get(str(string), self.f["taught"].get(string, {}))
        return t.pop(str(fret), t.pop(fret, None)) is not None

    def fit(self, string):
        """steps = a + b * 2^(-n/12) through the taught frets. None until two are taught."""
        t = self.taught(string)
        if len(t) < 2:
            return None
        xs = [2 ** (-n / 12) for n in t]
        ys = list(t.values())
        k = len(xs)
        mx, my = sum(xs) / k, sum(ys) / k
        sxx = sum((x - mx) ** 2 for x in xs)
        b = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
        return my - b * mx, b

    def reach(self, string):
        t = self.taught(string)
        return (min(t), max(t)) if t else None

    def steps(self, string, fret):
        """Where the carriage goes for a taught fret. None for any fret that isn't taught."""
        return self.taught(string).get(fret)

    def fret_at(self, string, steps):
        """The taught fret within 1 mm of this position, else the fitted fractional fret, else None."""
        t = self.taught(string)
        if t:
            n, st = min(t.items(), key=lambda kv: abs(kv[1] - steps))
            if abs(st - steps) <= STEPS_MM:
                return float(n)
        ab = self.fit(string)
        if ab is None or ab[1] == 0:
            return None
        v = (steps - ab[0]) / ab[1]
        return -12 * math.log2(v) if v > 0 else None
