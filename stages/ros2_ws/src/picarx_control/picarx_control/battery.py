"""Battery check from the readings base_node publishes anyway. No ROS or hardware imports.

Nothing here opens the ADC: a second user of the I2C bus knocks the BNO055 out of its
mode. The wheels do not turn either; the voltage under load is what earlier drives showed.
"""
import threading
import time
from collections import deque

SAMPLES = 8          # readings at rest, one per second
SETTLE = 3.0         # s after driving during which the voltage is still recovering
RECENT = 600.0       # s during which the voltage of a drive is still worth showing
# two Li-ion cells at rest: volts, % left (approximate, the computer and lidar draw current)
CURVE = [(6.0, 0), (6.6, 3), (7.0, 10), (7.2, 20), (7.4, 35), (7.6, 50), (7.8, 65), (8.0, 80),
         (8.2, 90), (8.4, 100)]
LEVELS = [(7.6, "good", "Akumuliatorius įkrautas gerai."),
          (7.1, "ok", "Važiuoti galima, bet netrukus reikės įkrauti."),
          (6.6, "low", "Laikas įkrauti: ilgai nebevažiuokite."),
          (0.0, "critical", "Akumuliatorius beveik tuščias. Nevažiuokite, išjunkite robotą ir įkraukite.")]


class BatteryError(Exception):
    pass


def percent(volts):
    if volts <= CURVE[0][0]:
        return 0
    for (v0, p0), (v1, p1) in zip(CURVE, CURVE[1:]):
        if volts <= v1:
            return round(p0 + (p1 - p0) * (volts - v0) / (v1 - v0))
    return 100


def judge(samples, driving=()):
    """Result for the app from readings at rest and, if any, from recent driving."""
    ordered = sorted(samples)
    volts = ordered[len(ordered) // 2]
    if not 5.0 <= volts <= 9.0:
        raise BatteryError(f"Matavimas neįtikimas ({volts:.2f} V). Patikrinkite akumuliatoriaus jungtį.")
    if ordered[-1] - ordered[0] > 0.4:
        raise BatteryError(f"Įtampa šokinėja ({ordered[0]:.2f}–{ordered[-1]:.2f} V). "
                           "Patikrinkite akumuliatoriaus jungtį ir pakartokite.")
    _, level, text = next(row for row in LEVELS if volts >= row[0])
    # one low reading alone may be noise
    lowest = sorted(driving)[1] if len(driving) >= 3 else None
    return {"volts": round(volts, 2), "percent": percent(volts), "level": level, "text": text,
            "driving": lowest}


class Monitor:
    """Remembers the readings; add() is called by ROS, check() by a worker thread."""

    def __init__(self):
        self.lock = threading.Lock()
        self.rest, self.load = [], deque(maxlen=120)
        self.drove_at = float("-inf")

    def drove(self, now=None):
        with self.lock:
            self.drove_at = time.monotonic() if now is None else now
            self.rest.clear()

    def add(self, volts, now=None):
        """One reading; None when base_node could not read it."""
        now = time.monotonic() if now is None else now
        if volts is None:
            return
        with self.lock:
            if now - self.drove_at < 1.0:
                self.load.append((now, volts))
            elif now - self.drove_at > SETTLE:
                self.rest = self.rest[1 - SAMPLES:] + [volts]

    def check(self, timeout=SAMPLES + SETTLE + 5):
        """Collect new readings at rest and judge them."""
        start = time.monotonic()
        with self.lock:
            self.rest.clear()
        while time.monotonic() - start < timeout:
            time.sleep(0.1)
            with self.lock:
                if self.drove_at > start:
                    raise BatteryError("Tikrinimas nutrauktas: robotas pajudėjo")
                if len(self.rest) >= SAMPLES:
                    recent = [v for t, v in self.load if time.monotonic() - t < RECENT]
                    return judge(self.rest, recent)
        raise BatteryError("Akumuliatoriaus matuoklis neatsako")
