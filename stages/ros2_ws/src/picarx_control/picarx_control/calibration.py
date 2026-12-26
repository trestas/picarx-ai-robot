"""Sensor and servo corrections kept on the robot. No ROS or hardware imports."""
import json
import os
from pathlib import Path

FILE = Path.home() / "robot_runtime" / "calibration.json"
DEFAULTS = {
    "pan": 0.0, "tilt": 0.0,  # deg added so that 0 is straight ahead and level
    "steer": 4.5,             # servo angle that drives straight, deg
    "max_steer": 20.0,        # largest turn of the front wheels to either side, deg
    "sonar": 0.0,             # cm added to the reading
    "floor": 200,             # raw reading below which the floor is missing
    "balance": 0.0,           # % of power taken from the left wheel (+) or the right one (-)
    "swap": 0.0,              # 1: motor 1 is the right wheel; here it is the left (tried in the air)
    "gyro": 0.0,              # rad/s shown by the gyro while standing
}
# narrow on purpose: no calibration may switch off a safety check
LIMITS = {"pan": (-20, 20), "tilt": (-20, 20), "steer": (-10, 15), "max_steer": (10, 25), "sonar": (-5, 5),
          "floor": (150, 400), "balance": (-10, 10), "swap": (0, 1), "gyro": (-0.1, 0.1)}


class CalibrationError(Exception):
    pass


def checked(name, value):
    low, high = LIMITS[name]
    if not low <= value <= high:
        raise CalibrationError(f"Reikšmė {value:.4g} už leistinų ribų ({low}…{high})")
    return value


def load(path=FILE):
    values = dict(DEFAULTS)
    try:
        saved = json.loads(Path(path).read_text())
        for name in DEFAULTS:
            try:
                values[name] = checked(name, float(saved[name]))
            except (KeyError, TypeError, ValueError, CalibrationError):
                pass
    except (OSError, ValueError, TypeError):
        pass
    return values


def save(values, path=FILE):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(values))
    os.replace(temp, path)


def floor_limit(samples):
    """Cliff threshold from readings [left, middle, right] taken on the normal floor."""
    lowest = min(sorted(column)[len(column) // 2] for column in zip(*samples))
    if lowest < 340:
        raise CalibrationError("Grindų jutikliai rodo per mažai: robotas pakeltas arba grindys per tamsios")
    return round(min(LIMITS["floor"][1], 0.45 * lowest))


def sonar_offset(samples, real):
    good = sorted(s for s in samples if s and s > 0)
    if len(good) < 3:
        raise CalibrationError("Ultragarsas negauna aido")
    return checked("sonar", round(real - good[len(good) // 2], 1))


def turn_rate(raw, bias, standing):
    """Corrected rad/s. At rest its noise would slowly turn the pose: call it zero."""
    rate = raw - bias
    return 0.0 if standing and abs(rate) < 0.01 else rate


def gyro_bias(samples):
    if len(samples) < 20:
        raise CalibrationError("IMU neatsako")
    mean = sum(samples) / len(samples)
    if max(samples) - min(samples) > 0.05:
        raise CalibrationError("Robotas judėjo. Pakartokite jam stovint.")
    return checked("gyro", mean)
