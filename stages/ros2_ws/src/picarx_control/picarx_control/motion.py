"""Pure geometry and safety rules. No ROS or hardware imports, so it can be unit tested."""
import math

import numpy as np

try:
    from scipy.spatial import cKDTree
except ImportError:  # slower brute force, fine for tests
    cKDTree = None

ADC_GARBAGE = [2571, 3085, 3599]  # bytes returned on a bad I2C read
CLIFF_RAW = 200                   # dark wood reads 430-830
WHEELBASE = 0.17                  # m
SERVO_END = 30.0                  # deg, the vendor library goes no further
CAREFUL_PWM = 38                  # 0.30 m/s: the stop distances in veto() are meant for this


def scan_points(ranges, angle_min, angle_increment, min_r=0.12, max_r=8.0):
    """Scan as base_link XY (x forward). The lidar is mounted rotated 180 deg."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + np.arange(len(r)) * angle_increment + math.pi
    ok = np.isfinite(r) & (r > min_r) & (r < max_r)
    return np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])]


def clearance(points, direction, half_width=0.11):
    """Nearest obstacle in the strip ahead (direction=1) or behind (-1), metres."""
    x = points[:, 0] * direction
    mask = (x > 0.05) & (np.abs(points[:, 1]) < half_width)
    return float(x[mask].min()) if mask.any() else math.inf


# A threshold right under the sensors is too close for them and reads 170-200, so between
# HOLE * limit and the limit something is there: neither floor at its usual distance nor a drop.
HOLE = 0.75
RETREAT_TIME = 3.0                # s of reversing allowed without seeing the floor


def is_cliff(gray, threshold=CLIFF_RAW * HOLE):
    """True if any floor sensor sees nothing below it. Bad reads are ignored."""
    return list(gray) != ADC_GARBAGE and min(gray) < threshold


def steer_radius(angle):
    """Radius to command so that the front wheels turn by `angle` degrees."""
    return WHEELBASE / math.tan(math.radians(angle))


def drive_command(v, w, wheelbase=WHEELBASE, trim_deg=4.5, max_steer=20.0,
                  pwm_per_mps=125.0, min_pwm=12, max_pwm=63):
    """Twist (v m/s, w rad/s) -> (signed motor speed, servo angle; positive = right).

    max_steer: largest turn from straight ahead, the same to both sides.
    An Ackermann base cannot turn in place, so v near zero means stop.
    """
    if abs(v) < 0.01:
        return 0, 0.0
    left = math.degrees(math.atan(wheelbase * w / v))  # signed v: correct in reverse too
    left = max(-max_steer, min(max_steer, left))
    servo = max(-SERVO_END, min(SERVO_END, trim_deg - left))
    pwm = int(round(min(max_pwm, max(min_pwm, abs(v) * pwm_per_mps))))
    return (pwm if v > 0 else -pwm), servo


def inner_wheel_cut(speed, servo, trim_deg=4.5, track=0.117, real=0.34 / 0.45):
    """Duty (%) to take from the (left, right) rear motor: the inner wheel turns slower.

    servo: positive = right. real: measured turning radius / the one its angle should give.
    The motors get 50 % + speed / 2, and measured on the floor
    that makes 0.15 m/s at 57 % but only 0.24 at 81 %, i.e. speed ~ duty - 18. So the cut
    is made in duty: scaling `speed` instead hardly changed how fast the wheel turned.
    """
    right_turn = servo - trim_deg
    half = track / 2 * math.tan(math.radians(abs(right_turn))) / (WHEELBASE * real)
    duty = 50 + abs(speed) / 2
    cut = duty - max(50.0, 18 + (duty - 18) * (1 - half) / (1 + half))
    return (0.0, cut) if right_turn > 0 else (cut, 0.0)


def next_duty(now, target, step=8.0):
    """Signed motor duty (%) one control tick later: no jumps, so the wheels do not jerk.

    A standing or reversing wheel starts at 50 %, below which it hardly turns.
    """
    if now * target <= 0:
        now = math.copysign(min(50.0, abs(target)), target)
    return now + max(-step, min(step, target - now))


def lifted(gray, threshold=CLIFF_RAW):
    """No floor under any of the three sensors: the robot is held in the air."""
    return gray is not None and len(gray) == 3 and list(gray) != ADC_GARBAGE and max(gray) < threshold


class Lifting:
    """Tells a robot in the air from one that drove onto a threshold.

    Both can hide the floor from all sensors, but a threshold only while driving onto it.
    """

    def __init__(self):
        self.low, self.ledge = False, True  # at the start: standing, until it reads like air

    def in_air(self, gray, threshold, just_drove):
        low = lifted(gray, threshold)
        if not low or lifted(gray, threshold * HOLE):
            self.ledge = False
        elif not self.low:
            self.ledge = self.ledge or just_drove
        self.low = low
        return low and not self.ledge


def veto(speed, points, scan_age, sonar_cm, gray,
         stop_front=0.28, stop_back=0.25, stop_sonar_cm=15, max_scan_age=0.4, floor=CLIFF_RAW, retreated=RETREAT_TIME):
    """Reason why this motion must not happen, or None.

    retreated: s already reversed without seeing the floor. The floor sensors are in
    front, so they must not hold the robot at an edge it can back away from.
    """
    if speed == 0:
        return None
    if points is None or scan_age > max_scan_age:
        return "no fresh scan"
    if is_cliff(gray, floor * HOLE) and (speed > 0 or retreated >= RETREAT_TIME):
        return "cliff"
    direction = 1 if speed > 0 else -1
    clear = clearance(points, direction)
    if clear < (stop_front if speed > 0 else stop_back):
        return f"obstacle {clear:.2f} m {'ahead' if speed > 0 else 'behind'}"
    if speed > 0 and sonar_cm is not None and 0 < sonar_cm < stop_sonar_cm:
        return f"sonar {sonar_cm:.0f} cm"
    return None


def usual_echo(echoes):
    """Middle of the last sonar readings, cm; None when most had no echo.

    At speed about one reading in five is a false short echo from the motors.
    """
    ordered = sorted(e if e is not None and e > 0 else math.inf for e in echoes)
    middle = ordered[len(ordered) // 2] if ordered else math.inf
    return middle if math.isfinite(middle) else None


def slowed(speed, points, scan_age, sonar_cm, slow_from=0.65):
    """Speed allowed after veto(): fast only with free space ahead and a recent scan.

    From 0.65 m there is time to drop from 0.5 m/s to 0.3 before the stop distance.
    """
    if abs(speed) <= CAREFUL_PWM:
        return speed
    near = clearance(points, 1 if speed > 0 else -1) < slow_from
    echo = speed > 0 and sonar_cm is not None and 0 < sonar_cm < slow_from * 100
    if near or echo or scan_age > 0.25:
        return CAREFUL_PWM if speed > 0 else -CAREFUL_PWM
    return speed


def _nearest(ref):
    if cKDTree is not None:
        tree = cKDTree(ref)
        return tree.query

    def brute(points):
        d = ((points[:, None, :] - ref[None, :, :]) ** 2).sum(axis=2)
        j = d.argmin(axis=1)
        return np.sqrt(d[np.arange(len(points)), j]), j
    return brute


def icp(ref, cur, guess=(0.0, 0.0, 0.0), max_points=360):
    """Pose (x, y, yaw) of scan `cur` in the frame of scan `ref`, and mean fit error.

    Returns None when too few points overlap.
    """
    if len(ref) < 30 or len(cur) < 30:
        return None
    cur = cur[::max(1, len(cur) // max_points)]
    ref = ref[::max(1, len(ref) // (2 * max_points))]
    x, y, yaw = guess
    c, s = math.cos(yaw), math.sin(yaw)
    R, t = np.array([[c, -s], [s, c]]), np.array([x, y], dtype=float)
    err = None
    nearest = _nearest(ref)
    for limit in [0.4] * 10 + [0.15] * 15 + [0.07] * 15:
        moved = cur @ R.T + t
        dist, j = nearest(moved)
        m = dist < limit
        if m.sum() < 30:
            return None
        p, q = moved[m], ref[j[m]]
        pc, qc = p.mean(axis=0), q.mean(axis=0)
        u, _, vt = np.linalg.svd((p - pc).T @ (q - qc))
        dR = vt.T @ u.T
        step = dR @ (t - pc) + qc
        shift = np.abs(step - t).max() + abs(dR[1, 0])
        R, t = dR @ R, step
        err = float(dist[m].mean())
        if shift < 1e-4 and limit <= 0.07:
            break
    return (float(t[0]), float(t[1]), math.atan2(R[1, 0], R[0, 0])), err
