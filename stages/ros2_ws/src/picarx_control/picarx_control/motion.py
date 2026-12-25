"""Pure geometry and safety rules. No ROS or hardware imports, so it can be unit tested."""
import math

import numpy as np

try:
    from scipy.spatial import cKDTree
except ImportError:  # slower brute force, fine for tests
    cKDTree = None

ADC_GARBAGE = [2571, 3085, 3599]  # bytes returned on a bad I2C read
CLIFF_RAW = 200                   # dark wood reads 430-830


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


def is_cliff(gray, threshold=CLIFF_RAW):
    """True if any floor sensor sees no floor. Bad reads are ignored."""
    return list(gray) != ADC_GARBAGE and min(gray) < threshold


def drive_command(v, w, wheelbase=0.17, trim_deg=4.5, max_steer=24.0,
                  pwm_per_mps=125.0, min_pwm=12, max_pwm=55):
    """Twist (v m/s, w rad/s) -> (signed motor speed, servo angle; positive = right).

    An Ackermann base cannot turn in place, so v near zero means stop.
    """
    if abs(v) < 0.01:
        return 0, 0.0
    left = math.degrees(math.atan(wheelbase * w / v))  # signed v: correct in reverse too
    servo = max(-max_steer, min(max_steer, -left + trim_deg))
    pwm = int(round(min(max_pwm, max(min_pwm, abs(v) * pwm_per_mps))))
    return (pwm if v > 0 else -pwm), servo


def wheel_speeds(speed, servo, trim_deg=4.5):
    """Signed (left, right) rear motor speeds: the wheel inside the turn is slower.

    servo: positive = right. The vendor library slows the outer wheel when going
    forward, and one wheel even when driving straight with a trimmed servo.
    """
    right_turn = servo - trim_deg
    inner = speed * (100 - min(30.0, abs(right_turn))) / 100
    return (speed, inner) if right_turn > 0 else (inner, speed)


def lifted(gray, threshold=CLIFF_RAW):
    """No floor under any of the three sensors: the robot is held in the air."""
    return gray is not None and len(gray) == 3 and list(gray) != ADC_GARBAGE and max(gray) < threshold


def veto(speed, points, scan_age, sonar_cm, gray,
         stop_front=0.28, stop_back=0.25, stop_sonar_cm=15, max_scan_age=0.4, floor=CLIFF_RAW):
    """Reason why this motion must not happen, or None."""
    if speed == 0:
        return None
    if points is None or scan_age > max_scan_age:
        return "no fresh scan"
    if is_cliff(gray, floor):
        return "cliff"
    direction = 1 if speed > 0 else -1
    clear = clearance(points, direction)
    if clear < (stop_front if speed > 0 else stop_back):
        return f"obstacle {clear:.2f} m {'ahead' if speed > 0 else 'behind'}"
    if speed > 0 and sonar_cm is not None and 0 < sonar_cm < stop_sonar_cm:
        return f"sonar {sonar_cm:.0f} cm"
    return None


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
