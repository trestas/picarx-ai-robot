import math

import numpy as np

from picarx_control.motion import ADC_GARBAGE, drive_command, icp, is_cliff, scan_points, veto

FLOOR = [600, 550, 650]


def room(n=200):
    """Walls of an asymmetric room, robot inside."""
    t = np.linspace(0, 1, n)
    front = np.c_[np.full(n, 1.5), -1 + 2.2 * t]
    left = np.c_[-1 + 2.5 * t, np.full(n, 1.2)]
    right = np.c_[-1 + 2.5 * t, np.full(n, -1.0)]
    box = np.c_[np.full(n, 0.7), 0.3 + 0.4 * t]
    return np.vstack([front, left, right, box])


def seen_from(world, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return (world - [x, y]) @ np.array([[c, -s], [s, c]])


def test_icp_recovers_motion():
    world = room()
    pose, _ = icp(world, seen_from(world, 0.08, -0.03, math.radians(7)))
    assert math.isclose(pose[0], 0.08, abs_tol=0.01)
    assert math.isclose(pose[1], -0.03, abs_tol=0.01)
    assert math.isclose(math.degrees(pose[2]), 7, abs_tol=0.7)


def test_lidar_is_rotated_180_degrees():
    pts = scan_points([1.0], math.pi, 0.01)  # laser angle 180 deg is the robot front
    assert math.isclose(pts[0, 0], 1.0, abs_tol=1e-6)


def test_steering_sign_forward_and_reverse():
    speed, servo = drive_command(0.1, 0.3, trim_deg=0)
    assert speed > 0 and servo < 0            # turn left forward: wheels left
    speed, servo = drive_command(-0.1, 0.3, trim_deg=0)
    assert speed < 0 and servo > 0            # turn left in reverse: wheels right


def test_no_turning_in_place():
    assert drive_command(0.0, 1.0) == (0, 0.0)


def test_cliff_ignores_bad_reads():
    assert not is_cliff(ADC_GARBAGE)
    assert not is_cliff([430, 500, 600])
    assert is_cliff([50, 600, 600])


def test_veto():
    ahead = np.array([[0.2, 0.0]])
    assert veto(15, ahead, 0.0, None, FLOOR).startswith("obstacle")
    assert veto(-15, ahead, 0.0, None, FLOOR) is None
    assert veto(15, ahead, 1.0, None, FLOOR) == "no fresh scan"
    assert veto(15, np.array([[2.0, 0.0]]), 0.0, 10, FLOOR).startswith("sonar")
    assert veto(15, np.array([[2.0, 0.0]]), 0.0, -2, FLOOR) is None
    assert veto(0, None, 9.0, None, [0, 0, 0]) is None


def test_inner_wheel_is_slower_both_ways():
    from picarx_control.motion import lifted, wheel_speeds
    assert wheel_speeds(37, 4.5) == (37, 37)
    for speed in (37, -37):
        left, right = wheel_speeds(speed, 24.0)     # right turn
        assert left == speed and 0.7 < right / left < 0.9
        left, right = wheel_speeds(speed, -16.0)    # left turn
        assert right == speed and 0.7 < left / right < 0.9
    assert lifted([20, 30, 25]) and not lifted([20, 450, 25]) and not lifted(None)
