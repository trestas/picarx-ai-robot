import math

import numpy as np

from picarx_control.motion import ADC_GARBAGE, drive_command, icp, is_cliff, scan_points, slowed, usual_echo, veto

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


def test_fast_only_with_free_space():
    fast, _ = drive_command(0.5, 0.0)
    assert fast > 60 and drive_command(5.0, 0.0)[0] == 63
    free, near = np.array([[2.0, 0.0]]), np.array([[0.6, 0.0]])
    assert slowed(fast, free, 0.1, 150) == fast and slowed(-fast, near, 0.1, None) == -fast
    assert slowed(fast, near, 0.1, None) == 38 and slowed(-fast, -near, 0.1, None) == -38
    assert slowed(fast, free, 0.3, None) == 38 and slowed(fast, free, 0.1, 50) == 38
    assert slowed(15, near, 0.3, 20) == 15     # slow driving is as before


def test_single_false_echoes_do_not_slow_down():
    assert usual_echo([150, 20, 160, -1, 25]) == 150
    assert usual_echo([-1, 20, -2, -1, 25]) is None and usual_echo([]) is None
    assert usual_echo([-1, 60, 55, 20, 50]) == 55


def test_wheel_power_changes_smoothly():
    from picarx_control.motion import next_duty
    duty, seen = 0.0, []
    for target in [81] * 5 + [63] * 4 + [-81] * 5:
        duty = next_duty(duty, target)
        seen.append(duty)
    assert seen == [58, 66, 74, 81, 81, 73, 65, 63, 63, -58, -66, -74, -81, -81]


def test_inner_wheel_is_slower_both_ways():
    from picarx_control.motion import inner_wheel_cut, lifted
    assert inner_wheel_cut(62, 4.5) == (0, 0)
    for speed in (62, -62):
        left, right = inner_wheel_cut(speed, 24.0)     # right turn
        assert left == 0 and 15 < right < 20
        left, right = inner_wheel_cut(speed, -16.0)    # left turn
        assert right == 0 and 15 < left < 20
    assert 5 < inner_wheel_cut(15, 24.0)[1] <= 7.5     # never below 50 % duty: it would stall
    assert lifted([20, 30, 25]) and not lifted([20, 450, 25]) and not lifted(None)


def test_steering_limit_is_the_same_both_ways():
    from picarx_control.motion import steer_radius
    for limit in (10, 20, 25):
        for v in (0.2, -0.2):
            w = abs(v) / steer_radius(limit)
            for hard in (w, 5 * w):
                right = drive_command(v, -hard if v > 0 else hard, max_steer=limit)[1]
                left = drive_command(v, hard if v > 0 else -hard, max_steer=limit)[1]
                assert math.isclose(right, 4.5 + limit) and math.isclose(left, 4.5 - limit)
    assert drive_command(0.2, -5, trim_deg=15, max_steer=25)[1] == 30   # end of the servo


THRESHOLD = [190, 199, 176]   # measured standing on one


def test_threshold_under_the_sensors_is_not_a_drop():
    free = np.array([[2.0, 0.0]])
    assert veto(15, free, 0.0, None, THRESHOLD) is None and veto(-15, free, 0.0, None, THRESHOLD) is None
    for hole in ([20, 30, 25], [500, 500, 40], [154, 124, 153]):
        assert veto(15, free, 0.0, None, hole, retreated=0.0) == "cliff"
        assert veto(-15, free, 0.0, None, hole, retreated=0.0) is None      # may back away
        assert veto(-15, free, 0.0, None, hole, retreated=3.0) == "cliff"   # but not for ever
        assert veto(-15, np.array([[-0.2, 0.0]]), 0.0, None, hole, retreated=0.0).startswith("obstacle")


def test_threshold_is_not_lifting():
    from picarx_control.motion import Lifting
    air, floor = [20, 30, 25], FLOOR
    robot = Lifting()
    assert not robot.in_air(THRESHOLD, 200, False)       # switched on while standing on it
    assert robot.in_air(air, 200, False) and robot.in_air(THRESHOLD, 200, False)
    assert not robot.in_air(floor, 200, False)
    assert not robot.in_air(THRESHOLD, 200, True)        # drove onto it, then stands there
    assert not robot.in_air(THRESHOLD, 200, False)
    assert not robot.in_air(floor, 200, False)
    assert robot.in_air(THRESHOLD, 200, False)           # low without driving: held in hands
    assert not robot.in_air(None, 200, False)
