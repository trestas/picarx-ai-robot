import math

import numpy as np
import pytest

from picarx_control import explore as e


def room(open_right=True):
    """3 x 2 m known room; the right side opens into unknown space."""
    data = np.zeros((40, 60), dtype=int)
    data[0, :] = data[-1, :] = data[:, 0] = 100
    data[:, -1] = 100
    if open_right:
        data[1:-1, 50:] = -1
    return data


def grid(data, **kw):
    return e.Grid(data, 0.05, 0.0, 0.0, **kw)


def run(path_grid, start, steps):
    for d, k, end in steps:
        assert path_grid.free_pose(*end, d)
    return steps[-1][2]


def test_finds_the_frontier():
    found = e.frontiers(grid(room()))
    assert len(found) == 1
    assert math.isclose(found[0][0], 2.475, abs_tol=0.03)
    assert e.frontiers(grid(room(open_right=False))) == []


def test_plan_reaches_the_frontier_going_forward():
    g = grid(room())
    goals = e.frontiers(g)
    steps, goal = e.plan(g, (0.6, 1.0, 0.0), goals)
    end = run(g, (0.6, 1.0, 0.0), steps)
    assert math.hypot(end[0] - goal[0], end[1] - goal[1]) <= 0.35
    assert steps[0][0] == 1


def test_plan_turns_around_when_facing_away():
    g = grid(room())
    start = (0.9, 1.0, math.pi)
    steps, goal = e.plan(g, start, e.frontiers(g))
    end = run(g, start, steps)
    assert math.hypot(end[0] - goal[0], end[1] - goal[1]) <= 0.35
    assert sum(d < 0 for d, _, _ in steps) < len(steps) / 2  # mostly drives forward


def test_no_path_through_a_wall():
    data = room()
    data[:, 30] = 100
    g = grid(data)
    assert e.plan(g, (0.6, 1.0, 0.0), e.frontiers(g)) is None


def test_remembered_obstacle_is_avoided():
    start = (0.6, 1.0, 0.0)
    g = grid(room(), memory=[(1.3, 1.0)])
    steps, _ = e.plan(g, start, e.frontiers(g))
    assert all(math.hypot(x - 1.3, y - 1.0) > 0.11 for _, _, (x, y, _) in steps)
    assert any(k != 0 for _, k, _ in steps)


def test_arc_direction_in_reverse():
    x, y, yaw = e.move((0, 0, 0), -1, 1 / 0.35, 0.12)
    assert x < 0 and yaw < 0        # reversing on a left-curving arc turns clockwise


def test_next_step_stops_at_direction_change():
    steps = [(1, 0.0, None), (-1, 0.0, None)]
    assert e.next_step(steps) == (1, 0.0, e.ARC)


def test_stuck_detection():
    assert e.is_stuck(0.2, 0.005, False)
    assert not e.is_stuck(0.2, 0.15, False)
    assert not e.is_stuck(0.2, 0.0, True)
    x, y = e.obstacle_from_stuck((1.0, 1.0, math.pi), 1)
    assert x < 1.0 and math.isclose(y, 1.0, abs_tol=1e-9)


def test_edge_ahead_distance_and_angle():
    head_on = [(0.3, y / 100) for y in range(-10, 11, 4)]
    distance, angle = e.edge_ahead((0, 0, 0), head_on)
    assert math.isclose(distance, 0.3, abs_tol=0.01) and abs(angle) < 0.05
    slanted = [(0.3 + y / 100, y / 100) for y in range(-10, 11, 4)]
    assert abs(e.edge_ahead((0, 0, 0), slanted)[1]) > e.MAX_CLIMB_ANGLE
    assert e.edge_ahead((0, 0, math.pi), head_on) is None


def test_climb_judgement():
    assert e.climbed(0.45, 0.45, False)
    assert e.climbed(0.80, 0.71, False)  # measured: all four wheels over
    assert not e.climbed(0.73, 0.435, False)  # measured on the robot: front wheels only
    assert not e.climbed(0.45, 0.45, True)


def open_floor(memory=()):
    return e.Grid([[0] * 100 for _ in range(100)], 0.05, -2.5, -2.5, memory=memory)


def test_follow_keeps_the_path_from_the_real_pose():
    forward = [(1, 0.0, (0, 0, 0))] * 8
    goal = (1.2, 0.0, 20)
    steps, kept = e.follow(open_floor(), (0.05, 0.02, 0.0), (forward, goal), [(1.25, 0.0, 18)])
    assert len(steps) == 8 and all(d == 1 for d, _, _ in steps) and kept[0] == 1.25


def test_follow_gives_up_when_the_plan_no_longer_fits():
    route = ([(1, 0.0, (0, 0, 0))] * 8, (1.2, 0.0, 20))
    goals = [(1.2, 0.0, 20)]
    assert e.follow(open_floor(), (0, 0, 0), None, goals) is None
    assert e.follow(open_floor(), (0, 0, 0), route, []) is None            # frontier mapped
    assert e.follow(open_floor([(0.6, 0.0)]), (0, 0, 0), route, goals) is None  # blocked
    assert e.follow(open_floor(), (0, 0, 1.0), route, goals) is None       # drifted


def test_plan_does_not_turn_back_without_need():
    goals = [(0.0, 1.2, 20)]  # off to the side: both directions could start
    steps, _ = e.plan(open_floor(), (0, 0, 0), goals, last=1)
    assert steps[0][0] == 1


def test_plan_respects_banned_first_direction():
    steps, _ = e.plan(open_floor(), (0, 0, 0), [(1.2, 0.0, 20)], banned=(1,))
    assert steps[0][0] == -1


def test_distance_field_goes_around_walls():
    data = [[0] * 100 for _ in range(100)]
    for row in range(20, 100):
        data[row][60] = 100  # wall at x = 0.5 with a gap below y = -1.5
    grid = e.Grid(data, 0.05, -2.5, -2.5)
    field = e.distance_field(grid, [(1.0, 0.0, 20)], 0.35)
    row, col = grid.cell(0.0, 0.0)
    assert field[row][col] > 2.5  # 1 m in a straight line
    assert e.plan(grid, (0.0, 0.0, -math.pi / 2), [(1.0, 0.0, 20)], max_expansions=5000)


def test_edge_running_alongside_is_ignored():
    alongside = [(x / 100, 0.05) for x in range(10, 36, 5)]
    assert e.edge_ahead((0, 0, 0), alongside) is None


def test_longer_step_only_straight_forward_with_room():
    straight = [(1, 0.0, (0, 0, 0))] * 6
    assert math.isclose(e.next_step(straight, e.step_limit(straight, 2.0))[2], 0.48)
    assert math.isclose(e.step_limit(straight, 0.80), 0.36)
    assert e.step_limit(straight, 0.40) == e.STEP
    assert e.step_limit([(-1, 0.0, (0, 0, 0))] * 6, 2.0) == e.STEP
    assert e.step_limit([(1, 2.9, (0, 0, 0))] * 6, 2.0) == e.STEP
    # chosen by a person: never longer than that, still short near obstacles
    assert math.isclose(e.next_step(straight, e.step_limit(straight, 2.0, 0.60))[2], 0.60)
    assert e.step_limit(straight, 0.40, 0.60) == e.STEP
    assert math.isclose(e.next_step(straight, e.step_limit(straight, 2.0, 0.12))[2], 0.12)
    assert e.step_limit([(-1, 0.0, (0, 0, 0))] * 6, 2.0, 0.12) == 0.12


def test_struggling_step():
    assert e.struggling(0.12, 0.045, False)      # measured on the carpet
    assert not e.struggling(0.24, 0.165, False)
    assert not e.struggling(0.12, 0.0, True)     # a veto is not a weak motor


def test_planner_sees_the_whole_veto_lane():
    grid = open_floor([(0.33, 0.14)])  # off the axis, inside what base_node watches
    assert not grid.free_pose(0.06, 0.0, 0.0, 1)


def test_blocking_point_in_map_frame():
    points = np.array([[0.20, 0.05], [0.35, 0.0], [0.10, 0.30]])
    x, y = e.blocking_point(points, (1.0, 1.0, math.pi / 2), 1)
    assert math.isclose(x, 0.95) and math.isclose(y, 1.20)
    assert e.blocking_point(points, (0, 0, 0), -1) is None


def test_approach_ends_square_in_front_of_the_edge():
    for slope in (0.9, 0.5, -0.5, -0.9):
        for distance in (0.15, 0.35, 0.55):
            edge = [(distance + slope * y / 100, y / 100) for y in range(-10, 11, 4)]
            line = e.edge_line((0, 0, 0), edge, reach=0.8)
            path = e.approach(open_floor(), (0, 0, 0), line)
            assert path, (slope, distance)
            end = path[-1][2]
            assert e.lined_up(end, line)
            limit = min(e.STANDOFF[0], e.edge_offsets((0, 0, 0), line)[0]) - 0.02
            assert all(e.edge_offsets(p, line)[0] >= limit for _, _, p in path)


def test_approach_is_empty_when_already_lined_up():
    edge = [(0.45, y / 100) for y in range(-10, 11, 4)]
    assert e.approach(open_floor(), (0, 0, 0), e.edge_line((0, 0, 0), edge)) == []


def test_turns_round_in_a_narrow_corridor():
    xs = [i / 100 for i in range(-150, 46, 2)]
    walls = [(x, side) for x in xs for side in (-0.43, 0.43)]
    walls += [(0.45, y / 100) for y in range(-43, 44, 2)]  # dead end ahead
    path = e.turn_path(walls, (0.0, 0.0, 0.0), math.pi)
    assert path and abs(e.heading_error(path[-1][2], math.pi)) <= e.TURNED
    assert {d for d, _, _ in path} == {1, -1}


def test_live_scan_clears_stale_walls_near_the_robot():
    data = [[0] * 100 for _ in range(100)]
    for row in range(40, 61):
        data[row][52] = 100  # a wall in the map that the lidar no longer sees
    for row in range(46, 55):
        data[row][57] = 100  # and one that it does see
    real = [(0.4, y / 100) for y in range(-20, 21, 2)]
    grid = e.Grid(data, 0.05, -2.5, -2.5, start=(0, 0, 0), walls=real)
    assert not grid.occupied[grid.cell(0.12, 0.0)]
    assert grid.occupied[grid.cell(0.4, 0.0)]


def test_driven_trail_opens_a_false_wall():
    data = [[0] * 100 for _ in range(100)]
    for row in range(100):
        data[row][70] = 100  # across the whole map at x = 1.0
    assert e.plan(e.Grid(data, 0.05, -2.5, -2.5), (0, 0, 0), [(1.8, 0.0, 20)]) is None
    trail = [(x / 10, 0.0) for x in range(0, 19, 3)]
    grid = e.Grid(data, 0.05, -2.5, -2.5, trail=trail)
    assert e.plan(grid, (0, 0, 0), [(1.8, 0.0, 20)]) is not None


def test_driven_trail_keeps_what_the_lidar_sees_now():
    data = [[0] * 100 for _ in range(100)]
    trail = [(x / 10, 0.0) for x in range(0, 19, 3)]
    walls = [(1.01, y / 20) for y in range(-50, 50)]
    grid = e.Grid(data, 0.05, -2.5, -2.5, start=(0, 0, 0), walls=walls, trail=trail)
    assert grid.occupied[grid.cell(1.01, 0.0)]


def test_repeated_vetoes_in_one_place():
    here = [((0.0, 0.0), step) for step in (1, 3, 5)]
    assert not e.blocked_again(here, (0.0, 0.0), 5)
    assert e.blocked_again(here + [((0.1, 0.0), 7)], (0.1, 0.0), 7)
    assert not e.blocked_again(here + [((1.0, 0.0), 7)], (1.0, 0.0), 7)
    assert not e.blocked_again(here + [((0.0, 0.0), 40)], (0.0, 0.0), 40)


def test_path_keeps_away_from_a_wall():
    data = [[0] * 100 for _ in range(100)]
    for col in range(100):
        data[44][col] = 100  # wall along y = -0.28
    grid = e.Grid(data, 0.05, -2.5, -2.5)
    steps, _ = e.plan(grid, (-1.0, -0.12, 0.0), [(1.0, -0.12, 20)])
    assert max(end[1] for _, _, end in steps) > -0.09


def test_precise_turn_gets_close_to_the_requested_angle():
    walls = [(x / 20, y) for x in range(-40, 41) for y in (-1.5, 1.5)]
    for degrees in (15, 30, -40):
        heading = math.radians(degrees)
        path = e.turn_path(walls, (0.0, 0.0, 0.0), heading, tolerance=math.radians(7), arc=e.ARC / 2)
        assert path and abs(e.heading_error(path[-1][2], heading)) <= math.radians(7)


@pytest.mark.parametrize("angle", [10, 15, 20, 25])
def test_plans_with_the_chosen_steering_angle(monkeypatch, angle):
    ratio = e.TURN_RADIUS / e.STEER_RADIUS
    monkeypatch.setattr(e, "TURN_RADIUS", e.TURN_RADIUS)   # put back afterwards
    monkeypatch.setattr(e, "STEER_RADIUS", e.STEER_RADIUS)
    e.set_max_steer(angle)
    e.set_max_steer(angle)  # again changes nothing
    assert math.isclose(math.degrees(math.atan(0.17 / e.STEER_RADIUS)), angle)
    assert math.isclose(e.TURN_RADIUS / e.STEER_RADIUS, ratio)
    walls = [(x / 20, y) for x in range(-40, 41) for y in (-1.0, 1.0)]
    for degrees in (30, 90, 180):
        path = e.turn_path(walls, (0.0, 0.0, 0.0), math.radians(degrees))
        assert path and len(path) <= 30    # explorer_node gives up after TURN_STEPS
    steps, goal = e.plan(open_floor(), (0, 0, 0), [(-1.2, 0.5, 20)])
    assert math.hypot(steps[-1][2][0] - goal[0], steps[-1][2][1] - goal[1]) <= 0.36
