import math

import numpy as np

from picarx_control import locate as lo

RES = 0.05


def room(boxes, width=6.0, height=4.0):
    w, h = round(width / RES), round(height / RES)
    walls = np.zeros((h, w), bool)
    walls[[0, -1], :] = walls[:, [0, -1]] = True
    for x0, y0, x1, y1 in boxes:
        walls[round(y0 / RES):round(y1 / RES), round(x0 / RES):round(x1 / RES)] = True
    return lo.SavedMap(walls, ~walls, RES, (-1.0, -2.0))


def scan(grid, pose):
    points = []
    for a in np.radians(np.arange(0, 360, 1)):
        for r in np.arange(0.12, 8, 0.02):
            p = np.array([[r * math.cos(a), r * math.sin(a)]])
            if grid.occupied[grid.cells(lo.place(p, pose))][0]:
                points.append(p[0])
                break
    return np.array(points) + np.random.default_rng(1).normal(0, 0.01, (len(points), 2))


HOME = [(2.0, 0, 2.1, 2.6), (4.0, 1.5, 4.6, 2.2), (0.3, 3.2, 1.2, 3.7)]


def test_finds_the_robot_in_the_map():
    grid = room(HOME)
    for pose in ((0.0, -1.0, 0.6), (3.0, 1.0, -2.5), (4.4, -1.2, 3.0)):
        found, score, certain = lo.locate(grid, scan(grid, pose))
        assert certain and score > 0.8
        assert math.dist(found[:2], pose[:2]) < 0.08
        assert abs((found[2] - pose[2] + math.pi) % (2 * math.pi) - math.pi) < math.radians(3)


def test_does_not_guess():
    grid = room([])                      # looks the same turned by 180 degrees
    assert not lo.locate(grid, scan(grid, (0.0, -1.0, 0.6)))[2]
    other = room([(1.0, 1.0, 1.8, 1.4), (3.0, 2.4, 3.2, 4.0)], 4.4, 5.6)
    assert not lo.locate(room(HOME), scan(other, (0.5, 1.5, 0.3)))[2]


def test_choosing_between_maps():
    home, points = room(HOME), scan(room(HOME), (0.0, -1.0, 0.6))
    r = lo.locate(home, points)
    empty = room([])
    assert lo.choose([(empty, lo.locate(empty, points)), (home, r)]) == 1
    assert lo.choose([(home, r), (home, r)]) == 0      # two maps of one home: the preferred one
    twin = room([(2.0, 0, 2.1, 2.6), (0.3, 3.2, 1.2, 3.7)])
    assert lo.choose([(empty, None)]) is None
    far = (r[0][0] + 1.0, r[0][1], r[0][2])
    assert lo.choose([(home, r), (twin, (far, r[1], True))]) is None
