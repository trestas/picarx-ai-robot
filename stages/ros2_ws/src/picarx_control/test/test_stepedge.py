import numpy as np
import pytest

pytest.importorskip("cv2")

from picarx_control import stepedge as s  # noqa: E402


def frame(edge_row):
    image = np.full((616, 820, 3), 40, np.uint8)
    image[:edge_row] = 170          # light floor beyond a dark one
    return image


def test_step_ahead_is_found():
    points = s.obstacle_points(s.find_edges(frame(500)), np.array([[3.0, 0.0]]))
    assert points and 0.25 < min(x for x, _ in points) < 0.45


def test_edge_explained_by_lidar_is_ignored():
    wall = np.array([[0.36, y] for y in np.linspace(-0.3, 0.3, 61)])
    assert s.obstacle_points(s.find_edges(frame(500)), wall) == []


def test_plain_floor_has_no_step():
    assert s.find_edges(np.full((616, 820, 3), 90, np.uint8)) == []


def test_map_points_are_thinned():
    assert len(s.to_map([(0.3, 0.0), (0.301, 0.001)], (1.0, 1.0, 0.0))) == 1
