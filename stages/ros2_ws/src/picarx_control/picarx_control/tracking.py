"""Keeping to the planned path and learning from every drive. No ROS imports."""
import json
import math
import os
from pathlib import Path

from picarx_control.explore import move

LOOK = 0.25        # m ahead on the path to steer for
FINE = 0.01        # m between the points of a path being followed
BEYOND = 0.4       # m the path is continued past its end: the robot rolls on
CELL = 0.05        # m, floor cell
MAX_CELLS = 6000   # the oldest are forgotten first


class Track:
    """A path of (direction, curvature, length) pieces, all in one direction, from `start`."""

    def __init__(self, start, pieces):
        self.direction = pieces[0][0]
        self.length = sum(length for _, _, length in pieces)
        self.points, pose = [tuple(start)], start
        for d, curvature, length in list(pieces) + [(self.direction, 0.0, BEYOND)]:
            n = max(1, int(round(length / FINE)))
            for i in range(1, n + 1):
                self.points.append(move(pose, d, curvature, length * i / n))
            pose = self.points[-1]
        self.at = 0

    def update(self, pose):
        """Progress along the path, m, for the robot at pose."""
        ahead = range(self.at, min(len(self.points), self.at + 25))
        self.at = min(ahead, key=lambda i: math.dist(self.points[i][:2], pose[:2]))
        return self.at * FINE

    def curvature(self, pose):
        """Curvature that leads back to the path (+ = left)."""
        x, y, _ = self.points[min(len(self.points) - 1, self.at + int(LOOK / FINE))]
        dx, dy = x - pose[0], y - pose[1]
        side = -dx * math.sin(pose[2]) + dy * math.cos(pose[2])
        return 2 * side / max(dx * dx + dy * dy, (LOOK / 2) ** 2)


class DriveModel:
    """How this robot really drives: its pull to a side and how far it rolls on."""

    LIMITS = {"pull": (-0.8, 0.8), "roll": (0.0, 0.10)}

    def __init__(self, path=None):
        self.path = path and Path(path)
        # for forward and reverse: 1/m added to the wanted curvature; m after the stop
        self.values = {"pull": {"1": 0.0, "-1": 0.0}, "roll": {"1": 0.04, "-1": 0.04}}
        try:
            saved = json.loads(self.path.read_text())
            for name, both in self.values.items():
                for way in both:
                    both[way] = self._limited(name, float(saved[name][way]))
        except (AttributeError, OSError, ValueError, KeyError, TypeError):
            pass

    def _limited(self, name, value):
        low, high = self.LIMITS[name]
        if not math.isfinite(value):
            raise ValueError(name)
        return max(low, min(high, value))

    def get(self, name, direction):
        return self.values[name][str(direction)]

    def learn(self, name, direction, measured, share=0.2):
        """Move a fifth of the way to the new measurement: one odd step must not spoil it."""
        way = str(direction)
        old = self.values[name][way]
        self.values[name][way] = old + share * (self._limited(name, measured) - old)

    def save(self):
        write(self.path, self.values)


class KnownFloor:
    """Where the robot has driven without trouble: no need to stop and look there again."""

    def __init__(self, path=None):
        self.path = path and Path(path)
        self.cells = {}
        try:
            self.cells = {(int(a), int(b)): True for a, b in json.loads(self.path.read_text())["floor"]}
        except (AttributeError, OSError, ValueError, KeyError, TypeError):
            pass

    @staticmethod
    def cell(x, y):
        return math.floor(x / CELL), math.floor(y / CELL)

    def add(self, points):
        for x, y in points:
            cell = self.cell(x, y)
            self.cells.pop(cell, None)  # again the newest
            self.cells[cell] = True
        while len(self.cells) > MAX_CELLS:
            del self.cells[next(iter(self.cells))]

    def forget(self, x, y, radius=0.3):
        """Something went wrong there: look again next time."""
        a, b = self.cell(x, y)
        self.cells = {c: True for c in self.cells if math.hypot(c[0] - a, c[1] - b) * CELL > radius}

    def __contains__(self, point):
        """Driven within about 10 cm of that point."""
        a, b = self.cell(point[0], point[1])
        return any((a + i, b + j) in self.cells
                   for i in range(-2, 3) for j in range(-2, 3) if i * i + j * j <= 5)

    def save(self):
        write(self.path, {"floor": list(self.cells)})


def write(path, values):
    """Replace the file in one go: the program may be stopped at any moment."""
    if path is None:
        return
    temp = path.with_name(path.name + ".tmp")
    temp.write_text(json.dumps(values))
    os.replace(temp, path)
