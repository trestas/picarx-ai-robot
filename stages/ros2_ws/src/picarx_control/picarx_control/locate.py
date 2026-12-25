"""Find where the robot stands in a saved map from one lidar scan. No ROS imports."""
import math

import numpy as np
from scipy.ndimage import distance_transform_edt

GOOD = 0.70        # share of scan points that must lie on walls of the map
CLEAR_LEAD = 0.10  # how much better than any other place in the same map
SIMILAR = 0.05     # maps closer than this in score are equally good
ON_WALL = 0.10     # m


class SavedMap:
    """occupied, free: boolean arrays, row 0 at the lowest y."""

    def __init__(self, occupied, free, resolution, origin):
        self.resolution, self.origin = resolution, np.array(origin[:2], dtype=float)
        self.pad = int(8.5 / resolution)  # scan points may fall outside the map
        self.occupied = np.pad(occupied, self.pad)
        self.free = np.pad(free, self.pad)
        self.distance = (distance_transform_edt(~self.occupied) * resolution if occupied.any()
                         else np.full(self.occupied.shape, 99.0))

    @classmethod
    def from_picture(cls, pixels, width, height, resolution, origin):
        image = np.frombuffer(pixels, np.uint8).reshape(height, width)[::-1]
        return cls(image < 50, image > 230, resolution, origin)

    def cells(self, xy):
        cell = np.floor((xy - self.origin) / self.resolution).astype(int) + self.pad
        rows, cols = self.occupied.shape
        return np.clip(cell[..., 1], 0, rows - 1), np.clip(cell[..., 0], 0, cols - 1)

    def walls(self):
        rows, cols = np.nonzero(self.occupied)
        return (np.c_[cols, rows] - self.pad + 0.5) * self.resolution + self.origin


def place(points, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return points @ np.array([[c, s], [-s, c]]) + np.asarray(pose[:2])


def quality(grid, points, pose):
    """Share of points on walls, less the share of rays that would pass through walls."""
    hit = (grid.distance[grid.cells(place(points, pose))] <= ON_WALL).mean()
    r = np.hypot(points[:, 0], points[:, 1])
    far = r > 0.6
    if not far.any():
        return float(hit)
    blocked = np.zeros(far.sum(), dtype=bool)
    for part in np.linspace(0.1, 1.0, 12):
        short = points[far] * (part * (1 - 0.3 / r[far]))[:, None]
        blocked |= grid.occupied[grid.cells(place(short, pose))]
    return float(hit - blocked.mean())


def spread(points, count):
    """Points evenly spaced along the walls: near walls have far more of them."""
    _, first = np.unique(np.floor(points / 0.08).astype(int), axis=0, return_index=True)
    points = points[np.sort(first)]
    return points[np.linspace(0, len(points) - 1, min(count, len(points))).astype(int)]


def apart_by(a, b, distance, angle):
    turn = abs((a[2] - b[2] + math.pi) % (2 * math.pi) - math.pi)
    return math.hypot(a[0] - b[0], a[1] - b[1]) > distance or turn > angle


def apart(a, b):
    return apart_by(a, b, 0.4, math.radians(20))


def refine(grid, points, pose):
    for reach, step, turn_reach, turn_step in ((0.15, 0.05, 6, 1.5), (0.04, 0.02, 1.5, 0.5)):
        moves = np.arange(-reach, reach + 1e-6, step)
        best = (-1.0, pose)
        for turn in np.arange(-turn_reach, turn_reach + 1e-6, turn_step):
            yaw = pose[2] + math.radians(turn)
            turned = place(points, (pose[0], pose[1], yaw))
            shifts = np.stack(np.meshgrid(moves, moves), -1).reshape(-1, 2)
            d = grid.distance[grid.cells(turned[None] + shifts[:, None])]
            score = np.exp(-(d / 0.07) ** 2 / 2).mean(axis=1)
            i = int(score.argmax())
            if score[i] > best[0]:
                best = (score[i], (pose[0] + shifts[i, 0], pose[1] + shifts[i, 1], yaw))
        pose = best[1]
    return pose


def locate(grid, scan):
    """(pose, score, certain) of the best place, or None. certain: no other place is close."""
    points = spread(np.asarray(scan, dtype=float), 160)
    stride = max(1, round(0.10 / grid.resolution))
    here = np.zeros_like(grid.free)
    here[::stride, ::stride] = True
    rows, cols = np.nonzero(here & grid.free & (grid.distance > 0.09))
    if len(points) < 40 or not len(rows):
        return None
    coarse = points[::2]
    width = grid.free.shape[1]
    field = np.exp(-(grid.distance / 0.16) ** 2 / 2).astype(np.float32).ravel()
    base = rows * width + cols
    xy = (np.c_[cols, rows] - grid.pad + 0.5) * grid.resolution + grid.origin
    found = []
    for yaw in np.arange(0, 2 * math.pi, math.radians(4)):
        offset = np.rint(place(coarse, (0, 0, yaw)) / grid.resolution).astype(int)
        offset = np.clip(offset, -grid.pad, grid.pad - 1)
        score = np.zeros(len(base), np.float32)
        for step in offset[:, 1] * width + offset[:, 0]:
            score += field[base + step]
        for i in np.argsort(score)[-15:]:
            found.append((float(score[i]), (*xy[i], yaw)))
    found.sort(key=lambda f: -f[0])
    kept = []
    for _, pose in found:
        if all(apart(pose, other) for other in kept):
            kept.append(pose)
            if len(kept) == 25:
                break
    results = []
    for pose in kept:
        pose = refine(grid, points, pose)
        results.append((quality(grid, points, pose), pose))
    results.sort(key=lambda r: -r[0])
    score, pose = results[0]
    rival = max((s for s, p in results[1:] if apart(p, pose)), default=0.0)
    pose = (float(pose[0]), float(pose[1]), (float(pose[2]) + math.pi) % (2 * math.pi) - math.pi)
    return pose, score, score >= GOOD and score - rival >= CLEAR_LEAD


def same_place(a, pose_a, b, pose_b):
    """Do two maps show the same rooms, once laid over each other at the robot?"""
    turn = pose_b[2] - pose_a[2]
    walls = place(place(a.walls() - np.asarray(pose_a[:2]), (0, 0, turn)), (*pose_b[:2], 0))
    cells = b.cells(walls)
    known = (b.free | (b.distance <= 0.15))[cells]
    return known.sum() >= 40 and (b.distance[cells][known] <= 0.15).mean() >= 0.6


def choose(found):
    """Index of the map to use. found: [(grid, result of locate)], preferred ones first."""
    usable = [(i, grid, r) for i, (grid, r) in enumerate(found) if r is not None]
    if not usable:
        return None
    top = max(r[1] for _, _, r in usable)
    close = [u for u in usable if u[2][1] >= top - SIMILAR]
    certain = [u for u in close if u[2][2]]
    if not certain:
        return None
    first, grid, result = certain[0]
    for i, other, r in close:
        if i != first and not (r[2] and same_place(other, r[0], grid, result[0])):
            return None  # another place looks just as good
    return first
