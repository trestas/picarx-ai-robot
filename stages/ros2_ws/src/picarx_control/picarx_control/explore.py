"""Exploration decisions: frontiers, arc planning, stuck detection. No ROS imports."""
import heapq
import math

import numpy as np

from picarx_control.motion import steer_radius

TURN_RADIUS = 0.34          # measured on the robot, left and right
# commanded to get it; the car turns tighter than the bicycle model says. A larger
# steering angle makes the front wheels stick
STEER_RADIUS = 0.45
ARC = 0.12                  # length of one planner motion, m
BODY_RADIUS = 0.11


def set_max_steer(angle):
    """Plan with the turning radius that this largest front wheel angle (deg) gives."""
    global TURN_RADIUS, STEER_RADIUS
    TURN_RADIUS *= steer_radius(angle) / STEER_RADIUS
    STEER_RADIUS = steer_radius(angle)


NEAR_WALL = 0.20            # keep to the middle: driving closer than this costs more
NEAR_COST = 1.6             # base_node vetoes paths that drift into a wall
# circles along the robot axis that must stay clear (x offsets, m)
BODY = (0.0, 0.10)
# base_node vetoes obstacles closer than 0.28 m ahead / 0.25 m behind: plan outside that
AHEAD, BEHIND = (0.22, 0.26, 0.30), (-0.19, -0.23, -0.27)
STRIP = (-0.08, 0.0, 0.08)  # across the lane base_node watches (half width 0.11)
HEADINGS = 24
REVERSE_COST = 3.0         # nothing watches the floor behind
SWITCH_COST = 0.15
TURN_BACK_COST = 0.6       # first motion opposes the step just driven: avoid dithering


class Grid:
    """Occupancy grid. data[row, col]: -1 unknown, 0..100 occupancy."""

    def __init__(self, data, resolution, origin_x, origin_y, memory=(), start=None, walls=None, trail=()):
        self.res, self.ox, self.oy = resolution, origin_x, origin_y
        self.data = np.array(data, dtype=np.int16)
        occupied = self.data > 50
        if start is not None and walls is not None:
            self._trust_scan(occupied, start, walls)
        driven = np.zeros_like(occupied)  # the robot has been there: it is free
        for (x0, y0), (x1, y1) in zip(trail, trail[1:]):
            n = int(math.hypot(x1 - x0, y1 - y0) / self.res) + 1
            if n * self.res < 0.8:  # a longer gap is not a driven stretch
                for i in range(n + 1):
                    self._disc(driven, x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n, 0.17, True)
        occupied[driven] = False
        if walls is not None:  # but not what the lidar sees there right now
            for x, y in walls:
                row, col = self.cell(x, y)
                if self.inside(row, col) and driven[row, col]:
                    occupied[row, col] = True
        for x, y in memory:  # obstacles the lidar cannot see
            self._disc(occupied, x, y, 0.08, True)
        self.occupied = occupied
        blocked = self._inflate(occupied, BODY_RADIUS)
        unknown = (self.data < 0) & ~driven
        if start is not None:  # the floor under the robot is often not mapped yet
            self._disc(unknown, start[0], start[1], 0.25, False)
        self.blocked = blocked | unknown
        self.near = self._inflate(occupied, NEAR_WALL)

    def _trust_scan(self, occupied, start, walls, reach=2.5):
        """What the lidar now sees through is free, whatever the map still holds."""
        points = np.asarray(walls, dtype=float)
        if not len(points):
            return
        delta = points - np.array(start[:2])
        length = np.hypot(delta[:, 0], delta[:, 1])
        ok = length > 0
        delta, length, points = delta[ok], length[ok], points[ok]
        along = np.arange(0.0, reach, self.res / 2)
        rays = (np.array(start[:2])[None, None, :]
                + delta[:, None, :] / length[:, None, None] * along[None, :, None])
        rays = rays[along[None, :] < length[:, None] - 0.07]  # stop short of the hit
        cols = np.floor((rays[:, 0] - self.ox) / self.res).astype(int)
        rows = np.floor((rays[:, 1] - self.oy) / self.res).astype(int)
        keep = (rows >= 0) & (rows < occupied.shape[0]) & (cols >= 0) & (cols < occupied.shape[1])
        seen = np.zeros_like(occupied)
        seen[rows[keep], cols[keep]] = True
        for x, y in points:
            if math.hypot(x - start[0], y - start[1]) < reach + 0.1:
                self._disc(seen, x, y, self.res, False)
        occupied[seen] = False

    def cell(self, x, y):
        return int(math.floor((y - self.oy) / self.res)), int(math.floor((x - self.ox) / self.res))

    def world(self, row, col):
        return self.ox + (col + 0.5) * self.res, self.oy + (row + 0.5) * self.res

    def inside(self, row, col):
        return 0 <= row < self.data.shape[0] and 0 <= col < self.data.shape[1]

    def _disc(self, mask, x, y, radius, value):
        r0, c0 = self.cell(x, y)
        n = int(math.ceil(radius / self.res))
        for dr in range(-n, n + 1):
            for dc in range(-n, n + 1):
                if dr * dr + dc * dc <= n * n and self.inside(r0 + dr, c0 + dc):
                    mask[r0 + dr, c0 + dc] = value

    def _inflate(self, mask, radius):
        n = int(round(radius / self.res))
        rows, cols = mask.shape
        padded = np.pad(mask, n)
        out = np.zeros_like(mask)
        for dr in range(-n, n + 1):
            for dc in range(-n, n + 1):
                if dr * dr + dc * dc <= n * n:
                    out |= padded[n + dr:n + dr + rows, n + dc:n + dc + cols]
        return out

    def free_pose(self, x, y, yaw, direction):
        c, s = math.cos(yaw), math.sin(yaw)
        for offset in BODY:
            row, col = self.cell(x + offset * c, y + offset * s)
            if not self.inside(row, col) or self.blocked[row, col]:
                return False
        for reach in AHEAD if direction > 0 else BEHIND:
            for side in STRIP:
                row, col = self.cell(x + reach * c - side * s, y + reach * s + side * c)
                if self.inside(row, col) and self.occupied[row, col]:
                    return False
        return True


def frontiers(grid, min_cells=8):
    """Clusters of free cells that touch unknown space: [(x, y, size)], largest first."""
    free = (grid.data >= 0) & (grid.data <= 50)
    unknown = np.pad(grid.data < 0, 1)
    near = unknown[:-2, 1:-1] | unknown[2:, 1:-1] | unknown[1:-1, :-2] | unknown[1:-1, 2:]
    cells = set(zip(*np.nonzero(free & near)))
    clusters = []
    while cells:
        stack = [cells.pop()]
        group = []
        while stack:
            r, c = stack.pop()
            group.append((r, c))
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    if (r + dr, c + dc) in cells:
                        cells.remove((r + dr, c + dc))
                        stack.append((r + dr, c + dc))
        if len(group) >= min_cells:
            pts = np.array(group)
            mean = pts.mean(axis=0)
            # a real member cell, so a curved frontier does not yield a point in a wall
            r, c = pts[((pts - mean) ** 2).sum(axis=1).argmin()]
            clusters.append((*grid.world(r, c), len(group)))
    return sorted(clusters, key=lambda k: -k[2])


def move(pose, direction, curvature, length):
    """Pose after driving `length` m along an arc (direction -1 is reverse)."""
    x, y, yaw = pose
    s = direction * length
    if curvature == 0:
        return x + s * math.cos(yaw), y + s * math.sin(yaw), yaw
    end = yaw + s * curvature
    return (x + (math.sin(end) - math.sin(yaw)) / curvature,
            y - (math.cos(end) - math.cos(yaw)) / curvature,
            math.atan2(math.sin(end), math.cos(end)))


def distance_field(grid, goals, reach):
    """Driving distance from every free cell to the nearest goal, around walls (m).

    Guides the search: a straight-line estimate leads it into dead ends behind
    walls until it runs out of expansions.
    """
    blocked = grid.blocked.tolist()
    near = grid.near.tolist()
    rows, cols = grid.blocked.shape
    field = [[math.inf] * cols for _ in range(rows)]
    n = int(reach / grid.res)
    queue = []
    for gx, gy, _ in goals:
        r0, c0 = grid.cell(gx, gy)
        for r in range(max(0, r0 - n), min(rows, r0 + n + 1)):
            for c in range(max(0, c0 - n), min(cols, c0 + n + 1)):
                if not blocked[r][c] and (r - r0) ** 2 + (c - c0) ** 2 <= n * n:
                    field[r][c] = 0.0
                    queue.append((0.0, r, c))
    heapq.heapify(queue)
    moves = [(dr, dc, grid.res * math.hypot(dr, dc))
             for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc]
    while queue:
        d, r, c = heapq.heappop(queue)
        if d > field[r][c]:
            continue
        for dr, dc, step in moves:
            a, b = r + dr, c + dc
            if not (0 <= a < rows and 0 <= b < cols) or blocked[a][b]:
                continue
            total = d + step * (NEAR_COST if near[a][b] else 1.0)
            if total < field[a][b]:
                field[a][b] = total
                heapq.heappush(queue, (total, a, b))
    return field


def plan(grid, start, goals, reach=0.35, max_expansions=60000, last=0, banned=()):
    """Arc path to the best frontier. goals: [(x, y, size)].

    last: direction of the step just driven (1, -1, or 0 for none).
    banned: directions base_node would veto right now, not allowed as first motion.
    Returns (steps, goal) where steps = [(direction, curvature, end_pose)], or None.
    """
    if not goals:
        return None
    targets = np.array([(g[0], g[1]) for g in goals])
    bonus = [min(g[2], 40) * 0.02 for g in goals]  # prefer large frontiers
    best_bonus = max(bonus)

    field = distance_field(grid, goals, reach)

    def remaining(x, y):
        row, col = grid.cell(x, y)
        return field[row][col] if grid.inside(row, col) else math.inf

    def key(pose, direction):
        row, col = grid.cell(pose[0], pose[1])
        return row, col, int(round(pose[2] / (2 * math.pi / HEADINGS))) % HEADINGS, direction

    motions = [(d, k) for d in (1, -1) for k in (0.0, 1 / TURN_RADIUS, -1 / TURN_RADIUS)]
    queue = [(remaining(*start[:2]), 0, 0.0, start, 0, ())]
    seen, best, counter = set(), None, 0
    while queue and counter < max_expansions * len(motions):
        estimate, _, cost, pose, direction, path = heapq.heappop(queue)
        if best is not None and estimate - best_bonus >= best[0]:
            break
        k = key(pose, direction)
        if k in seen:
            continue
        seen.add(k)
        if len(seen) > max_expansions:
            break
        if path:  # a goal already in reach without moving teaches us nothing
            distance = np.hypot(targets[:, 0] - pose[0], targets[:, 1] - pose[1])
            for i in np.nonzero(distance <= reach)[0]:
                score = cost - bonus[i]
                if best is None or score < best[0]:
                    best = (score, path, goals[i])
        for d, curvature in motions:
            if not path and d in banned:
                continue
            middle = move(pose, d, curvature, ARC / 2)
            end = move(pose, d, curvature, ARC)
            if not (grid.free_pose(*middle, d) and grid.free_pose(*end, d)):
                continue
            if remaining(*end[:2]) == math.inf:  # no goal can be reached from there
                continue
            step = ARC * (REVERSE_COST if d < 0 else 1.0) * (1.05 if curvature else 1.0)
            row, col = grid.cell(end[0], end[1])
            if grid.near[row, col]:
                step *= NEAR_COST
            if direction and d != direction:
                step += SWITCH_COST
            if not path and last and d != last:
                step += TURN_BACK_COST
            counter += 1
            heapq.heappush(queue, (cost + step + remaining(*end[:2]), counter, cost + step,
                                   end, d, path + ((d, curvature, end),)))
    return None if best is None else (list(best[1]), best[2])


def follow(grid, pose, route, goals, reach=0.55):
    """Keep to the earlier path while it still works from where the robot really is.

    route: (remaining steps, goal) as returned by plan. Returns the same, with the
    path re-simulated from `pose`, or None when a new plan is needed. Replanning
    after every step instead makes the robot dither back and forth.
    """
    if route is None or not route[0]:
        return None
    steps, old = route
    goal = next((g for g in goals if math.hypot(g[0] - old[0], g[1] - old[1]) <= 0.3), None)
    if goal is None:  # that frontier has been mapped
        return None
    replay = []
    for direction, curvature, _ in steps:
        middle = move(pose, direction, curvature, ARC / 2)
        pose = move(pose, direction, curvature, ARC)
        if not (grid.free_pose(*middle, direction) and grid.free_pose(*pose, direction)):
            return None
        replay.append((direction, curvature, pose))
    if math.hypot(goal[0] - pose[0], goal[1] - pose[1]) > reach:
        return None  # drifted too far from the plan
    return replay, goal


STEP, LONG_STEP = 0.24, 0.48
STEP_RANGE = 0.12, 0.60      # what a person may choose; the camera sees the floor to 0.75 m


def step_limit(steps, clear_ahead, longest=LONG_STEP):
    """Longest step allowed now: longer than STEP only straight forward with open space.

    clear_ahead is the live lidar distance. Keep 0.28 m for base_node plus a margin.
    Reverse stays short because nothing watches the floor behind.
    """
    direction, curvature, _ = steps[0]
    if direction < 0 or curvature != 0:
        return min(STEP, longest)
    room = clear_ahead - 0.28 - 0.15
    return min(longest, max(STEP, ARC * math.floor(room / ARC + 1e-9)))


def next_step(steps, max_length=STEP):
    """First motion to execute: (direction, curvature, length)."""
    direction, curvature, _ = steps[0]
    length = 0.0
    for d, k, _ in steps:
        if d != direction or k != curvature or length + ARC > max_length + 1e-9:
            break
        length += ARC
    return direction, curvature, length


MAX_CLIMB_ANGLE = math.radians(12)  # a step is crossed best head on: line up first
ALONG_ANGLE = math.radians(70)  # an edge this turned runs beside the robot, not across


def edge_ahead(pose, edges, reach=0.40, half_width=0.11):
    """Low edge in the robot's lane: (distance, approach angle) or None.

    The angle is how far the robot must turn to face the edge head on (rad,
    positive = left, 0 means it already does).
    """
    c, s = math.cos(pose[2]), math.sin(pose[2])
    local = [((x - pose[0]) * c + (y - pose[1]) * s, -(x - pose[0]) * s + (y - pose[1]) * c)
             for x, y in edges]
    near = [p for p in local if 0.05 < p[0] < reach and abs(p[1]) < half_width]
    if len(near) < 2:
        return None
    pts = np.array(near)
    axis = np.linalg.svd(pts - pts.mean(axis=0))[2][0]  # direction along the edge
    nx, ny = -float(axis[1]), float(axis[0])  # edge normal, pointing ahead
    if nx < 0:
        nx, ny = -nx, -ny
    angle = math.atan2(ny, nx)
    if abs(angle) > ALONG_ANGLE:
        return None
    return float(pts[:, 0].min()), angle


STANDOFF = (0.35, 0.55)     # robot centre to the edge where the run-up may start, m
LINE_UP_OFFSET = 0.06       # sideways error allowed there, m
LINE_UP_ANGLE = math.radians(10)


def edge_line(pose, edges, reach=0.60, half_width=0.25):
    """The low edge ahead as (centre, heading) on the map, or None.

    heading is the direction that crosses the edge square on. Call it when
    edge_ahead has seen the edge; this also uses points beside the lane.
    """
    c, s = math.cos(pose[2]), math.sin(pose[2])
    near = [(x, y) for x, y in edges
            if 0.05 < (x - pose[0]) * c + (y - pose[1]) * s < reach
            and abs(-(x - pose[0]) * s + (y - pose[1]) * c) < half_width]
    if len(near) < 2:
        return None
    pts = np.array(near)
    centre = pts.mean(axis=0)
    axis = np.linalg.svd(pts - centre)[2][0]
    nx, ny = -float(axis[1]), float(axis[0])
    if nx * c + ny * s < 0:
        nx, ny = -nx, -ny
    return (float(centre[0]), float(centre[1])), math.atan2(ny, nx)


def edge_offsets(pose, line):
    """(distance still to the edge, sideways offset, heading error) from a pose."""
    (cx, cy), heading = line
    c, s = math.cos(heading), math.sin(heading)
    dx, dy = pose[0] - cx, pose[1] - cy
    error = math.atan2(math.sin(heading - pose[2]), math.cos(heading - pose[2]))
    return -(dx * c + dy * s), -dx * s + dy * c, error


def lined_up(pose, line):
    along, side, error = edge_offsets(pose, line)
    return (STANDOFF[0] <= along <= STANDOFF[1] and abs(side) <= LINE_UP_OFFSET
            and abs(error) <= LINE_UP_ANGLE)


def approach(grid, start, line, banned=(), max_expansions=20000):
    """Arcs, forward and reverse, to a spot square in front of an edge.

    Returns [(direction, curvature, end_pose)] ([] if already there) or None.
    The path never comes closer to the edge than it has to, so it is not
    crossed at an angle on the way.
    """
    if lined_up(start, line):
        return []
    limit = min(STANDOFF[0], edge_offsets(start, line)[0]) - 0.01
    aim = sum(STANDOFF) / 2
    cx, cy = line[0]
    tx, ty = cx - aim * math.cos(line[1]), cy - aim * math.sin(line[1])

    def estimate(pose):
        error = edge_offsets(pose, line)[2]
        return max(math.hypot(tx - pose[0], ty - pose[1]) - 0.1, abs(error) * TURN_RADIUS)

    motions = [(d, k) for d in (1, -1) for k in (0.0, 1 / TURN_RADIUS, -1 / TURN_RADIUS)]
    queue = [(estimate(start), 0, 0.0, start, 0, ())]
    seen, counter = set(), 0
    while queue and len(seen) < max_expansions:
        _, _, cost, pose, direction, path = heapq.heappop(queue)
        if path and lined_up(pose, line):
            return list(path)
        key = (round(pose[0] / 0.04), round(pose[1] / 0.04),
               round(pose[2] / math.radians(8)), direction)
        if key in seen:
            continue
        seen.add(key)
        for d, curvature in motions:
            if not path and d in banned:
                continue
            middle = move(pose, d, curvature, ARC / 2)
            end = move(pose, d, curvature, ARC)
            if not (grid.free_pose(*middle, d) and grid.free_pose(*end, d)):
                continue
            along, side, _ = edge_offsets(end, line)
            if along < limit and abs(side) < 0.4:
                continue
            step = ARC * (1.5 if d < 0 else 1.0) * (1.05 if curvature else 1.0)
            if direction and d != direction:
                step += SWITCH_COST
            counter += 1
            heapq.heappush(queue, (cost + step + estimate(end), counter, cost + step,
                                   end, d, path + ((d, curvature, end),)))
    return None


TURNED = math.radians(25)   # close enough: ordinary planning steers the rest


def heading_error(pose, heading):
    return math.atan2(math.sin(heading - pose[2]), math.cos(heading - pose[2]))


def turn_path(walls, start, heading, banned=(), max_expansions=60000, tolerance=TURNED, arc=ARC):
    """Several short arcs, forward and reverse, that turn the robot to `heading`.

    walls: live lidar points on the map (N x 2). There is no room to spare in a
    corridor, so this uses them with margins just outside base_node's vetoes
    instead of the coarser map.
    Returns [(direction, curvature, end_pose)] ([] if already facing it) or None.
    """
    if abs(heading_error(start, heading)) <= tolerance:
        return []
    walls = np.asarray(walls, dtype=float)

    def free(pose, direction):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = walls[:, 0] - pose[0], walls[:, 1] - pose[1]
        x, y = dx * c + dy * s, -dx * s + dy * c
        for offset in BODY:
            if (np.hypot(x - offset, y) < 0.10).any():
                return False
        ahead = x * direction
        lane = (ahead > 0.05) & (np.abs(y) <= 0.11)
        return not (ahead[lane] < (0.29 if direction > 0 else 0.26)).any()

    motions = [(d, k) for d in (1, -1) for k in (1 / TURN_RADIUS, -1 / TURN_RADIUS, 0.0)]
    queue = [(abs(heading_error(start, heading)) * TURN_RADIUS, 0, 0.0, start, 0, ())]
    seen, counter = set(), 0
    while queue and len(seen) < max_expansions:
        _, _, cost, pose, direction, path = heapq.heappop(queue)
        if path and abs(heading_error(pose, heading)) <= tolerance:
            return list(path)
        key = (round(pose[0] / 0.02), round(pose[1] / 0.02),
               round(pose[2] / math.radians(5)), direction)
        if key in seen:
            continue
        seen.add(key)
        for d, curvature in motions:
            if not path and d in banned:
                continue
            middle = move(pose, d, curvature, arc / 2)
            end = move(pose, d, curvature, arc)
            if not (free(middle, d) and free(end, d)):
                continue
            step = arc + (SWITCH_COST if direction and d != direction else 0.0)
            counter += 1
            estimate = abs(heading_error(end, heading)) * TURN_RADIUS
            heapq.heappush(queue, (cost + step + estimate, counter, cost + step,
                                   end, d, path + ((d, curvature, end),)))
    return None


def climbed(expected, measured, blocked_by_base):
    """A climb worked if the robot did not stall short of the planned distance."""
    return not blocked_by_base and measured >= 0.82 * expected  # it coasts less off a step


def struggling(expected, measured, blocked_by_base):
    """Moved, but well short: carpet or a small bump. More power is worth a try."""
    return not blocked_by_base and expected > 0.05 and measured < 0.6 * expected


def blocked_again(vetoes, where, step, limit=4, radius=0.35, window=15):
    """base_node keeps stopping the robot here: planning again will not help."""
    near = [at for point, at in vetoes
            if step - at < window and math.dist(point, where) < radius]
    return len(near) >= limit


def is_stuck(expected, measured, blocked_by_base):
    """The robot was told to move and did not. A base_node veto is not 'stuck'."""
    return not blocked_by_base and expected > 0.05 and measured < 0.02


def blocking_point(points, pose, direction, half_width=0.11):
    """Map position of the scan point base_node stopped for, or None.

    points: live scan in the robot frame.
    """
    x = points[:, 0] * direction
    mask = (x > 0.05) & (x < 0.40) & (np.abs(points[:, 1]) < half_width)
    if not mask.any():
        return None
    px, py = points[mask][np.argmin(x[mask])]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return float(pose[0] + px * c - py * s), float(pose[1] + px * s + py * c)


def obstacle_from_stuck(pose, direction):
    """Where to remember the invisible obstacle: just past the front or back."""
    reach = 0.22 if direction > 0 else -0.20
    return pose[0] + reach * math.cos(pose[2]), pose[1] + reach * math.sin(pose[2])
