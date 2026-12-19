#!/usr/bin/env python3

import math
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import NavigateToPose
from sensor_msgs.msg import LaserScan


class ExplorationNode(Node):
    def __init__(self):
        super().__init__('exploration_node')

        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.map_msg = None
        self.first_map_time = None
        self.startup_delay = 15.0
        self.scan_msg = None
        self.robot_pose = None
        self.robot_yaw = 0.0

        self.busy = False
        self.current_goal = None
        self.current_goal_type = None
        self.current_goal_heading = None

        self.last_goal_time = 0.0
        self.min_goal_interval = 4.0

        self.blacklist = []
        self.blacklist_radius = 0.80
        self.blacklist_ttl = 150.0

        self.visited_goals = []
        self.visited_radius = 0.50
        self.visited_ttl = 180.0

        self.explore_heading = None
        self.heading_lock_until = 0.0
        self.heading_lock_time = 70.0
        self.heading_sector_deg = 55.0

        self.pose_history = deque(maxlen=20)
        self.min_motion_for_heading = 0.35
        self.successful_goals = deque(maxlen=10)

        self.last_area_pose = None
        self.area_change_distance = 1.50

        self.no_goal_count = 0
        self.last_rotate_time = 0.0
        self.rotate_cooldown = 10.0

        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            map_qos
        )

        self.pose_sub = self.create_subscription(
            Odometry,
            '/odometry/filtered',
            self.pose_callback,
            10
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.timer = self.create_timer(4.0, self.loop)

        self.tty('corridor exploration_node started')

    def tty(self, text):
        msg = f'[EXPLORATION COMMAND] {text}'
        print(msg, flush=True)
        self.get_logger().info(msg)

    def map_callback(self, msg):
        self.map_msg = msg
        if self.first_map_time is None:
            self.first_map_time = __import__('time').time()

    def scan_callback(self, msg):
        self.scan_msg = msg

    def pose_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation

        self.robot_pose = (x, y)
        self.robot_yaw = self.yaw_from_quaternion(q.x, q.y, q.z, q.w)

        now = time.time()

        if not self.pose_history:
            self.pose_history.append((x, y, now))
            return

        px, py, _ = self.pose_history[-1]

        if math.hypot(x - px, y - py) > 0.08:
            self.pose_history.append((x, y, now))

    def yaw_from_quaternion(self, x, y, z, w):
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    def quaternion_from_yaw(self, yaw):
        return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)

    def angle_wrap(self, a):
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

    def angle_diff(self, a, b):
        return abs(self.angle_wrap(a - b))

    def signed_angle_diff_deg(self, target, current):
        return math.degrees(self.angle_wrap(target - current))

    def describe_motion_to_goal(self, wx, wy, yaw, goal_type):
        if self.robot_pose is None:
            return 'roboto pozicija dar nežinoma'

        rx, ry = self.robot_pose
        distance_m = math.hypot(wx - rx, wy - ry)
        distance_cm = distance_m * 100.0

        target_heading = math.atan2(wy - ry, wx - rx)
        turn_deg = self.signed_angle_diff_deg(target_heading, self.robot_yaw)
        final_yaw_deg = self.signed_angle_diff_deg(yaw, self.robot_yaw)

        if goal_type == 'rotate_to_open_space':
            if final_yaw_deg > 0:
                return f'suku į kairę {abs(final_yaw_deg):.0f} laipsnių į atviresnę LiDAR kryptį'
            if final_yaw_deg < 0:
                return f'suku į dešinę {abs(final_yaw_deg):.0f} laipsnių į atviresnę LiDAR kryptį'
            return 'laikau kryptį tiesiai į atvirą LiDAR sektorių'

        if abs(turn_deg) < 8.0:
            return f'važiuoju į priekį {distance_cm:.0f} cm'

        if turn_deg > 0:
            return f'suku į kairę {abs(turn_deg):.0f} laipsnių ir važiuoju į priekį {distance_cm:.0f} cm'

        return f'suku į dešinę {abs(turn_deg):.0f} laipsnių ir važiuoju į priekį {distance_cm:.0f} cm'

    def world_from_grid(self, gx, gy):
        res = self.map_msg.info.resolution
        ox = self.map_msg.info.origin.position.x
        oy = self.map_msg.info.origin.position.y

        wx = ox + (gx + 0.5) * res
        wy = oy + (gy + 0.5) * res

        return wx, wy

    def grid_from_world(self, wx, wy):
        res = self.map_msg.info.resolution
        ox = self.map_msg.info.origin.position.x
        oy = self.map_msg.info.origin.position.y

        gx = int((wx - ox) / res)
        gy = int((wy - oy) / res)

        return gx, gy

    def is_blacklisted(self, wx, wy):
        now = time.time()

        self.blacklist = [
            (bx, by, ts)
            for bx, by, ts in self.blacklist
            if now - ts < self.blacklist_ttl
        ]

        for bx, by, _ in self.blacklist:
            if math.hypot(wx - bx, wy - by) < self.blacklist_radius:
                return True

        return False

    def is_recently_visited(self, wx, wy):
        now = time.time()

        self.visited_goals = [
            (vx, vy, ts)
            for vx, vy, ts in self.visited_goals
            if now - ts < self.visited_ttl
        ]

        for vx, vy, _ in self.visited_goals:
            if math.hypot(wx - vx, wy - vy) < self.visited_radius:
                return True

        return False

    def get_motion_heading(self):
        if self.robot_pose is None or len(self.pose_history) < 2:
            return None

        rx, ry = self.robot_pose

        for px, py, _ in self.pose_history:
            d = math.hypot(rx - px, ry - py)

            if d >= self.min_motion_for_heading:
                return math.atan2(ry - py, rx - px)

        return None

    def update_area_state(self):
        if self.robot_pose is None:
            return

        rx, ry = self.robot_pose

        if self.last_area_pose is None:
            self.last_area_pose = (rx, ry)
            return

        dist = math.hypot(rx - self.last_area_pose[0], ry - self.last_area_pose[1])

        if dist >= self.area_change_distance:
            self.last_area_pose = (rx, ry)
            self.heading_lock_until = min(self.heading_lock_until, time.time() + 12.0)
            self.tty('pasiekta nauja zona: kryptį dar laikau, bet netrukus leisiu ją atnaujinti')

    def find_frontier_cells(self):
        if self.map_msg is None:
            return []

        width = self.map_msg.info.width
        height = self.map_msg.info.height
        data = np.array(self.map_msg.data, dtype=np.int16).reshape((height, width))

        frontiers = []

        for y in range(1, height - 1):
            for x in range(1, width - 1):
                if data[y, x] != 0:
                    continue

                neighbors = data[y - 1:y + 2, x - 1:x + 2]

                if np.any(neighbors == -1):
                    frontiers.append((x, y))

        return frontiers

    def cluster_frontiers(self, frontier_cells):
        if not frontier_cells:
            return []

        frontier_set = set(frontier_cells)
        visited = set()
        clusters = []

        directions = [
            (-1, -1), (0, -1), (1, -1),
            (-1,  0),          (1,  0),
            (-1,  1), (0,  1), (1,  1),
        ]

        for cell in frontier_cells:
            if cell in visited:
                continue

            cluster = []
            queue = deque([cell])
            visited.add(cell)

            while queue:
                cx, cy = queue.popleft()
                cluster.append((cx, cy))

                for dx, dy in directions:
                    nx = cx + dx
                    ny = cy + dy
                    ncell = (nx, ny)

                    if ncell in frontier_set and ncell not in visited:
                        visited.add(ncell)
                        queue.append(ncell)

            clusters.append(cluster)

        return clusters

    def line_is_reasonably_free(self, x0, y0, x1, y1, data, width, height):
        gx0, gy0 = self.grid_from_world(x0, y0)
        gx1, gy1 = self.grid_from_world(x1, y1)

        steps = max(abs(gx1 - gx0), abs(gy1 - gy0), 1)

        # Skip first 3 steps — robot may be adjacent to a wall
        for i in range(5, steps + 1):
            t = i / steps

            gx = int(gx0 + (gx1 - gx0) * t)
            gy = int(gy0 + (gy1 - gy0) * t)

            if gx < 2 or gx >= width - 2 or gy < 2 or gy >= height - 2:
                return False

            local = data[gy - 1:gy + 2, gx - 1:gx + 2]

            if np.any(local > 50):
                return False

        return True

    def choose_best_lidar_heading(self):
        if self.scan_msg is None:
            return None

        ranges = np.array(self.scan_msg.ranges, dtype=np.float32)

        angle_min = self.scan_msg.angle_min
        angle_inc = self.scan_msg.angle_increment
        range_max = min(self.scan_msg.range_max, 6.0)

        valid = np.isfinite(ranges)
        ranges[~valid] = range_max
        ranges = np.clip(ranges, self.scan_msg.range_min, range_max)

        sector_width_deg = 25.0
        sector_step_deg = 10.0

        best_score = -1.0
        best_angle = None

        for center_deg in range(-150, 151, int(sector_step_deg)):
            center = math.radians(center_deg)
            half = math.radians(sector_width_deg / 2.0)

            values = []

            for i, r in enumerate(ranges):
                a = angle_min + i * angle_inc

                if abs(self.angle_wrap(a - center)) <= half:
                    values.append(float(r))

            if len(values) < 5:
                continue

            values = np.array(values)

            p30 = float(np.percentile(values, 30))
            p60 = float(np.percentile(values, 60))
            min_v = float(np.min(values))

            if min_v < 0.35:
                continue

            score = p30 * 2.0 + p60

            if abs(center_deg) > 120:
                score *= 0.65

            if self.explore_heading is not None:
                world_heading = self.angle_wrap(self.robot_yaw + center)
                diff = self.angle_diff(world_heading, self.explore_heading)
                score += max(0.0, math.radians(90.0) - diff) * 1.5

            if score > best_score:
                best_score = score
                best_angle = center

        if best_angle is None:
            return None

        return self.angle_wrap(self.robot_yaw + best_angle)

    def build_candidates(self, clusters, use_heading_lock=True):
        rx, ry = self.robot_pose

        width = self.map_msg.info.width
        height = self.map_msg.info.height
        data = np.array(self.map_msg.data, dtype=np.int16).reshape((height, width))

        min_cluster_size = 3
        min_goal_distance = 0.40
        max_goal_distance = 11.00
        backoff_m = 0.50
        forward_push_m = 0.00

        now = time.time()
        candidates = []

        motion_heading = self.get_motion_heading()
        reference_heading = self.explore_heading

        if reference_heading is None:
            reference_heading = motion_heading

        for cluster in clusters:
            cluster_size = len(cluster)

            if cluster_size < min_cluster_size:
                continue

            best_cell = None
            best_forward_score = -999999.0

            for gx, gy in cluster:
                wx, wy = self.world_from_grid(gx, gy)
                heading = math.atan2(wy - ry, wx - rx)
                dist = math.hypot(wx - rx, wy - ry)

                forward_score = dist

                if reference_heading is not None:
                    diff = self.angle_diff(heading, reference_heading)
                    forward_score += (math.pi - diff) * 2.0

                if forward_score > best_forward_score:
                    best_forward_score = forward_score
                    best_cell = (gx, gy, wx, wy)

            if best_cell is None:
                continue

            _, _, wx, wy = best_cell

            norm = math.hypot(wx - rx, wy - ry)

            if norm < 1e-6:
                continue

            fx = (wx - rx) / norm
            fy = (wy - ry) / norm

            target_wx = wx - fx * backoff_m + fx * forward_push_m
            target_wy = wy - fy * backoff_m + fy * forward_push_m

            tgx, tgy = self.grid_from_world(target_wx, target_wy)

            if tgx < 2 or tgx >= width - 2 or tgy < 2 or tgy >= height - 2:
                continue

            if data[tgy, tgx] > 50:
                continue

            dist = math.hypot(target_wx - rx, target_wy - ry)

            if dist < min_goal_distance or dist > max_goal_distance:
                continue

            if self.is_blacklisted(target_wx, target_wy):
                continue

            if self.is_recently_visited(target_wx, target_wy):
                continue

            if not self.line_is_reasonably_free(rx, ry, target_wx, target_wy, data, width, height):
                continue

            heading = math.atan2(target_wy - ry, target_wx - rx)

            if motion_heading is not None:
                if self.angle_diff(heading, motion_heading) > math.radians(115):
                    continue

            heading_bonus = 0.0

            if use_heading_lock and self.explore_heading is not None and now < self.heading_lock_until:
                diff = self.angle_diff(heading, self.explore_heading)

                if diff > math.radians(self.heading_sector_deg):
                    continue

                heading_bonus = (math.radians(self.heading_sector_deg) - diff) * 650.0

            local = data[max(0, tgy - 2):min(height, tgy + 3), max(0, tgx - 2):min(width, tgx + 3)]
            unknown_count = int(np.sum(local == -1))
            obstacle_count = int(np.sum(local > 50))

            if obstacle_count > 0:
                continue

            score = (
                dist * 500.0 +
                heading_bonus +
                unknown_count * 8.0 +
                min(cluster_size, 400) * 2.0
            )

            candidates.append((score, target_wx, target_wy, cluster_size, dist, heading))

        return candidates

    def build_relaxed_fallback(self, clusters):
        rx, ry = self.robot_pose

        width = self.map_msg.info.width
        height = self.map_msg.info.height
        data = np.array(self.map_msg.data, dtype=np.int16).reshape((height, width))

        candidates = []
        motion_heading = self.get_motion_heading()

        for cluster in clusters:
            if len(cluster) < 2:
                continue

            for gx, gy in cluster:
                wx, wy = self.world_from_grid(gx, gy)

                dx = wx - rx
                dy = wy - ry
                norm = math.hypot(dx, dy)

                if norm < 1e-6:
                    continue

                heading = math.atan2(dy, dx)

                if motion_heading is not None:
                    if self.angle_diff(heading, motion_heading) > math.radians(130):
                        continue

                target_wx = wx - (dx / norm) * 0.50
                target_wy = wy - (dy / norm) * 0.50

                tgx, tgy = self.grid_from_world(target_wx, target_wy)

                if tgx < 1 or tgx >= width - 1 or tgy < 1 or tgy >= height - 1:
                    continue

                if data[tgy, tgx] > 50:
                    continue

                dist = math.hypot(target_wx - rx, target_wy - ry)

                if dist < 0.50 or dist > 4.00:
                    continue

                if self.is_blacklisted(target_wx, target_wy):
                    continue

                if not self.line_is_reasonably_free(rx, ry, target_wx, target_wy, data, width, height):
                    continue

                score = dist * 200.0 + len(cluster)
                candidates.append((score, target_wx, target_wy, len(cluster), dist, heading))
                break

        return candidates

    def choose_goal_from_clusters(self, clusters):
        if not clusters or self.robot_pose is None or self.map_msg is None:
            return None

        candidates = self.build_candidates(clusters, use_heading_lock=True)

        if not candidates and self.explore_heading is not None:
            self.tty('neradau tikslo užrakinta koridoriaus kryptimi, atrakinu kryptį')
            self.explore_heading = None
            self.heading_lock_until = 0.0
            candidates = self.build_candidates(clusters, use_heading_lock=False)

        if not candidates:
            self.tty('neradau koridoriaus tikslo, bandau atsarginį frontier tikslą')
            candidates = self.build_relaxed_fallback(clusters)

        if not candidates:
            return None

        candidates.sort(key=lambda x: x[0], reverse=True)
        best = candidates[0]

        score, wx, wy, cluster_size, dist, heading = best

        self.explore_heading = heading
        self.heading_lock_until = time.time() + self.heading_lock_time

        self.tty(
            f'pasirinkau koridoriaus tikslą: atstumas {dist * 100.0:.0f} cm, '
            f'kryptis {math.degrees(heading):.1f} laipsnių, klasteris {cluster_size}, score {score:.1f}'
        )

        return wx, wy, cluster_size

    def send_goal(self, wx, wy, yaw=None, goal_type='move'):
        if not self.nav_client.wait_for_server(timeout_sec=3.0):
            self.tty('navigate_to_pose serveris nepasiekiamas')
            return False

        if yaw is None:
            rx, ry = self.robot_pose
            yaw = math.atan2(wy - ry, wx - rx)

        qx, qy, qz, qw = self.quaternion_from_yaw(yaw)

        command_text = self.describe_motion_to_goal(wx, wy, yaw, goal_type)
        self.tty(command_text)

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()

        goal_msg.pose.pose.position.x = float(wx)
        goal_msg.pose.pose.position.y = float(wy)

        goal_msg.pose.pose.orientation.x = qx
        goal_msg.pose.pose.orientation.y = qy
        goal_msg.pose.pose.orientation.z = qz
        goal_msg.pose.pose.orientation.w = qw

        self.tty(
            f'siunčiu Nav2 tikslą: type={goal_type}, x={wx:.2f}, y={wy:.2f}, yaw={math.degrees(yaw):.1f}'
        )

        self.busy = True
        self.current_goal = (wx, wy)
        self.current_goal_type = goal_type
        self.current_goal_heading = yaw
        self.last_goal_time = time.time()

        future = self.nav_client.send_goal_async(goal_msg)
        future.add_done_callback(self.goal_response_callback)

        return True

    def send_rotate_to_best_lidar_heading_goal(self):
        if self.robot_pose is None:
            return False

        now = time.time()

        if now - self.last_rotate_time < self.rotate_cooldown:
            return False

        target_yaw = self.choose_best_lidar_heading()

        if target_yaw is None:
            self.tty('neradau atviros LiDAR krypties')
            return False

        rx, ry = self.robot_pose

        self.explore_heading = target_yaw
        self.heading_lock_until = time.time() + 25.0
        self.last_rotate_time = now

        return self.send_goal(rx, ry, yaw=target_yaw, goal_type='rotate_to_open_space')

    def goal_response_callback(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.tty('Nav2 tikslas atmestas')

            if self.current_goal is not None and self.current_goal_type == 'move':
                self.blacklist.append(
                    (self.current_goal[0], self.current_goal[1], time.time())
                )

            self.busy = False
            self.current_goal = None
            self.current_goal_type = None
            self.current_goal_heading = None
            return

        self.tty('Nav2 tikslas priimtas')

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.goal_result_callback)

    def goal_result_callback(self, future):
        result = future.result()
        status = result.status

        self.tty(f'Nav2 tikslas baigtas: status={status}, type={self.current_goal_type}')

        if self.current_goal is not None and self.current_goal_type == 'move':
            self.visited_goals.append(
                (self.current_goal[0], self.current_goal[1], time.time())
            )
            self.visited_goals = self.visited_goals[-70:]

        if self.current_goal_type == 'rotate_to_open_space':
            if status == 4 and self.current_goal_heading is not None:
                self.explore_heading = self.current_goal_heading
                self.heading_lock_until = time.time() + 35.0

                self.tty(
                    f'apsisukimas baigtas, nauja tyrinėjimo kryptis '
                    f'{math.degrees(self.explore_heading):.1f} laipsnių'
                )

        elif status == 4 and self.current_goal is not None:
            self.tty(
                f'tikslas pasiektas: x={self.current_goal[0]:.2f}, y={self.current_goal[1]:.2f}'
            )
            if self.current_goal_type == 'move':
                self.successful_goals.append(
                    (self.current_goal[0], self.current_goal[1], time.time())
                )
        elif status in [5, 6] and self.current_goal is not None:
            self.blacklist.append(
                (self.current_goal[0], self.current_goal[1], time.time())
            )

            self.tty(
                f'tikslas nepavyko (status={status}), įtraukiu į blacklist: '
                f'x={self.current_goal[0]:.2f}, y={self.current_goal[1]:.2f}'
            )

            self.explore_heading = None
            self.heading_lock_until = 0.0

        self.busy = False
        self.current_goal = None
        self.current_goal_type = None
        self.current_goal_heading = None

    def _try_return_to_previous_goal(self):
        if not self.successful_goals or self.robot_pose is None:
            return False

        rx, ry = self.robot_pose

        for wx, wy, _ in reversed(list(self.successful_goals)):
            dist = math.hypot(wx - rx, wy - ry)
            if dist < 0.60:
                continue
            if self.is_blacklisted(wx, wy):
                continue
            self.tty(f'grįžtu į ankstesnį tikslą: x={wx:.2f}, y={wy:.2f}, atstumas {dist*100:.0f} cm')
            self.send_goal(wx, wy, goal_type='return')
            self.no_goal_count = 0
            return True

        return False

    def loop(self):
        if self.busy:
            return

        if self.map_msg is None:
            self.tty('laukiu /map')
            return

        if self.first_map_time is not None:
            elapsed = __import__('time').time() - self.first_map_time
            if elapsed < self.startup_delay:
                self.tty(f'startup delay: laukiu {self.startup_delay - elapsed:.0f} sek. kol costmap stabilizuosis')
                return

        if self.robot_pose is None:
            self.tty('laukiu /odometry/filtered')
            return

        if self.scan_msg is None:
            self.tty('laukiu /scan')
            return

        self.update_area_state()

        if time.time() - self.last_goal_time < self.min_goal_interval:
            return

        frontier_cells = self.find_frontier_cells()
        self.tty(f'rasta frontier taškų: {len(frontier_cells)}')

        if not frontier_cells:
            self.tty('frontier taškų nėra, renkuosi geriausią LiDAR kryptį')
            self.send_rotate_to_best_lidar_heading_goal()
            return

        clusters = self.cluster_frontiers(frontier_cells)
        self.tty(f'rasta frontier klasterių: {len(clusters)}')

        goal = self.choose_goal_from_clusters(clusters)

        if goal is None:
            self.no_goal_count += 1
            self.tty(f'tinkamo koridoriaus tikslo nėra, count={self.no_goal_count}')
            if self.no_goal_count >= 2 and self._try_return_to_previous_goal():
                return
            self.send_rotate_to_best_lidar_heading_goal()
            return

        self.no_goal_count = 0

        wx, wy, cluster_size = goal

        # Pull goal 0.5m toward robot so it stays inside current map bounds
        rx, ry = self.robot_pose
        dist = math.hypot(wx - rx, wy - ry)
        pull = min(0.5, dist * 0.4)
        if dist > 0.01:
            wx = wx - (wx - rx) / dist * pull
            wy = wy - (wy - ry) / dist * pull

        # Also clip to current SLAM map bounds with 2-cell margin
        if self.map_msg is not None:
            info = self.map_msg.info
            margin = info.resolution * 3
            ox, oy = info.origin.position.x, info.origin.position.y
            wx = max(ox + margin, min(ox + info.width * info.resolution - margin, wx))
            wy = max(oy + margin, min(oy + info.height * info.resolution - margin, wy))

        self.tty(
            f'pasirinktas corridor goal: x={wx:.2f}, y={wy:.2f}, cluster_size={cluster_size}'
        )

        self.send_goal(wx, wy, goal_type='move')


def main():
    rclpy.init()
    node = ExplorationNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
