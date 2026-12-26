#!/usr/bin/env python3
"""Frontier exploration: stop, look, plan an arc path, move one short step, verify.

By default it only plans (publishes /explorer/path and /explorer/state). It has no
/cmd_vel publisher unless started with `-p drive:=true`, and then stops after
`max_steps` steps.
"""
import math
import subprocess
import time

import rclpy
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformException, TransformListener

from picarx_control import calibration
from picarx_control import explore as ex
from picarx_control.motion import clearance, scan_points

SPEED = 0.12        # commanded m/s; measured about the same
CLIMB_SPEED = 0.44  # PWM 55: at 40 only the front wheels got over the threshold
BOOST_SPEED = 0.20  # extra power on carpet (PWM 25)
CLIMB_PAST = 0.36   # beyond the edge: the rear wheels (wheelbase 17 cm) must cross too
COAST = 0.04          # it rolls on after stopping: measured 3-7 cm past the target
VETO_MEMORY = 8       # steps to remember what base_node stopped for
EDGE_REACH = 0.60    # react to a low edge this far ahead, while there is room to line up
LINE_UP_STEPS = 14    # give up lining up after this many steps
SETTLE = 2.5        # s standing still before judging a step (the map updates every 2 s)
MAX_STUCK = 3
TURN_STEPS = 30      # give up turning round after this many steps
ARRIVED = 0.25       # close enough to a requested point, m


class ExplorerNode(Node):
    def __init__(self):
        super().__init__("explorer_node")
        # fixed for this run: the app changes it only while no explorer is running
        ex.set_max_steer(calibration.load()["max_steer"])
        self.drive = self.declare_parameter("drive", False).value
        self.max_steps = self.budget = self.declare_parameter("max_steps", 5).value
        self.image = self.declare_parameter("debug_image", "").value
        self.camera = self.declare_parameter("camera", True).value
        self.frame = self.declare_parameter("frame_path", "/tmp/explorer_frame.jpg").value
        self.climb = self.declare_parameter("climb", True).value
        x = self.declare_parameter("goal_x", math.nan).value
        y = self.declare_parameter("goal_y", math.nan).value
        # drive to this map point instead of exploring
        self.target = None if math.isnan(x) or math.isnan(y) else (x, y)
        path = self.declare_parameter("trail_file", "").value
        self.trail = []  # points driven over earlier, "x y" per line: the way back
        if path:
            with open(path) as f:
                self.trail = [tuple(map(float, line.split())) for line in f if line.strip()]
        # only turn by this many degrees (+ = left, the shorter way round) and stop
        self.turn_by = self.declare_parameter("turn_deg", 0.0).value
        # stop this close to turn_deg; below 25 the last steps are half as long
        self.turn_tolerance = min(ex.TURNED, math.radians(
            self.declare_parameter("turn_tolerance_deg", 25.0).value))
        if self.turn_by:
            self.max_steps = max(self.max_steps, TURN_STEPS)
        self.longest = self.step_length(self.declare_parameter("max_step", ex.LONG_STEP).value)
        self.turn = None  # heading to turn round to before driving to the point
        self.turn_steps = 0
        self.turn_checked = False
        self.scan = None
        self.edges, self.crossed = [], []  # low edges to try; edges already driven over
        self.climbing = False
        self.line = None  # the low edge being lined up with: (centre, heading)
        self.line_steps = 0
        self.boost = 0  # steps left to drive with more power (carpet)
        self.target_edge = []
        self.given_up = []  # edge points that could not be lined up with
        self.edge_retries = 0
        self.route = None  # (remaining steps, goal) of the path being followed
        self.last_direction = 0
        self.no_plan = 0  # planning failures in a row
        self.no_way = 0  # times in a row a low edge left no way on

        self.map = None
        self.memory, self.blacklist = [], []
        self.phase, self.since = "plan", 0.0
        self.step = None
        self.steps_done = self.stuck_count = 0
        self.last_veto = None  # where base_node last stopped a step
        self.vetoed = []  # (map point, forget at this step): the lidar usually sees these
        self.vetoes = []  # (robot position, step) of every veto
        self.blocked = False
        self.goal, self.goal_tries, self.goal_best = None, 0, math.inf

        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(
            OccupancyGrid, "/map", self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, "/base/status", self.on_status, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        # latched: a goal changed while this node was still starting is not lost
        self.create_subscription(
            Point, "/explorer/goal", self.on_goal,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Float32, "/explorer/max_step", self.on_max_step, 1)
        self.path_pub = self.create_publisher(Path, "/explorer/path", 1)
        self.state_pub = self.create_publisher(String, "/explorer/state", 10)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10) if self.drive else None
        self.create_timer(0.1, self.tick)
        self.say(f"started, drive={self.drive}")

    def say(self, text):
        self.get_logger().info(text)
        self.state_pub.publish(String(data=text))

    def on_goal(self, msg):
        """Head for another point, keeping what was learnt about obstacles on the way."""
        if self.target is None:  # exploring or turning: not driving to a point
            return
        goal = (msg.x, msg.y)
        if math.dist(goal, self.target) > 0.005:
            self.target = goal
            self.route = self.line = self.turn = None
            self.turn_checked = False
            self.turn_steps = self.no_plan = self.no_way = 0
            self.stuck_count = self.edge_retries = 0
            self.max_steps = self.steps_done + self.budget
            if self.phase == "done":
                self.enter("plan")
        self.say(f"goal is ({goal[0]:.2f}, {goal[1]:.2f})")

    @staticmethod
    def step_length(metres):
        low, high = ex.STEP_RANGE
        return max(low, min(high, metres))

    def on_max_step(self, msg):
        self.longest = self.step_length(msg.data)  # from the next step on

    def on_map(self, msg):
        self.map = msg

    def on_scan(self, msg):
        self.scan = scan_points(msg.ranges, msg.angle_min, msg.angle_increment)

    def look_for_steps(self, pose):
        """Photograph the floor ahead; remember low edges the lidar cannot see."""
        if not self.camera or self.scan is None:
            return
        import cv2
        from picarx_control import stepedge
        try:
            subprocess.run(["rpicam-still", "-n", "-t", "600", "--width", "820", "--height", "616",
                            "-o", self.frame], capture_output=True, timeout=8, check=True)
            image = cv2.imread(self.frame)
        except (OSError, subprocess.SubprocessError) as error:
            image = None
            self.get_logger().warn(f"camera failed: {error}")
        if image is None:
            return
        points = stepedge.obstacle_points(stepedge.find_edges(image), self.scan)
        new = [p for p in stepedge.to_map(points, pose)
               if all(math.dist(p, m) > 0.05 for m in self.memory + self.edges)
               and all(math.dist(p, m) > 0.15 for m in self.crossed)]
        if new:
            (self.edges if self.climb else self.memory).extend(new)
            nearest = min(math.dist(p, pose[:2]) for p in new)
            self.say(f"camera: low edge {nearest * 100:.0f} cm away that the lidar misses "
                     f"({len(new)} points remembered)")

    def on_status(self, msg):
        if msg.data.startswith("blocked"):
            self.blocked = True

    def pose(self, frame):
        try:
            t = self.tf.lookup_transform(frame, "base_link", rclpy.time.Time()).transform
        except TransformException:
            return None
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.translation.x, t.translation.y, yaw

    def stop_robot(self):
        if self.cmd_pub is not None:
            self.cmd_pub.publish(Twist())

    def enter(self, phase):
        self.phase, self.since = phase, time.monotonic()

    def tick(self):
        now = time.monotonic()
        if self.phase == "plan":
            if (not self.drive or self.no_plan) and now - self.since < 3.0:
                return
            self.plan_once()
        elif self.phase == "drive":
            self.drive_tick(now)
        elif self.phase == "settle" and now - self.since > SETTLE:
            self.judge()
        elif self.phase == "done" and self.drive:
            raise SystemExit

    def plan_once(self):
        pose = self.pose("map")
        if self.map is None or pose is None:
            self.enter("plan")
            self.say("waiting for /map and TF")
            return
        if self.target and math.dist(pose[:2], self.target) <= ARRIVED:
            self.say(f"arrived at ({pose[0]:.2f}, {pose[1]:.2f})")
            self.enter("done")
            return
        self.look_for_steps(pose)
        info = self.map.info
        data = [self.map.data[i * info.width:(i + 1) * info.width] for i in range(info.height)]
        grid = ex.Grid(data, info.resolution, info.origin.position.x, info.origin.position.y,
                       memory=self.obstacles(), start=pose, walls=self.walls(pose), trail=self.trail)
        goals = [g for g in ex.frontiers(grid)
                 if all(math.hypot(g[0] - x, g[1] - y) > 0.3 for x, y in self.blacklist)]
        if self.target:
            goals = [(*self.target, 1)]
        reach = ARRIVED if self.target else 0.35
        started = time.monotonic()
        # what base_node would veto now; the map can miss what the live scan sees
        banned = () if self.scan is None else tuple(
            d for d, limit in ((1, 0.28), (-1, 0.25)) if clearance(self.scan, d) < limit)
        if self.target and not self.turn_checked:  # the point is behind: turn round first
            self.turn_checked = True
            bearing = math.atan2(self.target[1] - pose[1], self.target[0] - pose[0])
            if abs(ex.heading_error(pose, bearing)) > math.radians(110):
                self.turn = bearing
        if self.turn_by and not self.turn_checked:
            self.turn_checked = True
            self.turn = pose[2] + math.radians(self.turn_by)
        if self.turn is not None and self.turn_round(pose, banned):
            return
        if self.turn_by:
            self.enter("done")
            return
        if self.line is not None and self.line_up(grid, pose, banned):
            return
        result = ex.follow(grid, pose, self.route, goals)
        if result is None or result[0][0][0] in banned:
            # far frontiers need a longer search; spend the time only after a failure
            result = ex.plan(grid, pose, goals, reach=reach, last=self.last_direction,
                             banned=banned,
                             max_expansions=250000 if self.no_plan or self.target else 60000)
        self.route = result
        took = time.monotonic() - started
        if result is None:
            self.save_image(grid, pose, goals, [])
            self.say(f"no reachable frontier ({len(goals)} frontiers, {took:.1f} s)")
            self.no_plan += 1
            self.vetoed = []  # temporary obstacles must not box the robot in
            self.last_direction = 0  # allow turning back on the next try
            # the edge given up may be the only door to the requested point
            if self.target and self.given_up and self.edge_retries < 2:
                self.edge_retries += 1
                self.memory = [m for m in self.memory if m not in self.given_up]
                self.edges.extend(self.given_up)
                self.given_up, self.no_plan = [], 0
                self.say("no way round the low edge: trying it again")
                self.enter("plan")
                return
            if self.no_plan == 2:  # a wrongly remembered obstacle may be boxing us in
                self.memory = [m for m in self.memory if math.dist(m, pose[:2]) > 0.45]
            # too close to a wall for any planned move, but free behind: back away
            if (self.drive and self.no_plan < 3 and self.scan is not None
                    and clearance(self.scan, -1) > 0.45):
                self.say("boxed in: backing away")
                self.route = None
                self.start_step(-1, 0.0, ex.ARC)
                return
            # the map and scan change a little while standing: try again before giving up
            self.enter("done" if self.drive and self.no_plan >= 3 else "plan")
            return
        self.no_plan = 0
        steps, goal = result
        direction, curvature, length = self.next_step(steps)
        self.climbing = False
        ahead = ex.edge_ahead(pose, self.edges, reach=max(EDGE_REACH, length + 0.12)) if direction > 0 else None
        if ahead is not None:
            distance, angle = ahead
            line = ex.edge_line(pose, self.edges, reach=max(EDGE_REACH, length + 0.12))
            if self.drive and line is not None:
                self.say(f"low edge {distance * 100:.0f} cm ahead, {math.degrees(abs(angle)):.0f} "
                         "deg off head on: lining up")
                self.line, self.line_steps, self.route = line, 0, None
                if self.line_up(grid, pose, banned):
                    return
            # cannot line up with it from here: go around for now
            grid = ex.Grid(data, info.resolution, info.origin.position.x,
                           info.origin.position.y, memory=self.obstacles() + self.edges,
                           start=pose, walls=self.walls(pose), trail=self.trail)
            result = ex.plan(grid, pose, goals, reach=reach, last=self.last_direction,
                             banned=banned)
            if result is None:
                self.no_way += 1
                self.say(f"no way around the low edge {distance * 100:.0f} cm ahead, "
                         f"{math.degrees(abs(angle)):.0f} deg off head on ({self.no_way}/{MAX_STUCK})")
                self.route = None
                if not self.drive:
                    self.enter("plan")
                elif self.no_way >= MAX_STUCK:
                    self.enter("done")
                elif -1 not in banned:  # back off: more room to line up or go round
                    self.start_step(-1, 0.0, 2 * ex.ARC)
                else:
                    self.enter("done")
                return
            steps, goal = self.route = result
            direction, curvature, length = self.next_step(steps)
        side = "straight" if curvature == 0 else ("left" if curvature > 0 else "right")
        self.say(f"pose ({pose[0]:.2f}, {pose[1]:.2f}, {math.degrees(pose[2]):.0f} deg); "
                 f"{len(goals)} frontiers; goal ({goal[0]:.2f}, {goal[1]:.2f}) size {goal[2]}; "
                 f"path {len(steps) * ex.ARC:.2f} m; next: "
                 f"{'forward' if direction > 0 else 'reverse'} {side} {length * 100:.0f} cm "
                 f"(planned in {took:.1f} s)")
        if direction > 0:
            self.no_way = 0
        self.publish_path(steps)
        self.save_image(grid, pose, goals, steps)
        if not self.drive:
            self.enter("plan")
            return
        # turning round first takes a requested point further away: never drop it
        if not self.target and self.give_up_on(goal, pose):
            self.enter("plan")
            return
        self.start_step(direction, curvature, length)

    def walls(self, pose):
        """Live lidar points on the map, or None without a scan."""
        if self.scan is None:
            return None
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return [(pose[0] + c * x - s * y, pose[1] + s * x + c * y) for x, y in self.scan]

    def turn_round(self, pose, banned):
        """One step of turning towards self.turn. False: finished or not possible."""
        error = ex.heading_error(pose, self.turn)
        path = None
        if self.turn_steps < TURN_STEPS and self.scan is not None:
            fine = {}
            if self.turn_by and self.turn_tolerance < ex.TURNED and abs(error) < math.radians(45):
                fine = {"tolerance": self.turn_tolerance, "arc": ex.ARC / 2}
            path = ex.turn_path(self.walls(pose), pose, self.turn, banned=banned, **fine)
        if not path:
            self.say(f"turned round, {math.degrees(abs(error)):.0f} deg left" if path == []
                     else f"cannot turn further, {math.degrees(abs(error)):.0f} deg left")
            self.turn = None
            return False
        self.turn_steps += 1
        direction, curvature, _ = path[0]
        arc = ex.ARC / 2 if fine else ex.ARC
        same = [step[:2] for step in path[:round(ex.ARC / arc)]]
        length = arc * (len(same) if len(set(same)) == 1 else 1)
        side = "straight" if curvature == 0 else ("left" if curvature > 0 else "right")
        self.publish_path(path)
        self.say(f"turning round, step {self.turn_steps}: {'forward' if direction > 0 else 'reverse'} "
                 f"{side} {length * 100:.0f} cm; {math.degrees(abs(error)):.0f} deg left, "
                 f"{len(path) * arc:.2f} m planned")
        if not self.drive:
            self.enter("plan")
            return True
        self.start_step(direction, curvature, length)
        return True

    def line_up(self, grid, pose, banned):
        """One step toward crossing self.line square on. False: give this edge up."""
        path = None
        if self.line_steps < LINE_UP_STEPS:
            path = ex.approach(grid, pose, self.line, banned=banned)
        if path == []:  # in place: run at it
            distance = ex.edge_offsets(pose, self.line)[0]
            if grid.free_pose(*ex.move(pose, 1, 0.0, distance + CLIMB_PAST), 1) and 1 not in banned:
                self.climbing = True
                self.target_edge = [e for e in self.edges if math.dist(e, self.line[0]) < 0.3]
                self.line = None
                self.say(f"low edge {distance * 100:.0f} cm ahead: climbing head on")
                self.start_step(1, 0.0, distance + CLIMB_PAST)
                return True
            path = None
        if path is None:
            self.say("cannot line up with the low edge: going around it")
            self.given_up = [e for e in self.edges if math.dist(e, self.line[0]) < 0.3]
            self.memory.extend(self.given_up)
            self.edges = [e for e in self.edges if math.dist(e, self.line[0]) >= 0.3]
            self.line = None
            return False
        self.line_steps += 1
        direction, curvature, length = ex.next_step(path)
        self.publish_path(path)
        self.say(f"lining up, step {self.line_steps}: {'forward' if direction > 0 else 'reverse'} "
                 f"{length * 100:.0f} cm")
        self.start_step(direction, curvature, length)
        return True

    def obstacles(self):
        """What the planner must avoid besides the map."""
        return self.memory + [point for point, until in self.vetoed if until > self.steps_done]

    def next_step(self, steps):
        # with extra power the robot coasts further: keep those steps short
        clear = 0.0 if self.scan is None or self.boost else clearance(self.scan, 1)
        return ex.next_step(steps, ex.step_limit(steps, clear, self.longest))

    def give_up_on(self, goal, pose):
        """Blacklist a frontier that many steps have not brought closer."""
        distance = math.hypot(goal[0] - pose[0], goal[1] - pose[1])
        if self.goal is None or math.hypot(goal[0] - self.goal[0], goal[1] - self.goal[1]) > 0.3:
            self.goal, self.goal_tries, self.goal_best = goal, 0, distance
            return False
        if distance < self.goal_best - 0.05:
            self.goal_best, self.goal_tries = distance, 0
            return False
        self.goal_tries += 1
        if self.goal_tries < 10:
            return False
        self.blacklist.append((goal[0], goal[1]))
        self.goal = self.route = None
        self.say("frontier blacklisted: not getting closer")
        return True

    def start_step(self, direction, curvature, length):
        start = self.pose("odom")
        if start is None:
            self.enter("plan")
            return
        self.step = (direction, curvature, length, start)
        self.last_direction = direction
        self.blocked = False
        self.enter("drive")

    def drive_tick(self, now):
        direction, curvature, length, start = self.step
        pose = self.pose("odom")
        travelled = 0.0 if pose is None else math.dist(start[:2], pose[:2])
        if (pose is None or self.blocked or travelled >= length - (0.0 if self.climbing else COAST)
                or now - self.since > length / SPEED + 0.8):
            self.stop_robot()
            self.enter("settle")
            return
        msg = Twist()
        msg.linear.z = float(self.climbing)  # base_node: do not slow down near obstacles
        msg.linear.x = direction * (CLIMB_SPEED if self.climbing else BOOST_SPEED if self.boost else SPEED)
        msg.angular.z = msg.linear.x * curvature * ex.TURN_RADIUS / ex.STEER_RADIUS
        self.cmd_pub.publish(msg)

    def judge(self):
        direction, _, length, start = self.step
        pose, where = self.pose("odom"), self.pose("map")
        if pose is None or where is None:
            self.say("lost TF, stopping")
            self.enter("done")
            return
        travelled = math.dist(start[:2], pose[:2])
        self.steps_done += 1
        failed = ex.is_stuck(length, travelled, self.blocked)
        if self.route:  # drop the motions just driven
            self.route = self.route[0][round(length / ex.ARC):], self.route[1]
        if self.climbing or failed or self.blocked:
            self.route = None
        if self.climbing:
            near = self.target_edge
            self.edges = [e for e in self.edges if e not in near]
            failed = not ex.climbed(length, travelled, self.blocked)
            if failed:
                self.memory.extend(near)
                self.say(f"climb failed after {travelled * 100:.0f} of {length * 100:.0f} cm: "
                         "the edge is now an obstacle")
            else:
                self.crossed.extend(near)
                self.say(f"climbed over the low edge: {travelled * 100:.0f} of {length * 100:.0f} cm")
            self.climbing = False
        boosted = self.boost > 0
        if ex.struggling(length, travelled, self.blocked):
            self.boost = 4
            self.say(f"short step ({travelled * 100:.1f} of {length * 100:.0f} cm): more power")
        else:
            self.boost = max(0, self.boost - 1)
        if failed and not boosted:
            self.stuck_count += 1
            self.route = None
            failed = False  # try again with more power before calling it an obstacle
        elif failed:
            self.stuck_count += 1
            self.memory.append(ex.obstacle_from_stuck(where, direction))
            self.say(f"STUCK ({self.stuck_count}/{MAX_STUCK}): commanded {length * 100:.0f} cm, "
                     f"moved {travelled * 100:.1f} cm; obstacle remembered")
        elif self.blocked:
            self.say(f"base_node vetoed the step, moved {travelled * 100:.1f} cm")
            # twice around the same spot: the plan does not know what is there.
            # Backing off in between must not reset this, or it goes back and forth.
            if self.last_veto and math.dist(where[:2], self.last_veto) < 0.35:
                point = None if self.scan is None else ex.blocking_point(self.scan, where, direction)
                self.vetoed.append((point or ex.obstacle_from_stuck(where, direction),
                                    self.steps_done + VETO_MEMORY))
                self.say("vetoed here before: avoiding that spot for a while")
            self.last_veto = where[:2]
            self.vetoes.append((where[:2], self.steps_done))
            if ex.blocked_again(self.vetoes, where[:2], self.steps_done):
                self.vetoes = []
                if self.target or self.turn_by:
                    self.say("the way is blocked: stopping, a person is needed")
                    self.enter("done")
                    return
                if self.goal is not None:
                    self.blacklist.append((self.goal[0], self.goal[1]))
                    self.goal = self.route = None
                    self.say("frontier blacklisted: vetoed again and again on the way")
        else:
            self.stuck_count = 0
            self.say(f"step {self.steps_done}: commanded {length * 100:.0f} cm, "
                     f"moved {travelled * 100:.1f} cm")
        if self.stuck_count >= MAX_STUCK:
            self.say("stuck three times in a row: stopping, a person is needed")
            self.enter("done")
        elif self.steps_done >= self.max_steps:
            self.say(f"finished {self.max_steps} steps")
            self.enter("done")
        elif failed:
            self.start_step(-direction, 0.0, ex.ARC)  # back out the way it came
        else:
            self.enter("plan")

    def publish_path(self, steps):
        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = self.get_clock().now().to_msg()
        for _, _, (x, y, yaw) in steps:
            p = PoseStamped()
            p.header = path.header
            p.pose.position.x, p.pose.position.y = x, y
            p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            path.poses.append(p)
        self.path_pub.publish(path)

    def save_image(self, grid, pose, goals, steps):
        """Map with robot (red), frontiers (blue) and path (green; reverse orange)."""
        if not self.image:
            return
        import cv2
        import numpy as np
        k = 6
        img = np.where(grid.data < 0, 160, np.where(grid.data > 50, 0, 255)).astype(np.uint8)
        img = cv2.resize(cv2.cvtColor(img, cv2.COLOR_GRAY2BGR), None, fx=k, fy=k,
                         interpolation=cv2.INTER_NEAREST)

        def px(x, y):
            return int((x - grid.ox) / grid.res * k), int((y - grid.oy) / grid.res * k)

        for x, y, _ in goals:
            cv2.circle(img, px(x, y), 6, (255, 0, 0), -1)
        last = pose[:2]
        for direction, _, end in steps:
            cv2.line(img, px(*last), px(*end[:2]), (0, 160, 0) if direction > 0 else (0, 140, 255), 3)
            last = end[:2]
        tip = (pose[0] + 0.25 * math.cos(pose[2]), pose[1] + 0.25 * math.sin(pose[2]))
        cv2.arrowedLine(img, px(*pose[:2]), px(*tip), (0, 0, 255), 3, tipLength=0.4)
        cv2.imwrite(self.image, cv2.flip(img, 0))


def main(args=None):
    rclpy.init(args=args)
    node = ExplorerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        pass
    except Exception:
        if rclpy.ok():  # publishing while shutting down is not an error
            raise
    finally:
        if rclpy.ok():
            node.stop_robot()
        node.destroy_node()
        rclpy.try_shutdown()
