#!/usr/bin/env python3
"""Serves the Android app (see app_api.py) and turns its commands into ROS ones.

It never touches the hardware: manual driving is /cmd_vel, which base_node may veto
and stops by itself 0.5 s after the last message. Goals, exploring and turns run
explorer_node as a child process, killed at once by STOP.
"""
import json
import math
import os
import secrets
import signal
import subprocess
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Twist, Vector3
from nav_msgs.msg import OccupancyGrid, Path as PathMsg
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformException, TransformListener

from picarx_control import battery, locate
from picarx_control.app_api import ApiError, MapStore, free_goal, make_server, png
from picarx_control.explore import LONG_STEP
from picarx_control.motion import Lifting, clearance, scan_points, steer_radius
from picarx_control.voice import Voice

RUNTIME = Path.home() / "robot_runtime"
DRIVE_TIMEOUT = 0.4      # s without a message from the app: stop
AFTER_STOP = 0.6         # s to ignore drive messages still on their way after STOP
FRESH = 3.0              # s after which a sensor value is no longer shown
CAMERA_IDLE = 6.0        # s without viewers: switch the camera off
CAMERA_REST = (0.0, -5.0)  # stepedge.py assumes this pan and tilt
EXPLORER_FRAME = Path("/tmp/explorer_frame.jpg")
GOAL_STEPS = 150
MAP_AFTER = 1.5         # s after the wheels stop during which scans may still change the map
KEEP_AFTER = 5.0        # s at rest after which corrections of a saved map are written to it
KEEP_EVERY = 180.0      # s, the same during a long drive
CLOCK_SET = Path("/run/systemd/timesync/synchronized")  # made by systemd-timesyncd
CLOCK_WAIT = 60.0       # s to wait for it; without internet it never comes
BOOTED = 300              # s after power-on during which the service start means "robot switched on"


class Camera:
    """rpicam-vid while someone is watching. Only one program can use the camera."""

    def __init__(self):
        self.lock = threading.RLock()
        self.new = threading.Condition()
        self.process, self.image, self.count = None, None, int(time.time() * 1000)
        self.asked = 0.0
        self.reserved = False  # explorer_node is taking its own pictures
        threading.Thread(target=self.switch_off_when_idle, daemon=True).start()

    def start(self):
        with self.lock:
            if self.reserved or (self.process and self.process.poll() is None):
                return
            try:
                self.process = subprocess.Popen(
                    ["rpicam-vid", "-n", "-t", "0", "--codec", "mjpeg", "--quality", "60",
                     "--width", "820", "--height", "616", "--framerate", "10", "--flush", "-o", "-"],
                    stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
            except OSError as error:
                raise ApiError(503, f"Kamera nepasileido: {error}")
            threading.Thread(target=self.read, args=(self.process,), daemon=True).start()

    def read(self, process):
        buffer = b""
        while True:
            block = process.stdout.read1(65536)
            if not block:
                return
            buffer += block
            end = buffer.rfind(b"\xff\xd9")
            if end >= 0:
                start = buffer.rfind(b"\xff\xd8\xff", 0, end)
                if start >= 0:
                    self.publish(buffer[start:end + 2])
                buffer = buffer[end + 2:]
            elif len(buffer) > 4_000_000:
                buffer = b""

    def publish(self, image):
        with self.new:
            self.image, self.count = image, self.count + 1
            self.new.notify_all()

    def stop(self):
        with self.lock:
            process, self.process = self.process, None
            if process and process.poll() is None:
                process.terminate()
                try:
                    process.wait(3)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()

    def reserve(self, on):
        with self.lock:
            self.reserved = on
            if on:
                self.stop()

    def switch_off_when_idle(self):
        while True:
            time.sleep(1)
            if self.process and time.monotonic() - self.asked > CAMERA_IDLE:
                self.stop()

    def frame(self, after):
        self.asked = time.monotonic()
        if self.reserved:
            return self.explorer_frame(after)
        end = time.monotonic() + 6
        while time.monotonic() < end:
            self.start()  # again if a photo or explorer_node has switched it off meanwhile
            with self.new:
                if self.new.wait_for(lambda: self.image and self.count != after, timeout=1):
                    return self.count, self.image
            if self.reserved:
                return self.explorer_frame(after)
        raise ApiError(503, "Kamera neatsako")

    def explorer_frame(self, after):
        """The last picture explorer_node took; it takes one before every step."""
        end = time.monotonic() + 5
        while self.reserved and time.monotonic() < end:
            try:
                number, image = EXPLORER_FRAME.stat().st_mtime_ns // 1_000_000, EXPLORER_FRAME.read_bytes()
                if number != after and image.endswith(b"\xff\xd9"):
                    return number, image
            except OSError:
                pass
            time.sleep(0.2)
        raise ApiError(503, "Kol robotas važiuoja pats, vaizdas atsinaujina tik jam sustojus")

    def photo(self):
        with self.lock:
            if self.reserved:
                return self.explorer_frame(0)[1]
            self.stop()
            path = Path("/tmp/app_photo.jpg")
            try:
                subprocess.run(["rpicam-still", "-n", "-t", "1000", "-o", str(path)],
                               capture_output=True, timeout=20, check=True)
                return path.read_bytes()
            except (OSError, subprocess.SubprocessError) as error:
                raise ApiError(503, f"Nepavyko nufotografuoti: {error}")


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class AppServer(Node):
    def __init__(self):
        super().__init__("app_server")
        self.lock = threading.RLock()
        self.maps = MapStore(RUNTIME / "maps")
        self.camera = Camera()
        self.voice = Voice(log=RUNTIME / "logs" / "voice.log")
        self.log = deque(maxlen=40)
        self.seen = {}  # name -> (value, time received)
        self.map, self.map_count = None, 0
        self.active = None       # name of the saved map in use
        self.busy, self.error = "", ""
        self.goal, self.path = None, []
        self.goal_sent = False   # explorer_node has not confirmed the goal yet
        self.mode, self.child = "idle", None
        self.command, self.command_time = (0, 0.0, 0.0), 0.0
        self.moving, self.stopped_at = False, 0.0
        self.aimed = list(CAMERA_REST)
        self.longest = LONG_STEP  # longest step when driving by itself, m

        self.save_lock = threading.RLock()  # one map job at a time
        self.kept, self.kept_at = None, 0.0  # pose and time when the active map was last on disk
        self.changed, self.rest, self.rest_since = False, None, 0.0
        self.in_air, self.carried, self.down_since = 0, False, 0.0
        self.driven = False     # the wheels have turned since the map was last on disk
        self.map_until = 0.0    # until then scans may change the map
        self.slam_paused = None  # unknown
        self.lost = False       # the place in the active map is not trusted: do not write to it

        self.battery = battery.Monitor()
        self.lifting = Lifting()
        self.max_steer = 20.0  # deg; base_node tells the real one
        self.battery_check = None  # result of the last check

        self.tf = Buffer()
        TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu", self.on_imu, 10)
        self.create_subscription(String, "/base/status", self.on_status, 10)
        self.create_subscription(String, "/base/sensors", self.on_sensors, 10)
        self.create_subscription(String, "/explorer/state", self.on_explorer, 10)
        self.create_subscription(PathMsg, "/explorer/path", self.on_path, 1)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.goal_pub = self.create_publisher(Point, "/explorer/goal", latched)
        self.step_pub = self.create_publisher(Float32, "/explorer/max_step", 1)
        self.aim_pub = self.create_publisher(Vector3, "/camera/aim", 1)
        self.calibrate_pub = self.create_publisher(String, "/base/calibrate", 10)
        from rcl_interfaces.srv import GetParameters
        from slam_toolbox.srv import Pause
        self.pause_client = self.create_client(Pause, "/slam_toolbox/pause_new_measurements")
        self.param_client = self.create_client(GetParameters, "/slam_toolbox/get_parameters")
        self.slam_lock = threading.Lock()
        self.create_timer(0.1, self.tick)
        threading.Thread(target=self.map_gate, daemon=True).start()
        threading.Thread(target=self.keeper, daemon=True).start()

    # --- ROS side ---

    def note(self, name, value):
        self.seen[name] = (value, time.monotonic())

    def fresh(self, name, limit=FRESH):
        value, at = self.seen.get(name, (None, 0.0))
        return value if value is not None and time.monotonic() - at < limit else None

    def say(self, text):
        self.log.append([int(time.time()), text])

    def on_status(self, msg):
        self.note("status", msg.data)
        if msg.data.startswith("drive"):
            self.driven = True
            self.battery.drove()
            self.map_until = max(self.map_until, time.monotonic() + MAP_AFTER)

    def on_sensors(self, msg):
        sensors = json.loads(msg.data)
        self.note("sensors", sensors)
        self.battery.add(sensors.get("battery"))
        self.max_steer = (sensors.get("cal") or {}).get("max_steer", self.max_steer)

    def on_explorer(self, msg):
        if self.goal and msg.data == "goal is ({:.2f}, {:.2f})".format(*self.goal):
            self.goal_sent = False
        self.say(msg.data)

    def on_map(self, msg):
        self.map = msg
        self.map_count += 1

    def on_scan(self, msg):
        self.note("scan", scan_points(msg.ranges, msg.angle_min, msg.angle_increment))

    def on_imu(self, msg):
        q, w, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
        self.note("imu", {
            "roll": math.degrees(math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x ** 2 + q.y ** 2))),
            "pitch": math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))),
            "yaw": math.degrees(yaw_of(q)), "rate": math.degrees(w.z),
            "accel": math.sqrt(a.x ** 2 + a.y ** 2 + a.z ** 2)})

    def on_path(self, msg):
        self.path = [[round(p.pose.position.x, 3), round(p.pose.position.y, 3)] for p in msg.poses]

    def pose(self):
        try:
            stamped = self.tf.lookup_transform("map", "base_link", rclpy.time.Time())
        except TransformException:
            return None
        t = stamped.transform
        return [t.translation.x, t.translation.y, yaw_of(t.rotation)]

    def tick(self):
        """10 Hz: repeat the driving command while the app keeps confirming it."""
        with self.lock:
            if not self.moving:
                return
            direction, steer, speed = self.command
            if direction and time.monotonic() - self.command_time < DRIVE_TIMEOUT:
                msg = Twist()
                msg.linear.x = direction * speed
                msg.angular.z = msg.linear.x * steer / steer_radius(self.max_steer)  # signed v: right in reverse too
                self.cmd_pub.publish(msg)
            else:
                self.halt()

    def halt(self):
        self.moving = False
        self.cmd_pub.publish(Twist())
        if self.mode == "manual":
            self.mode = "idle"

    # --- commands from the app (HTTP threads) ---

    def ready(self, need_map=False):
        if self.busy:
            raise ApiError(409, f"Palaukite: {self.busy}")
        if self.fresh("status", 2.0) is None:
            raise ApiError(409, "Roboto sistema išjungta. Pirma ją įjunkite.")
        if need_map and (self.map is None or self.pose() is None):
            raise ApiError(409, "Žemėlapis dar neparuoštas")

    def stop(self):
        with self.lock:
            self.stopped_at = time.monotonic()
            self.command = (0, 0.0, 0.0)
            child = self.child
            if child is not None:
                self.kill(child)
                self.mode = "idle"
                self.path = []
                self.say("stopped from the app")
            self.halt()

    @staticmethod
    def kill(child):
        # SIGKILL, not SIGTERM: planning can block explorer_node for half a minute
        try:
            os.killpg(child.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass

    def drive(self, direction, steer, speed):
        with self.lock:
            if direction == 0:
                if self.moving:
                    self.halt()
                return
            if self.child is not None:
                raise ApiError(409, "Robotas važiuoja pats. Pirma jį sustabdykite.")
            if time.monotonic() - self.stopped_at < AFTER_STOP:
                return
            self.ready()
            self.command, self.command_time = (direction, steer, speed), time.monotonic()
            self.moving, self.mode = True, "manual"

    def launch(self, mode, *params):
        """Run explorer_node with the given parameters."""
        with self.lock:
            if self.child is not None:
                raise ApiError(409, "Robotas jau važiuoja. Pirma jį sustabdykite.")
            self.ready(need_map=True)
            self.halt()
            self.aim(*CAMERA_REST)
            self.camera.reserve(True)
            args = ["ros2", "run", "picarx_control", "explorer_node", "--ros-args",
                    "-p", "drive:=true", "-p", f"max_step:={self.longest:.2f}",
                    "-p", f"model_file:={RUNTIME / 'driving.json'}"]
            if self.active is not None:
                args += ["-p", f"known_file:={self.maps.file(self.active, 'known')}"]
            for param in params:
                args += ["-p", param]
            logs = RUNTIME / "logs"
            logs.mkdir(parents=True, exist_ok=True)
            try:
                with open(logs / "app_explorer.log", "w") as out:
                    self.child = subprocess.Popen(args, stdout=out, stderr=subprocess.STDOUT,
                                                  stdin=subprocess.DEVNULL, start_new_session=True)
            except OSError as error:
                self.camera.reserve(False)
                raise ApiError(500, f"Nepavyko paleisti: {error}")
            self.mode, self.path = mode, []
            threading.Thread(target=self.watch, args=(self.child,), daemon=True).start()

    def watch(self, child):
        code = child.wait()
        with self.lock:
            self.child = None
            self.cmd_pub.publish(Twist())
            self.camera.reserve(False)
            self.path = []
            missed = self.mode == "goal" and self.goal_sent and code == 0
            if self.mode == "goal" and not missed and any(text.startswith("arrived") for _, text in list(self.log)[-3:]):
                self.goal = None
            if code not in (0, -signal.SIGKILL):
                self.error = f"explorer_node baigė darbą su klaida ({code})"
            self.mode = "idle"
            if missed:  # the goal was changed just as the old one was reached
                try:
                    self.start("goal", GOAL_STEPS)
                except ApiError as error:
                    self.error = error.text

    def turn(self, degrees):
        self.launch("turn", f"turn_deg:={degrees:.1f}", "turn_tolerance_deg:=7.0", "camera:=false")

    def start(self, what, steps):
        if what == "explore":
            self.launch("explore", f"max_steps:={steps}")
            return
        if self.goal is None:
            raise ApiError(409, "Pirma pažymėkite tikslą žemėlapyje")
        x, y = self.goal
        self.send_goal()  # replaces the latched goal of an earlier run
        self.launch("goal", f"goal_x:={x:.3f}", f"goal_y:={y:.3f}", f"max_steps:={GOAL_STEPS}")

    def set_step(self, metres):
        """Longest step from now on, also while it is driving."""
        with self.lock:
            self.longest = metres
            self.step_pub.publish(Float32(data=metres))

    def send_goal(self):
        self.goal_sent = True
        self.goal_pub.publish(Point(x=self.goal[0], y=self.goal[1]))

    def set_goal(self, goal, go=False):
        """Mark a goal or remove it (None). With go, drive there, whatever it was doing."""
        if goal is None:
            if self.mode == "goal":
                raise ApiError(409, "Robotas važiuoja į tikslą. Pirma jį sustabdykite.")
        else:
            grid = self.map
            if grid is None:
                raise ApiError(409, "Nėra aktyvaus žemėlapio")
            info = grid.info
            goal = free_goal(grid.data, info.width, info.height, info.resolution,
                             (info.origin.position.x, info.origin.position.y), goal)
        with self.lock:
            self.goal = goal
            if goal is not None and self.mode == "goal":
                self.send_goal()  # it turns to the new goal after the current short step
                return
        if goal is None or not go:
            return
        if self.child is not None:  # exploring or turning
            self.stop()
            end = time.monotonic() + 3
            while self.child is not None and time.monotonic() < end:
                time.sleep(0.05)
        self.start("goal", GOAL_STEPS)

    def background(self, title, job):
        """One long job at a time; the app sees its title, then the error if it fails."""
        with self.lock:
            if self.busy:
                raise ApiError(409, f"Palaukite: {self.busy}")
            if self.child is not None:
                raise ApiError(409, "Robotas važiuoja. Pirma jį sustabdykite.")
            self.halt()
            self.busy, self.error = title, ""

        def work():
            try:
                with self.save_lock:
                    job()
            except Exception as error:
                self.error = getattr(error, "text", None) or str(error)
            finally:
                self.busy = ""
        threading.Thread(target=work, daemon=True).start()

    def script(self, name, *args, timeout=120):
        try:
            done = subprocess.run([str(RUNTIME / "scripts" / name), *args], stdin=subprocess.DEVNULL,
                                  stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=timeout)
        except (OSError, subprocess.TimeoutExpired) as error:
            raise ApiError(500, f"{name}: {error}")
        return done.returncode, done.stdout.decode(errors="replace").strip()

    def forget(self):
        self.map, self.active, self.goal, self.path = None, None, None, []
        self.lost = self.carried = False
        self.slam_paused = None
        self.seen.clear()
        self.tf.clear()

    @staticmethod
    def ask(client, request, timeout=3.0):
        """Service answer, or None. Not for the ROS thread."""
        if not client.service_is_ready():
            return None
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            client.remove_pending_request(future)
            return None
        return future.result() if future.exception() is None else None

    def pause_slam(self, pause):
        """The service only toggles, so look at the present state first."""
        with self.slam_lock:
            for _ in range(3):
                request = self.param_client.srv_type.Request(names=["paused_new_measurements"])
                answer = self.ask(self.param_client, request)
                if answer is None or not answer.values:
                    self.slam_paused = None
                    return False
                self.slam_paused = answer.values[0].bool_value
                if self.slam_paused == pause:
                    return True
                self.ask(self.pause_client, self.pause_client.srv_type.Request())
            return False

    def map_gate(self):
        """Only a robot driving on its own wheels changes the map."""
        while True:
            time.sleep(0.1)
            try:
                pause = time.monotonic() > self.map_until
                if self.map is not None and self.slam_paused != pause:
                    if not self.pause_slam(pause):
                        time.sleep(1)
            except Exception as error:
                self.get_logger().warning(f"slam_toolbox not paused: {error}")
                time.sleep(1)

    def on_disk(self):
        self.driven = False
        self.kept, self.kept_at, self.changed = self.pose(), time.monotonic(), False

    def watch_lifting(self):
        """A robot carried by hand gets lost: SLAM sees no movement. True while that lasts."""
        now, sensors = time.monotonic(), self.fresh("sensors", 2.5) or {}
        just_drove = now < self.map_until + 2.5
        if self.lifting.in_air(sensors.get("gray"), (sensors.get("cal") or {}).get("floor", 200), just_drove):
            self.in_air += 1
            # an edge being climbed can hide the floor for a moment
            if self.in_air >= (4 if self.child else 2) and not self.carried:
                self.carried = True
                self.stop()
                self.say("Robotas pakeltas: pastačius jis ieškos savo vietos iš naujo")
            self.down_since = now
        else:
            self.in_air = 0
        if self.carried and not self.in_air and now - self.down_since > 3 and not self.busy \
                and not self.child and not self.moving:
            self.carried = False
            if self.active is None:
                self.say("Robotas buvo pakeltas: neišsaugotas žemėlapis gali būti netikslus")
            else:
                self.background("ieškoma vietos pastačius robotą", self.find_again)
        return self.carried

    def true_place(self):
        """Place in the active map as last saved, or None when it is not certain."""
        points = self.fresh("scan", 1.0)
        found = None if points is None else locate.locate(self.maps.grid(self.active), points)
        return found if found and found[2] else None

    def find_again(self):
        found = self.true_place()
        if found is None:
            self.lost = True
            self.say("Vieta žemėlapyje nerasta. Nurodykite ją valdymo lange; iki tol pataisymai neįsimenami")
            return
        self.load_map(self.active, found[0])
        self.say(f"Vieta nustatyta iš naujo (sutampa {found[1]:.0%})")

    def keeper(self):
        """Write what the robot corrected while driving back to the saved map in use."""
        while True:
            time.sleep(1)
            try:
                pose, now = self.pose(), time.monotonic()
                if self.watch_lifting():
                    continue
                if self.active is None or pose is None or self.busy:
                    continue
                if self.kept is None:
                    self.kept = pose
                if self.driven and locate.apart_by(pose, self.kept, 0.10, 0.2):
                    self.changed = True
                if self.rest is None or self.moving or self.child or locate.apart_by(pose, self.rest, 0.02, 0.05):
                    self.rest, self.rest_since = pose, now
                if self.changed and (now - self.rest_since > KEEP_AFTER or now - self.kept_at > KEEP_EVERY):
                    self.keep_changes()
            except Exception as error:
                self.get_logger().warning(f"map not updated: {error}")
                self.on_disk()  # try again after the next drive

    def keep_changes(self):
        with self.save_lock:
            name, pose = self.active, self.pose()
            if name is None or pose is None or not self.changed or self.lost or self.carried or self.fresh("status", 2.0) is None:
                return
            found = self.true_place()
            if found and locate.apart(found[0], pose):  # e.g. it was carried or slipped
                self.lost = True
                self.say(f"Robotas pasiklydo, žemėlapio „{name}“ pataisymai neįsiminti")
                if self.child is None and not self.moving and not self.busy:
                    self.load_map(name, found[0])
                    self.say(f"Vieta nustatyta iš naujo (sutampa {found[1]:.0%})")
                return
            folder = self.maps.folder / ".corrected"
            folder.mkdir(exist_ok=True)
            code, output = self.script("save_explorer_map.sh", ".corrected/map")
            if code:
                raise RuntimeError(output)
            corrected = MapStore(folder)
            here = (0.0, 0.0, 0.0)
            if locate.same_place(corrected.grid("map"), here, self.maps.grid(name), here):
                corrected.save_pose("map", pose)
                self.maps.update(name, folder)
                self.say(f"Žemėlapio „{name}“ pataisymai įsiminti")
            else:
                self.say(f"Žemėlapio „{name}“ pataisymai neįsiminti: jis per daug pasikeitė, patikrinkite roboto vietą")
            self.on_disk()

    def reboot(self):
        """Stop, keep the map changes and restart the robot's computer."""
        self.stop()
        end = time.monotonic() + 3
        while self.child is not None and time.monotonic() < end:
            time.sleep(0.05)

        def job():
            self.keep_changes()
            done = subprocess.run(["sudo", "-n", "/usr/bin/systemctl", "reboot"], stdin=subprocess.DEVNULL,
                                  capture_output=True, text=True, timeout=30)
            if done.returncode:
                raise ApiError(500, "Perkrauti neleidžiama. Vieną kartą paleiskite robote "
                                    "~/robot_runtime/scripts/allow_app_reboot.sh")
            time.sleep(60)  # stay "busy" until the computer goes down
        self.background("robotas perkraunamas (apie 2 min.)", job)

    def calibrate(self, what, value):
        self.ready()
        if self.mode != "idle":
            raise ApiError(409, "Kalibruoti galima tik robotui stovint")
        self.calibrate_pub.publish(String(data=json.dumps({"what": what, "value": value})))

    def check_battery(self):
        """Ten seconds of standing still; base_node keeps reading as always."""
        self.ready()
        if self.mode != "idle":
            raise ApiError(409, "Akumuliatorių galima tikrinti tik robotui stovint")

        def job():
            self.battery_check = None
            self.battery_check = {**self.battery.check(), "time": int(time.time())}
        self.background("tikrinamas akumuliatorius (apie 10 s)", job)

    def wait_for_clock(self):
        """After a power cut the clock is hours behind; its jump crashes slam_toolbox."""
        if CLOCK_SET.exists():
            return
        title, self.busy = self.busy, "laukiama tikslaus laiko iš interneto (iki 1 min.)"
        end = time.monotonic() + CLOCK_WAIT
        while not CLOCK_SET.exists():
            if time.monotonic() > end:
                self.say("Tikslus laikas negautas: jei jis pasikeis vėliau, sistemą reikės įjungti iš naujo")
                break
            time.sleep(0.5)
        else:
            time.sleep(1)
        self.busy = title

    def start_stack(self):
        self.wait_for_clock()
        self.keep_changes()
        self.script("stop_explorer_mapping.sh")  # or its last messages would look new
        self.forget()
        self.map_until = time.monotonic() + 120  # the first scan makes the map
        self.script("start_explorer_mapping.sh")
        end = time.monotonic() + 40
        while time.monotonic() < end:
            if self.fresh("status", 2.0) is not None and self.map is not None:
                self.map_until = time.monotonic() + 3
                return
            time.sleep(0.5)
        missing = "varikliai (base_node)" if self.fresh("status", 2.0) is None else "žemėlapis (slam_toolbox)"
        raise ApiError(500, f"Sistema paleista ne visa, neatsako: {missing}")

    def stop_stack(self):
        self.keep_changes()
        self.script("stop_explorer_mapping.sh")
        self.forget()

    def system(self, on):
        if on and self.fresh("status", 2.0) is not None:
            raise ApiError(409, "Sistema jau įjungta")
        if on:
            self.background("įjungiama roboto sistema (iki 1 min.)", self.start_and_locate)
        else:
            self.background("išjungiama roboto sistema", self.stop_stack)

    def start_and_locate(self):
        """Start and find the robot in the last used map, else in another saved one.

        If none fits, the empty map just started stays in use. The robot stands still.
        """
        self.start_stack()
        end = time.monotonic() + 10
        while (points := self.fresh("scan", 1.0)) is None and time.monotonic() < end:
            time.sleep(0.2)
        if points is None:
            raise ApiError(500, "Lidaras neatsako, todėl vieta žemėlapyje nenustatyta")
        self.busy = "ieškoma roboto vietos išsaugotuose žemėlapiuose"
        names = [m["name"] for m in self.maps.list() if m["usable"]]
        last = self.maps.last()
        if last in names:
            names.remove(last)
            names.insert(0, last)
        found = []
        for i, name in enumerate(names):
            try:
                grid = self.maps.grid(name)
                found.append((grid, locate.locate(grid, points)))
            except (OSError, ValueError) as error:
                self.get_logger().warning(f"map {name}: {error}")
                found.append((None, None))
            if (i == 0 and name == last) or i == len(names) - 1:
                best = locate.choose(found)
                if best is not None:
                    pose, score, _ = found[best][1]
                    self.load_map(names[best], pose)
                    self.say(f"Vieta rasta žemėlapyje „{names[best]}“ (sutampa {score:.0%})")
                    return
        self.say("Išsaugotuose žemėlapiuose vieta nerasta, pradėtas naujas žemėlapis")

    def start_after_boot(self):
        """Robot just switched on: get ready without being asked. Nothing here drives."""
        time.sleep(3)
        if float(Path("/proc/uptime").read_text().split()[0]) < BOOTED and self.fresh("status", 2.0) is None:
            try:
                self.system(True)
            except ApiError as error:
                self.get_logger().warning(error.text)

    def new_map(self, steps=None):
        """Start an empty map; with steps, then explore by itself to fill it."""
        asked = time.monotonic()

        def job():
            self.start_stack()
            if steps is None:
                return
            end = time.monotonic() + 10
            while self.pose() is None and time.monotonic() < end:
                time.sleep(0.2)
            with self.lock:
                if self.stopped_at > asked:  # STOP while the system was starting
                    return
                self.busy = ""
                self.start("explore", steps)
        self.background("pradedamas naujas žemėlapis (iki 1 min.)", job)

    def save_map(self, name):
        self.ready(need_map=True)

        def job():
            pose = self.pose()
            code, output = self.script("save_explorer_map.sh", name)
            if code:
                raise ApiError(500, f"Neišsaugota: {output}")
            if pose:
                self.maps.save_pose(name, pose)
            self.active = name
            self.maps.set_last(name)
            self.on_disk()
        self.background(f"išsaugomas žemėlapis „{name}“", job)

    def activate_map(self, name, pose):
        def job():
            if self.fresh("status", 2.0) is None or self.map is None:
                self.start_stack()
            if name != self.active:  # the same map again: its last changes are not wanted
                self.keep_changes()
            self.active = None
            self.load_map(name, pose)
        self.background(f"įkeliamas žemėlapis „{name}“", job)

    def delete_map(self, name):
        with self.lock:  # no job can start meanwhile
            if self.busy:
                raise ApiError(409, f"Palaukite: {self.busy}")
            if name == self.active:
                raise ApiError(409, "Šis žemėlapis dabar naudojamas. Pirma pasirinkite kitą.")
            self.maps.delete(name)
        self.say(f"Žemėlapis „{name}“ ištrintas")

    def load_map(self, name, pose):
        from slam_toolbox.srv import DeserializePoseGraph
        client = self.create_client(DeserializePoseGraph, "/slam_toolbox/deserialize_map")
        try:
            if not client.wait_for_service(timeout_sec=10):
                raise ApiError(500, "slam_toolbox neatsako")
            request = DeserializePoseGraph.Request()
            request.filename = str(self.maps.folder / name)
            request.match_type = DeserializePoseGraph.Request.START_AT_GIVEN_POSE
            p = request.initial_pose
            p.x, p.y, p.theta = (float(v) for v in pose)
            self.map_until = time.monotonic() + 90  # the first scan places the robot
            self.pause_slam(False)
            done = threading.Event()
            future = client.call_async(request)
            future.add_done_callback(lambda _: done.set())
            if not done.wait(60) or future.exception() is not None:
                raise ApiError(500, "Žemėlapio įkelti nepavyko")
            if getattr(future.result(), "result", 0) not in (0, None):
                raise ApiError(500, "slam_toolbox negalėjo perskaityti žemėlapio")
        finally:
            self.destroy_client(client)
        self.goal = None
        self.lost = False
        self.active = name
        self.maps.set_last(name)
        count, end = self.map_count, time.monotonic() + 15
        while self.map_count < count + 2 and time.monotonic() < end:  # let the picture catch up
            time.sleep(0.2)
        self.map_until = time.monotonic() + 1
        self.on_disk()

    def aim(self, pan, tilt):
        if self.mode not in ("idle", "manual"):
            raise ApiError(409, "Kol robotas važiuoja pats, kamera turi žiūrėti tiesiai")
        self.aimed = [pan, tilt]
        self.aim_pub.publish(Vector3(x=float(pan), y=float(tilt)))

    def camera_frame(self, after):
        return self.camera.frame(after)

    def photo(self):
        return self.camera.photo()

    def map_picture(self):
        grid = self.map
        if grid is None:
            raise ApiError(404, "Žemėlapio dar nėra")
        data = np.array(grid.data, dtype=np.int16).reshape(grid.info.height, grid.info.width)
        image = np.where(data < 0, 205, np.where(data > 50, 0, 254)).astype(np.uint8)
        return png(image[::-1].tobytes(), grid.info.width, grid.info.height)

    def state(self):
        pose, points, grid = self.pose(), self.fresh("scan", 1.5), self.map
        on = self.fresh("status", 2.0) is not None
        scan, near = [], {"front": None, "back": None}
        if points is not None and len(points):
            for key, direction in (("front", 1), ("back", -1)):
                distance = clearance(points, direction)
                near[key] = round(distance, 2) if math.isfinite(distance) else None
            if pose is not None:
                c, s = math.cos(pose[2]), math.sin(pose[2])
                xy = points[::max(1, len(points) // 240)] @ np.array([[c, s], [-s, c]]) + pose[:2]
                scan = np.round(xy, 2).tolist()
        return {
            "on": on, "busy": self.busy, "error": self.error, "mode": self.mode,
            "status": self.fresh("status", 2.0), "log": list(self.log),
            "pose": [round(v, 3) for v in pose] if pose and on else None,
            "goal": self.goal, "path": self.path, "scan": scan,
            "active": self.active,
            "map": None if grid is None else {
                "id": self.map_count, "resolution": grid.info.resolution,
                "origin": [grid.info.origin.position.x, grid.info.origin.position.y],
                "width": grid.info.width, "height": grid.info.height},
            "battery_check": self.battery_check,
            "voice": self.voice.state(),
            "camera": self.aimed, "step": round(self.longest * 100),
            "sensors": {**(self.fresh("sensors", 5.0) or {}), **near, "imu": self.fresh("imu"),
                        "points": 0 if points is None else len(points), "cpu": cpu_temperature(),
                        "load": round(os.getloadavg()[0], 2)},
        }

    def close(self):
        if self.child is not None:
            self.kill(self.child)
        self.camera.stop()
        self.voice.close()
        if rclpy.ok():
            self.cmd_pub.publish(Twist())


def cpu_temperature():
    try:
        return round(int(Path("/sys/class/thermal/thermal_zone0/temp").read_text()) / 1000, 1)
    except (OSError, ValueError):
        return None


def access_key():
    """Made once, readable only by the robot's user."""
    path = RUNTIME / "app_key"
    if path.exists():
        key = path.read_text().strip()
        if key:
            return key
    path.parent.mkdir(parents=True, exist_ok=True)
    key = "".join(secrets.choice("abcdefghjkmnpqrstuvwxyz23456789") for _ in range(12))
    with os.fdopen(os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600), "w") as f:
        f.write(key + "\n")
    return key


def main(args=None):
    rclpy.init(args=args)
    node = AppServer()
    port = node.declare_parameter("port", 8090).value
    server = make_server(node, node.maps, access_key(), port=port)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    threading.Thread(target=node.start_after_boot, daemon=True).start()
    node.get_logger().info(f"app server on port {port}")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        server.server_close()
        node.destroy_node()
        rclpy.try_shutdown()
