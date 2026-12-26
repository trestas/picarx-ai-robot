"""HTTP API for the Android app: routing, access key, map files. No ROS imports.

The robot itself is a `backend` object, see app_server_node.py. Error texts are shown
to the user as is.
"""
import hmac
import json
import math
import os
import re
import shutil
import struct
import tempfile
import threading
import zipfile
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

NAME = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_-]{0,59}")
# json: where the robot stood when saving; known: floor it has driven over (tracking.py)
PARTS = ("pgm", "yaml", "posegraph", "data", "json", "known")
MAX_JSON = 64 * 1024
MAX_UPLOAD = 300 * 1024 * 1024
MAX_UNPACKED = 1024 * 1024 * 1024


class ApiError(Exception):
    def __init__(self, status, text):
        super().__init__(text)
        self.status, self.text = status, text


def png(rows, width, height):
    """Greyscale PNG from bytes, top row first."""
    def chunk(kind, data):
        return (struct.pack(">I", len(data)) + kind + data
                + struct.pack(">I", zlib.crc32(kind + data)))
    raw = b"".join(b"\0" + rows[i * width:(i + 1) * width] for i in range(height))
    return (b"\x89PNG\r\n\x1a\n"
            + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


def read_pgm(path):
    """Binary PGM -> (pixels, width, height)."""
    data = Path(path).read_bytes()
    head = re.match(rb"P5\s+(?:#[^\n]*\n\s*)*(\d+)\s+(?:#[^\n]*\n\s*)*(\d+)\s+(\d+)\s", data)
    if not head or int(head.group(3)) > 255:
        raise ValueError("not an 8-bit PGM")
    width, height = int(head.group(1)), int(head.group(2))
    pixels = data[head.end():head.end() + width * height]
    if len(pixels) != width * height:
        raise ValueError("PGM is cut short")
    return pixels, width, height


def read_map_yaml(text):
    """The two fields the app needs, without a YAML dependency."""
    resolution = re.search(r"^resolution:\s*([-+.\deE]+)", text, re.M)
    origin = re.search(r"^origin:\s*\[([^\]]+)\]", text, re.M)
    if not resolution or not origin:
        raise ValueError("resolution or origin is missing")
    x, y = [float(v) for v in origin.group(1).split(",")[:2]]
    value = float(resolution.group(1))
    if not value > 0:
        raise ValueError("bad resolution")
    return value, [x, y]


def check_name(name):
    if not isinstance(name, str) or not NAME.fullmatch(name):
        raise ApiError(400, "Pavadinime galimos tik lotyniškos raidės, skaičiai, _ ir - (iki 60 ženklų)")
    return name


class MapStore:
    """Saved maps: <name>.pgm/.yaml (picture) and .posegraph/.data (to resume SLAM)."""

    def __init__(self, folder):
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=True)
        self.lock = threading.Lock()

    def file(self, name, part):
        return self.folder / f"{check_name(name)}.{part}"

    def exists(self, name):
        return any(self.file(name, part).exists() for part in PARTS)

    def must_be_new(self, name):
        if self.exists(name):
            raise ApiError(409, f"Žemėlapis „{name}“ jau yra. Pasirinkite kitą pavadinimą.")

    def resumable(self, name):
        return all(self.file(name, part).exists() for part in ("posegraph", "data"))

    def list(self):
        found = []
        for path in self.folder.glob("*.yaml"):
            name = path.stem
            if not NAME.fullmatch(name):
                continue
            try:
                resolution, origin = read_map_yaml(path.read_text())
                _, width, height = read_pgm(self.file(name, "pgm"))
            except (OSError, ValueError):
                continue
            size = sum(self.file(name, p).stat().st_size for p in PARTS if self.file(name, p).exists())
            found.append({"name": name, "resolution": resolution, "origin": origin,
                          "width": width, "height": height, "size": size,
                          "saved": int(path.stat().st_mtime), "usable": self.resumable(name)})
        return sorted(found, key=lambda m: -m["saved"])

    def picture(self, name):
        try:
            return png(*read_pgm(self.file(name, "pgm")))
        except (OSError, ValueError):
            raise ApiError(404, f"Žemėlapio „{name}“ nėra")

    def pose(self, name):
        """[x, y, yaw] of the robot when the map was saved, or None."""
        try:
            pose = json.loads(self.file(name, "json").read_text())["pose"]
            return [float(v) for v in pose][:3] if len(pose) >= 3 else None
        except (OSError, ValueError, KeyError, TypeError):
            return None

    def last(self):
        """Name of the last used map, or None."""
        try:
            return (self.folder / ".last").read_text().strip() or None
        except OSError:
            return None

    def set_last(self, name):
        (self.folder / ".last").write_text(check_name(name))

    def delete(self, name):
        with self.lock:
            if not self.exists(name):
                raise ApiError(404, f"Žemėlapio „{name}“ nėra")
            for part in sorted(PARTS, key=lambda p: p != "yaml"):  # yaml first: it makes it listed
                if self.file(name, part).exists():
                    self.file(name, part).unlink()
            if self.last() == name:
                (self.folder / ".last").unlink()

    def update(self, name, source):
        """Replace a map by a newer version of it, saved as map.* in the folder source."""
        new = MapStore(source)
        with self.lock:
            first = f"{name[:50]}_pradinis"
            if not self.exists(first):  # the map as it was before the first correction
                for part in sorted(PARTS, key=lambda p: p == "yaml"):
                    if self.file(name, part).exists():
                        shutil.copy2(self.file(name, part), self.file(first, part))
                self.rename_picture(first)
            new.file("map", "yaml").write_text(re.sub(
                r"^image:.*$", f"image: {name}.pgm", new.file("map", "yaml").read_text(), flags=re.M))
            for part in ("posegraph", "data", "pgm", "json", "yaml"):
                if new.file("map", part).exists():
                    os.replace(new.file("map", part), self.file(name, part))

    def rename_picture(self, name):
        path = self.file(name, "yaml")
        path.write_text(re.sub(r"^image:.*$", f"image: {name}.pgm", path.read_text(), flags=re.M))

    def grid(self, name):
        from picarx_control.locate import SavedMap  # needs scipy
        resolution, origin = read_map_yaml(self.file(name, "yaml").read_text())
        return SavedMap.from_picture(*read_pgm(self.file(name, "pgm")), resolution, origin)

    def save_pose(self, name, pose):
        self.file(name, "json").write_text(json.dumps({"pose": list(pose)}))

    def pack(self, name, out):
        files = [self.file(name, p) for p in PARTS if self.file(name, p).exists()]
        if not files:
            raise ApiError(404, f"Žemėlapio „{name}“ nėra")
        with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED, compresslevel=1) as z:
            for path in files:
                z.write(path, path.name)

    def unpack(self, name, archive):
        """Add an uploaded map. Entry names are ignored except for their extension."""
        check_name(name)
        with self.lock, tempfile.TemporaryDirectory(dir=self.folder, prefix=".upload-") as temp:
            self.must_be_new(name)
            try:
                with zipfile.ZipFile(archive) as z:
                    entries = {}
                    for info in z.infolist():
                        part = info.filename.rsplit(".", 1)[-1].lower()
                        if part not in PARTS or part in entries:
                            raise ApiError(400, "Faile yra ne tik vieno žemėlapio duomenys")
                        entries[part] = info
                    if sum(i.file_size for i in entries.values()) > MAX_UNPACKED:
                        raise ApiError(413, "Žemėlapis per didelis")
                    for part, info in entries.items():
                        with z.open(info) as src, open(Path(temp) / part, "wb") as dst:
                            shutil.copyfileobj(src, dst)
                read_pgm(Path(temp) / "pgm")
                text = (Path(temp) / "yaml").read_text()
                read_map_yaml(text)
            except (zipfile.BadZipFile, zlib.error, OSError, ValueError, RuntimeError, NotImplementedError):
                raise ApiError(400, "Tai ne žemėlapio failas (.zip) arba jis sugadintas")
            text, changed = re.subn(r"^image:.*$", f"image: {name}.pgm", text, flags=re.M)
            (Path(temp) / "yaml").write_text(text if changed else f"image: {name}.pgm\n{text}")
            for part in sorted(entries, key=lambda p: p == "yaml"):  # yaml last: it makes it listed
                os.replace(Path(temp) / part, self.file(name, part))


def number(body, key, low, high, default=None):
    value = body.get(key, default)
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not low <= value <= high:
        raise ApiError(400, f"Netinkama reikšmė: {key}")
    return float(value)


def read_pose(body):
    if body.get("pose") is None:
        return None
    pose = body["pose"]
    if not isinstance(pose, dict):
        raise ApiError(400, "Netinkama padėtis")
    return [number(pose, "x", -1000, 1000), number(pose, "y", -1000, 1000),
            number(pose, "yaw", -7, 7, 0.0)]


def post(backend, maps, path, body):
    """JSON commands. Returns a dict."""
    if path == "/api/stop":
        backend.stop()
    elif path == "/api/drive":
        backend.drive(int(number(body, "dir", -1, 1)), number(body, "steer", -1, 1, 0.0),
                      number(body, "speed", 0.10, 0.50, 0.12))
    elif path == "/api/turn":  # + = left
        degrees = number(body, "deg", -180, 180)
        if abs(degrees) < 10:
            raise ApiError(400, "Mažiausias posūkis – 10°")
        backend.turn(degrees)
    elif path == "/api/goal":
        if body.get("x") is None:
            backend.set_goal(None)
        else:
            backend.set_goal((number(body, "x", -1000, 1000), number(body, "y", -1000, 1000)),
                             body.get("go") is True)
    elif path == "/api/step":
        backend.set_step(number(body, "cm", 12, 60) / 100)
    elif path == "/api/start":
        if body.get("what") not in ("goal", "explore"):
            raise ApiError(400, "Netinkama reikšmė: what")
        backend.start(body["what"], int(number(body, "steps", 1, 500, 30)))
    elif path == "/api/system":
        backend.system(bool(body.get("on")))
    elif path == "/api/maps/save":
        name = check_name(body.get("name"))
        maps.must_be_new(name)
        backend.save_map(name)
    elif path == "/api/maps/activate":
        name = check_name(body.get("name"))
        if not maps.resumable(name):
            raise ApiError(409, "Šiame žemėlapyje nėra „slam_toolbox“ duomenų, todėl jį galima tik peržiūrėti")
        backend.activate_map(name, read_pose(body) or maps.pose(name) or [0.0, 0.0, 0.0])
    elif path == "/api/maps/delete":
        backend.delete_map(check_name(body.get("name")))
    elif path == "/api/maps/new":
        explore = body.get("explore") is True
        backend.new_map(int(number(body, "steps", 1, 500)) if explore else None)
    elif path == "/api/calibrate":
        what = body.get("what")
        if what not in ("pan", "tilt", "steer", "max_steer", "sonar", "balance", "swap", "wheel", "floor", "gyro", "reset"):
            raise ApiError(400, "Nežinomas kalibravimas")
        backend.calibrate(what, number(body, "value", -500, 500) if what not in ("floor", "gyro", "reset") else None)
    elif path == "/api/battery/check":
        backend.check_battery()
    elif path == "/api/reboot":
        backend.reboot()
    elif path == "/api/voice":
        listen, repeat, say = body.get("listen"), body.get("repeat"), body.get("say")
        if not all(v is None or isinstance(v, bool) for v in (listen, repeat)):
            raise ApiError(400, "Netinkama reikšmė: listen")
        if say is not None and not (isinstance(say, str) and 0 < len(say.strip()) <= 300):
            raise ApiError(400, "Tekstas turi būti nuo 1 iki 300 ženklų")
        backend.voice.request(listen=listen, repeat=repeat, say=say)
    elif path == "/api/camera/aim":
        backend.aim(number(body, "pan", -35, 35), number(body, "tilt", -35, 35))
    else:
        raise ApiError(404, "Nėra tokios komandos")
    return {"ok": True}


def free_goal(data, width, height, resolution, origin, goal, slack=0.15):
    """The goal, or the nearest free point if it hit a small gap in the scanned floor."""
    col = math.floor((goal[0] - origin[0]) / resolution)
    row = math.floor((goal[1] - origin[1]) / resolution)

    def value(c, r):
        return data[r * width + c] if 0 <= c < width and 0 <= r < height else -1
    if value(col, row) > 50:
        raise ApiError(400, "Čia siena arba kliūtis. Pasirinkite laisvą vietą.")
    if value(col, row) >= 0:
        return goal
    reach = int(slack / resolution + 1e-6)
    near = [(math.hypot(c, r), c, r) for c in range(-reach, reach + 1) for r in range(-reach, reach + 1)
            if math.hypot(c, r) <= reach and 0 <= value(col + c, row + r) <= 50]
    if not near:
        raise ApiError(400, "Ši vieta dar neištirta. Pasirinkite šviesų plotą.")
    _, c, r = min(near)
    return (origin[0] + (col + c + 0.5) * resolution, origin[1] + (row + r + 0.5) * resolution)


def make_server(backend, maps, token, host="0.0.0.0", port=8090):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        timeout = 30
        disable_nagle_algorithm = True

        def log_message(self, *args):
            pass

        def send(self, status, body, kind="application/json", headers=()):
            if not isinstance(body, bytes):
                body = json.dumps(body, ensure_ascii=False, allow_nan=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            for key, value in headers:
                self.send_header(key, value)
            self.end_headers()
            self.wfile.write(body)

        def handle_api(self, action):
            url = urlsplit(self.path)
            try:
                if url.path != "/api/hello":
                    given = self.headers.get("Authorization", "")
                    if not hmac.compare_digest(given.encode(), b"Bearer " + token.encode()):
                        raise ApiError(401, "Neteisingas prieigos raktas")
                action(url.path, parse_qs(url.query))
            except ApiError as error:
                self.close_connection = True  # part of the body may be unread
                self.send(error.status, {"error": error.text}, headers=[("Connection", "close")])
            except (ConnectionError, TimeoutError):
                self.close_connection = True
            except Exception as error:
                self.close_connection = True
                self.send(500, {"error": f"Roboto klaida: {error}"}, headers=[("Connection", "close")])

        def length(self, limit):
            try:
                size = int(self.headers["Content-Length"])
            except (TypeError, ValueError):
                raise ApiError(411, "Nenurodytas dydis")
            if not 0 <= size <= limit:
                raise ApiError(413, "Per daug duomenų")
            return size

        def do_GET(self):
            self.handle_api(self.get)

        def do_POST(self):
            self.handle_api(self.run_command)

        def do_PUT(self):
            self.handle_api(self.upload)

        def get(self, path, query):
            if path == "/api/hello":
                self.send(200, {"robot": "PiCar-X", "api": 1})
            elif path == "/api/state":
                self.send(200, backend.state())
            elif path == "/api/map.png":
                self.send(200, backend.map_picture(), "image/png")
            elif path == "/api/camera.jpg":
                after = int(query.get("after", ["0"])[0] or 0)
                number_, frame = backend.camera_frame(after)
                self.send(200, frame, "image/jpeg", [("X-Frame", str(number_))])
            elif path == "/api/maps":
                self.send(200, {"maps": maps.list()})
            elif path.startswith("/api/maps/") and path.endswith(".png"):
                self.send(200, maps.picture(check_name(path[10:-4])), "image/png")
            elif path.startswith("/api/maps/") and path.endswith(".zip"):
                with tempfile.TemporaryFile() as out:
                    maps.pack(check_name(path[10:-4]), out)
                    size = out.tell()
                    out.seek(0)
                    self.send_response(200)
                    self.send_header("Content-Type", "application/zip")
                    self.send_header("Content-Length", str(size))
                    self.end_headers()
                    try:
                        shutil.copyfileobj(out, self.wfile)
                    except OSError:
                        self.close_connection = True
            else:
                raise ApiError(404, "Nėra tokio adreso")

        def run_command(self, path, query):
            raw = self.rfile.read(self.length(MAX_JSON))
            try:
                body = json.loads(raw or b"{}")
            except ValueError:
                body = None
            if not isinstance(body, dict):
                raise ApiError(400, "Netinkama užklausa")
            if path == "/api/photo":
                self.send(200, backend.photo(), "image/jpeg")
            else:
                self.send(200, post(backend, maps, path, body))

        def upload(self, path, query):
            if not (path.startswith("/api/maps/") and path.endswith(".zip")):
                raise ApiError(404, "Nėra tokio adreso")
            name = check_name(path[10:-4])
            maps.must_be_new(name)
            left = self.length(MAX_UPLOAD)
            with tempfile.TemporaryFile() as archive:
                while left:
                    block = self.rfile.read(min(left, 1 << 20))
                    if not block:
                        raise ApiError(400, "Siuntimas nutrūko")
                    archive.write(block)
                    left -= len(block)
                archive.seek(0)
                maps.unpack(name, archive)
            self.send(200, {"ok": True})

    server = ThreadingHTTPServer((host, port), Handler)
    server.daemon_threads = True
    return server
