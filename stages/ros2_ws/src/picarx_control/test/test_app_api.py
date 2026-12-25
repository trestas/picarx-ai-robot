import http.client
import io
import json
import threading
import zipfile

import pytest
from picarx_control import app_api as api

KEY = "secret"
YAML = "image: old.pgm\nresolution: 0.050\norigin: [-1.5, 2, 0]\n"
PGM = b"P5\n# made by map_saver\n3 2\n255\n" + bytes([0, 205, 254, 254, 254, 0])


class Backend:
    def __init__(self):
        self.calls = []

    def __getattr__(self, name):
        return lambda *args: self.calls.append((name, *args))

    def state(self):
        return {"on": True}

    def photo(self):
        return b"jpeg"


@pytest.fixture
def robot(tmp_path):
    backend, maps = Backend(), api.MapStore(tmp_path / "maps")
    server = api.make_server(backend, maps, KEY, "127.0.0.1", 0)
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def call(method, path, body=None, key=KEY):
        c = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=5)
        if body is not None and not isinstance(body, bytes):
            body = json.dumps(body).encode()
        c.request(method, path, body, {"Authorization": "Bearer " + key})
        r = c.getresponse()
        data = r.read()
        c.close()
        return r.status, data
    call.backend, call.maps = backend, maps
    yield call
    server.shutdown()
    server.server_close()


def archive(**files):
    out = io.BytesIO()
    with zipfile.ZipFile(out, "w") as z:
        for name, data in files.items():
            z.writestr(name.replace("__", "."), data)
    return out.getvalue()


def test_key_is_required(robot):
    assert robot("GET", "/api/state", key="wrong")[0] == 401
    assert robot("POST", "/api/stop", {}, key="")[0] == 401
    assert robot("GET", "/api/hello", key="")[0] == 200
    assert robot.backend.calls == []


def test_commands_reach_the_robot(robot):
    assert robot("POST", "/api/drive", {"dir": -1, "steer": 0.5, "speed": 0.2})[0] == 200
    assert robot("POST", "/api/turn", {"deg": -45})[0] == 200
    assert robot("POST", "/api/goal", {"x": 1, "y": -2})[0] == 200
    assert robot("POST", "/api/goal", {})[0] == 200
    assert robot("POST", "/api/stop", {})[0] == 200
    assert robot.backend.calls == [("drive", -1, 0.5, 0.2), ("turn", -45.0), ("set_goal", (1.0, -2.0)),
                                   ("set_goal", None), ("stop",)]


@pytest.mark.parametrize("path, body", [
    ("/api/drive", {"dir": 1, "speed": 2.0}), ("/api/drive", {"dir": 1, "steer": float("nan")}),
    ("/api/drive", {"dir": "1"}), ("/api/turn", {"deg": 5}), ("/api/turn", {}),
    ("/api/start", {"what": "dance"}), ("/api/maps/save", {"name": "../x"}),
    ("/api/maps/save", {"name": "-rf"}), ("/api/drive", b"[1]"), ("/api/drive", b"{")])
def test_bad_commands_are_refused(robot, path, body):
    assert robot("POST", path, body)[0] == 400
    assert robot.backend.calls == []


def test_map_upload_list_and_download(robot):
    good = archive(old__pgm=PGM, old__yaml=YAML, old__posegraph="p", old__data="d")
    assert robot("PUT", "/api/maps/flat.zip", good)[0] == 200
    found = json.loads(robot("GET", "/api/maps")[1])["maps"][0]
    assert (found["name"], found["origin"], found["width"], found["usable"]) == ("flat", [-1.5, 2.0], 3, True)
    assert "image: flat.pgm" in robot.maps.file("flat", "yaml").read_text()
    assert robot("GET", "/api/maps/flat.png")[1].startswith(b"\x89PNG")
    status, packed = robot("GET", "/api/maps/flat.zip")
    assert status == 200
    assert robot("PUT", "/api/maps/copy.zip", packed)[0] == 200
    assert robot("PUT", "/api/maps/flat.zip", good)[0] == 409  # never overwrites
    assert robot("POST", "/api/maps/activate", {"name": "flat", "pose": {"x": 1, "y": 2, "yaw": 3}})[0] == 200
    assert robot.backend.calls == [("activate_map", "flat", [1.0, 2.0, 3.0])]


@pytest.mark.parametrize("data", [
    b"not a zip", archive(a__yaml=YAML), archive(a__pgm=PGM[:-2], a__yaml=YAML),
    archive(a__pgm=PGM, a__yaml="x"), archive(a__pgm=PGM, a__yaml=YAML, evil__sh="rm")])
def test_broken_uploads_leave_nothing(robot, data):
    assert robot("PUT", "/api/maps/bad.zip", data)[0] == 400
    assert list(robot.maps.folder.iterdir()) == []


def test_picture_only_map_cannot_be_activated(robot):
    assert robot("PUT", "/api/maps/pic.zip", archive(a__pgm=PGM, a__yaml=YAML))[0] == 200
    assert robot("POST", "/api/maps/activate", {"name": "pic"})[0] == 409


def test_saved_pose_is_the_default(robot):
    robot("PUT", "/api/maps/m.zip", archive(a__pgm=PGM, a__yaml=YAML, a__posegraph="p", a__data="d"))
    robot.maps.save_pose("m", (0.5, -1, 0.1))
    robot("POST", "/api/maps/activate", {"name": "m"})
    assert robot.backend.calls == [("activate_map", "m", [0.5, -1.0, 0.1])]
