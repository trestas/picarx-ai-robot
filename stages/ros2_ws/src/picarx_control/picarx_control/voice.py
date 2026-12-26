"""The voice worker as app_server_node sees it: a child process and what it last reported."""
import json
import subprocess
import threading
import time
from collections import deque
from pathlib import Path

from picarx_control.app_api import ApiError

PYTHON = Path.home() / "robot_runtime" / "voice" / "venv" / "bin" / "python"
WORKER = Path(__file__).with_name("voice_worker.py")


class Voice:
    def __init__(self, command=(str(PYTHON), str(WORKER)), log=None):
        self.command, self.log_path = list(command), log
        self.lock = threading.RLock()
        self.process = None
        self.listening, self.repeat = False, False
        self.status, self.partial, self.error = "off", "", ""
        self.lines = deque(maxlen=30)  # [id, time, "heard"|"said", text, command]
        self.count = int(time.time())

    def state(self):
        with self.lock:
            return {"listening": self.listening, "repeat": self.repeat, "state": self.status,
                    "partial": self.partial, "error": self.error, "lines": list(self.lines)}

    def request(self, listen=None, repeat=None, say=None):
        with self.lock:
            if repeat is not None:
                self.repeat = repeat
            if listen is not None:
                self.listening = listen
            running = self.process is not None and self.process.poll() is None
            if not running:
                if not (self.listening or say):
                    self.status = "off"
                    return
                self.start()
            self.error = ""
            message = {"listen": self.listening, "repeat": self.repeat}
            if say:
                message["say"] = say
            try:
                self.process.stdin.write(json.dumps(message) + "\n")
                self.process.stdin.flush()
            except OSError as error:
                raise ApiError(500, f"Balso programa neatsako: {error}")

    def start(self):
        out = open(self.log_path, "w") if self.log_path else subprocess.DEVNULL
        try:
            self.process = subprocess.Popen(self.command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                            stderr=out, text=True, encoding="utf-8")
        except OSError as error:
            self.listening = False
            raise ApiError(500, f"Balso programa neįdiegta: {error}")
        finally:
            if out is not subprocess.DEVNULL:
                out.close()
        threading.Thread(target=self.read, args=(self.process,), daemon=True).start()

    def read(self, process):
        for line in process.stdout:
            try:
                event = json.loads(line)
                self.note(event)
            except (ValueError, KeyError, TypeError):
                pass  # a library printing something of its own
        code = process.wait()
        with self.lock:
            if self.process is process:
                self.process, self.listening, self.status, self.partial = None, False, "off", ""
                if code:
                    self.error = f"Balso programa baigė darbą su klaida ({code})"

    def note(self, event):
        with self.lock:
            kind = event["kind"]
            if kind == "state":
                self.status = event["state"]
                if self.status in ("listening", "off"):
                    self.partial = ""
            elif kind == "partial":
                self.partial = event["text"]
            elif kind == "error":
                self.error = event["text"]
            elif kind in ("heard", "said"):
                self.partial = ""
                if event["text"]:
                    self.count += 1
                    self.lines.append([self.count, int(time.time()), kind, event["text"],
                                       event.get("command")])

    def close(self):
        with self.lock:
            if self.process and self.process.poll() is None:
                self.process.kill()
