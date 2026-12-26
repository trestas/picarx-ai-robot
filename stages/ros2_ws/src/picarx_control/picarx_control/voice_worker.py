#!/usr/bin/env python3
"""Lithuanian speech on the robot itself: microphone -> text, text -> speaker. No ROS.

Runs under the python of ~/robot_runtime/voice/venv (torch, transformers, piper), started
by app_server_node. Commands come as JSON lines on stdin, events leave as JSON lines on
stdout. It only reports what it hears; it never moves the robot.
"""
import json
import queue
import subprocess
import sys
import threading
import time
from collections import deque
from difflib import SequenceMatcher
from pathlib import Path

import numpy as np

ROOT = Path.home() / "robot_runtime" / "voice"
MODEL = "DeividasM/wav2vec2-large-xlsr-53-lithuanian"
VOICE = ROOT / "lt_LT-reginute1-medium.onnx"
MICROPHONE = "plughw:Device,0"   # the USB microphone, by name: card numbers can change
SPEAKER = "robothat"
RATE = 16000
FRAME = 480                      # samples, 30 ms
PARTIAL_EVERY = 2.0              # s of speech between texts shown while still talking
COMMAND_COST = 1.0               # measured: commands 0.1-0.7, other sentences 1.3 and more
COMMANDS = [
    "sustok", "stok", "važiuok pirmyn", "važiuok atgal", "pasisuk į kairę", "pasisuk į dešinę",
    "pasisuk į kairę devyniasdešimt laipsnių", "pasisuk į dešinę devyniasdešimt laipsnių",
    "apsisuk", "grįžk į pradžios tašką", "grįžk namo", "pradėk tyrinėti kambarį", "tyrinėk",
    "kiek liko baterijos", "kur tu esi", "nufotografuok", "išsaugok žemėlapį"]


class Segmenter:
    """Cuts a stream of 30 ms frames into phrases by loudness."""

    def __init__(self, quiet=23, longest=330, shortest=8):
        self.quiet, self.longest, self.shortest = quiet, longest, shortest  # frames
        self.floor = 0.005
        self.before = deque(maxlen=10)  # the start of a word is quieter than its middle
        self.frames, self.silent, self.loud = [], 0, 0

    def add(self, frame):
        """The finished phrase (float array) or None."""
        level = float(np.std(frame))
        threshold = max(self.floor * 3, 0.012)
        if not self.frames:
            self.before.append(frame)
            if level > threshold:
                self.frames = list(self.before)
                self.silent, self.loud = 0, 1
            else:
                self.floor += 0.05 * (level - self.floor)
            return None
        self.frames.append(frame)
        if level > threshold * 0.7:
            self.silent, self.loud = 0, self.loud + 1
        else:
            self.silent += 1
        if self.silent < self.quiet and len(self.frames) < self.longest:
            return None
        phrase = np.concatenate(self.frames) if self.loud >= self.shortest else None
        if len(self.frames) >= self.longest:
            self.floor = level  # a steady noise, not speech
        self.reset()
        return phrase

    def reset(self):
        self.frames, self.silent, self.loud = [], 0, 0
        self.before.clear()


def choose(text, costs):
    """The command meant by text, or None. costs: one per COMMANDS, from the sound itself."""
    index = int(np.argmin(costs))
    # noise can score well against a command while the free text is nothing like it
    alike = SequenceMatcher(None, text, COMMANDS[index]).ratio()
    return COMMANDS[index] if costs[index] < COMMAND_COST and alike >= 0.5 else None


def send(kind, **data):
    print(json.dumps({"kind": kind, **data}, ensure_ascii=False), flush=True)


class Recogniser:
    def __init__(self):
        import torch
        from transformers import Wav2Vec2ForCTC, Wav2Vec2Processor
        torch.set_num_threads(2)  # leave cores for driving
        self.torch = torch
        options = {"cache_dir": str(ROOT / "ctc"), "local_files_only": True}
        self.processor = Wav2Vec2Processor.from_pretrained(MODEL, **options)
        model = Wav2Vec2ForCTC.from_pretrained(MODEL, **options).eval()
        self.model = torch.ao.quantization.quantize_dynamic(model, {torch.nn.Linear}, dtype=torch.qint8)
        vocabulary = self.processor.tokenizer.get_vocab()
        self.blank = self.processor.tokenizer.pad_token_id
        self.commands = []
        for command in COMMANDS:
            ids = [vocabulary.get("|" if c == " " else c, vocabulary.get(c.upper())) for c in command]
            self.commands.append(torch.tensor([i for i in ids if i is not None]))

    def __call__(self, audio, commands=True):
        """(text, command or None)."""
        torch = self.torch
        with torch.no_grad():
            inputs = self.processor(audio, sampling_rate=RATE, return_tensors="pt")
            logp = self.model(**inputs).logits.log_softmax(-1)[0]
        text = self.processor.batch_decode(logp.argmax(-1)[None])[0].strip()
        if not commands or not text:
            return text, None
        frames, best = torch.tensor([len(logp)]), logp.max(-1).values.sum()
        costs = []
        for target in self.commands:
            loss = torch.nn.functional.ctc_loss(logp[:, None], target[None], frames,
                                                torch.tensor([len(target)]), blank=self.blank,
                                                reduction="sum", zero_infinity=False)
            costs.append((loss + best).item() / len(logp))
        return text, choose(text, costs)


class Speaker:
    """The amplifier is left alone: GPIO 20 belongs to the sound card's I2S pins, and
    claiming it stops the card from opening until the next reboot."""

    def say(self, text):
        path = "/tmp/voice_say.wav"
        subprocess.run([sys.executable, "-m", "piper", "-m", str(VOICE), "-f", path],
                       input=text.encode(), check=True, capture_output=True, timeout=60)
        for attempt in range(6):  # busy for a few seconds after the microphone closes
            played = subprocess.run(["aplay", "-q", "-D", SPEAKER, path], capture_output=True,
                                    text=True, timeout=60)
            if not played.returncode:
                return
            time.sleep(1)
        raise RuntimeError(played.stderr.strip().splitlines()[-1])


class Worker:
    def __init__(self):
        self.listen, self.repeat = False, False
        self.requests = queue.Queue()
        self.recogniser, self.speaker = None, None
        self.microphone, self.segmenter = None, Segmenter()
        self.partial_length = 0
        self.failures = 0               # microphone reads in a row that got nothing

    def read_requests(self):
        for line in sys.stdin:
            try:
                self.requests.put(json.loads(line))
            except ValueError:
                pass
        self.requests.put({"quit": True})  # the server is gone

    def say(self, text):
        self.close_microphone()  # it must not hear itself
        send("state", state="speaking")
        try:
            self.speaker = self.speaker or Speaker()
            self.speaker.say(text)
            send("said", text=text)
        except Exception as error:
            send("error", text=f"Nepavyko pasakyti: {error}")

    def open_microphone(self):
        self.microphone = subprocess.Popen(
            ["arecord", "-q", "-D", MICROPHONE, "-f", "S16_LE", "-r", str(RATE), "-c", "1", "-t", "raw"],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        self.segmenter.reset()
        send("state", state="listening")

    def close_microphone(self):
        if self.microphone:
            self.microphone.kill()
            self.microphone.wait()
            self.microphone = None

    def hear(self):
        data = self.microphone.stdout.read(FRAME * 2)
        if len(data) < FRAME * 2:
            reason = self.microphone.stderr.read().decode(errors="replace").strip().splitlines()
            self.close_microphone()
            self.failures += 1
            print(f"microphone: {reason[-1:]}", file=sys.stderr, flush=True)
            if self.failures >= 5:  # it can be busy for a few seconds after speaking
                send("error", text=f"Mikrofonas neatsako: {' '.join(reason[-1:])}")
            time.sleep(1)
            return
        self.failures = 0
        started = bool(self.segmenter.frames)
        phrase = self.segmenter.add(np.frombuffer(data, np.int16).astype(np.float32) / 32768)
        length = len(self.segmenter.frames) * FRAME / RATE
        if not started and self.segmenter.frames:
            self.partial_length = 0
            send("state", state="hearing")
        if phrase is None:
            if started and not self.segmenter.frames:
                send("state", state="listening")  # it was only a knock
            elif length - self.partial_length >= PARTIAL_EVERY:
                # arecord keeps buffering meanwhile, nothing is lost
                self.partial_length = length
                text, _ = self.recogniser(np.concatenate(self.segmenter.frames), commands=False)
                send("partial", text=text)
            return
        send("state", state="recognising")
        start = time.monotonic()
        text, command = self.recogniser(phrase)
        send("heard", text=text, command=command, seconds=round(time.monotonic() - start, 1))
        if self.repeat and text:
            self.say(f"Išgirdau: {command or text}")
            self.close_microphone()
        else:
            send("state", state="listening")

    def run(self):
        threading.Thread(target=self.read_requests, daemon=True).start()
        while True:
            try:
                request = self.requests.get(block=not self.listen)
            except queue.Empty:
                request = None
            if request is not None:
                if request.get("quit"):
                    break
                self.repeat = bool(request.get("repeat", self.repeat))
                self.listen = bool(request.get("listen", self.listen))
                if request.get("say"):
                    self.say(str(request["say"]))
                if not self.listen:
                    self.close_microphone()
                    send("state", state="off")
                continue
            try:
                if self.recogniser is None:
                    send("state", state="loading")
                    self.recogniser = Recogniser()
                elif self.microphone is None:
                    self.open_microphone()
                else:
                    self.hear()
            except Exception as error:
                send("error", text=f"Klausymas sustabdytas: {error}")
                self.listen = False
                self.close_microphone()
                send("state", state="off")
        self.close_microphone()


if __name__ == "__main__":
    Worker().run()
