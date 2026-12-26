import sys
import time

import numpy as np

from picarx_control.voice import Voice
from picarx_control.voice_worker import COMMANDS, FRAME, Segmenter, choose

QUIET = np.random.default_rng(0).normal(0, 0.003, FRAME).astype(np.float32)
LOUD = np.random.default_rng(1).normal(0, 0.1, FRAME).astype(np.float32)


def phrases(frames):
    segmenter = Segmenter()
    return [p for p in map(segmenter.add, frames) if p is not None]


def test_a_phrase_ends_after_a_pause():
    found = phrases([QUIET] * 20 + [LOUD] * 30 + [QUIET] * 40)
    assert len(found) == 1
    assert 30 * FRAME < len(found[0]) < 75 * FRAME


def test_a_knock_is_not_a_phrase():
    assert phrases([QUIET] * 20 + [LOUD] * 3 + [QUIET] * 40) == []


def test_noise_is_not_a_command():
    costs = [2.0] * len(COMMANDS)
    costs[COMMANDS.index("kur tu esi")] = 0.8
    assert choose("avų oe", costs) is None
    assert choose("kur tu es", costs) == "kur tu esi"
    costs[COMMANDS.index("grįžk į pradžios tašką")] = 0.6
    assert choose("gryškai pradžiaus tašką", costs) == "grįžk į pradžios tašką"


def test_worker_events_reach_the_state():
    script = ("import sys, json\n"
              "sys.stdin.readline()\n"
              "for e in ({'kind': 'state', 'state': 'listening'},"
              " {'kind': 'heard', 'text': 'sustok', 'command': 'sustok'}):\n"
              "    print(json.dumps(e), flush=True)\n"
              "sys.stdin.readline()\n")
    voice = Voice(command=(sys.executable, "-c", script))
    voice.request(listen=True)
    end = time.time() + 5
    while not voice.state()["lines"] and time.time() < end:
        time.sleep(0.05)
    state = voice.state()
    voice.close()
    assert state["listening"] and state["state"] == "listening"
    assert state["lines"][0][2:] == ["heard", "sustok", "sustok"]
