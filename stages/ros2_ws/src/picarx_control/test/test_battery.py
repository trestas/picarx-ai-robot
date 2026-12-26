import threading
import time

import pytest

from picarx_control import battery


def test_levels():
    assert [battery.judge([v] * 8)["level"] for v in (8.3, 7.6, 7.59, 7.1, 7.0, 6.6, 6.55)] == [
        "good", "good", "ok", "ok", "low", "low", "critical"]
    values = [battery.percent(5.5 + i / 100) for i in range(350)]
    assert values == sorted(values) and values[0] == 0 and values[-1] == 100


def test_bad_readings_are_not_judged():
    for samples in ([0.0] * 8, [12.0] * 8, [7.8] * 7 + [7.2]):
        with pytest.raises(battery.BatteryError):
            battery.judge(samples)


def test_driving_and_recovering_readings_are_kept_apart():
    m = battery.Monitor()
    m.drove(100.0)
    for at, volts in ((100.2, 7.0), (102.0, 7.3), (103.5, 7.8), (104.5, None)):
        m.add(volts, at)
    assert [v for _, v in m.load] == [7.0] and m.rest == [7.8]
    m.drove(105.0)
    assert m.rest == []
    assert battery.judge([7.8] * 8, [7.4, 6.2, 7.3])["driving"] == 7.3
    assert battery.judge([7.8] * 8, [7.4])["driving"] is None


def feed(m, action):
    def work():
        for _ in range(20):
            time.sleep(0.05)
            action(m)
    threading.Thread(target=work, daemon=True).start()


def test_check_waits_for_new_readings():
    m = battery.Monitor()
    for _ in range(20):
        m.add(6.5)  # old ones do not count
    assert len(m.rest) == battery.SAMPLES
    feed(m, lambda m: m.add(7.7))
    assert m.check(3)["volts"] == 7.7


def test_check_gives_up():
    m = battery.Monitor()
    with pytest.raises(battery.BatteryError, match="neatsako"):
        m.check(0.3)
    feed(m, lambda m: m.drove())
    with pytest.raises(battery.BatteryError, match="pajudėjo"):
        m.check(2)
