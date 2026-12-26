import json

import pytest

from picarx_control import calibration as cal


def test_values_survive_a_restart_and_bad_files(tmp_path):
    path = tmp_path / "c.json"
    assert cal.load(path) == cal.DEFAULTS
    cal.save({**cal.DEFAULTS, "pan": 3.0}, path)
    assert cal.load(path)["pan"] == 3.0
    path.write_text(json.dumps({"floor": 0, "tilt": "x", "steer": 6}))
    values = cal.load(path)
    assert (values["floor"], values["tilt"], values["steer"]) == (200, 0.0, 6.0)
    path.write_text("[broken")
    assert cal.load(path) == cal.DEFAULTS


def test_steering_angle_has_limits(tmp_path):
    path = tmp_path / "c.json"
    path.write_text(json.dumps({"max_steer": 60}))
    assert cal.load(path)["max_steer"] == 20       # an old or bad file: the default
    assert cal.checked("max_steer", 25) == 25
    with pytest.raises(cal.CalibrationError):
        cal.checked("max_steer", 26)


def test_noise_at_rest_does_not_turn_the_robot():
    assert cal.turn_rate(0.003, 0.0, True) == 0.0
    assert cal.turn_rate(0.003, 0.0, False) == 0.003
    assert cal.turn_rate(0.5, 0.1, True) == 0.4


def test_measurements():
    assert cal.floor_limit([[534, 437, 512]] * 5) == 197
    with pytest.raises(cal.CalibrationError):
        cal.floor_limit([[534, 30, 512]] * 5)      # over an edge
    assert cal.sonar_offset([28.0, 28.2, -1, 28.1], 30) == 1.9
    with pytest.raises(cal.CalibrationError):
        cal.sonar_offset([28.0] * 5, 60)
    assert abs(cal.gyro_bias([0.002, 0.004] * 20) - 0.003) < 1e-9
    with pytest.raises(cal.CalibrationError):
        cal.gyro_bias([0.0, 0.5] * 20)
