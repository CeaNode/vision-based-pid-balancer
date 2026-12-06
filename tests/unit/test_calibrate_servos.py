import os

import pytest
import yaml

from scripts.calibrate_servos import (
    ABSOLUTE_MAX_PULSE_US,
    Calibrator,
    calibration_config,
    safe_angle_range,
    update_servo_yaml,
    write_atomic,
)
from src.config.loader import DEFAULT_SERVO_CONFIG_PATH, ConfigError, parse_servo_config
from src.hardware.servo_controller import ServoController
from src.hardware.servo_motion import offset_to_angle, angle_to_pulse_us


class FakeController:
    def __init__(self, config):
        self.config = config
        self.targets = [0.0] * len(config.servos)

    def set_target(self, index, offset):
        self.targets[index] = offset
        return offset


CONFIG_TEXT = """# Servo controller configuration.

pca9685:
  address: 0x40
  frequency_hz: 50

movement:
  update_rate_hz: 100
  max_speed_deg_s: 300

servos:
  - name: servo_0
    channel: 0
    neutral_deg: 90
    direction: 1
    min_angle_deg: 55   # mechanical limit
    max_angle_deg: 125
    min_pulse_us: 732
    max_pulse_us: 2930

  - name: servo_1
    channel: 1
    neutral_deg: 90
    direction: 1
    min_angle_deg: 55
    max_angle_deg: 125
    min_pulse_us: 732
    max_pulse_us: 2930

  - name: servo_2
    channel: 2
    neutral_deg: 90
    direction: 1
    min_angle_deg: 55
    max_angle_deg: 125
    min_pulse_us: 732
    max_pulse_us: 2930
"""


def original_text():
    return CONFIG_TEXT


def test_repository_config_is_supported():
    text = DEFAULT_SERVO_CONFIG_PATH.read_text(encoding="utf-8")
    config = parse_servo_config(yaml.safe_load(text))
    values = [{key: getattr(s, key) for key in ("neutral_deg", "direction", "min_angle_deg", "max_angle_deg")} for s in config.servos]
    assert parse_servo_config(yaml.safe_load(update_servo_yaml(text, values))) == config


def make(tmp_path, answers=()):
    path = tmp_path / "servo.yaml"
    text = original_text()
    path.write_text(text, encoding="utf-8")
    config = parse_servo_config(yaml.safe_load(text))
    controller = FakeController(calibration_config(config, 60))
    out = []
    replies = list(answers)
    calibrator = Calibrator(
        path, text, config, controller,
        output=out.append, ask=lambda _: replies.pop(0), wait=lambda _: None,
    )
    return calibrator, controller, path, out


def commanded_angle(controller, index):
    return offset_to_angle(controller.config.servos[index], controller.targets[index])


def test_safe_angle_range_follows_absolute_pulse_limits():
    config = parse_servo_config(yaml.safe_load(original_text()))
    low, high = safe_angle_range(config.servos[0])
    assert low == 0.0
    assert angle_to_pulse_us(config.servos[0], high) == pytest.approx(ABSOLUTE_MAX_PULSE_US)


def test_moves_selected_servo_in_steps(tmp_path):
    calibrator, controller, _, _ = make(tmp_path)
    calibrator.handle("s 1")
    calibrator.handle("+")
    calibrator.handle("++")
    assert commanded_angle(controller, 1) == pytest.approx(96.0)
    calibrator.handle("step 2")
    calibrator.handle("-")
    assert commanded_angle(controller, 1) == pytest.approx(94.0)
    assert controller.targets[0] == 0.0


def test_absolute_pwm_limit_is_enforced(tmp_path):
    calibrator, controller, _, out = make(tmp_path)
    calibrator.handle("g 179")
    angle = commanded_angle(controller, 0)
    assert angle_to_pulse_us(controller.config.servos[0], angle) <= ABSOLUTE_MAX_PULSE_US + 1e-6
    assert any("safety" in line for line in out)


def test_controller_limits_are_absolute_not_configured():
    config = parse_servo_config(yaml.safe_load(original_text()))
    controller = ServoController(calibration_config(config, 60), driver_factory=lambda *_: None)
    controller.set_target(0, -100)
    assert offset_to_angle(controller.config.servos[0], controller.targets[0]) == 0.0


def test_set_neutral_direction_and_limits_then_save(tmp_path):
    calibrator, _, path, out = make(tmp_path, answers=["y"])
    calibrator.handle("s 2")
    calibrator.handle("g 93")
    calibrator.handle("n")
    calibrator.handle("r")
    calibrator.handle("g 60")
    calibrator.handle("min")
    calibrator.handle("g 128")
    calibrator.handle("max")
    assert calibrator.dirty
    calibrator.handle("w")
    saved = parse_servo_config(yaml.safe_load(path.read_text(encoding="utf-8")))
    servo = saved.servos[2]
    assert (servo.neutral_deg, servo.direction, servo.min_angle_deg, servo.max_angle_deg) == (93, -1, 60, 128)
    assert saved.servos[0] == parse_servo_config(yaml.safe_load(original_text())).servos[0]
    text = path.read_text(encoding="utf-8")
    assert "# Servo controller configuration." in text
    assert "min_angle_deg: 55   # mechanical limit" in text
    assert not calibrator.dirty


def test_save_requires_confirmation(tmp_path):
    calibrator, _, path, out = make(tmp_path, answers=["n"])
    calibrator.handle("g 95")
    calibrator.handle("n")
    calibrator.handle("w")
    assert path.read_text(encoding="utf-8") == original_text()
    assert "not saved" in out


def test_invalid_calibration_is_not_saved(tmp_path):
    calibrator, _, path, out = make(tmp_path, answers=["y"])
    calibrator.handle("g 70")
    calibrator.handle("max")
    calibrator.handle("w")
    assert path.read_text(encoding="utf-8") == original_text()
    assert any("invalid calibration" in line for line in out)


def test_quit_with_unsaved_changes_asks(tmp_path):
    calibrator, _, path, _ = make(tmp_path, answers=["n", "y"])
    calibrator.handle("g 95")
    calibrator.handle("n")
    assert calibrator.handle("q") is True
    assert calibrator.handle("q") is False
    assert path.read_text(encoding="utf-8") == original_text()


def test_quit_without_changes(tmp_path):
    calibrator, _, _, _ = make(tmp_path)
    assert calibrator.handle("q") is False


def test_direction_test_moves_up_and_back(tmp_path):
    calibrator, controller, _, _ = make(tmp_path)
    moves = []
    calibrator.go_to = lambda index, angle: moves.append(angle) or angle
    calibrator.handle("r")
    calibrator.handle("t")
    assert moves == [80.0, 90.0]


def test_bad_input_does_not_crash(tmp_path):
    calibrator, _, _, out = make(tmp_path)
    assert calibrator.handle("s 7") is True
    assert calibrator.handle("g abc") is True
    assert calibrator.handle("step 0") is True
    assert sum(line.startswith("error") for line in out) == 3


def test_update_servo_yaml_keeps_comments_and_other_values():
    text = original_text()
    config = parse_servo_config(yaml.safe_load(text))
    values = [
        {"neutral_deg": s.neutral_deg, "direction": s.direction, "min_angle_deg": s.min_angle_deg, "max_angle_deg": s.max_angle_deg}
        for s in config.servos
    ]
    values[1]["neutral_deg"] = 87.5
    new = update_servo_yaml(text, values)
    assert new.count("\n") == text.count("\n")
    assert "neutral_deg: 87.5" in new
    assert parse_servo_config(yaml.safe_load(new)).servos[1].neutral_deg == 87.5
    assert parse_servo_config(yaml.safe_load(new)).address == config.address


def test_update_servo_yaml_reports_missing_keys():
    text = "servos:\n  - channel: 0\n"
    with pytest.raises(ConfigError, match="could not find"):
        update_servo_yaml(text, [{"neutral_deg": 90, "direction": 1, "min_angle_deg": 60, "max_angle_deg": 120}])


def test_write_atomic_replaces_file_and_leaves_no_temp(tmp_path):
    path = tmp_path / "servo.yaml"
    path.write_text("old", encoding="utf-8")
    write_atomic(path, "new")
    assert path.read_text(encoding="utf-8") == "new"
    assert os.listdir(tmp_path) == ["servo.yaml"]


def test_write_atomic_keeps_original_on_failure(tmp_path, monkeypatch):
    path = tmp_path / "servo.yaml"
    path.write_text("old", encoding="utf-8")

    def fail(*_):
        raise OSError("disk full")

    monkeypatch.setattr(os, "replace", fail)
    with pytest.raises(OSError):
        write_atomic(path, "new")
    assert path.read_text(encoding="utf-8") == "old"
    assert os.listdir(tmp_path) == ["servo.yaml"]