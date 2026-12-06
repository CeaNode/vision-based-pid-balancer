import copy

import pytest
import yaml

from src.config.loader import (
    DEFAULT_SERVO_CONFIG_PATH,
    MOVEMENT_DEFAULTS,
    ConfigError,
    load_servo_config,
    parse_servo_config,
)


def valid_data():
    return {
        "pca9685": {"i2c_bus": 1, "address": 0x40, "frequency_hz": 50},
        "movement": {"update_rate_hz": 100, "max_speed_deg_s": 150},
        "servos": [
            {
                "name": f"servo_{index}",
                "channel": index,
                "neutral_deg": 90,
                "direction": 1 if index != 1 else -1,
                "min_angle_deg": 55,
                "max_angle_deg": 125,
                "min_pulse_us": 732,
                "max_pulse_us": 2930,
            }
            for index in range(3)
        ],
    }


def invalid(change):
    data = copy.deepcopy(valid_data())
    change(data)
    return data


def test_default_config_file_is_valid():
    config = load_servo_config(DEFAULT_SERVO_CONFIG_PATH)
    assert config.address == 0x40
    assert [servo.channel for servo in config.servos] == [0, 1, 2]


def test_valid_config():
    config = parse_servo_config(valid_data())
    assert config.i2c_bus == 1
    assert config.address == 0x40
    assert config.pwm_frequency_hz == 50
    assert config.update_rate_hz == 100
    assert config.max_speed_deg_s == 150
    servo = config.servos[1]
    assert servo.channel == 1
    assert servo.direction == -1
    assert servo.neutral_deg == 90
    assert (servo.min_angle_deg, servo.max_angle_deg) == (55, 125)
    assert (servo.min_pulse_us, servo.max_pulse_us) == (732, 2930)


def test_offset_range_from_angles():
    servo = parse_servo_config(
        invalid(lambda d: d["servos"][0].update(neutral_deg=100, min_angle_deg=70, max_angle_deg=120))
    ).servos[0]
    assert servo.min_offset_deg == -30
    assert servo.max_offset_deg == 20


def test_defaults_for_optional_settings():
    data = valid_data()
    del data["movement"]
    del data["pca9685"]["i2c_bus"]
    del data["servos"][0]["name"]
    config = parse_servo_config(data)
    assert config.i2c_bus == 1
    assert config.update_rate_hz == MOVEMENT_DEFAULTS["update_rate_hz"]
    assert config.max_speed_deg_s == MOVEMENT_DEFAULTS["max_speed_deg_s"]
    assert config.servos[0].name == "servo_0"


def test_yaml_hex_address(tmp_path):
    path = tmp_path / "servo.yaml"
    text = yaml.safe_dump(valid_data()).replace("address: 64", "address: 0x41")
    path.write_text(text, encoding="utf-8")
    assert load_servo_config(path).address == 0x41


@pytest.mark.parametrize(
    "change, message",
    [
        (lambda d: d.pop("pca9685"), "missing 'pca9685' section"),
        (lambda d: d["pca9685"].pop("address"), r"missing 'pca9685.address'"),
        (lambda d: d["pca9685"].pop("frequency_hz"), r"missing 'pca9685.frequency_hz'"),
        (lambda d: d.pop("servos"), "exactly 3"),
        (lambda d: d["servos"][0].pop("channel"), r"missing 'servos\[0\].channel'"),
        (lambda d: d["servos"][1].pop("neutral_deg"), r"missing 'servos\[1\].neutral_deg'"),
        (lambda d: d["servos"][2].pop("direction"), r"missing 'servos\[2\].direction'"),
        (lambda d: d["servos"][0].pop("min_angle_deg"), r"missing 'servos\[0\].min_angle_deg'"),
        (lambda d: d["servos"][0].pop("max_pulse_us"), r"missing 'servos\[0\].max_pulse_us'"),
    ],
)
def test_missing_values(change, message):
    with pytest.raises(ConfigError, match=message):
        parse_servo_config(invalid(change))


@pytest.mark.parametrize("direction", [0, 2, -2, "1", True, None])
def test_invalid_rotation_direction(direction):
    data = invalid(lambda d: d["servos"][1].update(direction=direction))
    with pytest.raises(ConfigError, match=r"servos\[1\].direction must be 1 or -1"):
        parse_servo_config(data)


@pytest.mark.parametrize("neutral", [54, 126, 0, 180])
def test_neutral_outside_angles(neutral):
    data = invalid(lambda d: d["servos"][0].update(neutral_deg=neutral))
    with pytest.raises(ConfigError, match=r"servos\[0\].neutral_deg .* must be within"):
        parse_servo_config(data)


@pytest.mark.parametrize(
    "minimum, maximum",
    [(120, 60), (90, 90), (-10, 90), (60, 190)],
)
def test_invalid_angle_limits(minimum, maximum):
    data = invalid(lambda d: d["servos"][0].update(min_angle_deg=minimum, max_angle_deg=maximum, neutral_deg=90))
    with pytest.raises(ConfigError, match="min_angle_deg < max_angle_deg"):
        parse_servo_config(data)


@pytest.mark.parametrize(
    "minimum, maximum",
    [(2500, 500), (1500, 1500), (50, 2500), (500, 5000), (-1, 2000)],
)
def test_invalid_pulse_limits(minimum, maximum):
    data = invalid(lambda d: d["servos"][2].update(min_pulse_us=minimum, max_pulse_us=maximum))
    with pytest.raises(ConfigError, match=r"servos\[2\].pulses"):
        parse_servo_config(data)


def test_pulse_longer_than_pwm_period():
    data = invalid(lambda d: d["pca9685"].update(frequency_hz=400))
    with pytest.raises(ConfigError, match="does not fit in the PWM period"):
        parse_servo_config(data)


@pytest.mark.parametrize("frequency", [0, 10, 2000, "50"])
def test_invalid_pwm_frequency(frequency):
    data = invalid(lambda d: d["pca9685"].update(frequency_hz=frequency))
    with pytest.raises(ConfigError, match="pca9685.frequency_hz"):
        parse_servo_config(data)


def test_duplicate_channels():
    data = invalid(lambda d: d["servos"][2].update(channel=0))
    with pytest.raises(ConfigError, match=r"duplicate servo channels: \[0\]"):
        parse_servo_config(data)


@pytest.mark.parametrize(
    "change, message",
    [
        (lambda d: d["servos"][0].update(channel=16), r"servos\[0\].channel"),
        (lambda d: d["pca9685"].update(address=0x80), "pca9685.address"),
        (lambda d: d["movement"].update(max_speed_deg_s=0), "max_speed_deg_s"),
        (lambda d: d["movement"].update(update_rate_hz=1000), "update_rate_hz"),
        (lambda d: d["servos"][0].update(nuetral_deg=90), r"unknown key\(s\) servos\[0\].nuetral_deg"),
        (lambda d: d.update(extra=1), r"unknown key\(s\) extra"),
        (lambda d: d["servos"][1].update(name="servo_0"), "names must be unique"),
    ],
)
def test_other_invalid_values(change, message):
    with pytest.raises(ConfigError, match=message):
        parse_servo_config(invalid(change))


def test_missing_file(tmp_path):
    with pytest.raises(ConfigError, match="not found"):
        load_servo_config(tmp_path / "missing.yaml")


def test_invalid_yaml(tmp_path):
    path = tmp_path / "servo.yaml"
    path.write_text("pca9685: [", encoding="utf-8")
    with pytest.raises(ConfigError, match="invalid YAML"):
        load_servo_config(path)


def test_error_message_contains_file_path(tmp_path):
    path = tmp_path / "servo.yaml"
    path.write_text(yaml.safe_dump(invalid(lambda d: d["servos"][0].update(direction=3))), encoding="utf-8")
    with pytest.raises(ConfigError, match="servo.yaml"):
        load_servo_config(path)


def test_core_loads_config_and_adds_servo_controller(tmp_path):
    from src.core.core import Core
    from src.hardware.servo_controller import ServoController

    path = tmp_path / "servo.yaml"
    path.write_text(yaml.safe_dump(valid_data()), encoding="utf-8")
    core = Core()
    controller = core.add_servo_controller(path)
    assert isinstance(controller, ServoController)
    assert controller.config == parse_servo_config(valid_data())
    assert core._components == [controller]


def test_core_rejects_invalid_config_before_adding(tmp_path):
    from src.core.core import Core

    path = tmp_path / "servo.yaml"
    path.write_text(yaml.safe_dump(invalid(lambda d: d["servos"][2].update(channel=0))), encoding="utf-8")
    core = Core()
    with pytest.raises(ConfigError, match="duplicate"):
        core.add_servo_controller(path)
    assert core._components == []
