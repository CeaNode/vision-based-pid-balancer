import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Tuple, Union

import yaml

DEFAULT_SERVO_CONFIG_PATH = Path(__file__).resolve().parents[2] / "config" / "servo.yaml"

SERVO_COUNT = 3
PCA9685_MIN_FREQUENCY = 24.0
PCA9685_MAX_FREQUENCY = 1526.0
PULSE_RANGE_US = (100.0, 3000.0)

PCA9685_DEFAULTS = {"i2c_bus": 1}
MOVEMENT_DEFAULTS = {"update_rate_hz": 50.0, "max_speed_deg_s": 200.0}

TOP_LEVEL_KEYS = {"pca9685", "movement", "servos"}
PCA9685_KEYS = {"i2c_bus", "address", "frequency_hz"}
MOVEMENT_KEYS = {"update_rate_hz", "max_speed_deg_s"}
SERVO_KEYS = {
    "name",
    "channel",
    "neutral_deg",
    "direction",
    "min_angle_deg",
    "max_angle_deg",
    "min_pulse_us",
    "max_pulse_us",
}


class ConfigError(ValueError):
    pass


@dataclass(frozen=True)
class ServoSettings:
    name: str
    channel: int
    neutral_deg: float
    direction: int
    min_angle_deg: float
    max_angle_deg: float
    min_pulse_us: float
    max_pulse_us: float

    @property
    def min_offset_deg(self) -> float:
        if self.direction > 0:
            return self.min_angle_deg - self.neutral_deg
        return self.neutral_deg - self.max_angle_deg

    @property
    def max_offset_deg(self) -> float:
        if self.direction > 0:
            return self.max_angle_deg - self.neutral_deg
        return self.neutral_deg - self.min_angle_deg


@dataclass(frozen=True)
class ServoControllerConfig:
    i2c_bus: int
    address: int
    pwm_frequency_hz: float
    update_rate_hz: float
    max_speed_deg_s: float
    servos: Tuple[ServoSettings, ...]


def load_servo_config(path: Union[str, Path, None] = None) -> ServoControllerConfig:
    path = Path(path) if path is not None else DEFAULT_SERVO_CONFIG_PATH
    if not path.is_file():
        raise ConfigError(f"servo config not found: {path}")

    try:
        with path.open("r", encoding="utf-8") as file:
            data = yaml.safe_load(file)
    except yaml.YAMLError as error:
        raise ConfigError(f"{path}: invalid YAML: {error}") from error

    try:
        return parse_servo_config(data)
    except ConfigError as error:
        raise ConfigError(f"{path}: {error}") from error


def parse_servo_config(data: Any) -> ServoControllerConfig:
    if not isinstance(data, dict):
        raise ConfigError("config must be a mapping")
    _check_keys(data, TOP_LEVEL_KEYS, "")

    pca = _section(data, "pca9685", required=True)
    _check_keys(pca, PCA9685_KEYS, "pca9685.")
    pca = {**PCA9685_DEFAULTS, **pca}
    i2c_bus = _integer(pca, "i2c_bus", "pca9685.", 0, 255)
    address = _integer(pca, "address", "pca9685.", 0x03, 0x77)
    frequency = _number(pca, "frequency_hz", "pca9685.")
    if not PCA9685_MIN_FREQUENCY <= frequency <= PCA9685_MAX_FREQUENCY:
        raise ConfigError(
            f"pca9685.frequency_hz must be within {PCA9685_MIN_FREQUENCY:.0f}-"
            f"{PCA9685_MAX_FREQUENCY:.0f}, got {frequency}"
        )

    movement = _section(data, "movement", required=False)
    _check_keys(movement, MOVEMENT_KEYS, "movement.")
    movement = {**MOVEMENT_DEFAULTS, **movement}
    update_rate = _number(movement, "update_rate_hz", "movement.")
    if not 1 <= update_rate <= 500:
        raise ConfigError(f"movement.update_rate_hz must be within 1-500, got {update_rate}")
    max_speed = _number(movement, "max_speed_deg_s", "movement.")
    if max_speed <= 0:
        raise ConfigError(f"movement.max_speed_deg_s must be positive, got {max_speed}")

    servos = data.get("servos")
    if not isinstance(servos, list) or len(servos) != SERVO_COUNT:
        raise ConfigError(f"'servos' must be a list of exactly {SERVO_COUNT} entries")
    parsed = tuple(_parse_servo(item, index, frequency) for index, item in enumerate(servos))

    channels = [servo.channel for servo in parsed]
    duplicates = sorted({channel for channel in channels if channels.count(channel) > 1})
    if duplicates:
        raise ConfigError(f"duplicate servo channels: {duplicates}")
    names = [servo.name for servo in parsed]
    if len(set(names)) != len(names):
        raise ConfigError(f"servo names must be unique, got {names}")

    return ServoControllerConfig(
        i2c_bus=i2c_bus,
        address=address,
        pwm_frequency_hz=frequency,
        update_rate_hz=update_rate,
        max_speed_deg_s=max_speed,
        servos=parsed,
    )


def _parse_servo(item: Any, index: int, frequency: float) -> ServoSettings:
    where = f"servos[{index}]."
    if not isinstance(item, dict):
        raise ConfigError(f"servos[{index}] must be a mapping")
    _check_keys(item, SERVO_KEYS, where)

    name = item.get("name", f"servo_{index}")
    if not isinstance(name, str) or not name:
        raise ConfigError(f"{where}name must be a non-empty string")

    channel = _integer(item, "channel", where, 0, 15)

    if "direction" not in item:
        raise ConfigError(f"missing '{where}direction'")
    direction = item["direction"]
    if isinstance(direction, bool) or direction not in (1, -1):
        raise ConfigError(f"{where}direction must be 1 or -1, got {direction!r}")

    min_angle = _number(item, "min_angle_deg", where)
    max_angle = _number(item, "max_angle_deg", where)
    if not 0 <= min_angle < max_angle <= 180:
        raise ConfigError(
            f"{where}angles must satisfy 0 <= min_angle_deg < max_angle_deg <= 180, "
            f"got {min_angle} and {max_angle}"
        )

    neutral = _number(item, "neutral_deg", where)
    if not min_angle <= neutral <= max_angle:
        raise ConfigError(
            f"{where}neutral_deg {neutral} must be within min_angle_deg {min_angle} "
            f"and max_angle_deg {max_angle}"
        )

    min_pulse = _number(item, "min_pulse_us", where)
    max_pulse = _number(item, "max_pulse_us", where)
    low, high = PULSE_RANGE_US
    if not low <= min_pulse < max_pulse <= high:
        raise ConfigError(
            f"{where}pulses must satisfy {low:.0f} <= min_pulse_us < max_pulse_us <= {high:.0f}, "
            f"got {min_pulse} and {max_pulse}"
        )
    period_us = 1_000_000 / frequency
    if max_pulse >= period_us:
        raise ConfigError(
            f"{where}max_pulse_us {max_pulse} does not fit in the PWM period "
            f"({period_us:.0f} us at {frequency} Hz)"
        )

    return ServoSettings(
        name=name,
        channel=channel,
        neutral_deg=neutral,
        direction=direction,
        min_angle_deg=min_angle,
        max_angle_deg=max_angle,
        min_pulse_us=min_pulse,
        max_pulse_us=max_pulse,
    )


def _section(data: Dict[str, Any], key: str, required: bool) -> Dict[str, Any]:
    if key not in data or data[key] is None:
        if required:
            raise ConfigError(f"missing '{key}' section")
        return {}
    value = data[key]
    if not isinstance(value, dict):
        raise ConfigError(f"'{key}' must be a mapping")
    return value


def _check_keys(data: Dict[str, Any], allowed: set, where: str) -> None:
    unknown = sorted(set(data) - allowed)
    if unknown:
        raise ConfigError(
            f"unknown key(s) {', '.join(where + str(key) for key in unknown)}; "
            f"allowed: {', '.join(sorted(allowed))}"
        )


def _number(data: Dict[str, Any], key: str, where: str) -> float:
    if key not in data:
        raise ConfigError(f"missing '{where}{key}'")
    value = data[key]
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ConfigError(f"{where}{key} must be a number, got {value!r}")
    return float(value)


def _integer(data: Dict[str, Any], key: str, where: str, low: int, high: int) -> int:
    if key not in data:
        raise ConfigError(f"missing '{where}{key}'")
    value = data[key]
    if isinstance(value, bool) or not isinstance(value, int) or not low <= value <= high:
        raise ConfigError(f"{where}{key} must be an integer {low}-{high}, got {value!r}")
    return value
