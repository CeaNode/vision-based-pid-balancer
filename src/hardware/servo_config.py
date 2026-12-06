import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Tuple, Union

import yaml

DEFAULT_CONFIG_PATH = Path(__file__).resolve().parents[2] / "config" / "servos.yaml"

SERVO_COUNT = 3


class ServoConfigError(ValueError):
    pass


@dataclass(frozen=True)
class ServoSettings:
    name: str
    channel: int
    neutral_deg: float
    direction: int
    min_pulse_us: float
    max_pulse_us: float
    max_offset_deg: float


@dataclass(frozen=True)
class ServoControllerConfig:
    i2c_bus: int
    address: int
    pwm_frequency_hz: float
    update_rate_hz: float
    max_speed_deg_s: float
    servos: Tuple[ServoSettings, ...]


def load_servo_config(path: Union[str, Path, None] = None) -> ServoControllerConfig:
    path = Path(path) if path is not None else DEFAULT_CONFIG_PATH
    if not path.is_file():
        raise ServoConfigError(f"servo config not found: {path}")

    try:
        with path.open("r", encoding="utf-8") as file:
            data = yaml.safe_load(file)
    except yaml.YAMLError as error:
        raise ServoConfigError(f"{path}: invalid YAML: {error}") from error

    try:
        return parse_servo_config(data)
    except ServoConfigError as error:
        raise ServoConfigError(f"{path}: {error}") from error


def parse_servo_config(data: Any) -> ServoControllerConfig:
    if not isinstance(data, dict):
        raise ServoConfigError("config must be a mapping")

    i2c_bus = _integer(data, "i2c_bus", "", 0, 255)
    address = _integer(data, "address", "", 0x03, 0x77)
    frequency = _number(data, "pwm_frequency_hz", "")
    if not 24 <= frequency <= 1526:
        raise ServoConfigError(f"pwm_frequency_hz must be within 24-1526, got {frequency}")
    update_rate = _number(data, "update_rate_hz", "")
    if not 1 <= update_rate <= 500:
        raise ServoConfigError(f"update_rate_hz must be within 1-500, got {update_rate}")
    max_speed = _number(data, "max_speed_deg_s", "")
    if max_speed <= 0:
        raise ServoConfigError(f"max_speed_deg_s must be positive, got {max_speed}")

    servos = data.get("servos")
    if not isinstance(servos, list) or len(servos) != SERVO_COUNT:
        raise ServoConfigError(f"'servos' must be a list of exactly {SERVO_COUNT} entries")
    parsed = tuple(_parse_servo(item, index, frequency) for index, item in enumerate(servos))

    channels = [servo.channel for servo in parsed]
    if len(set(channels)) != len(channels):
        raise ServoConfigError(f"servo channels must be unique, got {channels}")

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
        raise ServoConfigError(f"servos[{index}] must be a mapping")

    name = item.get("name", f"servo_{index}")
    if not isinstance(name, str) or not name:
        raise ServoConfigError(f"{where}name must be a non-empty string")

    channel = _integer(item, "channel", where, 0, 15)

    direction = item.get("direction", 1)
    if direction not in (1, -1) or isinstance(direction, bool):
        raise ServoConfigError(f"{where}direction must be 1 or -1, got {direction!r}")

    neutral = _number(item, "neutral_deg", where)
    if not 0 <= neutral <= 180:
        raise ServoConfigError(f"{where}neutral_deg must be within 0-180, got {neutral}")

    min_pulse = _number(item, "min_pulse_us", where)
    max_pulse = _number(item, "max_pulse_us", where)
    period_us = 1_000_000 / frequency
    if not 0 < min_pulse < max_pulse < period_us:
        raise ServoConfigError(
            f"{where}pulses must satisfy 0 < min_pulse_us < max_pulse_us < {period_us:.0f}, "
            f"got {min_pulse} and {max_pulse}"
        )

    max_offset = _number(item, "max_offset_deg", where)
    if max_offset <= 0:
        raise ServoConfigError(f"{where}max_offset_deg must be positive, got {max_offset}")
    if neutral - max_offset < 0 or neutral + max_offset > 180:
        raise ServoConfigError(
            f"{where}neutral_deg {neutral} +/- max_offset_deg {max_offset} must stay within 0-180"
        )

    return ServoSettings(
        name=name,
        channel=channel,
        neutral_deg=neutral,
        direction=direction,
        min_pulse_us=min_pulse,
        max_pulse_us=max_pulse,
        max_offset_deg=max_offset,
    )


def _number(data: Dict[str, Any], key: str, where: str) -> float:
    if key not in data:
        raise ServoConfigError(f"missing '{where}{key}'")
    value = data[key]
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ServoConfigError(f"{where}{key} must be a number, got {value!r}")
    return float(value)


def _integer(data: Dict[str, Any], key: str, where: str, low: int, high: int) -> int:
    if key not in data:
        raise ServoConfigError(f"missing '{where}{key}'")
    value = data[key]
    if isinstance(value, bool) or not isinstance(value, int) or not low <= value <= high:
        raise ServoConfigError(f"{where}{key} must be an integer {low}-{high}, got {value!r}")
    return value
