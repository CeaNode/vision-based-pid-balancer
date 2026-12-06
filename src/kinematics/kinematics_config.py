import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Tuple, Union

import yaml

DEFAULT_CONFIG_PATH = Path(__file__).resolve().parents[2] / "config" / "kinematics.yaml"

SERVO_COUNT = 3

Vector = Tuple[float, float, float]


class KinematicsConfigError(ValueError):
    pass


@dataclass(frozen=True)
class ServoGeometry:
    name: str
    channel: int
    pivot_mm: Vector
    arm_direction_deg: float
    arm_length_mm: float
    rod_length_mm: float
    plate_point_mm: Vector
    min_angle_deg: float
    max_angle_deg: float


@dataclass(frozen=True)
class KinematicsConfig:
    plate_center_height_mm: float
    max_roll_deg: float
    max_pitch_deg: float
    servos: Tuple[ServoGeometry, ...]


def load_kinematics_config(path: Union[str, Path, None] = None) -> KinematicsConfig:
    path = Path(path) if path is not None else DEFAULT_CONFIG_PATH
    if not path.is_file():
        raise KinematicsConfigError(f"kinematics config not found: {path}")

    try:
        with path.open("r", encoding="utf-8") as file:
            data = yaml.safe_load(file)
    except yaml.YAMLError as error:
        raise KinematicsConfigError(f"{path}: invalid YAML: {error}") from error

    try:
        return parse_kinematics_config(data)
    except KinematicsConfigError as error:
        raise KinematicsConfigError(f"{path}: {error}") from error


def parse_kinematics_config(data: Any) -> KinematicsConfig:
    if not isinstance(data, dict):
        raise KinematicsConfigError("config must be a mapping")

    height = _positive(data, "plate_center_height_mm", "")

    limits = data.get("limits")
    if not isinstance(limits, dict):
        raise KinematicsConfigError("'limits' must be a mapping with max_roll_deg and max_pitch_deg")
    max_roll = _positive(limits, "max_roll_deg", "limits.")
    max_pitch = _positive(limits, "max_pitch_deg", "limits.")
    for key, value in (("max_roll_deg", max_roll), ("max_pitch_deg", max_pitch)):
        if value >= 45:
            raise KinematicsConfigError(f"limits.{key} must be below 45, got {value}")

    servos = data.get("servos")
    if not isinstance(servos, list) or len(servos) != SERVO_COUNT:
        raise KinematicsConfigError(f"'servos' must be a list of exactly {SERVO_COUNT} entries")

    parsed = tuple(_parse_servo(item, index) for index, item in enumerate(servos))

    channels = [servo.channel for servo in parsed]
    if len(set(channels)) != len(channels):
        raise KinematicsConfigError(f"servo channels must be unique, got {channels}")
    names = [servo.name for servo in parsed]
    if len(set(names)) != len(names):
        raise KinematicsConfigError(f"servo names must be unique, got {names}")

    return KinematicsConfig(
        plate_center_height_mm=height,
        max_roll_deg=max_roll,
        max_pitch_deg=max_pitch,
        servos=parsed,
    )


def _parse_servo(item: Any, index: int) -> ServoGeometry:
    where = f"servos[{index}]."
    if not isinstance(item, dict):
        raise KinematicsConfigError(f"servos[{index}] must be a mapping")

    name = item.get("name", f"servo_{index}")
    if not isinstance(name, str) or not name:
        raise KinematicsConfigError(f"{where}name must be a non-empty string")

    channel = item.get("channel", index)
    if isinstance(channel, bool) or not isinstance(channel, int) or not 0 <= channel <= 15:
        raise KinematicsConfigError(f"{where}channel must be an integer 0-15, got {channel!r}")

    limits = item.get("angle_limits_deg")
    if not _is_number_list(limits, 2):
        raise KinematicsConfigError(f"{where}angle_limits_deg must be [min, max], got {limits!r}")
    min_angle, max_angle = float(limits[0]), float(limits[1])
    if not min_angle < max_angle:
        raise KinematicsConfigError(f"{where}angle_limits_deg min must be below max, got {limits!r}")
    if min_angle < -90 or max_angle > 90:
        raise KinematicsConfigError(f"{where}angle_limits_deg must be within [-90, 90], got {limits!r}")

    return ServoGeometry(
        name=name,
        channel=channel,
        pivot_mm=_vector(item, "pivot_mm", where),
        arm_direction_deg=_number(item, "arm_direction_deg", where),
        arm_length_mm=_positive(item, "arm_length_mm", where),
        rod_length_mm=_positive(item, "rod_length_mm", where),
        plate_point_mm=_vector(item, "plate_point_mm", where),
        min_angle_deg=min_angle,
        max_angle_deg=max_angle,
    )


def _is_number_list(value: Any, length: int) -> bool:
    return (
        isinstance(value, list)
        and len(value) == length
        and all(_is_number(item) for item in value)
    )


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _number(data: Dict[str, Any], key: str, where: str) -> float:
    if key not in data:
        raise KinematicsConfigError(f"missing '{where}{key}'")
    value = data[key]
    if not _is_number(value):
        raise KinematicsConfigError(f"{where}{key} must be a number, got {value!r}")
    return float(value)


def _positive(data: Dict[str, Any], key: str, where: str) -> float:
    value = _number(data, key, where)
    if value <= 0:
        raise KinematicsConfigError(f"{where}{key} must be positive, got {value}")
    return value


def _vector(data: Dict[str, Any], key: str, where: str) -> Vector:
    if key not in data:
        raise KinematicsConfigError(f"missing '{where}{key}'")
    value: List[Any] = data[key]
    if not _is_number_list(value, 3):
        raise KinematicsConfigError(f"{where}{key} must be [x, y, z] in mm, got {value!r}")
    return float(value[0]), float(value[1]), float(value[2])
