from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple, Union

import yaml

from src.vision.plate_calibration import PlateCalibration

DEFAULT_CONFIG_PATH = Path(__file__).resolve().parents[2] / "config" / "vision.yaml"

HSV_LIMITS = (179, 255, 255)
HSV_NAMES = ("H", "S", "V")

Hsv = Tuple[int, int, int]


class ConfigError(ValueError):
    pass


@dataclass(frozen=True)
class HsvRange:
    lower: Hsv
    upper: Hsv


@dataclass(frozen=True)
class VisionConfig:
    profile: str
    hsv_ranges: Tuple[HsvRange, ...]
    min_area: float
    max_area: float
    blur_kernel: int
    morph_kernel: int
    available_profiles: Tuple[str, ...]
    plate: PlateCalibration


DETECTION_DEFAULTS = {
    "min_area": 300,
    "max_area": 120000,
    "blur_kernel": 5,
    "morph_kernel": 5,
}


def load_vision_config(
    path: Union[str, Path, None] = None, profile: Optional[str] = None
) -> VisionConfig:
    path = Path(path) if path is not None else DEFAULT_CONFIG_PATH
    if not path.is_file():
        raise ConfigError(f"vision config not found: {path}")

    try:
        with path.open("r", encoding="utf-8") as file:
            data = yaml.safe_load(file)
    except yaml.YAMLError as error:
        raise ConfigError(f"{path}: invalid YAML: {error}") from error

    try:
        return parse_vision_config(data, profile)
    except ConfigError as error:
        raise ConfigError(f"{path}: {error}") from None


def parse_vision_config(data: Any, profile: Optional[str] = None) -> VisionConfig:
    root = _require_mapping(data, "config")

    profiles = _require_mapping(root.get("profiles"), "profiles")
    if not profiles:
        raise ConfigError("'profiles' must define at least one color profile")

    name = profile if profile is not None else root.get("active_profile")
    if not isinstance(name, str) or not name:
        raise ConfigError("'active_profile' must be a profile name")
    if name not in profiles:
        raise ConfigError(f"unknown profile '{name}', available: {', '.join(profiles)}")

    hsv_ranges = _parse_profile(profiles[name], f"profiles.{name}")
    detection = _parse_detection(root.get("detection", {}))
    plate = _parse_plate(root.get("plate"))

    return VisionConfig(
        profile=name,
        hsv_ranges=hsv_ranges,
        available_profiles=tuple(profiles),
        plate=plate,
        **detection,
    )


def _parse_profile(data: Any, where: str) -> Tuple[HsvRange, ...]:
    profile = _require_mapping(data, where)
    ranges = profile.get("hsv_ranges")
    if not isinstance(ranges, list) or not ranges:
        raise ConfigError(f"{where}.hsv_ranges must be a non-empty list")

    result: List[HsvRange] = []
    for index, item in enumerate(ranges):
        item_where = f"{where}.hsv_ranges[{index}]"
        entry = _require_mapping(item, item_where)
        lower = _parse_hsv(entry.get("lower"), f"{item_where}.lower")
        upper = _parse_hsv(entry.get("upper"), f"{item_where}.upper")
        for channel, low, high in zip(HSV_NAMES, lower, upper):
            if low > high:
                raise ConfigError(
                    f"{item_where}: lower {channel}={low} is greater than upper {channel}={high} "
                    "(for hues wrapping around 0/179 use two ranges)"
                )
        result.append(HsvRange(lower=lower, upper=upper))
    return tuple(result)


def _parse_hsv(value: Any, where: str) -> Hsv:
    if not isinstance(value, list) or len(value) != 3:
        raise ConfigError(f"{where} must be a list of 3 integers [H, S, V]")
    result = []
    for channel, limit, number in zip(HSV_NAMES, HSV_LIMITS, value):
        if isinstance(number, bool) or not isinstance(number, int):
            raise ConfigError(f"{where}: {channel} must be an integer, got {number!r}")
        if not 0 <= number <= limit:
            raise ConfigError(f"{where}: {channel}={number} is out of range 0-{limit}")
        result.append(number)
    return result[0], result[1], result[2]


def _parse_detection(data: Any) -> Dict[str, Any]:
    detection = _require_mapping(data, "detection")
    unknown = set(detection) - set(DETECTION_DEFAULTS)
    if unknown:
        raise ConfigError(f"detection: unknown keys: {', '.join(sorted(unknown))}")

    values = {**DETECTION_DEFAULTS, **detection}

    for key in ("min_area", "max_area"):
        number = values[key]
        if isinstance(number, bool) or not isinstance(number, (int, float)) or number <= 0:
            raise ConfigError(f"detection.{key} must be a positive number, got {number!r}")
    if values["min_area"] >= values["max_area"]:
        raise ConfigError("detection.min_area must be smaller than detection.max_area")

    for key in ("blur_kernel", "morph_kernel"):
        number = values[key]
        if isinstance(number, bool) or not isinstance(number, int) or number < 1 or number % 2 == 0:
            raise ConfigError(f"detection.{key} must be a positive odd integer, got {number!r}")

    return {
        "min_area": float(values["min_area"]),
        "max_area": float(values["max_area"]),
        "blur_kernel": values["blur_kernel"],
        "morph_kernel": values["morph_kernel"],
    }


PLATE_KEYS = {"center_px", "radius_px", "diameter_mm", "mirror_x", "rotation_deg"}


def _parse_plate(data: Any) -> PlateCalibration:
    if data is None:
        raise ConfigError("missing 'plate' section (center_px, radius_px, diameter_mm)")
    plate = _require_mapping(data, "plate")
    unknown = set(plate) - PLATE_KEYS
    if unknown:
        raise ConfigError(f"plate: unknown keys: {', '.join(sorted(unknown))}")

    center = plate.get("center_px")
    if (
        not isinstance(center, list)
        or len(center) != 2
        or not all(_is_number(v) and v >= 0 for v in center)
    ):
        raise ConfigError("plate.center_px must be a list of 2 non-negative numbers [x, y]")

    for key in ("radius_px", "diameter_mm"):
        value = plate.get(key)
        if not _is_number(value) or value <= 0:
            raise ConfigError(f"plate.{key} must be a positive number, got {value!r}")

    mirror_x = plate.get("mirror_x", True)
    if not isinstance(mirror_x, bool):
        raise ConfigError(f"plate.mirror_x must be true or false, got {mirror_x!r}")

    rotation = plate.get("rotation_deg", 0)
    if not _is_number(rotation) or not -360 <= rotation <= 360:
        raise ConfigError(f"plate.rotation_deg must be a number between -360 and 360, got {rotation!r}")

    return PlateCalibration(
        center_px=(float(center[0]), float(center[1])),
        radius_px=float(plate["radius_px"]),
        diameter_mm=float(plate["diameter_mm"]),
        mirror_x=mirror_x,
        rotation_deg=float(rotation),
    )


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _require_mapping(value: Any, where: str) -> Dict[str, Any]:
    if value is None:
        value = {}
    if not isinstance(value, dict):
        raise ConfigError(f"'{where}' must be a mapping")
    return value
