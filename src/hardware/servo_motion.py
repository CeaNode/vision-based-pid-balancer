import math
from typing import Sequence, Tuple

from src.hardware.servo_config import ServoSettings

PCA9685_RESOLUTION = 4096


def clamp_offset(settings: ServoSettings, offset_deg: float) -> float:
    if not math.isfinite(offset_deg):
        raise ValueError(f"{settings.name}: target must be finite, got {offset_deg}")
    return max(-settings.max_offset_deg, min(settings.max_offset_deg, offset_deg))


def clamp_offsets(servos: Sequence[ServoSettings], offsets: Sequence[float]) -> Tuple[float, ...]:
    if len(offsets) != len(servos):
        raise ValueError(f"expected {len(servos)} targets, got {len(offsets)}")
    return tuple(clamp_offset(settings, offset) for settings, offset in zip(servos, offsets))


def step_towards(current: float, target: float, max_step: float) -> float:
    if max_step < 0:
        raise ValueError(f"max_step must not be negative, got {max_step}")
    delta = target - current
    if abs(delta) <= max_step:
        return target
    return current + math.copysign(max_step, delta)


def step_all(
    current: Sequence[float], target: Sequence[float], max_step: float
) -> Tuple[float, ...]:
    return tuple(step_towards(c, t, max_step) for c, t in zip(current, target))


def offset_to_angle(settings: ServoSettings, offset_deg: float) -> float:
    return settings.neutral_deg + settings.direction * clamp_offset(settings, offset_deg)


def angle_to_pulse_us(settings: ServoSettings, angle_deg: float) -> float:
    angle = max(0.0, min(180.0, angle_deg))
    span = settings.max_pulse_us - settings.min_pulse_us
    return settings.min_pulse_us + span * angle / 180.0


def pulse_to_ticks(pulse_us: float, frequency_hz: float) -> int:
    period_us = 1_000_000.0 / frequency_hz
    ticks = int(round(pulse_us / period_us * PCA9685_RESOLUTION))
    return max(0, min(PCA9685_RESOLUTION - 1, ticks))


def offset_to_ticks(settings: ServoSettings, offset_deg: float, frequency_hz: float) -> int:
    return pulse_to_ticks(angle_to_pulse_us(settings, offset_to_angle(settings, offset_deg)), frequency_hz)
