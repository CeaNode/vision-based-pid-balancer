import math
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

from src.kinematics.kinematics_config import KinematicsConfig, KinematicsConfigError, ServoGeometry

Vector = Tuple[float, float, float]
Matrix = Tuple[Vector, Vector, Vector]

SEARCH_STEPS = 30


class UnreachableTiltError(ValueError):
    pass


@dataclass(frozen=True)
class ServoAngles:
    angles_deg: Tuple[float, ...]
    roll_deg: float
    pitch_deg: float
    limited: bool = False


class PlateKinematics:
    def __init__(self, config: KinematicsConfig):
        self.config = config
        try:
            self.neutral = self.solve(0.0, 0.0)
        except UnreachableTiltError as error:
            raise KinematicsConfigError(f"geometry cannot reach zero tilt: {error}") from error

    @property
    def neutral_angles_deg(self) -> Tuple[float, ...]:
        return self.neutral.angles_deg

    def solve(self, roll_deg: float, pitch_deg: float) -> ServoAngles:
        _check_finite(roll_deg, pitch_deg)
        if abs(roll_deg) > self.config.max_roll_deg:
            raise UnreachableTiltError(
                f"roll {roll_deg:.2f} deg exceeds the limit of {self.config.max_roll_deg:.2f} deg"
            )
        if abs(pitch_deg) > self.config.max_pitch_deg:
            raise UnreachableTiltError(
                f"pitch {pitch_deg:.2f} deg exceeds the limit of {self.config.max_pitch_deg:.2f} deg"
            )

        angles = []
        for servo, angle in zip(self.config.servos, self._raw_angles(roll_deg, pitch_deg)):
            if angle is None:
                raise UnreachableTiltError(
                    f"{servo.name}: rod cannot reach the plate at roll {roll_deg:.2f}, pitch {pitch_deg:.2f}"
                )
            if not servo.min_angle_deg <= angle <= servo.max_angle_deg:
                raise UnreachableTiltError(
                    f"{servo.name}: angle {angle:.2f} deg outside "
                    f"[{servo.min_angle_deg:.1f}, {servo.max_angle_deg:.1f}]"
                )
            angles.append(angle)
        return ServoAngles(tuple(angles), roll_deg, pitch_deg)

    def solve_limited(self, roll_deg: float, pitch_deg: float) -> ServoAngles:
        _check_finite(roll_deg, pitch_deg)
        roll = _clamp(roll_deg, self.config.max_roll_deg)
        pitch = _clamp(pitch_deg, self.config.max_pitch_deg)
        limited = roll != roll_deg or pitch != pitch_deg

        try:
            result = self.solve(roll, pitch)
            return ServoAngles(result.angles_deg, roll, pitch, limited)
        except UnreachableTiltError:
            pass

        best = self.neutral
        low, high = 0.0, 1.0
        for _ in range(SEARCH_STEPS):
            scale = (low + high) / 2.0
            try:
                best = self.solve(roll * scale, pitch * scale)
                low = scale
            except UnreachableTiltError:
                high = scale
        return ServoAngles(best.angles_deg, best.roll_deg, best.pitch_deg, True)

    def _raw_angles(self, roll_deg: float, pitch_deg: float) -> Tuple[Optional[float], ...]:
        rotation = plate_rotation(roll_deg, pitch_deg)
        center = (0.0, 0.0, self.config.plate_center_height_mm)
        return tuple(
            servo_angle(servo, _add(center, _rotate(rotation, servo.plate_point_mm)))
            for servo in self.config.servos
        )


def plate_rotation(roll_deg: float, pitch_deg: float) -> Matrix:
    roll = math.radians(roll_deg)
    pitch = math.radians(pitch_deg)
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    return (
        (cr, -sr * sp, -sr * cp),
        (0.0, cp, -sp),
        (sr, cr * sp, cr * cp),
    )


def servo_angle(servo: ServoGeometry, plate_point: Sequence[float]) -> Optional[float]:
    direction = math.radians(servo.arm_direction_deg)
    ax, ay = math.cos(direction), math.sin(direction)
    dx = plate_point[0] - servo.pivot_mm[0]
    dy = plate_point[1] - servo.pivot_mm[1]
    dz = plate_point[2] - servo.pivot_mm[2]

    arm = servo.arm_length_mm
    e = 2.0 * arm * (dx * ax + dy * ay)
    f = 2.0 * arm * dz
    g = dx * dx + dy * dy + dz * dz + arm * arm - servo.rod_length_mm ** 2

    amplitude = math.hypot(e, f)
    if amplitude == 0.0 or abs(g) > amplitude:
        return None

    base = math.atan2(f, e)
    offset = math.acos(g / amplitude)
    middle = (servo.min_angle_deg + servo.max_angle_deg) / 2.0
    candidates = (_wrap(math.degrees(base + offset)), _wrap(math.degrees(base - offset)))
    return min(candidates, key=lambda angle: abs(angle - middle))


def _rotate(matrix: Matrix, vector: Vector) -> Vector:
    return tuple(sum(row[i] * vector[i] for i in range(3)) for row in matrix)


def _add(a: Vector, b: Vector) -> Vector:
    return a[0] + b[0], a[1] + b[1], a[2] + b[2]


def _wrap(angle_deg: float) -> float:
    return (angle_deg + 180.0) % 360.0 - 180.0


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def _check_finite(*values: float) -> None:
    if not all(math.isfinite(value) for value in values):
        raise UnreachableTiltError(f"tilt must be finite, got {values}")
