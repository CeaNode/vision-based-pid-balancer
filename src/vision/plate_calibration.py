import math
from dataclasses import dataclass
from typing import Tuple


@dataclass(frozen=True)
class PlatePosition:
    x_mm: float
    y_mm: float
    x_norm: float
    y_norm: float
    distance_mm: float
    outside_plate: bool


@dataclass(frozen=True)
class PlateCalibration:
    center_px: Tuple[float, float]
    radius_px: float
    diameter_mm: float
    mirror_x: bool = True
    rotation_deg: float = 0.0

    @property
    def radius_mm(self) -> float:
        return self.diameter_mm / 2.0

    @property
    def mm_per_px(self) -> float:
        return self.radius_mm / self.radius_px

    def to_plate(self, x_px: float, y_px: float) -> PlatePosition:
        dx = x_px - self.center_px[0]
        dy = self.center_px[1] - y_px
        if self.mirror_x:
            dx = -dx

        angle = math.radians(self.rotation_deg)
        cos_a, sin_a = math.cos(angle), math.sin(angle)
        x = (dx * cos_a - dy * sin_a) * self.mm_per_px
        y = (dx * sin_a + dy * cos_a) * self.mm_per_px

        distance = math.hypot(x, y)
        return PlatePosition(
            x_mm=x,
            y_mm=y,
            x_norm=x / self.radius_mm,
            y_norm=y / self.radius_mm,
            distance_mm=distance,
            outside_plate=distance > self.radius_mm,
        )

    def to_image(self, x_mm: float, y_mm: float) -> Tuple[float, float]:
        angle = math.radians(self.rotation_deg)
        cos_a, sin_a = math.cos(angle), math.sin(angle)
        dx = (x_mm * cos_a + y_mm * sin_a) / self.mm_per_px
        dy = (-x_mm * sin_a + y_mm * cos_a) / self.mm_per_px
        if self.mirror_x:
            dx = -dx
        return self.center_px[0] + dx, self.center_px[1] - dy
