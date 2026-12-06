from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import cv2
import numpy as np

from src.vision.vision_config import VisionConfig, load_vision_config

HsvRange = Tuple[Tuple[int, int, int], Tuple[int, int, int]]

DEFAULT_HSV_RANGES: Sequence[HsvRange] = (
    ((140, 80, 80), (179, 255, 255)),
    ((0, 80, 80), (5, 255, 255)),
)


@dataclass(frozen=True)
class BallDetection:
    x: float
    y: float
    radius: float
    area: float

    @property
    def center(self) -> Tuple[float, float]:
        return self.x, self.y


class BallDetector:
    def __init__(
        self,
        hsv_ranges: Sequence[HsvRange] = DEFAULT_HSV_RANGES,
        min_area: float = 300.0,
        max_area: float = 120000.0,
        blur_kernel: int = 5,
        morph_kernel: int = 5,
    ):
        self.hsv_ranges = [
            (np.array(low, dtype=np.uint8), np.array(high, dtype=np.uint8)) for low, high in hsv_ranges
        ]
        self.min_area = min_area
        self.max_area = max_area
        self.blur_kernel = blur_kernel
        self._morph = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (morph_kernel, morph_kernel))

    @classmethod
    def from_config(cls, config: VisionConfig) -> "BallDetector":
        return cls(
            hsv_ranges=[(r.lower, r.upper) for r in config.hsv_ranges],
            min_area=config.min_area,
            max_area=config.max_area,
            blur_kernel=config.blur_kernel,
            morph_kernel=config.morph_kernel,
        )

    @classmethod
    def from_file(cls, path=None, profile: Optional[str] = None) -> "BallDetector":
        return cls.from_config(load_vision_config(path, profile))

    def detect(self, image: np.ndarray) -> Optional[Tuple[float, float]]:
        detection = self.detect_details(image)
        return detection.center if detection else None

    def detect_details(self, image: np.ndarray) -> Optional[BallDetection]:
        mask = self.create_mask(image)
        contour = self._find_ball_contour(mask)
        if contour is None:
            return None

        moments = cv2.moments(contour)
        if moments["m00"] == 0:
            return None
        x = moments["m10"] / moments["m00"]
        y = moments["m01"] / moments["m00"]
        _, radius = cv2.minEnclosingCircle(contour)
        return BallDetection(x=x, y=y, radius=radius, area=cv2.contourArea(contour))

    def create_mask(self, image: np.ndarray) -> np.ndarray:
        if self.blur_kernel > 1:
            image = cv2.GaussianBlur(image, (self.blur_kernel, self.blur_kernel), 0)
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for low, high in self.hsv_ranges:
            mask |= cv2.inRange(hsv, low, high)

        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._morph)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._morph)
        return mask

    def _find_ball_contour(self, mask: np.ndarray) -> Optional[np.ndarray]:
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        valid = [c for c in contours if self.min_area <= cv2.contourArea(c) <= self.max_area]
        if not valid:
            return None
        return max(valid, key=cv2.contourArea)
