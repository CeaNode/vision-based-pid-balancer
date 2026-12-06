import math
from typing import Optional, Tuple

import cv2
import numpy as np

from src.core.frame_buffer import Frame
from src.vision.plate_calibration import PlateCalibration
from src.vision.vision_processor import BallBuffer, BallMeasurement, BallStatus

BALL_COLOR = (0, 255, 0)
BALL_COLOR_OUTSIDE = (0, 165, 255)
PLATE_COLOR = (255, 200, 0)
CENTER_COLOR = (0, 0, 255)
X_AXIS_COLOR = (80, 80, 255)
Y_AXIS_COLOR = (80, 255, 80)
FONT = cv2.FONT_HERSHEY_SIMPLEX
AXIS_LENGTH = 40
AXIS_MARGIN = 40


def draw_ball_overlay(
    image: np.ndarray,
    measurement: Optional[BallMeasurement],
    calibration: Optional[PlateCalibration] = None,
) -> np.ndarray:
    output = image.copy()

    if calibration is not None:
        _draw_plate(output, calibration)
        _draw_axes(output, calibration)

    if measurement is None or measurement.status == BallStatus.NOT_DETECTED:
        return output

    outside = measurement.status == BallStatus.OUTSIDE_PLATE
    color = BALL_COLOR_OUTSIDE if outside else BALL_COLOR
    ball = (int(round(measurement.x_px)), int(round(measurement.y_px)))

    if calibration is not None:
        cv2.line(output, _point(calibration.center_px), ball, color, 1, cv2.LINE_AA)
    if measurement.radius_px:
        cv2.circle(output, ball, int(round(measurement.radius_px)), color, 2, cv2.LINE_AA)
    cv2.drawMarker(output, ball, color, cv2.MARKER_CROSS, 16, 2, cv2.LINE_AA)
    return output


def _draw_plate(image: np.ndarray, calibration: PlateCalibration) -> None:
    center = _point(calibration.center_px)
    cv2.circle(image, center, int(round(calibration.radius_px)), PLATE_COLOR, 2, cv2.LINE_AA)
    cv2.drawMarker(image, center, CENTER_COLOR, cv2.MARKER_CROSS, 18, 2, cv2.LINE_AA)
    cv2.circle(image, center, 3, CENTER_COLOR, -1, cv2.LINE_AA)


def _draw_axes(image: np.ndarray, calibration: PlateCalibration) -> None:
    origin = (AXIS_MARGIN + AXIS_LENGTH, image.shape[0] - AXIS_MARGIN - AXIS_LENGTH)
    for label, x_mm, y_mm, color in (("X", 1.0, 0.0, X_AXIS_COLOR), ("Y", 0.0, 1.0, Y_AXIS_COLOR)):
        dx, dy = _image_direction(calibration, x_mm, y_mm)
        tip = (int(round(origin[0] + dx * AXIS_LENGTH)), int(round(origin[1] + dy * AXIS_LENGTH)))
        cv2.arrowedLine(image, origin, tip, color, 2, cv2.LINE_AA, tipLength=0.25)
        label_pos = (int(round(tip[0] + dx * 10 - 5)), int(round(tip[1] + dy * 10 + 5)))
        cv2.putText(image, f"+{label}", label_pos, FONT, 0.45, color, 1, cv2.LINE_AA)


def _image_direction(calibration: PlateCalibration, x_mm: float, y_mm: float) -> Tuple[float, float]:
    cx, cy = calibration.center_px
    px, py = calibration.to_image(x_mm, y_mm)
    dx, dy = px - cx, py - cy
    length = math.hypot(dx, dy) or 1.0
    return dx / length, dy / length


def _point(xy) -> Tuple[int, int]:
    return int(round(xy[0])), int(round(xy[1]))


class BallOverlay:
    def __init__(self, ball_buffer: BallBuffer, calibration: Optional[PlateCalibration] = None):
        self.ball_buffer = ball_buffer
        self.calibration = calibration

    def __call__(self, frame: Frame) -> np.ndarray:
        return draw_ball_overlay(frame.image, self.ball_buffer.latest(), self.calibration)

