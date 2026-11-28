from typing import Optional

import cv2
import numpy as np

from src.core.frame_buffer import Frame
from src.vision.vision_processor import BallBuffer, BallMeasurement

MARKER_COLOR = (0, 255, 0)
TEXT_COLOR_OK = (255, 255, 255)
TEXT_COLOR_LOST = (90, 90, 255)
PANEL_COLOR = (0, 0, 0)
PANEL_ALPHA = 0.75
FONT = cv2.FONT_HERSHEY_SIMPLEX
FONT_SCALE = 0.6
FONT_THICKNESS = 1
PANEL_MARGIN = 10
PANEL_PADDING = 8


def draw_ball_overlay(image: np.ndarray, measurement: Optional[BallMeasurement]) -> np.ndarray:
    output = image.copy()

    if measurement is not None and measurement.detected:
        center = (int(round(measurement.x)), int(round(measurement.y)))
        if measurement.radius:
            cv2.circle(output, center, int(round(measurement.radius)), MARKER_COLOR, 2, cv2.LINE_AA)
        cv2.drawMarker(output, center, MARKER_COLOR, cv2.MARKER_CROSS, 20, 2, cv2.LINE_AA)
        text = f"Ball: x={measurement.x:.0f}  y={measurement.y:.0f}"
        color = TEXT_COLOR_OK
    else:
        text = "Ball not detected"
        color = TEXT_COLOR_LOST

    _draw_panel(output, text, color)
    return output


def _draw_panel(image: np.ndarray, text: str, color) -> None:
    (text_w, text_h), baseline = cv2.getTextSize(text, FONT, FONT_SCALE, FONT_THICKNESS)
    x0, y0 = PANEL_MARGIN, PANEL_MARGIN
    x1 = x0 + text_w + 2 * PANEL_PADDING
    y1 = y0 + text_h + baseline + 2 * PANEL_PADDING

    region = image[y0:y1, x0:x1]
    panel = np.full_like(region, PANEL_COLOR)
    cv2.addWeighted(panel, PANEL_ALPHA, region, 1 - PANEL_ALPHA, 0, dst=region)

    origin = (x0 + PANEL_PADDING, y0 + PANEL_PADDING + text_h)
    cv2.putText(image, text, origin, FONT, FONT_SCALE, color, FONT_THICKNESS, cv2.LINE_AA)


class BallOverlay:
    def __init__(self, ball_buffer: BallBuffer):
        self.ball_buffer = ball_buffer

    def __call__(self, frame: Frame) -> np.ndarray:
        return draw_ball_overlay(frame.image, self.ball_buffer.latest())
