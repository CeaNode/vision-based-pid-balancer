from typing import Optional

import cv2
import numpy as np

from src.core.frame_buffer import Frame
from src.vision.plate_calibration import PlateCalibration
from src.vision.vision_processor import BallBuffer, BallMeasurement, BallStatus

MARKER_COLOR = (0, 255, 0)
MARKER_COLOR_OUTSIDE = (0, 165, 255)
PLATE_COLOR = (255, 200, 0)
TEXT_COLOR_OK = (255, 255, 255)
TEXT_COLOR_OUTSIDE = (0, 165, 255)
TEXT_COLOR_LOST = (90, 90, 255)
PANEL_COLOR = (0, 0, 0)
PANEL_ALPHA = 0.75
FONT = cv2.FONT_HERSHEY_SIMPLEX
FONT_SCALE = 0.6
FONT_THICKNESS = 1
LINE_GAP = 6
PANEL_MARGIN = 10
PANEL_PADDING = 8
AXIS_LENGTH_MM = 15


def draw_ball_overlay(
    image: np.ndarray,
    measurement: Optional[BallMeasurement],
    calibration: Optional[PlateCalibration] = None,
) -> np.ndarray:
    output = image.copy()

    if calibration is not None:
        _draw_plate(output, calibration)

    if measurement is None or measurement.status == BallStatus.NOT_DETECTED:
        lines = ["Ball not detected"]
        color = TEXT_COLOR_LOST
    else:
        outside = measurement.status == BallStatus.OUTSIDE_PLATE
        marker = MARKER_COLOR_OUTSIDE if outside else MARKER_COLOR
        center = (int(round(measurement.x_px)), int(round(measurement.y_px)))
        if measurement.radius_px:
            cv2.circle(output, center, int(round(measurement.radius_px)), marker, 2, cv2.LINE_AA)
        cv2.drawMarker(output, center, marker, cv2.MARKER_CROSS, 20, 2, cv2.LINE_AA)

        lines = [f"Ball: x={measurement.x_mm:+.1f} mm  y={measurement.y_mm:+.1f} mm"]
        lines.append(f"pixels: ({measurement.x_px:.0f}, {measurement.y_px:.0f})")
        if outside:
            lines.append("OUTSIDE PLATE")
        color = TEXT_COLOR_OUTSIDE if outside else TEXT_COLOR_OK

    _draw_panel(output, lines, color)
    return output


def _draw_plate(image: np.ndarray, calibration: PlateCalibration) -> None:
    cx, cy = calibration.center_px
    center = (int(round(cx)), int(round(cy)))
    cv2.circle(image, center, int(round(calibration.radius_px)), PLATE_COLOR, 1, cv2.LINE_AA)

    for x_mm, y_mm, label in ((AXIS_LENGTH_MM, 0, "x"), (0, AXIS_LENGTH_MM, "y")):
        end = tuple(int(round(v)) for v in calibration.to_image(x_mm, y_mm))
        cv2.arrowedLine(image, center, end, PLATE_COLOR, 2, cv2.LINE_AA, tipLength=0.25)
        cv2.putText(image, label, (end[0] + 4, end[1] - 4), FONT, 0.5, PLATE_COLOR, 1, cv2.LINE_AA)


def _draw_panel(image: np.ndarray, lines, color) -> None:
    sizes = [cv2.getTextSize(line, FONT, FONT_SCALE, FONT_THICKNESS) for line in lines]
    line_h = max(h + baseline for (_, h), baseline in sizes)
    text_w = max(w for (w, _), _ in sizes)

    x0, y0 = PANEL_MARGIN, PANEL_MARGIN
    x1 = min(image.shape[1], x0 + text_w + 2 * PANEL_PADDING)
    y1 = min(image.shape[0], y0 + len(lines) * line_h + (len(lines) - 1) * LINE_GAP + 2 * PANEL_PADDING)

    region = image[y0:y1, x0:x1]
    panel = np.full_like(region, PANEL_COLOR)
    cv2.addWeighted(panel, PANEL_ALPHA, region, 1 - PANEL_ALPHA, 0, dst=region)

    y = y0 + PANEL_PADDING
    for line, ((_, h), _) in zip(lines, sizes):
        y += h
        cv2.putText(image, line, (x0 + PANEL_PADDING, y), FONT, FONT_SCALE, color, FONT_THICKNESS, cv2.LINE_AA)
        y += line_h - h + LINE_GAP


class BallOverlay:
    def __init__(self, ball_buffer: BallBuffer, calibration: Optional[PlateCalibration] = None):
        self.ball_buffer = ball_buffer
        self.calibration = calibration

    def __call__(self, frame: Frame) -> np.ndarray:
        return draw_ball_overlay(frame.image, self.ball_buffer.latest(), self.calibration)