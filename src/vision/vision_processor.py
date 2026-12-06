import logging
import threading
import time
from dataclasses import dataclass
from enum import Enum
from typing import Optional

from src.core.frame_buffer import BufferClosedError, FrameBuffer, LatestBuffer
from src.vision.ball_detector import BallDetector
from src.vision.plate_calibration import PlateCalibration


class BallStatus(str, Enum):
    ON_PLATE = "on_plate"
    OUTSIDE_PLATE = "outside_plate"
    NOT_DETECTED = "not_detected"


logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class BallMeasurement:
    frame_id: int
    timestamp: float
    status: BallStatus
    x_px: Optional[float] = None
    y_px: Optional[float] = None
    radius_px: Optional[float] = None
    x_mm: Optional[float] = None
    y_mm: Optional[float] = None
    x_norm: Optional[float] = None
    y_norm: Optional[float] = None
    distance_mm: Optional[float] = None

    @property
    def detected(self) -> bool:
        return self.status != BallStatus.NOT_DETECTED

    @property
    def on_plate(self) -> bool:
        return self.status == BallStatus.ON_PLATE

    def to_dict(self) -> dict:
        return {
            "frame_id": self.frame_id,
            "timestamp": self.timestamp,
            "status": self.status.value,
            "x_px": self.x_px,
            "y_px": self.y_px,
            "x_mm": self.x_mm,
            "y_mm": self.y_mm,
            "distance_mm": self.distance_mm,
        }


class BallBuffer(LatestBuffer[BallMeasurement]):
    name = "ball buffer"

    def latest_info(self) -> dict:
        measurement = self.latest()
        if measurement is None:
            return {"status": BallStatus.NOT_DETECTED.value}
        return measurement.to_dict()


class VisionProcessor:
    name = "vision"

    def __init__(
        self,
        frame_buffer: FrameBuffer,
        ball_buffer: BallBuffer,
        detector: BallDetector,
        calibration: PlateCalibration,
    ):
        self.frame_buffer = frame_buffer
        self.ball_buffer = ball_buffer
        self.detector = detector
        self.calibration = calibration
        self._running = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        self._running.set()
        self._thread = threading.Thread(target=self._loop, name="vision", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running.clear()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def measure(self, frame_id: int, timestamp: float, image) -> BallMeasurement:
        detection = self.detector.detect_details(image)
        if detection is None:
            return BallMeasurement(frame_id, timestamp, BallStatus.NOT_DETECTED)

        position = self.calibration.to_plate(detection.x, detection.y)
        return BallMeasurement(
            frame_id=frame_id,
            timestamp=timestamp,
            status=BallStatus.OUTSIDE_PLATE if position.outside_plate else BallStatus.ON_PLATE,
            x_px=detection.x,
            y_px=detection.y,
            radius_px=detection.radius,
            x_mm=position.x_mm,
            y_mm=position.y_mm,
            x_norm=position.x_norm,
            y_norm=position.y_norm,
            distance_mm=position.distance_mm,
        )

    def _loop(self) -> None:
        last_frame_id = 0
        while self._running.is_set():
            frame = self.frame_buffer.wait_for_next_frame(last_frame_id, timeout=1.0)
            if frame is None:
                continue
            last_frame_id = frame.frame_id

            try:
                measurement = self.measure(frame.frame_id, frame.timestamp, frame.image)
            except Exception:
                logger.exception("Ball detection failed")
                time.sleep(0.1)
                continue

            try:
                self.ball_buffer.put(measurement)
            except BufferClosedError:
                break

