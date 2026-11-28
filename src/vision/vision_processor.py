import logging
import threading
import time
from dataclasses import dataclass
from typing import Optional

from src.core.frame_buffer import BufferClosedError, FrameBuffer, LatestBuffer
from src.vision.ball_detector import BallDetector

logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class BallMeasurement:
    frame_id: int
    timestamp: float
    detected: bool
    x: Optional[float] = None
    y: Optional[float] = None
    radius: Optional[float] = None


class BallBuffer(LatestBuffer[BallMeasurement]):
    name = "ball buffer"


class VisionProcessor:
    name = "vision"

    def __init__(self, frame_buffer: FrameBuffer, ball_buffer: BallBuffer, detector: BallDetector):
        self.frame_buffer = frame_buffer
        self.ball_buffer = ball_buffer
        self.detector = detector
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

    def _loop(self) -> None:
        last_frame_id = 0
        was_detected = None
        while self._running.is_set():
            frame = self.frame_buffer.wait_for_next_frame(last_frame_id, timeout=1.0)
            if frame is None:
                continue
            last_frame_id = frame.frame_id

            try:
                detection = self.detector.detect_details(frame.image)
            except Exception:
                logger.exception("Ball detection failed")
                time.sleep(0.1)
                continue

            if detection is None:
                measurement = BallMeasurement(frame.frame_id, frame.timestamp, detected=False)
            else:
                measurement = BallMeasurement(
                    frame.frame_id,
                    frame.timestamp,
                    detected=True,
                    x=detection.x,
                    y=detection.y,
                    radius=detection.radius,
                )

            if measurement.detected != was_detected:
                logger.info("Ball %s", "detected" if measurement.detected else "not detected")
                was_detected = measurement.detected

            try:
                self.ball_buffer.put(measurement)
            except BufferClosedError:
                break
