from __future__ import annotations

import logging
import threading
import time
from typing import TYPE_CHECKING, Optional, Tuple

if TYPE_CHECKING:
    from picamera2 import Picamera2

from src.core.frame_buffer import BufferClosedError, Frame, FrameBuffer

logger = logging.getLogger(__name__)

DEFAULT_SENSOR_MODE = (1296, 972)


class Camera:
    name = "camera"

    def __init__(
        self,
        frame_buffer: FrameBuffer,
        width: int = 640,
        height: int = 480,
        fps: int = 30,
        sensor_mode: Tuple[int, int] = DEFAULT_SENSOR_MODE,
    ):
        self.frame_buffer = frame_buffer
        self.width = width
        self.height = height
        self.fps = fps
        self.sensor_mode = sensor_mode

        self._picam: Optional[Picamera2] = None
        self._thread: Optional[threading.Thread] = None
        self._running = threading.Event()

    def start(self) -> None:
        if self._running.is_set():
            return

        from picamera2 import Picamera2

        self._picam = Picamera2()
        try:
            config = self._picam.create_video_configuration(
                main={"size": (self.width, self.height), "format": "RGB888"},
                raw={"size": self.sensor_mode},
                controls={"FrameRate": self.fps},
            )
            self._picam.configure(config)
            self._picam.start()
        except Exception:
            self._picam.close()
            self._picam = None
            raise

        self._running.set()
        self._thread = threading.Thread(target=self._capture_loop, name="camera-capture", daemon=True)
        self._thread.start()
        logger.info("Camera started (%dx%d @ %d fps)", self.width, self.height, self.fps)

    def stop(self) -> None:
        self._running.clear()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

        if self._picam is not None:
            try:
                self._picam.stop()
            finally:
                self._picam.close()
                self._picam = None
            logger.info("Camera stopped")

    @property
    def is_running(self) -> bool:
        return self._running.is_set()

    def get_latest_frame(self) -> Optional[Frame]:
        return self.frame_buffer.latest()

    def _capture_loop(self) -> None:
        while self._running.is_set():
            try:
                image = self._picam.capture_array("main")
            except Exception:
                if self._running.is_set():
                    logger.exception("Frame capture failed")
                    time.sleep(0.1)
                continue

            try:
                self.frame_buffer.publish(image)
            except BufferClosedError:
                break
