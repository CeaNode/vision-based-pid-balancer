import logging
import threading
import time
from typing import Optional, Tuple

import numpy as np
from picamera2 import Picamera2

logger = logging.getLogger(__name__)

DEFAULT_SENSOR_MODE = (1296, 972)


class Camera:
    name = "camera"

    def __init__(
        self,
        width: int = 640,
        height: int = 480,
        fps: int = 30,
        sensor_mode: Tuple[int, int] = DEFAULT_SENSOR_MODE,
    ):
        self.width = width
        self.height = height
        self.fps = fps
        self.sensor_mode = sensor_mode

        self._picam: Optional[Picamera2] = None
        self._thread: Optional[threading.Thread] = None
        self._running = threading.Event()

        self._frame_ready = threading.Condition()
        self._frame: Optional[np.ndarray] = None
        self._frame_id = 0
        self._frame_time = 0.0


    def start(self) -> None:
        if self._running.is_set():
            return

        self._picam = Picamera2()
        config = self._picam.create_video_configuration(
            main={"size": (self.width, self.height), "format": "RGB888"},
            raw={"size": self.sensor_mode},
            controls={"FrameRate": self.fps},
        )
        self._picam.configure(config)
        self._picam.start()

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

        with self._frame_ready:
            self._frame_ready.notify_all()

    @property
    def is_running(self) -> bool:
        return self._running.is_set()

    def get_latest_frame(self) -> Optional[np.ndarray]:

        with self._frame_ready:
            return self._frame

    def wait_for_frame(
        self, last_frame_id: int = 0, timeout: float = 1.0
    ) -> Tuple[int, Optional[np.ndarray]]:

        with self._frame_ready:
            self._frame_ready.wait_for(
                lambda: self._frame_id > last_frame_id or not self._running.is_set(),
                timeout=timeout,
            )
            if self._frame_id > last_frame_id:
                return self._frame_id, self._frame
            return self._frame_id, None

    @property
    def frame_time(self) -> float:
        return self._frame_time


    def _capture_loop(self) -> None:
        while self._running.is_set():
            try:
                frame = self._picam.capture_array("main")
            except Exception:
                if self._running.is_set():
                    logger.exception("Frame capture failed")
                    time.sleep(0.1)
                continue

            with self._frame_ready:
                self._frame = frame
                self._frame_id += 1
                self._frame_time = time.monotonic()
                self._frame_ready.notify_all()
