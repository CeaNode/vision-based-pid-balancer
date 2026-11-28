import threading
import time
from dataclasses import dataclass
from typing import Callable, Generic, Optional, TypeVar

import numpy as np

T = TypeVar("T")


class BufferClosedError(RuntimeError):
    pass


class LatestBuffer(Generic[T]):
    name = "buffer"

    def __init__(self, name: Optional[str] = None):
        if name is not None:
            self.name = name
        self._condition = threading.Condition(threading.Lock())
        self._value: Optional[T] = None
        self._sequence = 0
        self._closed = False

    def start(self) -> None:
        with self._condition:
            self._value = None
            self._sequence = 0
            self._closed = False

    def stop(self) -> None:
        self.close()

    def close(self) -> None:
        with self._condition:
            self._closed = True
            self._value = None
            self._condition.notify_all()

    @property
    def closed(self) -> bool:
        return self._closed

    def put(self, value: T) -> T:
        return self._publish(lambda _sequence: value)

    def _publish(self, build: Callable[[int], T]) -> T:
        with self._condition:
            if self._closed:
                raise BufferClosedError(f"{self.name} is closed")
            sequence = self._sequence + 1
            value = build(sequence)
            self._sequence = sequence
            self._value = value
            self._condition.notify_all()
            return value

    @property
    def sequence(self) -> int:
        return self._sequence

    def latest(self) -> Optional[T]:
        with self._condition:
            return self._value

    def wait_for_next(self, last_sequence: int = 0, timeout: Optional[float] = None) -> Optional[T]:
        with self._condition:
            self._condition.wait_for(
                lambda: self._sequence > last_sequence or self._closed,
                timeout=timeout,
            )
            if self._closed or self._sequence <= last_sequence:
                return None
            return self._value


@dataclass(frozen=True)
class Frame:
    frame_id: int
    timestamp: float
    wall_time: float
    width: int
    height: int
    channels: int
    image: np.ndarray

    @property
    def age(self) -> float:
        return time.monotonic() - self.timestamp


class FrameBuffer(LatestBuffer[Frame]):
    name = "frame buffer"

    def publish(self, image: np.ndarray) -> Frame:
        image.setflags(write=False)
        height, width = image.shape[:2]
        channels = image.shape[2] if image.ndim == 3 else 1
        timestamp, wall_time = time.monotonic(), time.time()

        return self._publish(
            lambda sequence: Frame(
                frame_id=sequence,
                timestamp=timestamp,
                wall_time=wall_time,
                width=width,
                height=height,
                channels=channels,
                image=image,
            )
        )

    def wait_for_next_frame(self, last_frame_id: int = 0, timeout: Optional[float] = None) -> Optional[Frame]:
        return self.wait_for_next(last_frame_id, timeout)
