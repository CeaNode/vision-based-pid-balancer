import logging
import threading
import time
from typing import Callable, List, Optional, Protocol, Sequence, Tuple

from src.hardware.servo_config import ServoControllerConfig
from src.hardware.servo_motion import clamp_offset, clamp_offsets, offset_to_ticks, step_all

logger = logging.getLogger(__name__)

RECONNECT_INTERVAL = 2.0
PARK_TIMEOUT = 2.0


class PwmDriver(Protocol):
    def set_frequency(self, frequency_hz: float) -> None: ...

    def set_ticks(self, channel: int, ticks: int) -> None: ...

    def disable_all(self) -> None: ...

    def close(self) -> None: ...


def default_driver_factory(bus: int, address: int) -> PwmDriver:
    from src.hardware.pca9685 import PCA9685

    return PCA9685(bus, address)


class ServoController:
    name = "servo controller"

    def __init__(
        self,
        config: ServoControllerConfig,
        driver_factory: Callable[[int, int], PwmDriver] = default_driver_factory,
    ):
        self.config = config
        self._driver_factory = driver_factory
        self._servos = config.servos
        zero = tuple(0.0 for _ in self._servos)

        self._lock = threading.Lock()
        self._targets: Tuple[float, ...] = zero
        self._positions: Tuple[float, ...] = zero
        self._written: List[Optional[int]] = [None] * len(self._servos)

        self._driver: Optional[PwmDriver] = None
        self._last_connect_attempt = 0.0
        self._running = threading.Event()
        self._thread: Optional[threading.Thread] = None

    @property
    def connected(self) -> bool:
        return self._driver is not None

    @property
    def targets(self) -> Tuple[float, ...]:
        with self._lock:
            return self._targets

    @property
    def positions(self) -> Tuple[float, ...]:
        with self._lock:
            return self._positions

    def set_targets(self, offsets_deg: Sequence[float]) -> Tuple[float, ...]:
        clamped = clamp_offsets(self._servos, offsets_deg)
        with self._lock:
            self._targets = clamped
        return clamped

    def set_target(self, index: int, offset_deg: float) -> float:
        clamped = clamp_offset(self._servos[index], offset_deg)
        with self._lock:
            targets = list(self._targets)
            targets[index] = clamped
            self._targets = tuple(targets)
        return clamped

    def center(self) -> None:
        self.set_targets([0.0] * len(self._servos))

    def start(self) -> None:
        if self._running.is_set():
            return
        self._connect()
        self._running.set()
        self._thread = threading.Thread(target=self._loop, name="servo-controller", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running.clear()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        self.center()
        self._park()
        self._disconnect(disable=True)

    def update(self, dt: float) -> Tuple[float, ...]:
        max_step = self.config.max_speed_deg_s * max(0.0, dt)
        with self._lock:
            self._positions = step_all(self._positions, self._targets, max_step)
            positions = self._positions
        self._write(positions)
        return positions

    def _loop(self) -> None:
        period = 1.0 / self.config.update_rate_hz
        last = time.monotonic()
        while self._running.is_set():
            now = time.monotonic()
            dt = min(now - last, 0.1)
            last = now
            try:
                if self._driver is None and now - self._last_connect_attempt >= RECONNECT_INTERVAL:
                    self._connect()
                self.update(dt)
            except Exception:
                logger.exception("Servo update failed")
            time.sleep(max(0.0, period - (time.monotonic() - now)))

    def _park(self) -> None:
        if self._driver is None:
            return
        period = 1.0 / self.config.update_rate_hz
        deadline = time.monotonic() + PARK_TIMEOUT
        while time.monotonic() < deadline:
            positions = self.update(period)
            if self._driver is None or all(abs(p) < 1e-6 for p in positions):
                return
            time.sleep(period)

    def _connect(self) -> None:
        self._last_connect_attempt = time.monotonic()
        try:
            driver = self._driver_factory(self.config.i2c_bus, self.config.address)
        except Exception as error:
            logger.error(
                "PCA9685 not available on I2C bus %d at 0x%02X: %s",
                self.config.i2c_bus,
                self.config.address,
                error,
            )
            return
        try:
            driver.set_frequency(self.config.pwm_frequency_hz)
        except Exception as error:
            logger.error("PCA9685 initialization failed: %s", error)
            _close_quietly(driver)
            return
        self._driver = driver
        self._written = [None] * len(self._servos)
        logger.info("PCA9685 ready (bus %d, address 0x%02X)", self.config.i2c_bus, self.config.address)

    def _disconnect(self, disable: bool) -> None:
        driver, self._driver = self._driver, None
        if driver is None:
            return
        if disable:
            try:
                driver.disable_all()
                logger.info("Servo PWM disabled")
            except Exception as error:
                logger.error("Could not disable servo PWM: %s", error)
        _close_quietly(driver)

    def _write(self, positions: Sequence[float]) -> None:
        driver = self._driver
        if driver is None:
            return
        try:
            for index, (settings, position) in enumerate(zip(self._servos, positions)):
                ticks = offset_to_ticks(settings, position, self.config.pwm_frequency_hz)
                if ticks != self._written[index]:
                    driver.set_ticks(settings.channel, ticks)
                    self._written[index] = ticks
        except OSError as error:
            logger.error("I2C write to PCA9685 failed, reconnecting: %s", error)
            self._disconnect(disable=False)


def _close_quietly(driver: PwmDriver) -> None:
    try:
        driver.close()
    except Exception:
        pass
