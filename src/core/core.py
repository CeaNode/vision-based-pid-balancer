import logging
import signal
import threading
from pathlib import Path
from typing import List, Optional, Protocol, Union

from src.config.loader import load_servo_config
from src.hardware.servo_controller import ServoController

logger = logging.getLogger(__name__)


class Component(Protocol):
    name: str

    def start(self) -> None: ...

    def stop(self) -> None: ...


class Core:
    def __init__(self):
        self._components: List[Component] = []
        self._started: List[Component] = []
        self._stop_event = threading.Event()

    def add(self, component: Component) -> "Core":
        self._components.append(component)
        return self

    def add_servo_controller(self, config_path: Optional[Union[str, Path]] = None) -> ServoController:
        config = load_servo_config(config_path)
        logger.info(
            "Servo config loaded: %d servos, PCA9685 at 0x%02X, %.0f Hz",
            len(config.servos),
            config.address,
            config.pwm_frequency_hz,
        )
        controller = ServoController(config)
        self.add(controller)
        return controller

    def run(self) -> None:
        self._install_signal_handlers()
        try:
            self._start_all()
            logger.info("Running - press Ctrl+C to stop")
            self._stop_event.wait()
        finally:
            self._stop_all()

    def stop(self) -> None:
        self._stop_event.set()

    def _start_all(self) -> None:
        for component in self._components:
            logger.info("Starting %s", component.name)
            component.start()
            self._started.append(component)

    def _stop_all(self) -> None:
        while self._started:
            component = self._started.pop()
            logger.info("Stopping %s", component.name)
            try:
                component.stop()
            except Exception:
                logger.exception("Error while stopping %s", component.name)
        logger.info("Shutdown complete")

    def _install_signal_handlers(self) -> None:
        def handle_signal(signum, _frame):
            logger.info("Received %s, shutting down", signal.Signals(signum).name)
            self.stop()

        signal.signal(signal.SIGINT, handle_signal)
        signal.signal(signal.SIGTERM, handle_signal)
