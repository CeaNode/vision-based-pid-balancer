import logging
import signal
import threading
from typing import List, Protocol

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
