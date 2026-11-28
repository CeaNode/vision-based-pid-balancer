import argparse
import logging
import threading

import cv2

from src.core.core import Core
from src.core.frame_buffer import FrameBuffer
from src.hardware.camera import Camera
from src.vision.ball_detector import BallDetector
from src.vision.stream_server import StreamServer

logger = logging.getLogger("ball_test")


class DebugVision:
    name = "debug vision"

    def __init__(self, frames: FrameBuffer, output: FrameBuffer, detector: BallDetector, show_mask: bool):
        self.frames = frames
        self.output = output
        self.detector = detector
        self.show_mask = show_mask
        self._running = threading.Event()
        self._thread = None

    def start(self) -> None:
        self._running.set()
        self._thread = threading.Thread(target=self._loop, name="debug-vision", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running.clear()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def _loop(self) -> None:
        last_id = 0
        last_state = None
        while self._running.is_set():
            frame = self.frames.wait_for_next_frame(last_id, timeout=1.0)
            if frame is None:
                continue
            last_id = frame.frame_id

            detection = self.detector.detect_details(frame.image)
            if self.show_mask:
                mask = self.detector.create_mask(frame.image)
                image = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
            else:
                image = frame.image.copy()

            if detection is not None:
                center = (int(detection.x), int(detection.y))
                cv2.circle(image, center, int(detection.radius), (0, 255, 0), 2)
                cv2.drawMarker(image, center, (0, 255, 0), cv2.MARKER_CROSS, 20, 2)
                text = f"x={detection.x:.0f} y={detection.y:.0f} r={detection.radius:.0f}"
            else:
                text = "no ball"
            cv2.putText(image, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)

            state = text if detection is None else "ball"
            if state != last_state or frame.frame_id % 30 == 0:
                logger.info(text)
                last_state = state

            try:
                self.output.publish(image)
            except Exception:
                break


def main() -> None:
    parser = argparse.ArgumentParser(description="Live ball detection test")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--mask", action="store_true", help="show the binary mask instead of the camera image")
    parser.add_argument("--config", default=None, help="path to vision config (default: config/vision.yaml)")
    parser.add_argument("--profile", default=None, help="color profile to use instead of active_profile")
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    logging.getLogger("werkzeug").setLevel(logging.WARNING)

    frames = FrameBuffer("camera frames")
    debug_frames = FrameBuffer("debug frames")

    core = Core()
    core.add(frames)
    core.add(debug_frames)
    core.add(Camera(frames))
    detector = BallDetector.from_file(args.config, args.profile)
    core.add(DebugVision(frames, debug_frames, detector, args.mask))
    core.add(StreamServer(debug_frames, port=args.port))
    core.run()


if __name__ == "__main__":
    main()
