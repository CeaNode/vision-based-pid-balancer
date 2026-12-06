import argparse
import logging

from src.core.core import Core
from src.core.frame_buffer import FrameBuffer
from src.hardware.camera import Camera
from src.hardware.servo_config import load_servo_config
from src.hardware.servo_controller import ServoController
from src.vision.ball_detector import BallDetector
from src.vision.overlay import BallOverlay
from src.vision.stream_server import StreamServer
from src.vision.vision_config import load_vision_config
from src.vision.vision_processor import BallBuffer, VisionProcessor


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Ball balancer")
    parser.add_argument("--width", type=int, default=640, help="camera frame width (default: 640)")
    parser.add_argument("--height", type=int, default=480, help="camera frame height (default: 480)")
    parser.add_argument("--fps", type=int, default=30, help="camera frames per second (default: 30)")
    parser.add_argument("--no-stream", action="store_true", help="do not start the browser stream")
    parser.add_argument("--host", default="0.0.0.0", help="stream address (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8000, help="stream port (default: 8000)")
    parser.add_argument("--stream-fps", type=int, default=15, help="stream frames per second (default: 15)")
    parser.add_argument("--vision-config", default=None, help="vision config file (default: config/vision.yaml)")
    parser.add_argument("--profile", default=None, help="ball color profile (default: active_profile from config)")
    parser.add_argument("--no-overlay", action="store_true", help="stream the raw camera image without detection overlay")
    parser.add_argument("--servo-config", default=None, help="servo config file (default: config/servos.yaml)")
    parser.add_argument("--no-servos", action="store_true", help="run without the servo controller")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    logging.getLogger("werkzeug").setLevel(logging.WARNING)

    frame_buffer = FrameBuffer()
    ball_buffer = BallBuffer()
    vision_config = load_vision_config(args.vision_config, args.profile)
    detector = BallDetector.from_config(vision_config)

    core = Core()
    if not args.no_servos:
        core.add(ServoController(load_servo_config(args.servo_config)))
    core.add(frame_buffer)
    core.add(ball_buffer)
    core.add(Camera(frame_buffer, width=args.width, height=args.height, fps=args.fps))
    core.add(VisionProcessor(frame_buffer, ball_buffer, detector, vision_config.plate))

    if not args.no_stream:
        overlay = None if args.no_overlay else BallOverlay(ball_buffer, vision_config.plate)
        core.add(
            StreamServer(
                frame_buffer,
                host=args.host,
                port=args.port,
                fps=args.stream_fps,
                overlay=overlay,
                ball_info=ball_buffer.latest_info,
            )
        )

    core.run()


if __name__ == "__main__":
    main()