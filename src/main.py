import argparse
import logging

from src.core.core import Core
from src.core.frame_buffer import FrameBuffer
from src.hardware.camera import Camera
from src.vision.stream_server import StreamServer


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Ball balancer")
    parser.add_argument("--width", type=int, default=640, help="camera frame width (default: 640)")
    parser.add_argument("--height", type=int, default=480, help="camera frame height (default: 480)")
    parser.add_argument("--fps", type=int, default=30, help="camera frames per second (default: 30)")
    parser.add_argument("--no-stream", action="store_true", help="do not start the browser stream")
    parser.add_argument("--host", default="0.0.0.0", help="stream address (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8000, help="stream port (default: 8000)")
    parser.add_argument("--stream-fps", type=int, default=15, help="stream frames per second (default: 15)")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    logging.getLogger("werkzeug").setLevel(logging.WARNING)

    frame_buffer = FrameBuffer()
    core = Core()
    core.add(frame_buffer)
    core.add(Camera(frame_buffer, width=args.width, height=args.height, fps=args.fps))

    if not args.no_stream:
        core.add(StreamServer(frame_buffer, host=args.host, port=args.port, fps=args.stream_fps))

    core.run()


if __name__ == "__main__":
    main()
