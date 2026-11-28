#!/usr/bin/env python3

import argparse
import io
import logging
from threading import Condition

from flask import Flask, Response
from picamera2 import Picamera2
from picamera2.encoders import MJPEGEncoder
from picamera2.outputs import FileOutput

SENSOR_MODE = (1296, 972)

PAGE = """\
<!doctype html>
<html>
<head><meta charset="utf-8"><title>Ball balancer camera</title></head>
<body style="margin:0;background:#111;color:#eee;font-family:sans-serif;text-align:center">
  <h2>Ball balancer camera</h2>
  <img src="/stream.mjpg" style="max-width:100%;height:auto">
</body>
</html>
"""


class StreamingOutput(io.BufferedIOBase):
    """Holds the latest JPEG frame and notifies waiting clients."""

    def __init__(self):
        self.frame = None
        self.condition = Condition()

    def write(self, buf):
        with self.condition:
            self.frame = buf
            self.condition.notify_all()
        return len(buf)


def create_app(output: StreamingOutput) -> Flask:
    app = Flask(__name__)

    @app.route("/")
    def index():
        return PAGE

    def generate_frames():
        while True:
            with output.condition:
                if not output.condition.wait(timeout=5):
                    continue
                frame = output.frame
            yield (
                b"--FRAME\r\n"
                b"Content-Type: image/jpeg\r\n"
                + f"Content-Length: {len(frame)}\r\n\r\n".encode()
                + frame
                + b"\r\n"
            )

    @app.route("/stream.mjpg")
    def stream():
        return Response(
            generate_frames(),
            mimetype="multipart/x-mixed-replace; boundary=FRAME",
            headers={"Cache-Control": "no-cache, private", "Pragma": "no-cache"},
        )

    return app


def start_camera(width: int, height: int, fps: int, output: StreamingOutput) -> Picamera2:
    camera = Picamera2()
    config = camera.create_video_configuration(
        main={"size": (width, height)},
        raw={"size": SENSOR_MODE},
        controls={"FrameRate": fps},
    )
    camera.configure(config)
    camera.start_recording(MJPEGEncoder(), FileOutput(output))
    return camera


def main():
    parser = argparse.ArgumentParser(description="Raspberry Pi camera MJPEG stream")
    parser.add_argument("--host", default="0.0.0.0", help="address to listen on (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8000, help="HTTP port (default: 8000)")
    parser.add_argument("--width", type=int, default=640, help="stream width (default: 640)")
    parser.add_argument("--height", type=int, default=480, help="stream height (default: 480)")
    parser.add_argument("--fps", type=int, default=30, help="frames per second (default: 30)")
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")

    output = StreamingOutput()
    camera = start_camera(args.width, args.height, args.fps, output)
    logging.info("Camera started (%dx%d @ %d fps)", args.width, args.height, args.fps)
    logging.info("Stream: http://<pi-ip>:%d  (find the IP with: hostname -I)", args.port)

    try:
        create_app(output).run(host=args.host, port=args.port, threaded=True)
    except KeyboardInterrupt:
        pass
    finally:
        camera.stop_recording()
        camera.close()
        logging.info("Camera stopped")


if __name__ == "__main__":
    main()
