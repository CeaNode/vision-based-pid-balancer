import logging
import threading
import time
from typing import Callable, Optional

import numpy as np
import simplejpeg
from flask import Flask, Response
from werkzeug.serving import make_server

from src.core.frame_buffer import Frame, FrameBuffer

logger = logging.getLogger(__name__)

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


class StreamServer:
    name = "stream server"

    def __init__(
        self,
        frame_buffer: FrameBuffer,
        host: str = "0.0.0.0",
        port: int = 8000,
        fps: int = 15,
        jpeg_quality: int = 80,
        overlay: Optional[Callable[[Frame], np.ndarray]] = None,
    ):
        self.frame_buffer = frame_buffer
        self.host = host
        self.port = port
        self.fps = fps
        self.jpeg_quality = jpeg_quality
        self.overlay = overlay

        self._server = None
        self._thread: Optional[threading.Thread] = None
        self._running = threading.Event()

        self._jpeg_lock = threading.Lock()
        self._jpeg_frame_id = -1
        self._jpeg: Optional[bytes] = None

    def start(self) -> None:
        self._running.set()
        self._server = make_server(self.host, self.port, self._create_app(), threaded=True)
        self._thread = threading.Thread(target=self._server.serve_forever, name="stream-server", daemon=True)
        self._thread.start()
        logger.info("Stream available at http://<pi-ip>:%d (find the IP with: hostname -I)", self.port)

    def stop(self) -> None:
        self._running.clear()
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def _create_app(self) -> Flask:
        app = Flask(__name__)

        @app.route("/")
        def index():
            return PAGE

        @app.route("/stream.mjpg")
        def stream():
            return Response(
                self._generate(),
                mimetype="multipart/x-mixed-replace; boundary=FRAME",
                headers={"Cache-Control": "no-cache, private", "Pragma": "no-cache"},
            )

        return app

    def _generate(self):
        period = 1.0 / self.fps
        last_frame_id = 0
        next_time = time.monotonic()

        while self._running.is_set():
            frame = self.frame_buffer.wait_for_next_frame(last_frame_id, timeout=1.0)
            if frame is None:
                continue
            last_frame_id = frame.frame_id

            jpeg = self._encode(frame)
            yield (
                b"--FRAME\r\n"
                b"Content-Type: image/jpeg\r\n"
                + f"Content-Length: {len(jpeg)}\r\n\r\n".encode()
                + jpeg
                + b"\r\n"
            )

            next_time += period
            delay = next_time - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_time = time.monotonic()

    def _encode(self, frame: Frame) -> bytes:
        with self._jpeg_lock:
            if frame.frame_id != self._jpeg_frame_id:
                image = self.overlay(frame) if self.overlay is not None else frame.image
                self._jpeg = simplejpeg.encode_jpeg(
                    image, quality=self.jpeg_quality, colorspace="BGR", fastdct=True
                )
                self._jpeg_frame_id = frame.frame_id
            return self._jpeg