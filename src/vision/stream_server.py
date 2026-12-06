import logging
import threading
import time
from typing import Any, Callable, Dict, Optional

import numpy as np
import simplejpeg
from flask import Flask, Response, jsonify, request
from werkzeug.serving import make_server

from src.core.frame_buffer import Frame, FrameBuffer

logger = logging.getLogger(__name__)

PAGE = """\
<!doctype html>
<html>
<head>
<meta charset="utf-8">
<title>Ball balancer camera</title>
<style>
  body { margin: 0; background: #111; color: #eee; font-family: sans-serif; }
  h2 { text-align: center; }
  .layout { display: flex; flex-direction: column; gap: 12px; align-items: center; padding: 0 16px 16px; }
  .layout img { max-width: 100%; height: auto; }
  .panel { width: 640px; max-width: 100%; box-sizing: border-box; background: #1c1c1c; border-radius: 8px; padding: 16px; font-size: 18px; }
  .values { display: flex; justify-content: space-between; gap: 12px; }
  .values span { display: block; color: #888; font-size: 13px; }
  .values b { font-family: monospace; font-size: 20px; }
  .status { font-weight: bold; margin-bottom: 12px; }
  .on_plate { color: #4caf50; }
  .outside_plate { color: #ffa726; }
  .not_detected { color: #ef5350; }
  .hint { color: #888; font-size: 13px; margin-top: 12px; }
</style>
</head>
<body>
  <h2>Ball balancer camera</h2>
  <div class="layout">
    <img src="/stream.mjpg">
    <div class="panel">
      <div id="status" class="status not_detected">Ball not detected</div>
      <div class="values">
        <div><span>X</span><b id="x">-</b></div>
        <div><span>Y</span><b id="y">-</b></div>
        <div><span>Distance</span><b id="d">-</b></div>
        <div><span>Pixels</span><b id="px">-</b></div>
      </div>
      <div class="hint">Offset from the plate center, seen from above.<br>+X right, +Y forward.</div>
    </div>
  </div>
<script>
const LABELS = { on_plate: "On plate", outside_plate: "Outside plate", not_detected: "Ball not detected" };
const mm = v => v === null || v === undefined ? "-" : (v >= 0 ? "+" : "") + v.toFixed(1) + " mm";
async function update() {
  try {
    const ball = await (await fetch("/ball.json", { cache: "no-store" })).json();
    const status = document.getElementById("status");
    status.textContent = LABELS[ball.status] || ball.status;
    status.className = "status " + ball.status;
    const found = ball.status !== "not_detected";
    document.getElementById("x").textContent = found ? mm(ball.x_mm) : "-";
    document.getElementById("y").textContent = found ? mm(ball.y_mm) : "-";
    document.getElementById("d").textContent = found ? ball.distance_mm.toFixed(1) + " mm" : "-";
    document.getElementById("px").textContent = found ? `${Math.round(ball.x_px)}, ${Math.round(ball.y_px)}` : "-";
  } catch (e) {}
  setTimeout(update, 100);
}
update();
</script>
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
        ball_info: Optional[Callable[[], Dict[str, Any]]] = None,
    ):
        self.frame_buffer = frame_buffer
        self.host = host
        self.port = port
        self.fps = fps
        self.jpeg_quality = jpeg_quality
        self.overlay = overlay
        self.ball_info = ball_info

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

        @app.route("/ball.json")
        def ball():
            info = self.ball_info() if self.ball_info is not None else None
            return jsonify(info or {"status": "not_detected"})

        @app.route("/snapshot.jpg")
        def snapshot():
            frame = self.frame_buffer.latest()
            if frame is None:
                return Response("No frame yet", status=503, mimetype="text/plain")
            raw = request.args.get("raw") == "1"
            image = frame.image if raw or self.overlay is None else self.overlay(frame)
            jpeg = simplejpeg.encode_jpeg(image, quality=95, colorspace="BGR")
            return Response(
                jpeg,
                mimetype="image/jpeg",
                headers={"Content-Disposition": f"attachment; filename=frame_{frame.frame_id}.jpg"},
            )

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

