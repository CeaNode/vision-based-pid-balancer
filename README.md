# Vision-Based PID Ball Balancer

![Tests](https://github.com/CeaNode/vision-based-pid-balancer/actions/workflows/tests.yml/badge.svg)
![Python](https://img.shields.io/badge/Python-3.x-blue)
![OpenCV](https://img.shields.io/badge/OpenCV-Computer%20Vision-green)
![Platform](https://img.shields.io/badge/Platform-Raspberry%20Pi-red)

A ball balancing system that uses computer vision and PID control to keep a rolling ball at a desired position on a movable plate. A camera tracks the ball, while servo motors tilt the plate to keep it balanced.

Developed as an academic project at Poznan University of Technology, using a Raspberry Pi 4 Model B, MG90S micro servo motors, Python and OpenCV.

## Camera streaming

Live preview of the Raspberry Pi camera in a web browser on the local network.

### 1. System dependency

`picamera2` is a system package. Install it with `apt`, not pip:

```bash
sudo apt update
sudo apt install -y python3-picamera2 python3-opencv
```

This also installs `numpy` and `simplejpeg`, used for frames and JPEG encoding.

### 2. Python environment

Create a virtual environment with `--system-site-packages`, so it can see the apt-installed `picamera2`, and install the Python dependencies:

```bash
python3 -m venv --system-site-packages venv
source venv/bin/activate
pip install -r requirements.txt
```

### 3. Run the application

From the repository root:

```bash
source venv/bin/activate
python -m src.main
```

This starts the camera, ball detection and the browser stream. The stream shows a marker at the detected ball and the ball position (or "Ball not detected") in the top-left corner. Optional arguments:

| Argument | Default | Description |
|----------|---------|-------------|
| `--width` | `640` | Camera frame width |
| `--height` | `480` | Camera frame height |
| `--fps` | `30` | Camera frames per second |
| `--port` | `8000` | Stream HTTP port |
| `--stream-fps` | `15` | Stream frames per second |
| `--host` | `0.0.0.0` | Stream address |
| `--no-stream` | – | Run without the browser stream |
| `--no-overlay` | – | Stream the raw camera image without detection overlay |
| `--vision-config` | `config/vision.yaml` | Vision config file |
| `--profile` | from config | Ball color profile |

Example: `python -m src.main --port 8080 --stream-fps 10`

Stop the application with `Ctrl+C`. The camera is released on shutdown.

### 4. Open the stream in a browser

Find the IP address of the Raspberry Pi:

```bash
hostname -I
```

Then open on any device in the same network:

```
http://<pi-ip>:<port>
```

For example `http://192.168.1.14:8000`. The raw MJPEG stream is available at `http://<pi-ip>:<port>/stream.mjpg`.

### Ball detection settings

Ball color and detection parameters are set in `config/vision.yaml` (no code changes needed):

- `active_profile` – color profile used for detection (e.g. `pink`, `orange`, `green`)
- `profiles.<name>.hsv_ranges` – one or more HSV ranges (`lower` / `upper` as `[H, S, V]`, H 0–179, S and V 0–255); colors near red need two ranges
- `detection.min_area` / `detection.max_area` – accepted ball contour area in pixels
- `plate` – plate calibration (center and radius in pixels, diameter in mm); the ball position is converted to millimeters relative to the plate center, see [docs/SOFTWARE.md](docs/SOFTWARE.md)

The config is validated on load and errors point to the wrong entry.

Live detection test (camera image with the detected ball marked):

```bash
python -m scripts.test_ball_detection
python -m scripts.test_ball_detection --profile orange
python -m scripts.test_ball_detection --mask
```

### Project structure

```
src/
├── main.py                 # entry point, builds and runs the application
├── core/core.py            # lifecycle: start/stop of all components, Ctrl+C handling
├── core/frame_buffer.py    # FrameBuffer: thread-safe sharing of the latest frame + metadata
├── hardware/camera.py      # Camera: Picamera2 setup, publishes frames to FrameBuffer
├── vision/stream_server.py # MJPEG stream of camera frames (Flask)
├── vision/ball_detector.py # BallDetector: HSV thresholding, contours, ball center
├── vision/vision_config.py # loading and validation of config/vision.yaml
├── vision/vision_processor.py # runs BallDetector on every frame, publishes ball position
├── vision/plate_calibration.py # pixel -> plate coordinates (mm) conversion
├── vision/overlay.py       # draws ball marker and position panel on a frame copy
└── control/                # PID control (planned)
```

## Running tests

Install development dependencies and run the unit tests:

```bash
pip install -r requirements-dev.txt
pytest
```

Unit tests run without any hardware. Hardware test scripts are kept separately and are not part of `pytest`.
