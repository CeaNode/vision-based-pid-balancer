## Camera streaming

Live preview of the Raspberry Pi camera in a web browser on the local network.

### 1. System dependency

`picamera2` is a system package. Install it with `apt`, not pip:

```bash
sudo apt update
sudo apt install -y python3-picamera2
```

### 2. Python environment

Create a virtual environment with `--system-site-packages`, so it can see the apt-installed `picamera2`, and install the Python dependencies:

```bash
python3 -m venv --system-site-packages venv
source venv/bin/activate
pip install -r requirements.txt
```

### 3. Run the stream

```bash
source venv/bin/activate
python camera_stream.py
```

Optional arguments:

| Argument | Default | Description |
|----------|---------|-------------|
| `--port` | `8000` | HTTP port |
| `--width` | `640` | Stream width |
| `--height` | `480` | Stream height |
| `--fps` | `30` | Frames per second |
| `--host` | `0.0.0.0` | Address to listen on |

Example: `python camera_stream.py --port 8080 --fps 15`

Stop the stream with `Ctrl+C`.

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
