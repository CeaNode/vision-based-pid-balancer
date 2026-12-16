# Vision-Based PID Ball Balancer

## Overview

A ball balancing system that uses computer vision and PID control to keep a rolling ball at a desired position on a movable plate. A camera tracks the ball, while servo motors tilt the plate to maintain balance.

Developed as an academic project at Poznan University of Technology using a Raspberry Pi 4 Model B, MG90S micro servo motors, Python and OpenCV.

### Browser Interface

<p align="center">
  <img src="docs/images/browser-interface.gif" width="800" alt="Browser interface of the ball balancing system">
</p>

### Ball Balancing

<p align="center">
  <img src="docs/images/ball-balancing-demo.gif" width="800" alt="Ball balancing system in operation">
</p>

<p align="center">
  <img src="docs/images/ball-balancing-closeup.gif" width="800" alt="Close-up view of the ball balancing process">
</p>

## Hardware Design

<p align="center">
  <img src="docs/images/hardware-schematic.png" width="800" alt="Hardware schematic designed in KiCad">
</p>

## System Dependencies

`picamera2` is a system package. Install it with `apt`, not `pip`:

```bash
sudo apt update
sudo apt install -y python3-picamera2 python3-opencv
```

This also installs `numpy` and `simplejpeg`, used for frames and JPEG encoding.

## Python Environment

Create a virtual environment with `--system-site-packages` to make the system-installed `picamera2` package available, then install the Python dependencies:

```bash
python3 -m venv --system-site-packages venv
source venv/bin/activate
pip install -r requirements.txt
```

## Running the Demo

Run the ball balancing system with the following PID configuration:

```bash
python -m scripts.demo --stream --gain 0.12 --kd 0.058 --ki 0.04 --max-integral 2 --edge-gain 0 --max-rate 1000 --velocity-filter 0.75 --deadband 1.5
```

Make sure the Raspberry Pi camera and servo motors are properly connected before running the demo.

## Running Tests

Install development dependencies and run the unit tests:

```bash
pip install -r requirements-dev.txt
pytest
```

Unit tests run without any hardware. Hardware test scripts are kept separately and are not part of `pytest`.
