import argparse
import logging
import math
import sys
import threading
import time
from dataclasses import dataclass
from typing import Optional, Tuple

from src.config.loader import ConfigError
from src.core.core import Core
from src.core.frame_buffer import FrameBuffer
from src.hardware.servo_controller import ServoController
from src.kinematics.inverse_kinematics import PlateKinematics
from src.kinematics.kinematics_config import KinematicsConfigError, load_kinematics_config
from src.vision.ball_detector import BallDetector
from src.vision.vision_config import ConfigError as VisionConfigError
from src.vision.vision_config import load_vision_config
from src.vision.vision_processor import BallBuffer, BallMeasurement, VisionProcessor

logger = logging.getLogger("ball_follow")

DEFAULT_GAIN = 0.08
DEFAULT_KD = 0.035
DEFAULT_KI = 0.02
DEFAULT_MAX_INTEGRAL_TILT = 2.0
DEFAULT_INTEGRAL_SPEED = 20.0
DEFAULT_DEADBAND = 3.0
DEFAULT_EDGE_GAIN = 0.15
DEFAULT_EDGE_START = 25.0
DEFAULT_VELOCITY_FILTER = 0.5
DEFAULT_MAX_TILT = 12.0
DEFAULT_MAX_TILT_RATE = 60.0
DEFAULT_LOST_TIMEOUT = 0.3
LOG_INTERVAL = 1.0

Tilt = Tuple[float, float]


@dataclass(frozen=True)
class DemoSettings:
    gain_deg_per_mm: float = DEFAULT_GAIN
    kd_deg_per_mm_s: float = 0.0
    ki_deg_per_mm_s: float = 0.0
    max_integral_tilt_deg: float = DEFAULT_MAX_INTEGRAL_TILT
    integral_speed_mm_s: float = DEFAULT_INTEGRAL_SPEED
    deadband_mm: float = 0.0
    edge_gain_deg_per_mm: float = 0.0
    edge_start_mm: float = DEFAULT_EDGE_START
    velocity_filter: float = DEFAULT_VELOCITY_FILTER
    max_tilt_deg: float = DEFAULT_MAX_TILT
    max_tilt_rate_deg_s: float = DEFAULT_MAX_TILT_RATE
    sign_x: int = 1
    sign_y: int = 1
    swap_xy: bool = False
    lost_timeout_s: float = DEFAULT_LOST_TIMEOUT


def apply_deadband(value: float, deadband: float) -> float:
    if abs(value) <= deadband:
        return 0.0
    return value - math.copysign(deadband, value)


def edge_boost(x_mm: float, y_mm: float, settings: DemoSettings) -> Tilt:
    distance = math.hypot(x_mm, y_mm)
    beyond = distance - settings.edge_start_mm
    if settings.edge_gain_deg_per_mm == 0.0 or beyond <= 0.0:
        return 0.0, 0.0
    extra = settings.edge_gain_deg_per_mm * beyond
    return extra * x_mm / distance, extra * y_mm / distance


def desired_tilt(
    x_mm: float, y_mm: float, settings: DemoSettings, vx_mm_s: float = 0.0, vy_mm_s: float = 0.0
) -> Tilt:
    x_mm = apply_deadband(x_mm, settings.deadband_mm)
    y_mm = apply_deadband(y_mm, settings.deadband_mm)
    if settings.swap_xy:
        x_mm, y_mm = y_mm, x_mm
        vx_mm_s, vy_mm_s = vy_mm_s, vx_mm_s
    ex, ey = edge_boost(x_mm, y_mm, settings)
    roll = settings.sign_x * (settings.gain_deg_per_mm * x_mm + ex + settings.kd_deg_per_mm_s * vx_mm_s)
    pitch = settings.sign_y * (settings.gain_deg_per_mm * y_mm + ey + settings.kd_deg_per_mm_s * vy_mm_s)
    return _clamp(roll, settings.max_tilt_deg), _clamp(pitch, settings.max_tilt_deg)


def rate_limit(current: Tilt, target: Tilt, max_rate: float, dt: float) -> Tilt:
    step = max_rate * max(0.0, dt)
    return tuple(c + _clamp(t - c, step) for c, t in zip(current, target))


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


class BallFollower:
    name = "ball follower"

    def __init__(
        self,
        ball_buffer: BallBuffer,
        servos: ServoController,
        kinematics: PlateKinematics,
        settings: DemoSettings,
    ):
        self.ball_buffer = ball_buffer
        self.servos = servos
        self.kinematics = kinematics
        self.settings = settings
        self.tilt: Tilt = (0.0, 0.0)
        self._target: Tilt = (0.0, 0.0)
        self._last_seen = 0.0
        self._previous: Optional[Tuple[float, float, float]] = None
        self.velocity: Tuple[float, float] = (0.0, 0.0)
        self.integral: Tilt = (0.0, 0.0)
        self._last_error: Tuple[float, float] = (0.0, 0.0)
        self._last_log = 0.0
        self._last_kinematics_error = 0.0
        self._running = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        self._running.set()
        self._last_seen = time.monotonic()
        self._thread = threading.Thread(target=self._loop, name="ball-follower", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running.clear()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def step(self, measurement: Optional[BallMeasurement], now: float, dt: float) -> Tilt:
        if measurement is not None and measurement.on_plate:
            self._last_seen = now
            self._update_velocity(measurement)
            self._update_integral(measurement, dt)
            p_and_d = desired_tilt(measurement.x_mm, measurement.y_mm, self.settings, *self.velocity)
            limit = self.settings.max_tilt_deg
            self._target = tuple(_clamp(a + b, limit) for a, b in zip(p_and_d, self.integral))
        elif now - self._last_seen > self.settings.lost_timeout_s:
            self._target = (0.0, 0.0)
            self._previous = None
            self.velocity = (0.0, 0.0)
            self.integral = (0.0, 0.0)
            self._last_error = (0.0, 0.0)

        self.tilt = rate_limit(self.tilt, self._target, self.settings.max_tilt_rate_deg_s, dt)
        self._apply(self.tilt, now)
        return self.tilt

    def _update_integral(self, measurement: BallMeasurement, dt: float) -> None:
        ki = self.settings.ki_deg_per_mm_s
        if ki == 0.0:
            self.integral = (0.0, 0.0)
            return
        x = apply_deadband(measurement.x_mm, self.settings.deadband_mm)
        y = apply_deadband(measurement.y_mm, self.settings.deadband_mm)
        vx, vy = self.velocity
        if self.settings.swap_xy:
            x, y = y, x
            vx, vy = vy, vx
        limit = self.settings.max_integral_tilt_deg
        signs = (self.settings.sign_x, self.settings.sign_y)
        updated = []
        for index, (integral, sign, error, speed) in enumerate(zip(self.integral, signs, (x, y), (vx, vy))):
            previous = self._last_error[index]
            if error == 0.0 or (previous != 0.0 and error * previous < 0):
                integral = 0.0
            elif abs(speed) < self.settings.integral_speed_mm_s:
                integral = _clamp(integral + sign * ki * error * dt, limit)
            updated.append(integral)
        self._last_error = (x, y)
        self.integral = tuple(updated)

    def _update_velocity(self, measurement: BallMeasurement) -> None:
        current = (measurement.timestamp, measurement.x_mm, measurement.y_mm)
        previous, self._previous = self._previous, current
        if previous is None:
            self.velocity = (0.0, 0.0)
            return
        dt = current[0] - previous[0]
        if dt <= 0 or dt > 0.5:
            self.velocity = (0.0, 0.0)
            return
        raw = ((current[1] - previous[1]) / dt, (current[2] - previous[2]) / dt)
        alpha = self.settings.velocity_filter
        self.velocity = tuple(alpha * r + (1.0 - alpha) * v for r, v in zip(raw, self.velocity))

    def _apply(self, tilt: Tilt, now: float) -> None:
        try:
            result = self.kinematics.solve_limited(*tilt)
        except ValueError as error:
            if now - self._last_kinematics_error > LOG_INTERVAL:
                logger.warning("Kinematics failed for tilt %s, going to neutral: %s", _fmt(tilt), error)
                self._last_kinematics_error = now
            self.tilt = (0.0, 0.0)
            self._target = (0.0, 0.0)
            self.servos.center()
            return

        if result.limited:
            self.tilt = (result.roll_deg, result.pitch_deg)
        neutral = self.kinematics.neutral_angles_deg
        self.servos.set_targets([a - n for a, n in zip(result.angles_deg, neutral)])

    def _loop(self) -> None:
        last_sequence = self.ball_buffer.sequence
        last = time.monotonic()
        while self._running.is_set():
            measurement = self.ball_buffer.wait_for_next(last_sequence, timeout=0.1)
            if measurement is not None:
                last_sequence = self.ball_buffer.sequence
            now = time.monotonic()
            dt = min(now - last, 0.2)
            last = now
            try:
                self.step(measurement, now, dt)
            except Exception:
                logger.exception("Control step failed, going to neutral")
                self.tilt = (0.0, 0.0)
                self._target = (0.0, 0.0)
                self.servos.center()
            if now - self._last_log >= LOG_INTERVAL:
                self._last_log = now
                self._log(measurement)

    def _log(self, measurement: Optional[BallMeasurement]) -> None:
        if measurement is not None and measurement.detected:
            ball = f"{measurement.status.value} x={measurement.x_mm:+.1f} y={measurement.y_mm:+.1f} mm"
        else:
            ball = "not_detected"
        logger.info(
            "Ball %s v=%s mm/s | tilt roll=%+.1f pitch=%+.1f deg (integral %s) | servos %s",
            ball, _fmt(self.velocity), self.tilt[0], self.tilt[1], _fmt(self.integral), _fmt(self.servos.targets),
        )


def _fmt(values) -> str:
    return "[" + ", ".join(f"{v:+.1f}" for v in values) + "]"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Plate tilts to roll the ball back to the center (PID controller demo)")
    parser.add_argument("--gain", type=float, default=DEFAULT_GAIN, help=f"tilt per mm of ball offset, deg/mm (default: {DEFAULT_GAIN})")
    parser.add_argument("--kd", type=float, default=DEFAULT_KD, help=f"tilt per mm/s of ball speed, damping (default: {DEFAULT_KD})")
    parser.add_argument("--ki", type=float, default=DEFAULT_KI, help=f"tilt per mm*s of accumulated offset, pulls the ball to the center (default: {DEFAULT_KI})")
    parser.add_argument("--max-integral", type=float, default=DEFAULT_MAX_INTEGRAL_TILT, help=f"max tilt from the integral term in degrees (default: {DEFAULT_MAX_INTEGRAL_TILT})")
    parser.add_argument("--integral-speed", type=float, default=DEFAULT_INTEGRAL_SPEED, help=f"integral grows only while the ball is slower than this, mm/s (default: {DEFAULT_INTEGRAL_SPEED})")
    parser.add_argument("--deadband", type=float, default=DEFAULT_DEADBAND, help=f"offset from the center treated as zero, mm (default: {DEFAULT_DEADBAND})")
    parser.add_argument("--edge-gain", type=float, default=DEFAULT_EDGE_GAIN, help=f"extra tilt per mm beyond --edge-start, pushes harder near the edge (default: {DEFAULT_EDGE_GAIN})")
    parser.add_argument("--edge-start", type=float, default=DEFAULT_EDGE_START, help=f"distance from the center where the extra push starts, mm (default: {DEFAULT_EDGE_START})")
    parser.add_argument("--velocity-filter", type=float, default=DEFAULT_VELOCITY_FILTER, help=f"speed smoothing 0-1, lower = smoother (default: {DEFAULT_VELOCITY_FILTER})")
    parser.add_argument("--max-tilt", type=float, default=None, help="max roll/pitch in degrees (default: the limit from config/kinematics.yaml)")
    parser.add_argument("--max-rate", type=float, default=DEFAULT_MAX_TILT_RATE, help=f"max tilt change in deg/s (default: {DEFAULT_MAX_TILT_RATE})")
    parser.add_argument("--sign-x", type=int, choices=(1, -1), default=1, help="flip roll direction (default: 1)")
    parser.add_argument("--sign-y", type=int, choices=(1, -1), default=1, help="flip pitch direction (default: 1)")
    parser.add_argument("--swap-xy", action="store_true", help="use ball y for roll and ball x for pitch")
    parser.add_argument("--lost-timeout", type=float, default=DEFAULT_LOST_TIMEOUT, help=f"seconds without the ball before leveling (default: {DEFAULT_LOST_TIMEOUT})")
    parser.add_argument("--profile", default=None, help="ball color profile (default: active_profile from config)")
    parser.add_argument("--vision-config", default=None, help="vision config file (default: config/vision.yaml)")
    parser.add_argument("--servo-config", default=None, help="servo config file (default: config/servo.yaml)")
    parser.add_argument("--kinematics-config", default=None, help="kinematics config file (default: config/kinematics.yaml)")
    parser.add_argument("--stream", action="store_true", help="also start the browser stream with overlay")
    parser.add_argument("--port", type=int, default=8000, help="stream port (default: 8000)")
    return parser.parse_args()


def build(args: argparse.Namespace) -> Core:
    settings = DemoSettings(
        gain_deg_per_mm=args.gain,
        kd_deg_per_mm_s=args.kd,
        ki_deg_per_mm_s=args.ki,
        max_integral_tilt_deg=abs(args.max_integral),
        integral_speed_mm_s=abs(args.integral_speed),
        deadband_mm=abs(args.deadband),
        edge_gain_deg_per_mm=abs(args.edge_gain),
        edge_start_mm=abs(args.edge_start),
        velocity_filter=min(1.0, max(0.01, args.velocity_filter)),
        max_tilt_deg=abs(args.max_tilt) if args.max_tilt is not None else math.inf,
        max_tilt_rate_deg_s=abs(args.max_rate),
        sign_x=args.sign_x,
        sign_y=args.sign_y,
        swap_xy=args.swap_xy,
        lost_timeout_s=args.lost_timeout,
    )
    vision_config = load_vision_config(args.vision_config, args.profile)
    kinematics = PlateKinematics(load_kinematics_config(args.kinematics_config))
    limit = min(kinematics.config.max_roll_deg, kinematics.config.max_pitch_deg)
    if settings.max_tilt_deg > limit:
        if math.isfinite(settings.max_tilt_deg):
            logger.warning("max tilt %.1f limited to %.1f deg (kinematics limits)", settings.max_tilt_deg, limit)
        settings = DemoSettings(**{**settings.__dict__, "max_tilt_deg": limit})

    frame_buffer = FrameBuffer()
    ball_buffer = BallBuffer()
    core = Core()
    servos = core.add_servo_controller(args.servo_config)

    from src.hardware.camera import Camera

    core.add(frame_buffer)
    core.add(ball_buffer)
    core.add(Camera(frame_buffer))
    core.add(VisionProcessor(frame_buffer, ball_buffer, BallDetector.from_config(vision_config), vision_config.plate))
    core.add(BallFollower(ball_buffer, servos, kinematics, settings))

    if args.stream:
        from src.vision.overlay import BallOverlay
        from src.vision.stream_server import StreamServer

        core.add(
            StreamServer(
                frame_buffer,
                port=args.port,
                overlay=BallOverlay(ball_buffer, vision_config.plate),
                ball_info=ball_buffer.latest_info,
            )
        )

    logger.info(
        "Demo: gain %.3f deg/mm, kd %.3f deg/(mm/s), ki %.3f deg/(mm*s), max tilt %.1f deg, max rate %.0f deg/s, sign x %+d, sign y %+d, swap %s",
        settings.gain_deg_per_mm, settings.kd_deg_per_mm_s, settings.ki_deg_per_mm_s, settings.max_tilt_deg, settings.max_tilt_rate_deg_s,
        settings.sign_x, settings.sign_y, settings.swap_xy,
    )
    return core


def main() -> None:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    logging.getLogger("werkzeug").setLevel(logging.WARNING)
    args = parse_args()
    try:
        core = build(args)
    except (ConfigError, KinematicsConfigError, VisionConfigError) as error:
        logger.error("Invalid configuration, nothing was started: %s", error)
        sys.exit(2)
    try:
        core.run()
    except Exception:
        logger.exception("Demo failed")
        sys.exit(1)


if __name__ == "__main__":
    main()
