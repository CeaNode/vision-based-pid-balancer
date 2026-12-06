import argparse
import dataclasses
import logging
import math
import sys
import time

from src.config.loader import DEFAULT_SERVO_CONFIG_PATH, ConfigError, load_servo_config
from src.hardware.servo_controller import ServoController

logger = logging.getLogger("servo_circle")

DEFAULT_AMPLITUDE = 8.0
DEFAULT_SPEED = 60.0
DEFAULT_PERIOD = 4.0
DEFAULT_TURNS = 2
DEFAULT_RAMP = 1.0
UPDATE_RATE = 50.0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Tilt the plate in a circular motion")
    parser.add_argument("--config", default=None, help="servo config file (default: config/servo.yaml)")
    parser.add_argument("--amplitude", type=float, default=DEFAULT_AMPLITUDE, help=f"degrees from neutral (default: {DEFAULT_AMPLITUDE})")
    parser.add_argument("--speed", type=float, default=DEFAULT_SPEED, help=f"max speed in deg/s (default: {DEFAULT_SPEED})")
    parser.add_argument("--period", type=float, default=DEFAULT_PERIOD, help=f"seconds per turn (default: {DEFAULT_PERIOD})")
    parser.add_argument("--turns", type=float, default=DEFAULT_TURNS, help=f"number of turns (default: {DEFAULT_TURNS})")
    parser.add_argument("--reverse", action="store_true", help="turn in the opposite direction")
    return parser.parse_args()


def log_config(config, path) -> None:
    logger.info("Servo config: %s", path or DEFAULT_SERVO_CONFIG_PATH)
    for servo in config.servos:
        logger.info(
            "  %s: channel %d, neutral %.1f, direction %+d, angles %.1f-%.1f",
            servo.name,
            servo.channel,
            servo.neutral_deg,
            servo.direction,
            servo.min_angle_deg,
            servo.max_angle_deg,
        )


def safe_amplitude(config, requested: float) -> float:
    limit = min(min(servo.max_offset_deg, -servo.min_offset_deg) for servo in config.servos)
    amplitude = min(abs(requested), limit)
    if amplitude < abs(requested):
        logger.warning("Amplitude %.1f limited to %.1f deg (servo angle limits)", requested, amplitude)
    return amplitude


def circle_targets(amplitude: float, phase: float, count: int, reverse: bool) -> list:
    sign = -1.0 if reverse else 1.0
    return [amplitude * math.sin(phase + sign * index * 2.0 * math.pi / count) for index in range(count)]


def wait_for_neutral(controller: ServoController, timeout: float) -> None:
    controller.center()
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and any(abs(p) > 0.1 for p in controller.positions):
        time.sleep(0.02)


def run(args: argparse.Namespace) -> int:
    try:
        config = load_servo_config(args.config)
    except ConfigError as error:
        logger.error("Invalid servo configuration, no servo was moved: %s", error)
        return 2
    log_config(config, args.config)
    speed = min(args.speed, config.max_speed_deg_s)
    config = dataclasses.replace(config, max_speed_deg_s=speed)
    amplitude = safe_amplitude(config, args.amplitude)
    period = max(args.period, 2.0 * math.pi * amplitude / speed)
    if period > args.period:
        logger.warning("Period %.1f s too fast for %.0f deg/s, using %.1f s", args.period, speed, period)
    count = len(config.servos)

    controller = ServoController(config)
    try:
        controller.start()
        if not controller.connected:
            logger.error("PCA9685 not connected, check wiring and I2C")
            return 1

        logger.info(
            "Circle test: amplitude %.1f deg, %.1f s per turn, %.1f turns, speed %.0f deg/s",
            amplitude, period, args.turns, speed,
        )
        wait_for_neutral(controller, 2.0)

        duration = args.turns * period
        start = time.monotonic()
        next_log = start
        while True:
            elapsed = time.monotonic() - start
            if elapsed >= duration:
                break
            ramp = min(1.0, elapsed / DEFAULT_RAMP, (duration - elapsed) / DEFAULT_RAMP)
            phase = 2.0 * math.pi * elapsed / period
            targets = controller.set_targets(circle_targets(amplitude * ramp, phase, count, args.reverse))
            if time.monotonic() >= next_log:
                logger.info("Targets %s", "[" + ", ".join(f"{v:+.1f}" for v in targets) + "]")
                next_log += 0.5
            time.sleep(1.0 / UPDATE_RATE)

        wait_for_neutral(controller, 2.0)
        logger.info("Done. The plate should have tilted in a smooth circle and returned to level.")
        return 0
    except KeyboardInterrupt:
        logger.info("Interrupted")
        return 130
    except Exception:
        logger.exception("Circle test failed")
        return 1
    finally:
        controller.stop()


def main() -> None:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    sys.exit(run(parse_args()))


if __name__ == "__main__":
    main()