import argparse
import dataclasses
import logging
import sys
import time

from src.config.loader import DEFAULT_SERVO_CONFIG_PATH, ConfigError, load_servo_config
from src.hardware.servo_controller import ServoController

logger = logging.getLogger("servo_lift")

DEFAULT_AMPLITUDE = 10.0
DEFAULT_SPEED = 60.0
DEFAULT_CYCLES = 3
DEFAULT_HOLD = 0.5
TOLERANCE = 0.1


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Raise and lower all three servos together")
    parser.add_argument("--config", default=None, help="servo config file (default: config/servo.yaml)")
    parser.add_argument("--amplitude", type=float, default=DEFAULT_AMPLITUDE, help=f"degrees from neutral (default: {DEFAULT_AMPLITUDE})")
    parser.add_argument("--speed", type=float, default=DEFAULT_SPEED, help=f"max speed in deg/s (default: {DEFAULT_SPEED})")
    parser.add_argument("--cycles", type=int, default=DEFAULT_CYCLES, help=f"number of up/down cycles (default: {DEFAULT_CYCLES})")
    parser.add_argument("--hold", type=float, default=DEFAULT_HOLD, help=f"pause at each end in seconds (default: {DEFAULT_HOLD})")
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


def move_and_wait(controller: ServoController, offset: float, hold: float, timeout: float) -> None:
    targets = controller.set_targets([offset] * len(controller.config.servos))
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if all(abs(p - t) <= TOLERANCE for p, t in zip(controller.positions, targets)):
            break
        time.sleep(0.02)
    logger.info("Targets %s, positions %s", _fmt(targets), _fmt(controller.positions))
    time.sleep(hold)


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
    timeout = 2.0 * amplitude / speed + 1.0

    controller = ServoController(config)
    try:
        controller.start()
        if not controller.connected:
            logger.error("PCA9685 not connected, check wiring and I2C")
            return 1

        logger.info("Lift test: amplitude %.1f deg, speed %.0f deg/s, %d cycles", amplitude, speed, args.cycles)
        move_and_wait(controller, 0.0, args.hold, timeout)
        for cycle in range(1, args.cycles + 1):
            logger.info("Cycle %d/%d: up", cycle, args.cycles)
            move_and_wait(controller, amplitude, args.hold, timeout)
            logger.info("Cycle %d/%d: down", cycle, args.cycles)
            move_and_wait(controller, -amplitude, args.hold, timeout)
        move_and_wait(controller, 0.0, 0.0, timeout)
        logger.info("Done. All cranks should have moved together: up first, then down.")
        return 0
    except KeyboardInterrupt:
        logger.info("Interrupted")
        return 130
    except Exception:
        logger.exception("Lift test failed")
        return 1
    finally:
        controller.stop()


def _fmt(values) -> str:
    return "[" + ", ".join(f"{v:+.1f}" for v in values) + "]"


def main() -> None:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    sys.exit(run(parse_args()))


if __name__ == "__main__":
    main()