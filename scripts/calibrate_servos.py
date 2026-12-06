import argparse
import dataclasses
import logging
import os
import re
import sys
import tempfile
import time
from pathlib import Path
from typing import Callable, Dict, List, Optional

import yaml

from src.config.loader import (
    DEFAULT_SERVO_CONFIG_PATH,
    ConfigError,
    ServoControllerConfig,
    ServoSettings,
    parse_servo_config,
)
from src.hardware.servo_controller import ServoController

logger = logging.getLogger("calibrate_servos")

ABSOLUTE_MIN_PULSE_US = 500.0
ABSOLUTE_MAX_PULSE_US = 2500.0
DEFAULT_STEP = 1.0
DEFAULT_BIG_STEP = 5.0
DEFAULT_SPEED = 60.0
DIRECTION_TEST_OFFSET = 10.0
CALIBRATED_KEYS = ("neutral_deg", "direction", "min_angle_deg", "max_angle_deg")

HELP = """Commands:
  s N        select servo N (0-2)
  + / -      move selected servo by the small step
  ++ / --    move selected servo by the big step
  g ANGLE    go to a servo angle (degrees, 0-180)
  step X     set the small step (degrees)
  c          go to the current neutral
  n          set neutral = current angle (crank horizontal)
  t          direction test: crank must go UP, then back to neutral
  r          reverse direction (1 <-> -1)
  min / max  set min / max angle = current angle
  p          print calibration (current vs saved)
  w          validate and save to the config file (asks for confirmation)
  q          quit (asks if there are unsaved changes)
  h          help"""


def safe_angle_range(settings: ServoSettings) -> tuple:
    span = settings.max_pulse_us - settings.min_pulse_us
    low = (ABSOLUTE_MIN_PULSE_US - settings.min_pulse_us) / span * 180.0
    high = (ABSOLUTE_MAX_PULSE_US - settings.min_pulse_us) / span * 180.0
    return max(0.0, low), min(180.0, high)


def calibration_config(config: ServoControllerConfig, speed: float) -> ServoControllerConfig:
    servos = []
    for servo in config.servos:
        low, high = safe_angle_range(servo)
        neutral = min(high, max(low, servo.neutral_deg))
        servos.append(
            dataclasses.replace(servo, neutral_deg=neutral, direction=1, min_angle_deg=low, max_angle_deg=high)
        )
    return dataclasses.replace(
        config,
        max_speed_deg_s=min(speed, config.max_speed_deg_s),
        servos=tuple(servos),
    )


def format_number(value: float) -> str:
    rounded = round(float(value), 1)
    return str(int(rounded)) if rounded == int(rounded) else f"{rounded:.1f}"


def update_servo_yaml(text: str, values: List[Dict[str, float]]) -> str:
    lines = text.splitlines(keepends=True)
    in_servos = False
    servos_indent = -1
    index = -1
    item_indent = -1
    pending = {}
    found = [set() for _ in values]

    for number, line in enumerate(lines):
        stripped = line.strip()
        if not stripped or stripped.startswith("#"):
            continue
        indent = len(line) - len(line.lstrip(" "))
        if not in_servos:
            if re.match(r"^servos\s*:", stripped):
                in_servos = True
                servos_indent = indent
            continue
        if indent <= servos_indent and not stripped.startswith("-"):
            in_servos = False
            continue
        if stripped.startswith("-"):
            index += 1
            item_indent = indent + 2
            stripped = stripped[1:].strip()
            if not stripped:
                continue
        if index < 0 or index >= len(values):
            continue
        match = re.match(r"^([A-Za-z_]+)(\s*:\s*)([^#\s]+)(.*)$", stripped)
        if not match or match.group(1) not in CALIBRATED_KEYS:
            continue
        key = match.group(1)
        new_value = format_number(values[index][key])
        prefix = line[: line.index(key)]
        ending = "\n" if line.endswith("\n") else ""
        rest = match.group(4).rstrip("\n")
        lines[number] = f"{prefix}{key}{match.group(2)}{new_value}{rest}{ending}"
        found[index].add(key)

    for index, keys in enumerate(found):
        missing = set(CALIBRATED_KEYS) - keys
        if missing:
            raise ConfigError(f"could not find {', '.join(sorted(missing))} of servos[{index}] in the config file")
    return "".join(lines)


def write_atomic(path: Path, text: str) -> None:
    path = Path(path)
    fd, temp_name = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="") as file:
            file.write(text)
            file.flush()
            os.fsync(file.fileno())
        if path.exists():
            os.chmod(temp_name, path.stat().st_mode & 0o777)
        os.replace(temp_name, path)
    except BaseException:
        if os.path.exists(temp_name):
            os.remove(temp_name)
        raise


class Calibrator:
    def __init__(
        self,
        path: Path,
        text: str,
        config: ServoControllerConfig,
        controller,
        output: Callable[[str], None] = print,
        ask: Callable[[str], str] = input,
        step: float = DEFAULT_STEP,
        big_step: float = DEFAULT_BIG_STEP,
        wait: Callable[[float], None] = time.sleep,
    ):
        self.path = Path(path)
        self.text = text
        self.saved = config
        self.controller = controller
        self.output = output
        self.ask = ask
        self.step = step
        self.big_step = big_step
        self.wait = wait
        self.values = [
            {key: getattr(servo, key) for key in CALIBRATED_KEYS} for servo in config.servos
        ]
        self.base_neutral = [servo.neutral_deg for servo in controller.config.servos]
        self.angles = [servo.neutral_deg for servo in config.servos]
        self.selected = 0

    @property
    def dirty(self) -> bool:
        return any(
            self.values[i][key] != getattr(servo, key)
            for i, servo in enumerate(self.saved.servos)
            for key in CALIBRATED_KEYS
        )

    def go_to(self, index: int, angle: float) -> float:
        servo = self.controller.config.servos[index]
        clamped = min(servo.max_angle_deg, max(servo.min_angle_deg, angle))
        if clamped != angle:
            self.output(f"limited to {clamped:.1f} (absolute PWM safety limit)")
        self.controller.set_target(index, clamped - self.base_neutral[index])
        self.angles[index] = clamped
        return clamped

    def handle(self, line: str) -> bool:
        parts = line.split()
        if not parts:
            return True
        command, args = parts[0].lower(), parts[1:]
        try:
            return self._dispatch(command, args)
        except ValueError as error:
            self.output(f"error: {error}")
            return True

    def _dispatch(self, command: str, args: List[str]) -> bool:
        i = self.selected
        if command == "s" and len(args) == 1:
            index = int(args[0])
            if not 0 <= index < len(self.values):
                raise ValueError(f"servo must be 0-{len(self.values) - 1}")
            self.selected = index
            self.go_to(index, self.values[index]["neutral_deg"])
            self.output(f"servo {index} selected, at neutral {self.angles[index]:.1f}")
        elif command in ("+", "-", "++", "--"):
            size = self.big_step if len(command) == 2 else self.step
            sign = 1 if command[0] == "+" else -1
            self._show(self.go_to(i, self.angles[i] + sign * size))
        elif command == "g" and len(args) == 1:
            self._show(self.go_to(i, float(args[0])))
        elif command == "step" and len(args) == 1:
            value = float(args[0])
            if not 0 < value <= 20:
                raise ValueError("step must be within (0, 20]")
            self.step = value
            self.output(f"step = {value}")
        elif command == "c":
            self._show(self.go_to(i, self.values[i]["neutral_deg"]))
        elif command == "n":
            self.values[i]["neutral_deg"] = round(self.angles[i], 1)
            self.output(f"servo {i}: neutral_deg = {self.values[i]['neutral_deg']:.1f}")
        elif command == "r":
            self.values[i]["direction"] = -self.values[i]["direction"]
            self.output(f"servo {i}: direction = {self.values[i]['direction']:+d}")
        elif command == "t":
            self._direction_test(i)
        elif command in ("min", "max"):
            self.values[i][f"{command}_angle_deg"] = round(self.angles[i], 1)
            self.output(f"servo {i}: {command}_angle_deg = {self.angles[i]:.1f}")
        elif command == "p":
            self.print_values()
        elif command == "w":
            self.save()
        elif command == "q":
            return not self._confirm_quit()
        elif command == "h":
            self.output(HELP)
        else:
            self.output(HELP)
        return True

    def _show(self, angle: float) -> None:
        offset = (angle - self.values[self.selected]["neutral_deg"]) * self.values[self.selected]["direction"]
        self.output(f"servo {self.selected}: angle {angle:.1f} (offset {offset:+.1f} from neutral)")

    def _direction_test(self, index: int) -> None:
        neutral = self.values[index]["neutral_deg"]
        up = neutral + self.values[index]["direction"] * DIRECTION_TEST_OFFSET
        self.output(f"servo {index}: crank should go UP now (angle {up:.1f})")
        self.go_to(index, up)
        self.wait(1.5)
        self.go_to(index, neutral)
        self.output("if it went DOWN, use 'r' to reverse the direction")

    def print_values(self) -> None:
        for index, (values, servo) in enumerate(zip(self.values, self.saved.servos)):
            mark = ">" if index == self.selected else " "
            parts = []
            for key in CALIBRATED_KEYS:
                new, old = values[key], getattr(servo, key)
                text = f"{key}={format_number(new)}"
                if new != old:
                    text += f" (was {format_number(old)})"
                parts.append(text)
            self.output(f"{mark} servo {index} [ch {servo.channel}]: " + ", ".join(parts))

    def build_text(self) -> str:
        new_text = update_servo_yaml(self.text, self.values)
        parsed = parse_servo_config(yaml.safe_load(new_text))
        for index, servo in enumerate(parsed.servos):
            low, high = safe_angle_range(servo)
            if servo.min_angle_deg < low - 1e-6 or servo.max_angle_deg > high + 1e-6:
                raise ConfigError(
                    f"servos[{index}] angles {servo.min_angle_deg}-{servo.max_angle_deg} exceed the absolute "
                    f"PWM safety range {low:.1f}-{high:.1f}"
                )
        return new_text

    def save(self) -> bool:
        if not self.dirty:
            self.output("nothing changed")
            return False
        try:
            new_text = self.build_text()
        except ConfigError as error:
            self.output(f"not saved, invalid calibration: {error}")
            return False
        self.print_values()
        answer = self.ask(f"Save to {self.path}? [y/N] ").strip().lower()
        if answer != "y":
            self.output("not saved")
            return False
        write_atomic(self.path, new_text)
        self.text = new_text
        self.saved = parse_servo_config(yaml.safe_load(new_text))
        self.output(f"saved to {self.path}")
        return True

    def _confirm_quit(self) -> bool:
        if not self.dirty:
            return True
        answer = self.ask("Unsaved changes will be lost. Quit anyway? [y/N] ").strip().lower()
        return answer == "y"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Interactive servo calibration, saves to config/servo.yaml")
    parser.add_argument("--config", default=None, help="servo config file (default: config/servo.yaml)")
    parser.add_argument("--step", type=float, default=DEFAULT_STEP, help=f"small step in degrees (default: {DEFAULT_STEP})")
    parser.add_argument("--big-step", type=float, default=DEFAULT_BIG_STEP, help=f"big step in degrees (default: {DEFAULT_BIG_STEP})")
    parser.add_argument("--speed", type=float, default=DEFAULT_SPEED, help=f"max speed in deg/s (default: {DEFAULT_SPEED})")
    return parser.parse_args()


def run(args: argparse.Namespace) -> int:
    path = Path(args.config) if args.config else DEFAULT_SERVO_CONFIG_PATH
    try:
        text = path.read_text(encoding="utf-8")
        config = parse_servo_config(yaml.safe_load(text))
    except FileNotFoundError:
        logger.error("Servo config not found: %s", path)
        return 2
    except (ConfigError, yaml.YAMLError) as error:
        logger.error("Invalid servo configuration %s, no servo was moved: %s", path, error)
        return 2

    controller = ServoController(calibration_config(config, args.speed))
    try:
        controller.start()
        if not controller.connected:
            logger.error("PCA9685 not connected, check wiring and I2C")
            return 1
        calibrator = Calibrator(path, text, config, controller, step=args.step, big_step=args.big_step)
        print(HELP)
        calibrator.print_values()
        while True:
            line = input(f"[servo {calibrator.selected}] > ")
            if not calibrator.handle(line):
                break
        return 0
    except (KeyboardInterrupt, EOFError):
        print()
        logger.info("Interrupted, unsaved changes discarded")
        return 130
    except Exception:
        logger.exception("Calibration failed, unsaved changes discarded")
        return 1
    finally:
        controller.stop()


def main() -> None:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    sys.exit(run(parse_args()))


if __name__ == "__main__":
    main()
