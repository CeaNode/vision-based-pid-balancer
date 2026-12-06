import argparse
import logging
import math
import time

from src.hardware.servo_config import load_servo_config
from src.hardware.servo_controller import ServoController

HELP = """Commands:
  K OFFSET  move servo K (0-2) to OFFSET degrees from neutral, e.g. '1 10'
  a OFFSET  move all servos to OFFSET, e.g. 'a -10'
  n         all servos to neutral
  w         wave demo
  p         print targets and positions
  q         quit (servos go to neutral, PWM off)"""


def wave(controller: ServoController, amplitude: float) -> None:
    for step in range(0, 721, 4):
        controller.set_targets(
            [amplitude * math.sin(math.radians(step + k * 120)) for k in range(3)]
        )
        time.sleep(0.02)
    controller.center()


def main() -> None:
    parser = argparse.ArgumentParser(description="Manual servo test")
    parser.add_argument("--config", default=None, help="servo config file (default: config/servos.yaml)")
    parser.add_argument("--amplitude", type=float, default=20.0, help="wave demo amplitude in degrees")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")

    controller = ServoController(load_servo_config(args.config))
    controller.start()
    print(HELP)
    try:
        while True:
            parts = input("> ").split()
            if not parts:
                continue
            command = parts[0]
            try:
                if command == "q":
                    break
                if command == "n":
                    controller.center()
                elif command == "w":
                    wave(controller, args.amplitude)
                elif command == "p":
                    print("targets:  ", [round(v, 1) for v in controller.targets])
                    print("positions:", [round(v, 1) for v in controller.positions])
                elif command == "a" and len(parts) == 2:
                    print("targets:", controller.set_targets([float(parts[1])] * 3))
                elif command in ("0", "1", "2") and len(parts) == 2:
                    print(f"servo {command}:", controller.set_target(int(command), float(parts[1])))
                else:
                    print(HELP)
            except ValueError as error:
                print("error:", error)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        controller.stop()


if __name__ == "__main__":
    main()
