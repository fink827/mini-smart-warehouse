"""After changing hardware/config.py: pass the new numbers on to everything that uses them.

    python3 -m hardware.update

Writes firmware/robot/src/physical.h, the drawings and the printable pieces, then runs check.py."""
import sys
from pathlib import Path

from . import check, config as H, drawings, prints

HEADER = Path(__file__).resolve().parent.parent / "firmware/robot/src/physical.h"
FIRMWARE = ("WHEEL_BASE", "WHEEL_DIAMETER", "SENSOR_TO_AXLE", "SENSOR_PITCH", "GEAR_RATIO", "COUNTS_PER_MOTOR_REV",
            "MOTOR_RPM", "CELL", "TAPE", "LINE_WHITE_US", "LINE_BLACK_US", "SPEED", "ACCEL", "TURN_SPEED", "TURN_ACCEL",
            "MAX_POWER", "BATTERY_USUAL", "LIFT_SECONDS", "SERVO_DOWN_US", "SERVO_UP_US", "BATTERY_DIVIDER")


def header():
    lines = [f"constexpr float {name} = {float(getattr(H, name))!r}f;" for name in FIRMWARE]
    return ("// Made by python3 -m hardware.update from hardware/config.py. Change the numbers there, not here.\n"
            "#pragma once\n\nnamespace physical {\n\n" + "\n".join(lines) + "\n\n}  // namespace physical\n")


def main():
    HEADER.write_text(header())
    print("wrote firmware/robot/src/physical.h")
    drawings.main()
    prints.main()
    print()
    return check.main()


if __name__ == "__main__":
    sys.exit(main())
