"""The physical design: does it still fit, and do the drawings, guide and firmware agree with it?"""
import math
import re
import shutil
import struct
import tempfile
import unittest
from pathlib import Path

from hardware import check, design as D, drawings, fit, parts, prints
from warehouse import config as C

ROOT = Path(__file__).resolve().parent.parent


class Design(unittest.TestCase):
    def test_every_check_passes(self):
        for what, value, limit, unit, ok, _ in check.checks():
            self.assertTrue(ok, f"{what}: {value:.2f} {unit}, limit {limit}")

    def test_a_wider_robot_or_thicker_part_is_noticed(self):
        self.assertLess(check.inside_outline(((0, 1), (0, D.HALF_WIDTH + 2), (0, 1))), 0)
        self.assertGreater(check.overlap(((0, 5), (0, 5), (0, 5)), ((4, 9), (4, 9), (4, 9))), 0)

    def test_firmware_has_the_same_numbers(self):
        text = (ROOT / "firmware/robot/src/config.h").read_text()
        for name, value in (("wheel_base_mm", D.WHEEL_BASE), ("wheel_diameter_mm", D.WHEEL_DIAMETER),
                            ("sensor_to_axle_mm", D.SENSOR_TO_AXLE), ("tape_mm", D.TAPE), ("cell_mm", D.CELL),
                            ("speed_mm_s", 1000 * check.SPEED), ("accel_mm_s2", 1000 * check.ACCEL),
                            ("turn_accel_rad_s2", check.TURN_ACCEL)):
            self.assertEqual(float(re.search(rf"float {name} = ([\d.]+)f", text).group(1)), value, name)
        self.assertEqual((C.CELL_MM, C.GRID_COLS, C.GRID_ROWS, C.POD_MARKER_MM), (D.CELL, D.COLS, D.ROWS, D.POD_HEIGHT))
        self.assertAlmostEqual(C.ROBOT_MARKER_MM, D.ROBOT_HEIGHT, delta=1)

    def test_drawings_are_up_to_date(self):
        for name, draw in (("robot", drawings.robot), ("board", drawings.board)):
            self.assertEqual((ROOT / f"docs/{name}.svg").read_text(), draw(), "run python3 -m hardware.drawings")

    def test_guide_lists_the_right_pins_and_parts(self):
        guide = (ROOT / "hardware/README.md").read_text()
        text = (ROOT / "firmware/robot/pins.h").read_text()
        pin = {k: v for k, v in re.findall(r"PIN_(\w+) = (\d+)", text)}
        rows = [[pin[k] for k in keys] for keys in (
            ("LEFT_PWM", "LEFT_IN1", "LEFT_IN2"), ("RIGHT_PWM", "RIGHT_IN1", "RIGHT_IN2"), ("STANDBY",),
            ("LEFT_A", "LEFT_B"), ("RIGHT_A", "RIGHT_B"), ("SERVO",), ("BATTERY",))]
        rows.append(re.search(r"PIN_LINE\[5\] = \{([\d, ]+)\}", text).group(1).split(", "))
        for row in rows:
            self.assertIn(f"| {', '.join(row)} |", guide)
        for p in parts.PARTS:
            self.assertIn(f"| {p.name} |", guide)
            if p.price:
                self.assertIn(f"({p.link}) | {p.count} | ${p.price:.2f} |", guide)


    def test_uneven_load_is_worse(self):
        self.assertLess(check.balance(500)[0], 0)
        self.assertGreater(check.balance(500, 15)[0], check.balance(500)[0] + 5)


class Prints(unittest.TestCase):
    def test_pieces_are_closed_solids(self):
        for name, make in prints.PIECES.items():
            for solid in make():
                edges = [(f[i], f[(i + 1) % 3]) for f in solid for i in range(3)]
                self.assertEqual(len(edges), len(set(edges)), name)
                self.assertEqual(set(edges), {(b, a) for a, b in edges}, name)     # every edge has two sides
                volume = sum(a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
                             + a[2] * (b[0] * c[1] - b[1] * c[0]) for a, b, c in solid) / 6
                self.assertGreater(volume, 10, name)                               # and faces outwards

    def test_files_are_up_to_date(self):
        for name, make in prints.PIECES.items():
            data = (ROOT / f"hardware/prints/{name}.stl").read_bytes()
            fresh = prints.stl(make())
            self.assertEqual(len(data), len(fresh), "run python3 -m hardware.prints")
            for at in range(84, len(data), 50):         # the last digit may differ between computers
                for a, b in zip(struct.unpack_from("<12f", data, at), struct.unpack_from("<12f", fresh, at)):
                    self.assertAlmostEqual(a, b, places=3, msg="run python3 -m hardware.prints")


class Fit(unittest.TestCase):
    def test_gap_between_shapes(self):
        square = D.rounded_square(10, 2)
        self.assertAlmostEqual(fit.gap(fit.place(square, (0, 0, 0)), fit.place(square, (15, 0, 0))), 5)
        self.assertAlmostEqual(fit.gap(fit.place(square, (0, 0, 0)), fit.place(square, (20, 20, 0))),
                               math.sqrt(2) * 14 - 4)
        self.assertLess(fit.gap(fit.place(square, (0, 0, 0)), fit.place(square, (9, 0, 0.3))), 0)

    def test_plate_offset(self):
        self.assertAlmostEqual(fit.off_by((0, 0, 0), (3, -1, 0)), 3)
        self.assertAlmostEqual(fit.off_by((0, 0, 0), (0, 0, math.pi / 2)), 0)      # a quarter turn fits too
        self.assertGreater(fit.off_by((0, 0, 0), (0, 0, 0.1)), 2)

    @unittest.skipUnless(shutil.which("g++"), "needs a C++ compiler (g++)")
    def test_nothing_touches_while_driving(self):
        with tempfile.TemporaryDirectory() as folder:
            floor = fit.run(fit.load(folder), n_robots=4, n_orders=25)
        self.assertGreater(floor.trips, 15)
        self.assertEqual(floor.missed, 0)
        self.assertEqual(set(floor.closest), {"robot to robot", "robot to a pod's legs", "carried pod to carried pod",
                                              "carried pod to standing pod"})
        for what, (mm, *_) in floor.closest.items():
            self.assertGreater(mm, 3, what)


if __name__ == "__main__":
    unittest.main()
