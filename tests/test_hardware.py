"""The physical design: does it still fit, and do the drawings, guide and firmware agree with it?"""
import math
import re
import shutil
import struct
import tempfile
import unittest
from pathlib import Path

from hardware import check, config as H, design as D, drawings, fit, parts, prints, update
from warehouse import config as C

ROOT = Path(__file__).resolve().parent.parent


class Design(unittest.TestCase):
    def test_every_check_passes(self):
        for what, value, limit, unit, ok, _ in check.checks():
            self.assertTrue(ok, f"{what}: {value:.2f} {unit}, limit {limit}")

    def test_a_wider_robot_or_thicker_part_is_noticed(self):
        self.assertLess(check.inside_outline(((0, 1), (0, D.HALF_WIDTH + 2), (0, 1))), 0)
        self.assertGreater(check.overlap(((0, 5), (0, 5), (0, 5)), ((4, 9), (4, 9), (4, 9))), 0)

    def test_firmware_and_warehouse_have_the_same_numbers(self):
        self.assertEqual(update.HEADER.read_text(), update.header(), "run python3 -m hardware.update")
        self.assertEqual((C.CELL_MM, C.GRID_COLS, C.GRID_ROWS, C.POD_MARKER_MM, C.CAMERA_HEIGHT_MM),
                         (H.CELL, H.COLS, H.ROWS, H.POD_HEIGHT, H.CAMERA_HEIGHT))
        body = (ROOT / "firmware/test/sim.h").read_text()       # the simulated floor is the same one
        self.assertIn("CELL = physical::CELL, TAPE = physical::TAPE", body)
        self.assertIn(f"COLS = {H.COLS}, ROWS = {H.ROWS}", body)

    def test_pins_are_used_once_and_work_on_this_board(self):
        text = (ROOT / "firmware/robot/pins.h").read_text()
        pins = [int(v) for _, v in re.findall(r"PIN_(\w+) = (\d+)", text) if _ != "BUTTON"]
        line = [int(v) for v in re.search(r"PIN_LINE\[5\] = \{([\d, ]+)\}", text).group(1).split(",")]
        encoders = [int(v) for v in re.findall(r"PIN_(?:LEFT|RIGHT)_[AB] = (\d+)", text)]
        self.assertEqual(len(pins + line), len(set(pins + line)))
        self.assertFalse(set(pins + line) & {0, 1, 2, 3, 5, *range(6, 13), 15, 20, 24, 37, 38})
        self.assertTrue(all(p < 34 for p in pins + line if p not in encoders))      # 34 to 39 are inputs only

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
                self.assertIn(f"{'(' + p.link + ')' if p.link else p.number} | {p.count} | ${p.price:.2f} |", guide)


    def test_uneven_load_is_worse(self):
        self.assertLess(check.balance(450)[0], 0)
        self.assertGreater(check.balance(450, 15)[0], check.balance(450)[0] + 5)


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
