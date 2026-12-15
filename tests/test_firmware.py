"""Tests of the robot firmware on this computer, without any hardware.

The firmware's own tests are in firmware/test. Here the real firmware code drives simulated
robots (with physics: slow motors, uneven wheels, a noisy line sensor) under the real
controller and server, and we measure how close the robots really get to each other.

Run:  python3 -m unittest tests.test_firmware"""
import ctypes
import math
import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

from controller import calibrate
from controller.clock import SimClock
from controller.motion import DOCK_HEADING
from controller.server import FleetServer
from controller.source import PoissonSource
from controller.virtual import MemoryNetwork, Noise, VirtualPicker
from warehouse import fleet as F
from warehouse.orders import get_slotting
from warehouse.twin import docks

ROOT = Path(__file__).resolve().parent.parent
STEP = 0.02                 # seconds between exchanges with the firmware, which ticks every 5 ms
CELL_MM = 160
ROBOT_MM = 90               # widest the robot may be


class FirmwareRobot:
    """The firmware in a simulated body, with the same connections as VirtualRobot."""

    def __init__(self, lib, rid, node, clock, connect, flaw=1.0, seed=1):
        self.lib, self.rid, self.clock, self.connect = lib, rid, clock, connect
        self.body = lib.robot_new(rid, *node, DOCK_HEADING, flaw, seed * 100 + rid)
        self.link = None
        self.errors = []
        self._buffer = ctypes.create_string_buffer(200)
        self.look()
        clock.call_later(STEP, self._step)

    def look(self):
        out = (ctypes.c_float * 5)()
        self.lib.robot_state(self.body, out)
        self.x, self.y, self.heading, self.lift, self.speed = out

    def connected(self, link):
        self.link = link
        self.lib.robot_connected(self.body)
        self._talk()

    def received(self, link, line):
        if link is self.link:
            self.lib.robot_received(self.body, line.encode())
            self._talk()

    def closed(self, link):
        if link is self.link:
            self.link = None
            self.lib.robot_disconnected(self.body)
            self.clock.call_later(1.0, self.connect, self)

    def _talk(self):
        while self.lib.robot_pop(self.body, self._buffer, len(self._buffer)):
            line = self._buffer.value.decode()
            if '"t":"err"' in line:
                self.errors.append(line)
            if self.link is not None:
                self.link.send(line)

    def _step(self):
        self.lib.robot_run(self.body, STEP)
        self.look()
        self._talk()
        if self.link is not None and self.lib.robot_silent(self.body):
            link = self.link
            link.close()
            self.closed(link)
        self.clock.call_later(STEP, self._step)


@unittest.skipUnless(shutil.which("g++"), "needs a C++ compiler (g++)")
class Firmware(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        folder = tempfile.TemporaryDirectory()
        cls.addClassCleanup(folder.cleanup)
        path = Path(folder.name) / "robot.so"
        subprocess.run(["g++", "-std=c++17", "-O2", "-shared", "-fPIC", "-o", str(path),
                        str(ROOT / "firmware/test/capi.cpp"),
                        *map(str, sorted((ROOT / "firmware/robot/src").glob("*.cpp")))], check=True)
        lib = cls.lib = ctypes.CDLL(str(path))
        number, robot = ctypes.c_float, ctypes.c_void_p
        lib.robot_new.restype = robot
        lib.robot_new.argtypes = [ctypes.c_int, number, number, number, number, ctypes.c_uint]
        lib.robot_run.argtypes = [robot, number]
        lib.robot_received.argtypes = [robot, ctypes.c_char_p]
        lib.robot_place.argtypes = [robot, number, number, number]
        lib.robot_jam.argtypes = [robot, ctypes.c_int]
        lib.robot_state.argtypes = [robot, ctypes.POINTER(number)]
        lib.robot_pop.argtypes = [robot, ctypes.c_char_p, ctypes.c_int]
        for name in ("robot_free", "robot_connected", "robot_disconnected", "robot_silent"):
            getattr(lib, name).argtypes = [robot]

    def drive(self, n_robots, n_orders, rate, seed=1, noise=Noise(0.25, 0.0, drops_per_hr=30), hook=None):
        """Run until all orders are done. Returns (server, robots, closest distance in mm)."""
        self.addCleanup(F.set_station, "aisle")
        clock = SimClock()
        picker = VirtualPicker(clock, noise, seed)
        server = picker.server = FleetServer(get_slotting("abc", seed), n_robots, clock, picker)
        net = MemoryNetwork(clock, server, noise, seed)
        robots = [FirmwareRobot(self.lib, r, node, clock, net.connect, seed=seed)
                  for r, node in enumerate(docks(n_robots))]
        for robot in robots:
            self.addCleanup(self.lib.robot_free, robot.body)
            net.connect(robot)
        source = PoissonSource(clock, server.ctl.add_order, rate, seed, limit=n_orders)
        if hook:
            hook(server, robots, clock)
        closest = [math.inf]

        def measure():
            for i, a in enumerate(robots):
                for b in robots[:i]:
                    closest[0] = min(closest[0], CELL_MM * math.hypot(a.x - b.x, a.y - b.y))
            clock.call_later(STEP, measure)
        measure()
        while source.sent < n_orders or not server.ctl.finished():
            clock.step()
            self.assertLess(clock.now(), 3600 * n_orders / rate + 1200, f"stuck; faults: {server.faults}")
        return server, robots, closest[0]

    def test_firmware_unit_tests(self):
        r = subprocess.run(["sh", str(ROOT / "firmware/test/run.sh")], capture_output=True, text=True)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)

    def test_controller_drives_real_firmware(self):
        for n_robots, n_orders, rate in ((2, 30, 200), (4, 40, 300)):
            with self.subTest(robots=n_robots):
                server, robots, closest = self.drive(n_robots, n_orders, rate)
                self.assertEqual(sum(o["picked"] is not None for o in server.ctl.orders.values()), n_orders)
                self.assertEqual([r.errors for r in robots], [[]] * n_robots)
                self.assertGreater(closest, ROBOT_MM)
                for r in robots:
                    x, y = server.ctl.here[r.rid]
                    self.assertLess(CELL_MM * math.hypot(r.x - x, r.y - y), 8)
                    self.assertEqual(r.lift, 0)

    def test_calibration_predicts_how_long_trips_take(self):
        clock = SimClock()
        course = calibrate.Course(clock, 4)
        net = MemoryNetwork(clock, course.server, Noise(0, 0, drops_per_hr=0))
        robot = FirmwareRobot(self.lib, 0, docks(1)[0], clock, net.connect)
        self.addCleanup(self.lib.robot_free, robot.body)
        net.connect(robot)
        while not course.finished:
            clock.step()
            self.assertIsNone(course.trouble)
            self.assertLess(clock.now(), 900)
        values, _ = calibrate.estimate(course.timed)

        trips = []          # [predicted, real] seconds from pod lifted to pod back, without the pick

        def watch(server, robots, clock):
            def on_event(kind, info):
                if kind == "picked":
                    trips[-1][1] -= info["seconds"]
                elif kind == "action" and info["op"] == "lift":
                    trips.append([0, -clock.now()])
                elif kind == "action" and info["op"] == "lower":
                    trips[-1][0] += values["LOWER_SECONDS"]
                    trips[-1][1] += clock.now()
                elif kind == "action" and info["op"] == "move" and trips and trips[-1][1] < 0:
                    trips[-1][0] += F.edge_ticks(info["from"], info["to"]) / F.CELL * values["SECONDS_PER_CELL"]
                    trips[-1][0] += {0: 0, 90: values["TURN_SECONDS"], 180: values["UTURN_SECONDS"]}[abs(info["turn"])]
            server.ctl.on_event = on_event
        self.drive(1, 12, 200, noise=Noise(0.25, 0, drops_per_hr=0), hook=watch)
        if os.environ.get("SHOW"):
            print(values, *(f"{p:.1f}/{r:.1f}" for p, r in trips))
        self.assertGreater(len(trips), 5)
        for predicted, real in trips:
            self.assertAlmostEqual(predicted / real, 1, delta=0.08)

    def test_stuck_robot_is_put_back_and_finishes(self):
        helped = []

        def trouble(server, robots, clock):
            clock.call_later(40, self.lib.robot_jam, robots[0].body, 1)

            def help_out():
                for rid, fault in list(server.faults.items()):
                    if rid in server.online:
                        helped.append(fault["why"])
                        self.lib.robot_jam(robots[rid].body, 0)
                        self.lib.robot_place(robots[rid].body, *F.node_xy(fault["node"]), fault["heading"])
                        server.resume(rid)
                clock.call_later(20, help_out)
            help_out()
        server, robots, closest = self.drive(2, 15, 200, hook=trouble)
        self.assertEqual(helped, ["wheels are stuck"])
        self.assertGreater(closest, ROBOT_MM)


if __name__ == "__main__":
    unittest.main()
