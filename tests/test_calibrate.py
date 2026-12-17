"""Tests for calibration, run logs and counting every turn.   Run:  python3 -m unittest tests.test_calibrate"""
import asyncio
import random
import tempfile
import unittest
from itertools import product
from pathlib import Path
from unittest import mock

from controller import calibrate, live, runlog
from controller.simulate import run
from controller.virtual import NO_NOISE, VirtualRobot
from warehouse import config as C, fleet as F
from warehouse.layout import PICK, PODS
from warehouse.twin import run_static
from warehouse.validate import check


class RealTurns(unittest.TestCase):
    def test_every_turn_costs_time(self):
        for start, goal, turns in (((3, 2), (3, 1), 0), ((3, 2), (2, 2), F.TURN), ((3, 2), (3, 3), F.UTURN)):
            steps = F.plan(F.Reservations(), 0, start, 0, [F.Leg(goal, False, 1, "stop")], heading=F.NORTH)
            self.assertEqual(steps[0][6], turns)
            self.assertEqual(steps[0][4], turns + F.CELL)

    def test_heading_carries_over_to_the_next_leg(self):
        legs = [F.Leg((3, 2), False, 1, "stop"), F.Leg((3, 4), False, 1, "stop")]
        steps = F.plan(F.Reservations(), 0, (3, 4), 0, legs, heading=F.NORTH)
        self.assertEqual(sum(s[6] for s in steps if s[0] == "move"), F.UTURN)
        self.assertEqual(F.last_heading(F.NORTH, steps), F.SOUTH)

    def test_twin_with_real_turns_is_valid_and_slower(self):
        plain = run_static(n_robots=3, record=True, real_turns=False)
        real = run_static(n_robots=3, record=True, real_turns=True)
        self.assertGreater(real["makespan_min"], plain["makespan_min"])
        report = check(real["_twin"])
        self.assertEqual(report["node_conflicts"] + report["clearance_conflicts"] + report["pod_conflicts"], 0)
        self.assertEqual(report["problems"], [])

    def test_a_perfect_robot_takes_exactly_as_long_as_planned(self):
        r = run(n_robots=1, n_orders=25, noise=NO_NOISE, record=True)
        for trip, plan in zip(r["controller"].trips, r["controller"].plans[0]):
            moves = [d for d in r["robots"][0].log]
            planned = [s for s in plan["steps"] if s[0] == "move"]
            first = next(i for i, d in enumerate(moves) if d.end > trip.end - 1e-6) - len(planned) - 1
            for s, d in zip(planned, [d for d in moves[first:] if d.op == "move"]):
                self.assertEqual((s[1], s[2]), (d.a, d.b))
                self.assertAlmostEqual((s[4] - s[3]) * F.TICK, d.end - d.start, delta=F.TICK / 2 + 1e-9)

    def test_measured_timings_are_made_to_fit_the_planner(self):
        rng = random.Random(1)
        for _ in range(300):
            measured = {name: rng.uniform(0.6, 6) for name in runlog.TIMINGS}
            measured["SECONDS_PER_CELL"] = rng.uniform(0.8, 2.5)
            fitted = calibrate.fit_to_ticks(measured)
            for name in measured:
                self.assertAlmostEqual(fitted[name], measured[name], delta=0.16)
            written = {name: float(f"{v:.5g}") for name, v in fitted.items()}
            with mock.patch.multiple(C, **written):
                self.assertGreater(F._pick_tick(), 0.049)
        with mock.patch.multiple(C, TURN_SECONDS=0.97), self.assertRaises(ValueError):
            F._pick_tick()

    def test_picking_times_alone_leave_the_others_as_they_are(self):
        fitted = calibrate.fit_to_ticks({"PICK_SECONDS_BASE": 3.1, "PICK_SECONDS_PER_UNIT": 1.7})
        self.assertEqual(set(fitted), {"PICK_SECONDS_BASE", "PICK_SECONDS_PER_UNIT"})
        with mock.patch.multiple(C, **fitted):
            F._pick_tick()          # raises ValueError if they don't fit


class Course(unittest.TestCase):
    def test_a_loaded_robot_may_drive_the_course(self):
        home = PODS[calibrate.POD]
        self.addCleanup(F.set_station, "aisle")
        for clockwise, station in product((True, False), ("aisle", "column")):
            F.set_station(station)
            nodes = calibrate._lap(clockwise)
            self.assertEqual((nodes[0], nodes[-1]), (home, home))
            self.assertEqual(PICK in nodes, station == "aisle")
            for a, b in zip(nodes, nodes[1:]):
                self.assertIn(b, dict(F.fleet_neighbors(a)))
            self.assertFalse(F.POD_SPOTS & set(nodes[1:-1]))

    def test_finds_the_robots_timings(self):
        # Not config.py's own numbers: those it must not simply repeat.
        real = dict(TURN_SECONDS=0.9, UTURN_SECONDS=1.5, LIFT_SECONDS=1.7, LOWER_SECONDS=1.4)
        with mock.patch.multiple(C, **real):
            for station in ("column", "aisle"):
                values, half = calibrate.estimate(calibrate.drive_virtual(4, station=station))
                for name, value in real.items():    # virtual robots don't brake, so nothing is added for that
                    self.assertAlmostEqual(values[name], value, delta=0.15, msg=name)
                self.assertAlmostEqual(values["SECONDS_PER_CELL"], C.SECONDS_PER_CELL, delta=0.08)
                if station == "aisle":
                    self.assertAlmostEqual(2 * half, C.SECONDS_PER_CELL, delta=0.12)
                else:
                    self.assertIsNone(half)

    def test_too_few_laps_is_an_error_not_a_guess(self):
        with self.assertRaisesRegex(ValueError, "not enough"):
            calibrate.estimate(calibrate.drive_virtual(4)[:20])

    def test_whole_course_over_real_sockets(self):
        def ready(clock, net):
            net.connect(VirtualRobot(0, (1, 5), clock, net.connect))
        course = asyncio.run(calibrate.drive_real(3, 0, "127.0.0.1", say=lambda text: None, on_ready=ready, speed=40))
        self.assertTrue(course.finished)
        values, _ = calibrate.estimate(course.timed)
        self.assertAlmostEqual(values["TURN_SECONDS"], C.TURN_SECONDS, delta=0.3)
        self.assertAlmostEqual(values["SECONDS_PER_CELL"], C.SECONDS_PER_CELL, delta=0.3)

    def test_over_real_sockets_until_the_robot_needs_help(self):
        robots = []

        async def go():
            def ready(clock, net):
                robots.append(VirtualRobot(0, (1, 5), clock, net.connect))
                robots[0].jam = "lost the line"
                net.connect(robots[0])
            return await calibrate.drive_real(2, 0, "127.0.0.1", say=lambda text: None, on_ready=ready)
        course = asyncio.run(go())
        self.assertEqual(course.trouble, "lost the line")
        self.assertFalse(course.finished)


class Picks(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)

    def test_coffee_break_does_not_matter(self):
        rng = random.Random(1)
        picks = [(u, 3.2 + 1.5 * u + rng.gauss(0, 0.3)) for u in (1, 1, 2, 2, 3, 3, 4, 5, 1, 2, 3, 6)] + [(2, 400)]
        values = calibrate.estimate_picks(picks)
        self.assertAlmostEqual(values["PICK_SECONDS_BASE"], 3.2, delta=0.5)
        self.assertAlmostEqual(values["PICK_SECONDS_PER_UNIT"], 1.5, delta=0.25)

    def test_refuses_to_guess(self):
        for picks in ([(1, 5)] * 5, [(2, 5)] * 20, [(u, 20 - u) for u in range(1, 13)]):
            with self.assertRaises(ValueError):
                calibrate.estimate_picks(picks)

    def test_only_picks_by_people_with_real_robots_count(self):
        for virtual in (True, False):
            log = runlog.RunLog(self.folder, virtual=virtual)
            log.write(1, "picked", {"units": 2, "seconds": 7.0, "auto": False})
            log.write(2, "picked", {"units": 3, "seconds": 9.0, "auto": True})
            log.close()
        self.assertEqual(calibrate.picks_from_logs(self.folder), [(2, 7.0)])

    def test_log_cut_off_by_a_crash_is_still_readable(self):
        log = runlog.RunLog(self.folder, virtual=False)
        log.write(1, "online", {"robot": 0})
        log.close()
        with open(log.path, "a") as f:
            f.write('{"t": 2, "ki')
        about, events = runlog.read(log.path)
        self.assertEqual((about["virtual"], len(events)), (False, 1))

    def test_live_run_is_logged(self):
        r = asyncio.run(live.run(2, 3, 2000, speed=40, noise=NO_NOISE, port=0, say=lambda text: None,
                                 log_dir=self.folder))
        about, events = runlog.read(next(self.folder.glob("*.jsonl")))
        kinds = [e["kind"] for e in events]
        self.assertEqual(about["timings"]["TURN_SECONDS"], C.TURN_SECONDS)
        self.assertEqual(kinds.count("order_done"), 3)
        self.assertEqual(kinds.count("picked"), r["trips"])
        self.assertEqual([e["t"] for e in events], sorted(e["t"] for e in events))
        self.assertTrue(all(e["auto"] for e in events if e["kind"] == "picked"))


class WriteConfig(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
        self.path = self.folder / "config.py"
        self.path.write_text(calibrate.CONFIG.read_text())

    def write(self, values):
        return calibrate.write_config(values, self.path, self.folder / "backups")

    def test_changes_only_the_numbers_and_keeps_a_backup(self):
        before = self.path.read_text()
        backup = self.write({"SECONDS_PER_CELL": 1.3349, "PICK_SECONDS_BASE": 3})
        self.assertEqual(backup.read_text(), before)
        old, new = {}, {}
        exec(before, old)
        exec(self.path.read_text(), new)
        self.assertEqual((new["SECONDS_PER_CELL"], new["PICK_SECONDS_BASE"]), (1.3349, 3.0))
        changed = {k for k in old if k != "__builtins__" and old[k] != new[k]}
        self.assertEqual(changed, {"SECONDS_PER_CELL", "PICK_SECONDS_BASE"})
        self.assertEqual(before.count("\n"), self.path.read_text().count("\n"))
        self.assertNotEqual(backup, self.write({"TURN_SECONDS": 1.0}))     # never overwrites a backup

    def test_nonsense_changes_nothing(self):
        before = self.path.read_text()
        for values in ({"TURN_SECONDS": -0.3}, {"LIFT_SECONDS": 500}, {"TURN_SECONDS": 1, "NO_SUCH_THING": 1},
                       {"TURN_SECONDS": float("nan")}):
            with self.assertRaises(ValueError):
                self.write(values)
        self.assertEqual(self.path.read_text(), before)


if __name__ == "__main__":
    unittest.main()
