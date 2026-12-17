"""Tests for the station shelf and for getting ready for the next pod.

Run:  python3 -m unittest tests.test_shelf"""
import asyncio
import tempfile
import unittest
from collections import Counter
from pathlib import Path
from types import SimpleNamespace

from controller import calibrate, live, runlog
from controller.core import Controller
from controller.clock import SimClock
from controller.simulate import run
from controller.virtual import NO_NOISE, Noise, VirtualPicker
from tests.test_dashboard import DeskCase
from warehouse import config as C, fleet as F
from warehouse.orders import MAX_ON_SHELF, SHELF, get_slotting, make_skus, slot_with_shelf

TOP, REST = make_skus()[0][:3], make_skus()[0][3:]      # best sellers first


class Slotting(unittest.TestCase):
    def test_best_sellers_go_on_the_shelf_and_the_rest_moves_up(self):
        self.assertEqual(slot_with_shelf(0), get_slotting("abc", 1))
        slots = slot_with_shelf(3)
        self.assertEqual([s for s, p in slots.items() if p == SHELF], TOP)
        self.assertEqual([slots[s] for s in REST], list(slot_with_shelf(0).values())[:len(REST)])
        self.assertLessEqual(max(Counter(slots[s] for s in REST).values()), C.SKUS_PER_POD)

    def test_size_is_checked(self):
        for n in (-1, MAX_ON_SHELF + 1):
            with self.assertRaises(ValueError):
                slot_with_shelf(n)


class Orders(unittest.TestCase):
    def setUp(self):
        self.clock, self.ready = SimClock(), []
        self.ctl = Controller(slot_with_shelf(3), 2, self.clock, lambda rid, act: None,
                              shelf_ready=lambda: self.ready.append(1))

    def test_shelf_order_never_calls_a_robot(self):
        oid = self.ctl.add_order([(TOP[0], 2), (TOP[1], 1)])
        self.assertEqual((self.ctl.queue, self.ctl.active, self.ready), ([], {}, [1]))
        self.assertFalse(self.ctl.finished())
        self.assertEqual(self.ctl.start_shelf().units, 3)
        self.assertFalse(self.ctl.finished())
        self.ctl.shelf_done()
        self.assertTrue(self.ctl.finished())
        self.assertIsNotNone(self.ctl.orders[oid]["picked"])

    def test_mixed_order_needs_both_parts(self):
        oid = self.ctl.add_order([(TOP[0], 1), (REST[0], 1)])
        self.assertEqual(len(self.ctl.active), 1)
        self.ctl.start_shelf()
        self.ctl.shelf_done()
        self.assertIsNone(self.ctl.orders[oid]["picked"])
        self.assertEqual(self.ctl.next_pick().lines, [(oid, REST[0], 1)])

    def test_oldest_orders_first_and_not_too_many(self):
        for _ in range(C.SHELF_BATCH + 1):
            self.ctl.add_order([(TOP[0], 1), (TOP[2], 2)])
        self.assertEqual(self.ctl.start_shelf().orders, set(range(C.SHELF_BATCH)))
        with self.assertRaises(ValueError):         # one at a time
            self.ctl.start_shelf()
        self.ctl.shelf_done()
        self.assertEqual(self.ctl.start_shelf().orders, {C.SHELF_BATCH})
        self.ctl.shelf_done()
        with self.assertRaises(ValueError):
            self.ctl.start_shelf()


class FakeAct:
    def __init__(self, rid, units):
        self.rid, self.units, self.a = rid, units, (6, 2)
        self.trip = SimpleNamespace(lines=[(0, REST[0], units)])       # for the oldest order


class Picker(unittest.TestCase):
    """A perfect picker and a server that only takes notes."""

    def setUp(self):
        self.clock = SimClock()
        self.ctl = Controller(slot_with_shelf(3), 2, self.clock, lambda rid, act: None,
                              shelf_ready=lambda: self.picker.work())
        self.picker = self.person()

    def person(self, **options):
        picker = VirtualPicker(self.clock, **options)
        picker.server = self
        return picker

    def picked(self, rid):
        pass                        # what the picker tells the server

    @property
    def jobs(self):
        return [(d.op, d.start, d.end) for d in self.picker.log]

    def pod(self, at, rid, units):
        self.clock.call_later(at, lambda: self.picker.start(FakeAct(rid, units)))

    def finish(self):
        while self.clock.step():
            pass

    def test_free_time_before_a_pod_is_used_to_get_ready(self):
        self.pod(10, 0, 1)          # plenty of time: 2 s of the 4 s are done already
        self.pod(14.5, 1, 1)        # only half a second after the first one is finished
        self.pod(15, 0, 1)          # none at all
        self.finish()
        self.assertEqual(self.jobs, [("pick", 10, 14), ("pick", 14.5, 20), ("pick", 20, 26)])

    def test_without_early_setup(self):
        self.picker = self.person(early_setup=False)
        self.pod(10, 0, 1)
        self.finish()
        self.assertEqual(self.jobs, [("pick", 10, 16)])

    def test_older_pod_comes_first_but_work_is_not_interrupted(self):
        self.clock.call_later(1, self.ctl.add_order, [(TOP[0], 1)])     # 4 + 2 + 1 s
        self.clock.call_later(2, self.ctl.add_order, [(TOP[0], 2)])     # 4 + 4 + 2 s
        self.pod(3, 0, 1)
        self.finish()
        self.assertEqual(self.jobs, [("shelf", 1, 8), ("pick", 8, 14), ("shelf", 14, 24)])


class WholeSystem(unittest.TestCase):
    def test_everything_is_picked_once_by_one_person(self):
        for n, shelf, station in ((2, 3, "aisle"), (4, 3, "aisle"), (4, 6, "bay"), (3, 1, "aisle")):
            with self.subTest(robots=n, shelf=shelf, station=station):
                r = run(n, 150, 100 * n, seed=n, noise=Noise(), shelf=shelf, station=station)
                ctl = r["controller"]
                self.assertEqual((r["collisions"], r["shared_pods"], r["problems"]), (0, 0, []))
                wanted = Counter((oid, sku, u) for oid, o in ctl.orders.items() for sku, u in o["lines"])
                taken = Counter(x for t in ctl.trips + ctl.shelf_picks for x in t.lines)
                self.assertEqual(wanted, taken)
                self.assertGreater(len(ctl.shelf_picks), 10)
                jobs = sorted((d.start, d.end) for d in r["picker"].log)
                self.assertEqual(len(jobs), len(ctl.trips) + len(ctl.shelf_picks))
                self.assertTrue(all(a[1] <= b[0] for a, b in zip(jobs, jobs[1:])))
                for oid, o in ctl.orders.items():
                    ends = [t.pick_end for t in ctl.trips if oid in t.orders]
                    ends += [p.end for p in ctl.shelf_picks if oid in p.orders]
                    self.assertEqual(o["picked"], max(ends))
        F.set_station("aisle")

    def test_both_make_orders_faster(self):
        def mean(**options):
            return sum(run(2, 150, 150, seed, noise=Noise(0.25, 0, drops_per_hr=0), **options)["resp_mean_min"]
                       for seed in range(1, 5))
        plain, setup, shelf = mean(early_setup=False), mean(), mean(shelf=3)
        self.assertLess(setup, 0.97 * plain)
        self.assertLess(shelf, 0.95 * setup)


class Desks(DeskCase):
    slotting = slot_with_shelf(3)

    def test_shelf_gets_its_turn_before_a_newer_pod(self):
        pod = self.slot[REST[0]]
        self.do("order", lines=[[REST[0], 1]])          # its pod comes first
        self.do("start")
        self.wait_for(lambda: self.picker.job)
        self.do("order", lines=[[TOP[0], 1]])           # then the shelf
        self.wait(1)
        other = next(s for s in REST if self.slot[s] != pod)
        self.do("order", lines=[[other, 1]])            # then another pod, which arrives meanwhile
        self.wait_for(lambda: self.picker.docked)
        self.do("auto", on=True)
        self.wait_for(self.server.ctl.finished)
        done = [self.server.ctl.orders[i]["picked"] for i in range(3)]
        self.assertEqual(done, sorted(done))

    def test_shelf_panel_and_button(self):
        self.do("start")
        self.assertEqual(self.desk.layout()["shelf"], 3)
        self.do("order", lines=[[TOP[1], 2]])
        self.do("order", lines=[[TOP[0], 1]])
        self.do("order", lines=[[REST[0], 1]])
        self.wait(120)                                  # nobody presses anything; the pod arrives and waits
        snap = self.desk.snapshot()
        self.assertEqual(snap["shelf"], {"waiting": 1, "pick": {"pick": 0, "seconds": 120, "units": 2, "items": [
            {"sku": TOP[1], "bin": 2, "units": 2, "orders": [[0, 2]]}]}})
        self.assertEqual([o["lines"][0]["where"] for o in snap["orders"]], ["packing", "queued", "packing"])
        pod, = snap["picks"]
        with self.assertRaises(ValueError):             # first things first
            self.do("picked", robot=pod["robot"], trip=pod["trip"], units=1)
        for number in (1, None, [], "0"):
            with self.assertRaises(ValueError):
                self.do("shelf picked", pick=number)
        self.do("shelf picked", pick=0)
        with self.assertRaises(ValueError):             # a double click does nothing
            self.do("shelf picked", pick=0)
        self.assertIsNone(self.desk.snapshot()["shelf"]["pick"])        # now it's the pod's turn
        self.do("picked", robot=pod["robot"], trip=pod["trip"], units=1)
        self.assertEqual(self.desk.snapshot()["shelf"]["pick"]["pick"], 1)
        self.do("auto", on=True)                        # takes over in the middle
        self.wait_for(self.server.ctl.finished)
        self.assertEqual(self.desk.snapshot()["kpi"]["done"], 3)

    def test_up_next_shows_the_pod_that_arrives_next(self):
        self.do("start")
        self.assertIsNone(self.desk.snapshot()["next"])
        for sku in REST[::9]:
            self.do("order", lines=[[sku, 1]])
        self.do("auto", on=True)
        told, arrived, job = None, 0, None
        while not self.server.ctl.finished():
            self.clock.step()
            if self.picker.job is not job and (job := self.picker.job):
                arrived += 1
                self.assertEqual(told, job.act.trip.pod)
            told = (self.desk.snapshot()["next"] or {}).get("pod")
        self.assertEqual(arrived, len(REST[::9]))


class Logs(unittest.TestCase):
    def test_live_run_with_shelf_is_logged(self):
        with tempfile.TemporaryDirectory() as folder:
            r = asyncio.run(live.run(2, 12, 2000, speed=40, noise=NO_NOISE, port=0, say=lambda text: None,
                                     log_dir=folder, shelf=6))
            about, events = runlog.read(next(Path(folder).glob("*.jsonl")))
        self.assertEqual(about["shelf"], 6)
        kinds = Counter(e["kind"] for e in events)
        self.assertEqual((kinds["shelf_picked"], kinds["order_done"]), (r["shelf_picks"], 12))
        self.assertGreater(r["shelf_picks"], 0)
        # The logged time is the picker's own, even if the pod had to wait for them.
        for e in events:
            if e["kind"] == "picked":
                self.assertAlmostEqual(e["seconds"] + e["prepared"],
                                       C.PICK_SECONDS_BASE + C.PICK_SECONDS_PER_UNIT * e["units"], delta=1.5)

    def test_calibration_adds_what_was_done_early(self):
        with tempfile.TemporaryDirectory() as folder:
            log = runlog.RunLog(folder, virtual=False)
            log.write(1, "picked", {"units": 1, "seconds": 4.0, "prepared": 2.0, "auto": False})
            log.close()
            self.assertEqual(calibrate.picks_from_logs(folder), [(1, 6.0)])


if __name__ == "__main__":
    unittest.main()
