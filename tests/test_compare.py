"""Tests for comparing live runs with the twin.   Run:  python3 -m unittest tests.test_compare"""
import asyncio
import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path

from controller import compare, live, runlog, simulate
from controller.virtual import NO_NOISE, Noise
from tests.test_dashboard import DeskCase
from warehouse import config as C, fleet as F
from warehouse.twin import run_stream


class Compare(unittest.TestCase):
    def setUp(self):
        self.addCleanup(F.set_station, "aisle")
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)

    def logged(self, noise=NO_NOISE, robots=2, orders=40, rate=200, shelf=0, station="aisle", seed=1):
        """Log of a run in simulated time, written the way live.py does it."""
        log = runlog.RunLog(self.folder, robots=robots, station=station, seed=seed, speed=1, virtual=True, shelf=shelf)
        run = []

        def on_event(kind, info):
            if kind == "picked":
                info = {**info, **run[0].picker.last, "auto": True}
            log.write(run[0].clock.now(), kind, info)
        simulate.run(robots, orders, rate, seed, noise, station, shelf=shelf, on_event=on_event,
                     hook=lambda server, *_: run.append(server))
        log.close()
        return log.path

    def rewrite(self, path, change):
        """Pass every event of a log through change(event) -> list of events."""
        about, events = runlog.read(path)
        lines = [about] + [new for e in events for new in change(e)]
        path.write_text("".join(json.dumps(x) + "\n" for x in lines))

    # ------------------------------------------------------------ the predictions
    def test_a_run_that_keeps_to_config_is_predicted_exactly(self):
        for setup in (dict(robots=2), dict(robots=4, rate=300, station="bay"), dict(robots=2, shelf=3)):
            with self.subTest(setup):
                c = compare.Comparison(self.logged(**setup))
                self.assertEqual(len(c.compared), 40)
                for what in c.numbers["actual"]:
                    self.assertAlmostEqual(c.error("perfect run", what), 0, places=4)
                self.assertLess(c.typical_miss("perfect run"), 0.01)
                self.assertGreater(len(c.work), 3)
                for name, (_, actual, expected) in c.work.items():
                    self.assertAlmostEqual(actual, expected, delta=0.01, msg=name)

    def test_twin_does_what_it_does_in_the_experiments(self):
        tw = run_stream("pool", 150, seed=5, warmup_s=0, measure_s=1800, record=True, real_turns=True)["_twin"]
        orders = [(o["arrive"], o["lines"]) for o in tw.orders.values()]
        run = compare.run_twin(orders, C.N_ROBOTS, "aisle")
        self.assertGreater(len(orders), 50)
        for oid, o in tw.orders.items():
            self.assertAlmostEqual(run.done[oid], o["done"], places=6)

    def test_slow_robots_show_up_as_slow_robots(self):
        class Slow(Noise):
            def stretch(self, rng, seconds):
                return 1.25 * seconds
        c = compare.Comparison(self.logged(Slow(0, 0, (0, 0), (0, 0), 0)))
        self.assertLess(c.error("perfect run"), -0.1)
        for name, (_, actual, expected) in c.work.items():
            self.assertAlmostEqual(actual / expected, 1.25, places=2, msg=name)

    def test_twin_is_left_out_with_a_shelf(self):
        c = compare.Comparison(self.logged(shelf=3))
        self.assertEqual(list(c.runs), ["actual", "perfect run"])
        self.assertTrue(any("shelf" in n for n in c.notes()))

    # ------------------------------------------------------------ what happens in live runs
    def test_paused_time_does_not_count(self):
        path = self.logged()
        before = compare.Comparison(path)
        _, events = runlog.read(path)
        middle = next(e["t"] for e in events if e["t"] > 300)

        def pause(e):       # wait 30 s for Start, and 500 s in the middle
            for field in ("t", "sent"):
                if field in e:
                    e[field] += 30 + (500 if e[field] >= middle else 0)
            new = [e]
            if e["t"] == middle + 530 and not self.paused:
                self.paused = True
                new = [{"t": middle + 30, "kind": "paused"}, {"t": middle + 530, "kind": "started"}, e]
            return new
        self.paused = False
        self.rewrite(path, pause)
        about, events = runlog.read(path)
        events = [{"t": 0, "kind": "paused"}, {"t": 30, "kind": "started"}] + events
        path.write_text("".join(json.dumps(x) + "\n" for x in [about] + events))
        self.assertTrue(self.paused)
        after = compare.Comparison(path)
        for name in before.numbers:
            for what, value in before.numbers[name].items():
                self.assertAlmostEqual(after.numbers[name][what], value, places=2)
        self.assertAlmostEqual(after.seconds, before.seconds, places=2)

    def test_run_that_was_stopped_early(self):
        path = self.logged(robots=2, rate=400)
        _, events = runlog.read(path)
        arrivals = [e["t"] for e in events if e["kind"] == "order"]
        self.rewrite(path, lambda e: [e] if e["t"] <= arrivals[25] else [])
        with open(path, "a") as f:
            f.write('{"t": 99')         # and it crashed while writing
        c = compare.Comparison(path)
        self.assertEqual(len(c.compared) + c.unfinished, 26)
        self.assertGreater(c.unfinished, 0)
        for what in c.numbers["actual"]:
            self.assertAlmostEqual(c.error("perfect run", what), 0, places=2)

    def test_interrupted_actions_are_not_timed(self):
        def action(t, seq, sent):
            return {"t": t, "kind": "action", "robot": 0, "seq": seq, "op": "move", "from": [1, 5], "to": [1, 4],
                    "turn": 0, "sent": sent}
        good = [action(1.6, 0, 0), action(10, 1, 8.4)]          # it had to wait for the second one
        lost = [{"t": 11, "kind": "offline", "robot": 0}, action(60, 2, 8.4)]
        n, actual, expected = compare.work(good + lost)["drive one cell"]
        self.assertEqual(n, 2)
        self.assertAlmostEqual(actual, 1.6)
        self.assertAlmostEqual(expected, C.SECONDS_PER_CELL)
        old = [{k: v for k, v in e.items() if k != "sent"} for e in good]
        self.assertEqual(compare.work(old), {})                 # logs from before "sent" existed

    def test_live_run_over_tcp_can_be_compared(self):
        asyncio.run(live.run(2, 8, 2000, speed=20, noise=NO_NOISE, port=0, say=lambda text: None, log_dir=self.folder))
        c = compare.Comparison(next(self.folder.glob("*.jsonl")))
        self.assertEqual((len(c.compared), c.unfinished), (8, 0))
        self.assertIn("lift", c.work)

    # ------------------------------------------------------------ the report
    def report(self, *paths):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = compare.main([str(p) for p in paths])
        return code, out.getvalue()

    def test_report(self):
        path = self.logged(Noise())
        about, events = runlog.read(path)
        about["timings"]["LIFT_SECONDS"] += 1
        path.write_text("".join(json.dumps(x) + "\n" for x in [about] + events))
        code, text = self.report(path)
        self.assertEqual(code, 0)
        for words in ("average response", "perfect run", "virtual", "has changed since this run (LIFT_SECONDS)"):
            self.assertIn(words, text)
        code, text = self.report(path, self.logged(shelf=3, orders=15), self.folder / "missing.jsonl")
        self.assertEqual(code, 0)
        self.assertIn("skipped", text)
        self.assertIn("over 2 runs", text)

    def test_nothing_to_compare(self):
        log = runlog.RunLog(self.folder, robots=2, station="aisle", virtual=True, shelf=0)
        log.close()
        code, text = self.report(log.path)
        self.assertEqual(code, 1)
        self.assertIn("no order was finished", text)


class DeskLog(DeskCase):
    def test_start_and_pause_are_logged(self):
        kinds = []
        self.server.on_event = lambda kind, info: kinds.append(kind)
        self.do("start")
        self.do("pause")
        self.assertEqual(kinds, ["started", "paused"])


# importing DeskCase is enough; unittest shouldn't run it from here as well
del DeskCase

if __name__ == "__main__":
    unittest.main()
