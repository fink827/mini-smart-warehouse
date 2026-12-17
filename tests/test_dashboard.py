"""Tests for the operator's desk and the dashboard's web server.

Run:  python3 -m unittest discover tests"""
import asyncio
import http.client
import json
import unittest

from controller import live
from controller.clock import SimClock
from controller.desk import MAX_RATE, Desk, StationPicker, bins
from controller.server import FleetServer
from controller.source import PoissonSource
from controller.virtual import NO_NOISE, MemoryNetwork, VirtualRobot
from warehouse import config as C, fleet as F
from warehouse.layout import PODS
from warehouse.orders import get_slotting
from warehouse.twin import docks


class DeskCase(unittest.TestCase):
    slotting = get_slotting("abc", 1)

    def setUp(self):
        self.addCleanup(F.set_station, "aisle")
        self.clock = SimClock()
        self.picker = StationPicker(self.clock)
        self.slot = self.slotting
        self.server = self.picker.server = FleetServer(self.slot, 2, self.clock, self.picker)
        source = PoissonSource(self.clock, self.server.ctl.add_order, 0)
        self.desk = Desk(self.server, self.picker, source, rate=0, virtual=True)
        net = MemoryNetwork(self.clock, self.server)
        self.robots = [VirtualRobot(r, node, self.clock, net.connect) for r, node in enumerate(docks(2))]
        for robot in self.robots:
            net.connect(robot)
        self.wait(1)

    def wait(self, seconds):
        until = self.clock.now() + seconds
        self.clock.call_later(seconds, lambda: None)
        while self.clock.now() < until:
            self.clock.step()

    def wait_for(self, condition, limit=600):
        until = self.clock.now() + limit
        while not condition():
            self.assertLess(self.clock.now(), until, "waited too long")
            self.clock.step()

    def do(self, name, **fields):
        self.desk.command({"do": name, **fields})

    def item(self, pod, n=0):
        return sorted(s for s, p in self.slot.items() if p == pod)[n]


class Desks(DeskCase):
    def test_every_bin_is_used_once(self):
        places = {(self.slot[s], b) for s, b in bins(self.slot).items()}
        self.assertEqual(places, {(pod, b) for pod in PODS for b in range(1, C.SKUS_PER_POD + 1)})

    def test_nothing_moves_before_start_or_during_pause(self):
        self.do("order", lines=[[self.item("B4"), 1]])
        self.wait(30)
        self.assertEqual([len(r.log) for r in self.robots], [0, 0])
        self.do("start")
        self.wait(5)
        self.assertTrue(any(r.moving for r in self.robots))
        self.do("pause")
        self.wait(1)
        self.assertFalse(any(r.moving for r in self.robots))

    def test_rate_takes_effect_only_while_running(self):
        self.do("rate", rate=600)
        self.wait(120)
        self.assertEqual(self.server.ctl.orders, {})
        self.do("start")
        self.wait(120)
        arrived = len(self.server.ctl.orders)
        self.assertGreater(arrived, 5)
        self.do("pause")
        self.wait(120)
        self.assertEqual(len(self.server.ctl.orders), arrived)

    def test_pick_panel_and_picked_button(self):
        a, b = self.item("B4", 0), self.item("B4", 2)
        self.do("order", lines=[[a, 2]])
        self.do("order", lines=[[a, 1], [b, 1]])
        self.do("start")
        self.wait_for(lambda: self.picker.waiting)
        self.wait(60)                               # it waits for the person, however long
        pick, = self.desk.snapshot()["picks"]
        self.assertEqual((pick["pod"], pick["units"], pick["seconds"]), ("B4", 4, 60))
        self.assertEqual(pick["items"], [{"sku": a, "bin": 1, "units": 3, "orders": [[0, 2], [1, 1]]},
                                         {"sku": b, "bin": 3, "units": 1, "orders": [[1, 1]]}])
        with self.assertRaises(ValueError):         # clicked just when the 4th item was added
            self.do("picked", robot=pick["robot"], trip=pick["trip"], units=3)
        self.do("picked", robot=pick["robot"], trip=pick["trip"], units=4)
        with self.assertRaises(ValueError):         # a double click does nothing
            self.do("picked", robot=pick["robot"], trip=pick["trip"], units=4)
        snap = self.desk.snapshot()
        self.assertEqual((snap["picks"], snap["orders"], snap["kpi"]["done"]), ([], [], 2))
        self.assertEqual(snap["kpi"]["lines_per_trip"], 3)

    def test_automatic_picking_can_be_switched_on_while_a_pod_waits(self):
        self.do("order", lines=[[self.item("B4"), 1]])
        self.do("start")
        self.wait_for(lambda: self.picker.waiting)
        self.do("auto", on=True)
        self.do("auto", on=False)
        self.wait(60)
        self.assertTrue(self.picker.waiting)
        self.do("auto", on=True)
        self.wait_for(self.server.ctl.finished)

    def test_switching_automatic_picking_off_and_on_does_not_cut_a_pick_short(self):
        self.do("order", lines=[[self.item("B4"), 1]])
        self.do("start")
        self.do("auto", on=True)
        self.wait_for(lambda: self.picker.job)
        self.do("auto", on=False)
        self.do("order", lines=[[self.item("B4"), 20]])
        self.do("auto", on=True)
        self.do("auto", on=True)
        start = self.clock.now()
        self.wait_for(self.server.ctl.finished)
        self.assertGreaterEqual(self.clock.now() - start, 21 * C.PICK_SECONDS_PER_UNIT)

    def test_map_follows_the_robots(self):
        self.do("order", lines=[[self.item("A1"), 1]])
        self.do("start")
        self.do("auto", on=True)
        jumps, carried = [], set()
        last = {r["id"]: (r["x"], r["y"]) for r in self.desk.snapshot()["robots"]}
        while not self.server.ctl.finished():
            self.wait(0.2)
            snap = self.desk.snapshot()
            for r in snap["robots"]:
                jumps.append(max(abs(r["x"] - last[r["id"]][0]), abs(r["y"] - last[r["id"]][1])))
                last[r["id"]] = r["x"], r["y"]
            carried |= {p for p, info in snap["pods"].items() if info["robot"] is not None}
        # It glides, it doesn't jump: at most twice what a robot drives in 0.2 s.
        self.assertLess(max(jumps), 0.4 / C.SECONDS_PER_CELL + 0.01)
        self.assertEqual(carried, {"A1"})
        self.assertEqual([last[r.rid] for r in self.robots], [r.node for r in self.robots])

    def test_fault_is_shown_and_resumed(self):
        self.do("order", lines=[[self.item("B4"), 1]])
        self.do("start")
        self.wait_for(lambda: self.server.ctl.active and any(d.op == "lift" for r in self.robots for d in r.log))
        robot = next(r for r in self.robots if r.log)
        robot.jam = "lost the line"
        self.wait_for(lambda: self.server.faults)
        shown = self.desk.snapshot()["robots"][robot.rid]
        self.assertEqual((shown["status"], shown["fault"]["why"]), ("needs help", "lost the line"))
        self.assertIn("with pod B4 on it", shown["fault"]["fix"])
        self.do("resume", robot=robot.rid)
        self.assertIsNone(self.desk.snapshot()["robots"][robot.rid]["fault"])

    def test_bad_commands_are_refused(self):
        sku = self.item("B4")
        for msg in (None, [], {}, {"do": "fly"}, {"do": "rate"}, {"do": "rate", "rate": -1}, {"do": "rate", "rate": "9"},
                    {"do": "rate", "rate": MAX_RATE + 1}, {"do": "rate", "rate": float("nan")}, {"do": "order"},
                    {"do": "order", "lines": []}, {"do": "order", "lines": [[sku]]}, {"do": "order", "lines": [["S99", 1]]},
                    {"do": "order", "lines": [[sku, 0]]}, {"do": "order", "lines": [[sku, 100]]},
                    {"do": "order", "lines": [[sku, None]]}, {"do": "picked"}, {"do": "picked", "robot": [], "trip": 0},
                    {"do": "picked", "robot": 0, "trip": 0}, {"do": "resume", "robot": 9}, {"do": "resume", "robot": 0},
                    {"do": "auto", "on": 1}):
            with self.assertRaises(ValueError, msg=msg):
                self.desk.command(msg)
        self.assertEqual(self.server.ctl.orders, {})


class Web(unittest.TestCase):
    def test_page_stream_and_buttons_over_http(self):
        """The real thing: web server, controller loop and virtual robots on TCP."""
        self.addCleanup(F.set_station, "aisle")
        out = {}

        def browser(port):
            def ask(method, path, body=None, **headers):
                c = http.client.HTTPConnection("127.0.0.1", port, timeout=10)
                c.request(method, path, body, {k.replace("_", "-"): v for k, v in headers.items()})
                r = c.getresponse()
                reply = r.status, r.read().decode()
                c.close()
                return reply

            def post(msg, **headers):
                return ask("POST", "/command", json.dumps(msg), **{"Content_Type": "application/json", **headers})
            out["page"] = ask("GET", "/")
            out["layout"] = ask("GET", "/layout")
            out["missing"] = ask("GET", "/../core.py")[0]
            out["other site"] = post({"do": "start"}, Origin="http://evil.example")[0]
            out["other name"] = ask("GET", "/", Host="evil.example")[0]
            out["plain form"] = ask("POST", "/command", '{"do":"start"}', Content_Type="text/plain")[0]
            out["junk"] = ask("POST", "/command", "{", Content_Type="application/json")[0]
            out["bad item"] = post({"do": "order", "lines": [["S99", 1]]})
            out["sent"] = [post(m, Origin=f"http://localhost:{port}")[0] for m in (
                {"do": "auto", "on": True}, {"do": "order", "lines": [["S01", 1]]}, {"do": "start"})]
            c = http.client.HTTPConnection("127.0.0.1", port, timeout=10)
            c.request("GET", "/events")
            stream = c.getresponse()
            out["type"] = stream.getheader("Content-Type")
            while True:
                line = stream.readline()
                if line.startswith(b"data: "):
                    snap = json.loads(line[6:])
                    if snap["kpi"]["done"] == 1:
                        break
            out["snap"] = snap
            stream.close()
            c.close()

        async def both():
            started = asyncio.get_running_loop().create_future()
            run = asyncio.ensure_future(live.run(2, None, 0, speed=10, noise=NO_NOISE, port=0, web_port=0,
                                                 say=lambda line: None, on_ready=started.set_result))
            dash = await asyncio.wait_for(started, 10)
            try:
                await asyncio.wait_for(asyncio.to_thread(browser, dash.port), 40)
            finally:
                run.cancel()
                await asyncio.gather(run, return_exceptions=True)
        asyncio.run(both())
        self.assertEqual(out["page"][0], 200)
        self.assertIn("Mini Smart Warehouse", out["page"][1])
        self.assertEqual(len(json.loads(out["layout"][1])["items"]), len(PODS) * C.SKUS_PER_POD)
        self.assertEqual([out[k] for k in ("missing", "other site", "other name", "plain form", "junk")],
                         [404, 403, 403, 403, 400])
        self.assertEqual(out["bad item"][0], 400)
        self.assertIn("S99", out["bad item"][1])
        self.assertEqual((out["sent"], out["type"]), ([200] * 3, "text/event-stream"))
        self.assertTrue(out["snap"]["running"])


if __name__ == "__main__":
    unittest.main()
