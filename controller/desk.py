"""The operator's desk: what the dashboard shows, and what its buttons do.

Desk.snapshot() describes everything on the floor as plain data; Desk.command() carries out
one button press. Neither knows about web pages, see dashboard.py for that.
"""
import math
import statistics
from collections import deque

from camera.watch import STALE_S, Expected, Watch
from warehouse import config as C, fleet as F
from warehouse.layout import PICK, PODS
from warehouse.orders import SHELF
from . import protocol as P
from .adg import RELEASED
from .server import COMPASS
from .virtual import NO_NOISE, VirtualPicker

SILENT_S = 2 * P.PING_S     # a robot that hasn't answered for this long may have lost its connection
MAX_RATE = 600      # orders per hour; the highest rate tested in Experiment 3


def place(x, y):
    """For the operator, e.g. "column 3, row 2"."""
    def number(v):
        return f"{round(v)}" if abs(v - round(v)) < 0.15 else f"{v:.1f}"
    return f"column {number(x)}, row {number(y)}"


def facing(heading):
    return ("east", "north", "west", "south")[round(heading / 90) % 4]


def bins(slotting):
    """Which bin of its pod (or of the shelf) each item is in, 1 at the top: {sku: bin number}."""
    count, out = {}, {}
    for sku in sorted(slotting):
        pod = slotting[sku]
        count[pod] = out[sku] = count.get(pod, 0) + 1
    return out


class StationPicker(VirtualPicker):
    """The person at the packing station: waits for the "Picked" button, or presses it
    by itself after a realistic time when `auto` is on."""

    def __init__(self, clock, noise=NO_NOISE, seed=1, early_setup=True, auto=False):
        super().__init__(clock, noise, seed, early_setup)
        self.auto = auto
        self.waiting = {}           # robot -> (pick action, when the pod was ready)

    def start(self, act):
        self.waiting[act.rid] = (act, self.clock.now())
        super().start(act)

    def set_auto(self, on):
        was, self.auto = self.auto, on
        if on and not was and self.job:
            self._begin(self.job)

    def _begin(self, job):
        job.extra = 0.0             # seconds() counts everything that is wanted by now
        if self.auto:
            super()._begin(job)

    def _press(self, job, run):
        if self.auto and self.job is job:
            super()._press(job, run)

    def _finish(self, job):
        if job.act:
            del self.waiting[job.act.rid]
        super()._finish(job)

    # The numbers in these two guard against a second click landing on the next job.
    def picked(self, rid, trip, units):
        act = self.job and self.job.act
        if not act or (act.rid, act.trip.id) != (rid, trip):
            raise ValueError("that isn't what is being picked now")
        if act.trip.units != units:
            raise ValueError("another item was just added to this pod: check the list again")
        self._finish(self.job)

    def picked_shelf(self, number):
        shelf = self.job and self.job.shelf
        if not shelf or shelf.id != number:
            raise ValueError("that isn't what is being picked now")
        self._finish(self.job)


class Desk:
    def __init__(self, server, picker, source, rate=100, virtual=False, camera=None):
        """`camera` (optional) is called without arguments and returns (how old the newest
        picture is in seconds, tracker.Seen), or None if there is none yet."""
        self.server, self.ctl, self.clock = server, server.ctl, server.clock
        self.picker, self.source, self.rate, self.virtual = picker, source, rate, virtual
        self.bins = bins(self.ctl.slotting)
        self.running = False
        self.events = deque(maxlen=40)
        self.run_s = 0.0                # time spent running, for orders per hour
        self._seen = self.clock.now()
        self.camera, self.watch = camera, Watch(server.on_event)
        self._drive = {}                # robot -> [number of its current action, seconds spent on it]
        server.stopped = True           # nothing moves until Start
        source.set_rate(0)
        server.on_event("paused", {})   # for the log: compare.py leaves this time out

    def note(self, text, kind=""):
        self.events.appendleft({"t": round(self.clock.now(), 1), "text": text, "kind": kind})

    # ------------------------------------------------------------ buttons
    def command(self, msg):
        """Carry out {"do": name, ...}. Raises ValueError with a message for the operator."""
        do = msg.get("do") if isinstance(msg, dict) else None
        if do == "start":
            self.running = True
            self.server.go()
            self.source.set_rate(self.rate)
            self.note("started")
            self.server.on_event("started", {})
        elif do == "pause":
            self.running = False
            self.server.stop()
            self.source.set_rate(0)
            self.note("paused")
            self.server.on_event("paused", {})
        elif do == "rate":
            rate = msg.get("rate")
            if type(rate) not in (int, float) or not 0 <= rate <= MAX_RATE:
                raise ValueError(f"the order rate must be between 0 and {MAX_RATE} per hour")
            self.rate = rate
            if self.running:
                self.source.set_rate(rate)
        elif do == "order":
            lines = msg.get("lines")
            if not isinstance(lines, list) or not all(
                    isinstance(x, list) and len(x) == 2 and isinstance(x[0], str) for x in lines):
                raise ValueError("an order is a list of [item, quantity]")
            if any(type(u) is int and u > 99 for _, u in lines):
                raise ValueError("at most 99 of each item")
            self.ctl.add_order([tuple(x) for x in lines])
        elif do == "picked":
            self.picker.picked(self._rid(msg), msg.get("trip"), msg.get("units"))
        elif do == "shelf picked":
            self.picker.picked_shelf(msg.get("pick"))
        elif do == "resume":
            self.server.resume(self._rid(msg))
        elif do == "auto":
            if type(msg.get("on")) is not bool:
                raise ValueError("auto needs on: true or false")
            self.picker.set_auto(msg["on"])
        else:
            raise ValueError(f"unknown command {do!r}")

    def _rid(self, msg):
        rid = msg.get("robot")
        if type(rid) is not int or not 0 <= rid < self.ctl.n_robots:
            raise ValueError("no such robot")
        return rid

    # ------------------------------------------------------------ what's going on
    def snapshot(self):
        now = self.clock.now()
        dt, self._seen = now - self._seen, now
        if self.running:
            self.run_s += dt
        robots = [self._robot(rid, dt) for rid in range(self.ctl.n_robots)]
        camera = self._look(robots)
        return {
            "t": round(now, 2), "running": self.running, "rate": self.rate, "virtual": self.virtual,
            "auto": self.picker.auto, "robots": robots, "pods": self._pods(robots),
            "picks": [self._pick(rid, *w) for rid, w in sorted(self.picker.waiting.items(), key=self._turn)],
            "shelf": self._shelf(), "next": self._next(),
            "camera": camera, "orders": self._orders(), "kpi": self._kpi(), "events": list(self.events),
        }

    def layout(self):
        """What doesn't change during a run."""
        return {"cols": C.GRID_COLS, "rows": C.GRID_ROWS, "pods": PODS, "spots": [F.node_xy(n) for n in F.SPOTS],
                "pick_between": C.PICK_BETWEEN, "station": self.ctl.station, "max_rate": MAX_RATE,
                "docks": [self.ctl.here[r] for r in range(self.ctl.n_robots)],
                "bins": C.SKUS_PER_POD, "shelf": sum(p == SHELF for p in self.ctl.slotting.values()),
                "items": [{"sku": s, "pod": self.ctl.slotting[s], "bin": self.bins[s]}
                          for s in sorted(self.ctl.slotting)]}

    def _robot(self, rid, dt):
        todo = self.ctl.graph.todo[rid]
        act = todo[0] if todo else None
        node = act.a if act else self.ctl.here[rid]
        heading = act.heading if act else self.ctl.graph.heading[rid]
        (x, y), fault = F.node_xy(node), self.server.faults.get(rid)
        online = rid in self.server.online
        if act and act.op == "move" and act.state == RELEASED and not fault:
            # Robots only report at nodes; in between, show where they should be by now.
            drive = self._drive.get(rid)
            if drive is None or drive[0] != act.seq:
                drive = self._drive[rid] = [act.seq, 0.0]
            elif online and self.running:
                drive[1] += dt
            turn_s = F.turn_seconds(act.turn)
            turned = min(1.0, drive[1] / turn_s) if turn_s else 1.0
            driven = min(0.95, max(0.0, drive[1] - turn_s) / (F.edge_ticks(act.a, act.b) * F.TICK))
            heading += act.turn * turned
            bx, by = F.node_xy(act.b)
            x, y = x + (bx - x) * driven, y + (by - y) * driven
        loaded = bool(act) and not any(a.op == "lift" for a in todo)
        return {"id": rid, "x": round(x, 3), "y": round(y, 3), "heading": round(heading % 360, 1),
                "online": online, "fault": fault and {"why": fault["why"], "fix": fault["fix"]},
                "battery": self.server.battery.get(rid), "pod": act.trip.pod if act else None,
                "loaded": loaded, "status": self._status(rid, act, loaded, online, fault),
                "route": [F.node_xy(a.b) for a in todo if a.op == "move"][:self._leg(todo)]}

    # ------------------------------------------------------------ overhead camera
    def _look(self, robots):
        """Compare the newest picture with where the robots should be. Adds "astray" and "unseen"
        to `robots`; returns what the camera itself has to report."""
        watch = self.watch
        latest = self.camera and self.camera()
        trouble = None
        if not self.camera:
            return None
        if latest is None:
            trouble = "starting"
        elif latest[0] > STALE_S:
            trouble = "the camera gives no new pictures"
        elif latest[1].trouble:
            trouble = latest[1].trouble
        else:
            watch.check(self.clock.now(), latest[1], {r["id"]: self._expected(r["id"]) for r in robots})
        for r in robots:
            rid = r["id"]
            r["unseen"] = not trouble and rid in watch.unseen
            r["astray"] = None if trouble or rid not in watch.astray else self._astray(rid)
        return {"trouble": trouble}

    def _expected(self, rid):
        """Where the camera should see this robot."""
        todo, fault = self.ctl.graph.todo[rid], self.server.faults.get(rid)
        act = todo[0] if todo else None
        pod = act.trip.pod if act and act.up else None
        if fault:
            node, heading = fault["node"], fault["heading"]
        elif act is None:
            node, heading = self.ctl.here[rid], self.ctl.graph.heading[rid]
        elif act.op == "move" and act.state == RELEASED:
            # When the connection is gone, it may have done more than it could tell.
            conn = self.server.online.get(rid)
            fresh = conn and self.clock.now() - conn.heard < SILENT_S
            moves = [a for a in todo if a.op == "move" and a.state == RELEASED][:1 if fresh else None]
            hidden = not pod and any(n in PODS.values() for a in moves for n in (a.a, a.b))
            return Expected([(F.node_xy(a.a), F.node_xy(a.b)) for a in moves], None, pod, hidden)
        else:
            node, heading = act.a, act.heading
        return Expected([(F.node_xy(node),) * 2], heading, pod, not pod and node in PODS.values())

    def _astray(self, rid):
        x, y, heading = self.watch.where[rid]
        todo = self.ctl.graph.todo[rid]
        why = (f"the camera sees it at {place(x, y)}" if self.watch.astray[rid] == "place"
               else f"the camera sees it facing {facing(heading)}")
        if todo:
            fix = "press Pause, then switch the robot off and on: this page will say where to put it"
        else:
            fix = (f"put it on {place(*F.node_xy(self.ctl.here[rid]))}, "
                   f"facing {COMPASS[self.ctl.graph.heading[rid]]}")
        return {"why": why, "fix": fix, "x": round(x, 3), "y": round(y, 3)}

    @staticmethod
    def _leg(todo):
        """How many moves until the robot next has something to do."""
        n = 0
        for a in todo:
            if a.op != "move":
                break
            n += 1
        return n

    def _status(self, rid, act, loaded, online, fault):
        if fault:
            return "needs help"
        if not online:
            return "offline"
        if act is None:
            return "idle"
        if act.op == "pick":
            return f"{act.trip.pod} at packing" if act.state == RELEASED else f"arriving with {act.trip.pod}"
        others = sorted({a.rid for a in act.deps})
        if others:
            return "waiting for " + " and ".join(f"R{o}" for o in others)
        if not loaded:
            return f"fetching {act.trip.pod}"
        return f"returning {act.trip.pod}" if act.trip.pick_end is not None else f"bringing {act.trip.pod}"

    def _pods(self, robots):
        carried = {r["pod"]: r["id"] for r in robots if r["loaded"]}
        lines = {}
        for trip in self.ctl.queue + [t for t in self.ctl.active.values() if t.pick_end is None]:
            lines[trip.pod] = lines.get(trip.pod, 0) + len(trip.lines)
        return {pod: {"robot": carried.get(pod), "lines": lines.get(pod, 0)} for pod in PODS}

    def _items(self, lines):
        """What to take, per bin."""
        items = {}
        for oid, sku, units in lines:
            item = items.setdefault(sku, {"sku": sku, "bin": self.bins[sku], "units": 0, "orders": []})
            item["units"] += units
            item["orders"].append([oid, units])
        return sorted(items.values(), key=lambda i: i["bin"])

    def _turn(self, item):
        """Sorts pods at the station: the one being picked from, then the longest waiting."""
        rid, (act, since) = item
        return not (self.picker.job and self.picker.job.act is act), since, rid

    def _pick(self, rid, act, start):
        return {"robot": rid, "spot": F.node_xy(act.a), "trip": act.trip.id, "pod": act.trip.pod, "seconds": round(self.clock.now() - start, 1),
                "units": act.trip.units, "items": self._items(act.trip.lines)}

    def _shelf(self):
        """The station shelf: items waiting, and what is being taken from it now."""
        pick = self.ctl.shelf_pick
        return {"waiting": sum(u for _, _, u in self.ctl.shelf_queue),
                "pick": pick and {"pick": pick.id, "seconds": round(self.clock.now() - pick.start, 1),
                                  "units": pick.units, "items": self._items(pick.lines)}}

    def _next(self):
        """The pod to get ready for, perhaps already at the station. More items can still join."""
        docked = self.picker.docked
        trip = docked[0].trip if docked else self.ctl.next_pick()
        return trip and {"robot": trip.robot, "pod": trip.pod, "units": trip.units, "items": self._items(trip.lines)}

    def _orders(self):
        where = {}                      # (order, item) -> what its trip is doing
        for trip in self.ctl.queue:
            for oid, sku, _ in trip.lines:
                where[oid, sku] = "queued"
        for trip in self.ctl.active.values():
            if trip.pick_end is None:
                for oid, sku, _ in trip.lines:
                    where[oid, sku] = "packing" if trip.pick_start is not None else f"R{trip.robot}"
        for oid, sku, _ in self.ctl.shelf_queue:
            where[oid, sku] = "queued"
        for oid, sku, _ in self.ctl.shelf_pick.lines if self.ctl.shelf_pick else ():
            where[oid, sku] = "packing"
        out = []
        for oid, o in self.ctl.orders.items():
            if o["picked"] is None:
                out.append({"id": oid, "age": round(self.clock.now() - o["arrive"]),
                            "lines": [{"sku": s, "units": u, "pod": self.ctl.slotting[s],
                                       "where": where.get((oid, s), "picked")} for s, u in o["lines"]]})
        return out

    def _kpi(self):
        resp = sorted(o["picked"] - o["arrive"] for o in self.ctl.orders.values() if o["picked"] is not None)
        picked = [t for t in self.ctl.trips + list(self.ctl.active.values()) if t.pick_end is not None]
        n = len(resp)
        return {"done": n, "open": len(self.ctl.orders) - n,
                "per_hour": round(3600 * n / self.run_s) if self.run_s >= 60 else None,
                "mean_s": round(statistics.mean(resp)) if n else None,
                "p95_s": round(resp[math.ceil(0.95 * n) - 1]) if n else None,
                "trips": len(picked),
                "lines_per_trip": round(statistics.mean(len(t.lines) for t in picked), 1) if picked else None}
