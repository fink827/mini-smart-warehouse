"""The live fleet controller: orders in, robot actions out.

It does no input/output and has no loop of its own. Whoever runs it (the simulator
now, the network server next) calls
    add_order(lines)       when an order arrives
    done(rid, seq)         when a robot, or the picker for a "pick", finishes an action
and the controller calls
    send(rid, action)      when a robot may start (or queue up) its next action
    on_event(kind, info)   for logs and screens

Dispatching follows twin.py's "pool" policy: one robot per pod, and new order lines
join a trip to the same pod that is still waiting for a robot. It also pools LATE:
lines can join a trip that is already driving, until its pick starts.
"""
import math

from warehouse import fleet as F
from warehouse.layout import PODS, PICK
from warehouse.twin import docks
from .adg import Graph

RETRY_SECONDS = 2.0     # wait this long before planning again when no route was found


class Trip:
    """One visit of a pod to the packing station."""

    def __init__(self, tid, pod, created):
        self.id, self.pod, self.created = tid, pod, created
        self.lines = []             # (order id, sku, units)
        self.robot = None
        self.pick_start = self.pick_end = self.end = None
        self.late_lines = 0         # lines that joined after the robot had set off

    @property
    def units(self):
        return sum(u for _, _, u in self.lines)

    @property
    def orders(self):
        return {oid for oid, _, _ in self.lines}


class Controller:
    def __init__(self, slotting, n_robots, clock, send, on_event=None, station="aisle",
                 lookahead=3, late_pooling=True, record=False, real_turns=True):
        F.set_station(station)      # fleet.py keeps the layout globally: one controller at a time
        self.slotting, self.n_robots, self.clock, self.send = slotting, n_robots, clock, send
        self.on_event = on_event or (lambda kind, info: None)
        self.station, self.late_pooling, self.real_turns = station, late_pooling, real_turns
        self.res = F.Reservations()
        self.graph = Graph(lookahead)
        self.orders = {}            # order id -> dict
        self.queue = []             # trips waiting for a robot, oldest first
        self.active = {}            # pod -> trip that has it (this is the pod lock)
        self.trips = []             # finished trips
        self.idle = set(range(n_robots))
        self.available = set(range(n_robots))            # online and healthy, see set_available()
        self.here = dict(enumerate(docks(n_robots)))     # robot -> node where its last plan ended
        self.plan_failures = 0
        self.plans = {r: [] for r in range(n_robots)} if record else None
        self._trip_seq = 0
        self._retrying = False
        for rid, node in self.here.items():
            self.res.park_at(rid, node, 0)
            self.graph.add_robot(rid, node)

    # ------------------------------------------------------------ orders
    def add_order(self, lines):
        """Add an order, a list of (sku, units). Returns its id."""
        merged = {}
        for sku, units in lines:
            if sku not in self.slotting:
                raise ValueError(f"unknown item {sku!r}")
            if not isinstance(units, int) or isinstance(units, bool) or units < 1:
                raise ValueError(f"quantity of {sku} must be a whole number of at least 1, not {units!r}")
            merged[sku] = merged.get(sku, 0) + units
        if not merged:
            raise ValueError("an order needs at least one line")
        oid = len(self.orders)
        by_pod = {}
        for sku, units in merged.items():
            by_pod.setdefault(self.slotting[sku], []).append((oid, sku, units))
        self.orders[oid] = {"lines": list(merged.items()), "arrive": self.clock.now(),
                            "open": len(by_pod), "picked": None}
        self.on_event("order", {"order": oid, "lines": self.orders[oid]["lines"]})
        for pod, plines in by_pod.items():
            trip = self._trip_for(pod)
            trip.lines += plines
            if trip.robot is not None:
                trip.late_lines += len(plines)
        self._advance()
        return oid

    def _trip_for(self, pod):
        """The trip new lines for `pod` should join, created if there isn't one."""
        trip = self.active.get(pod)
        if self.late_pooling and trip is not None and trip.pick_start is None:
            return trip
        for trip in self.queue:
            if trip.pod == pod:
                return trip
        trip = Trip(self._trip_seq, pod, self.clock.now())
        self._trip_seq += 1
        self.queue.append(trip)
        return trip

    def set_available(self, rid, yes):
        """A robot that isn't available keeps its trip but is given nothing new."""
        if yes:
            self.available.add(rid)
            self._advance()
        else:
            self.available.discard(rid)

    # ------------------------------------------------------------ dispatch
    def _advance(self):
        self._dispatch()
        for rid in sorted(self.available):
            while (act := self.graph.releasable(rid)) is not None:
                if act.op == "pick":
                    self._start_pick(act)
                self.graph.release(act)
                self.send(rid, act)

    def _dispatch(self):
        for trip in list(self.queue):
            free = self.idle & self.available
            if not free:
                return
            if trip.pod in self.active:
                continue
            node = PODS[trip.pod]
            # A robot parked under the pod has to be the one to take it: nobody else fits there.
            under = [r for r in self.idle if self.here[r] == node]
            dist = F.lower_bound(node, False)
            rid = under[0] if under else min(free, key=lambda r: (dist[self.here[r]], r))
            if rid not in free:
                continue
            if self._start_trip(rid, trip):
                self.queue.remove(trip)
            elif not self._retrying:
                self._retrying = True
                self.clock.call_later(RETRY_SECONDS, self._retry)

    def _retry(self):
        self._retrying = False
        self._advance()

    def _start_trip(self, rid, trip):
        node = PODS[trip.pod]
        # New plans start after everything already released (see adg.py). An idle robot
        # has finished its last plan, so that plan's end is covered by the frontier too.
        t0 = max(math.ceil(self.clock.now() / F.TICK - 1e-9), self.graph.frontier)
        self.res.release(rid)
        steps = F.plan(self.res, rid, self.here[rid], t0, [
            F.Leg(node, False, F.LIFT, "lift"),
            F.Leg(PICK, True, F.pick_ticks(trip.units), "pick"),
            F.Leg(node, True, F.LOWER, "lower")],
            heading=self.graph.heading[rid] if self.real_turns else None)
        if steps is None:
            self.res.park_at(rid, self.here[rid], t0)
            self.plan_failures += 1
            return False
        F.book_plan(self.res, rid, steps)
        self.graph.add_plan(rid, steps, trip)
        self.res.prune(min(t0, self.graph.oldest_unfinished()))
        self.idle.remove(rid)
        self.here[rid] = node
        self.active[trip.pod] = trip
        trip.robot = rid
        if self.plans is not None:
            self.plans[rid].append({"steps": steps, "pod": trip.pod, "visit": trip.id})
        self.on_event("trip", {"trip": trip.id, "robot": rid, "pod": trip.pod})
        return True

    # ------------------------------------------------------------ progress
    def _start_pick(self, act):
        """The robot is at the station: from here on the trip's lines are fixed."""
        trip = act.trip
        trip.pick_start = self.clock.now()
        act.units = trip.units
        self.on_event("pick_start", {"trip": trip.id, "robot": act.rid, "pod": trip.pod,
                                     "lines": list(trip.lines)})

    def done(self, rid, seq):
        """Robot `rid` finished action `seq` (for a pick: the picker finished)."""
        act = self.graph.complete(rid, seq)
        trip = act.trip
        self.on_event("action", {"robot": rid, "seq": seq, "op": act.op, "from": act.a, "to": act.b, "turn": act.turn})
        if act.op == "pick":
            trip.pick_end = self.clock.now()
            self.on_event("picked", {"trip": trip.id, "robot": rid, "pod": trip.pod, "units": act.units,
                                     "seconds": trip.pick_end - trip.pick_start})
            for oid in sorted(trip.orders):
                order = self.orders[oid]
                order["open"] -= 1
                if order["open"] == 0:
                    order["picked"] = trip.pick_end
                    self.on_event("order_done", {"order": oid})
        elif act.op == "lower":
            trip.end = self.clock.now()
            del self.active[trip.pod]
            self.idle.add(rid)
            self.trips.append(trip)
            self.on_event("trip_done", {"trip": trip.id, "robot": rid, "pod": trip.pod})
        self._advance()

    def finished(self):
        """True when every order is picked and every pod is back home."""
        return not self.queue and not self.active
