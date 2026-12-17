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

Items slotted on the station shelf (orders.SHELF) never need a robot. They wait in
`shelf_queue` until the picker has no pod to pick from and asks for them with start_shelf().
"""
import math

from warehouse import config as C, fleet as F
from warehouse.layout import PODS
from warehouse.orders import SHELF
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


class ShelfPick:
    """Items of a few orders that the picker takes from the station shelf in one go."""

    def __init__(self, number, lines, start):
        self.id, self.lines, self.start, self.end = number, lines, start, None

    units, orders = Trip.units, Trip.orders


class Controller:
    def __init__(self, slotting, n_robots, clock, send, on_event=None, station="aisle",
                 lookahead=3, late_pooling=True, record=False, real_turns=True,
                 shelf_ready=None, pick_pooling=False, turn_around=False, rule="fifo", aging=60.0, more=None):
        F.set_station(station)      # fleet.py keeps the layout globally: one controller at a time
        self.slotting, self.n_robots, self.clock, self.send = slotting, n_robots, clock, send
        self.on_event = on_event or (lambda kind, info: None)
        self.station, self.late_pooling, self.real_turns = station, late_pooling, real_turns
        self.pick_pooling, self.turn_around, self.rule, self.aging = pick_pooling, turn_around, rule, aging
        self.more = more or (lambda act, units: None)   # called when items join a pod that is being picked
        self.turned = 0
        self.res = F.Reservations()
        self.graph = Graph(lookahead)
        self.orders = {}            # order id -> dict
        self.queue = []             # trips waiting for a robot, oldest first
        self.active = {}            # pod -> trip that has it (this is the pod lock)
        self.trips = []             # finished trips
        self.shelf_queue = []       # (order id, sku, units) to take from the station shelf, oldest first
        self.shelf_pick = None      # the ShelfPick the picker is busy with
        self.shelf_picks = []       # finished ones
        self.shelf_ready = shelf_ready or (lambda: None)    # called when shelf_queue gets longer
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
        on_shelf = by_pod.pop(SHELF, [])
        for pod, plines in by_pod.items():
            trip = self._trip_for(pod)
            trip.lines += plines
            if trip.robot is not None:
                trip.late_lines += len(plines)
            if trip.pick_start is not None:
                act = self.graph.todo[trip.robot][0]
                act.units = trip.units
                self.on_event("pick_more", {"trip": trip.id, "robot": trip.robot, "pod": pod, "lines": list(plines)})
                self.more(act, sum(u for _, _, u in plines))
            elif trip.robot is None and self.turn_around and pod in self.active:
                self._turn_around(trip)
        if on_shelf:
            self.shelf_queue += on_shelf
            self.shelf_ready()
        self._advance()
        return oid

    def _trip_for(self, pod):
        """The trip new lines for `pod` should join, created if there isn't one."""
        trip = self.active.get(pod)
        if self.late_pooling and trip is not None and (trip.pick_start is None or
                                                       self.pick_pooling and trip.pick_end is None):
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
                act.sent = self.clock.now()
                self.send(rid, act)

    def _dispatch(self):
        for trip in self._ranked():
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

    def _ranked(self):
        """Waiting trips, most urgent first."""
        if self.rule == "fifo" or len(self.queue) < 2:
            return list(self.queue)
        now, free = self.clock.now(), self.idle & self.available
        if not free:
            return []
        home = F.lower_bound(frozenset(F.SPOTS), True)

        def score(trip):
            node = PODS[trip.pod]
            dist = F.lower_bound(node, False)
            ticks = (min(dist[self.here[r]] for r in free) + F.LIFT + 2 * home[node]
                     + F.pick_ticks(trip.units) + F.LOWER)
            worth = sum(1.0 if self.orders[o]["open"] == 1 else 0.5 for o in trip.orders)
            return worth * (1 + (now - trip.created) / self.aging) / ticks
        return sorted(self.queue, key=lambda t: (-score(t), t.id))

    def _turn_around(self, trip):
        """`trip` is for a pod that is on its way home: bring it straight back, if it still can."""
        old = self.active[trip.pod]
        rid = old.robot
        act, node, heading, up = self.graph.tail(rid)
        if act is None or not up or rid not in self.available:
            return False
        t0 = max(math.ceil(self.clock.now() / F.TICK - 1e-9), self.graph.frontier, act.te)
        rest = [a for a in self.graph.todo[rid] if a.seq > act.seq]
        saved = {n: b[rid] for n, b in self.res.bits.items() if rid in b}
        self.res.release(rid)
        home = PODS[trip.pod]
        steps = None
        if self.res.free(node, act.te, t0 + 1, rid):
            steps = F.plan(self.res, rid, node, t0, [
                F.Leg(frozenset(F.SPOTS), True, F.pick_ticks(trip.units), "pick"),
                F.Leg(home, True, F.LOWER, "lower")], heading=heading if self.real_turns else None)
        for n, bits in saved.items():       # what it was already told to do stays booked
            keep = bits & ((1 << max(0, act.te - self.res.start)) - 1)
            if steps is None:
                keep = bits
            if keep:
                self.res.bits[n][rid] = keep
        if steps is None:
            self.res.park_at(rid, home, rest[-1].te)
            return False
        self.res.book(rid, node, act.te, t0)
        F.book_plan(self.res, rid, steps)
        self.graph.cut(rid)
        self.graph.add_plan(rid, steps, trip, up=True)
        old.end = self.clock.now()
        self.trips.append(old)
        self.queue.remove(trip)
        self.active[trip.pod], trip.robot = trip, rid
        self.turned += 1
        self.on_event("trip", {"trip": trip.id, "robot": rid, "pod": trip.pod})
        return True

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
            F.Leg(frozenset(F.SPOTS), True, F.pick_ticks(trip.units), "pick"),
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
        self.on_event("action", {"robot": rid, "seq": seq, "op": act.op, "from": act.a, "to": act.b, "turn": act.turn,
                                 "sent": round(act.sent, 3)})
        if act.op == "pick":
            trip.pick_end = self.clock.now()
            self.on_event("picked", {"trip": trip.id, "robot": rid, "pod": trip.pod, "units": act.units,
                                     "seconds": trip.pick_end - trip.pick_start})
            self._picked(trip.orders)
        elif act.op == "lower":
            trip.end = self.clock.now()
            del self.active[trip.pod]
            self.idle.add(rid)
            self.trips.append(trip)
            self.on_event("trip_done", {"trip": trip.id, "robot": rid, "pod": trip.pod})
        self._advance()

    def _picked(self, orders):
        """One pod's (or the shelf's) share of these orders is complete."""
        for oid in sorted(orders):
            order = self.orders[oid]
            order["open"] -= 1
            if order["open"] == 0:
                order["picked"] = self.clock.now()
                self.on_event("order_done", {"order": oid})

    def next_pick(self):
        """The trip whose pod the picker gets next, or None. Lines can still join it."""
        picks = [a for todo in self.graph.todo.values() for a in todo
                 if a.op == "pick" and a.trip.pick_start is None]
        return min(picks, key=lambda a: a.ts).trip if picks else None

    # ------------------------------------------------------------ station shelf
    def start_shelf(self):
        """The picker turns to the shelf: the oldest few orders. Returns a ShelfPick."""
        if self.shelf_pick or not self.shelf_queue:
            raise ValueError("there is nothing to start on the shelf")
        orders = list(dict.fromkeys(oid for oid, _, _ in self.shelf_queue))[:C.SHELF_BATCH]
        lines = [x for x in self.shelf_queue if x[0] in orders]
        del self.shelf_queue[:len(lines)]
        self.shelf_pick = ShelfPick(len(self.shelf_picks), lines, self.clock.now())
        self.on_event("shelf_start", {"lines": lines})
        return self.shelf_pick

    def shelf_done(self):
        """The picker has taken (and replaced) everything in `shelf_pick`."""
        pick, self.shelf_pick = self.shelf_pick, None
        pick.end = self.clock.now()
        self.shelf_picks.append(pick)
        self.on_event("shelf_picked", {"pick": pick.id, "units": pick.units, "seconds": pick.end - pick.start})
        self._picked(pick.orders)

    def finished(self):
        """True when every order is picked and every pod is back home."""
        return not (self.queue or self.active or self.shelf_queue or self.shelf_pick)
