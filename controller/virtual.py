"""Virtual robots: they speak the real protocol and drive a virtual floor.

A virtual robot knows only what a real one would: turn, follow the line, lift. It works
out where it ends up from its own turns, and that log (not the controller's opinion) is
what warehouse/validate.py gets to judge. They can be slow, get stuck, and lose Wi-Fi.
"""
import math
import random
from collections import namedtuple

from warehouse import config as C, fleet as F
from warehouse.layout import PICK, PODS
from . import protocol as P
from .motion import DOCK_HEADING, heading_between

RECONNECT_S = 1.0

# One finished action: where it started and ended, and when. `robot` is who did it.
# `seq` is its number (None for the picker's work).
Did = namedtuple("Did", "robot op a b start end seq")


class Noise:
    """How far the virtual robots and the picker stray from config.py's timings."""

    def __init__(self, spread=0.25, stall_chance=0.01, stall_s=(5, 30), delay_s=(0.005, 0.15), drops_per_hr=6):
        self.spread = spread                # std. dev. of the log of each duration
        self.stall_chance = stall_chance    # chance per action of getting stuck for a while
        self.stall_s = stall_s
        self.delay_s = delay_s              # network delay of each message
        self.drops_per_hr = drops_per_hr    # how often each robot loses its Wi-Fi

    def stretch(self, rng, seconds):
        if self.spread:
            seconds *= rng.lognormvariate(0, self.spread)
        if rng.random() < self.stall_chance:
            seconds += rng.uniform(*self.stall_s)
        return seconds


NO_NOISE = Noise(0, 0, (0, 0), (0, 0), 0)


class VirtualRobot:
    """Call connected(link) / received(link, line) / closed(link), as for FleetServer.
    `connect(robot)` is called whenever it wants a new connection."""

    def __init__(self, rid, node, clock, connect, noise=NO_NOISE, seed=1):
        self.rid, self.clock, self.connect, self.noise = rid, clock, connect, noise
        self.rng = random.Random(f"robot/{seed}/{rid}")
        self.node, self.heading = node, DOCK_HEADING
        self.carrying = None        # name of the pod on top of it
        self.log = []
        self.battery = 7.8
        self.link = None
        self._run = 0               # bumping this cancels the scheduled finish
        self._power_up()

    def _power_up(self):
        self.session, self.done = None, -1
        self.queue = []             # queue[0] is the action being done
        self.going = False          # allowed to move
        self.left = None            # seconds still needed for queue[0], None if not started
        self.whole = None           # what `left` was to begin with
        self.started = None         # when queue[0] was started
        self._run += 1
        self._since = None          # running since
        self.jam = None             # set to a reason to make the next action fail
        self.err = None             # why it is waiting for help

    @property
    def moving(self):
        return self._since is not None

    # ------------------------------------------------------------ connection
    def connected(self, link):
        self.link, self.heard = link, self.clock.now()
        link.send(P.encode("hello", robot=self.rid, session=self.session, done=self.done, err=self.err))
        self.clock.call_later(P.FAILSAFE_S, self._failsafe, link)

    def closed(self, link):
        if link is self.link:
            self.link = None
            self._pause()
            self.clock.call_later(RECONNECT_S, self.connect, self)

    def _failsafe(self, link):
        if link is not self.link:
            return
        silent = self.clock.now() - self.heard
        if silent >= P.FAILSAFE_S - 1e-6:
            link.close()
            self.closed(link)
        else:
            self.clock.call_later(P.FAILSAFE_S - silent, self._failsafe, link)

    def received(self, link, line):
        if link is not self.link:
            return
        self.heard = self.clock.now()
        msg = P.decode(line, P.FROM_MAC)
        kind = msg["t"]
        if kind == "welcome":
            if msg["session"] != self.session:
                self._pause()
                self.session, self.done, self.queue, self.left = msg["session"], -1, [], None
        elif kind == "clear":
            self.err = None
        elif self.err is not None and kind in ("act", "go"):
            pass                    # not until a person has helped
        elif kind == "act":
            if msg["seq"] > self.done and all(a["seq"] != msg["seq"] for a in self.queue):
                self.queue.append(msg)
                self._work()
        elif kind == "go":
            self.going = True
            self._work()
        elif kind == "stop":
            self._pause()
        elif kind == "ping":
            link.send(P.encode("state", battery=round(self.battery, 2), queue=len(self.queue)))

    def restart(self):
        """Power off and on: it forgets everything, but stays where it is."""
        link, self.link = self.link, None
        self._power_up()
        if link is not None:
            link.close()
        self.clock.call_later(RECONNECT_S, self.connect, self)

    def put_back(self, fault):
        """A person puts the robot where the server's fault message says. Anything it had
        finished without the Mac hearing about it is undone, and will be done again."""
        self.node, self.heading = fault["node"], fault["heading"]
        self.log = [d for d in self.log if d.seq < fault["seq"]]

    # ------------------------------------------------------------ driving
    def _pause(self):
        self.going = False
        if self.moving:
            self.left -= self.clock.now() - self._since
            self._since = None
            self._run += 1

    def _work(self):
        if not self.going or self.moving or not self.queue:
            return
        if self.left is None:
            self.started = self.clock.now()
            self.left = self.whole = self._seconds(self.queue[0])
        self._since = self.clock.now()
        self._run += 1
        self.clock.call_later(self.left, self._finish, self._run)

    def _seconds(self, act):
        if act["op"] == "move":
            s = (F.turn_seconds(act["turn"])
                 + F.edge_ticks(self.node, self._ahead(act)) * F.TICK)
        else:
            s = {"lift": C.LIFT_SECONDS, "lower": C.LOWER_SECONDS}[act["op"]]
        return self.noise.stretch(self.rng, s)

    def pose(self):
        """(x, y, heading) right now, also between two nodes. For the virtual camera."""
        (x, y), heading = F.node_xy(self.node), self.heading
        if self.left is None or not self.queue or self.queue[0]["op"] != "move":
            return x, y, heading
        act, ahead = self.queue[0], self._ahead(self.queue[0])
        left = self.left - (self.clock.now() - self._since if self.moving else 0)
        turn, drive = F.turn_seconds(act["turn"]), F.edge_ticks(self.node, ahead) * F.TICK
        done = (1 - left / self.whole) * (turn + drive) if self.whole else 1.0
        turned = min(1.0, done / turn) if turn else 1.0
        driven = min(1.0, max(0.0, done - turn) / drive)
        bx, by = F.node_xy(ahead)
        return x + (bx - x) * driven, y + (by - y) * driven, (heading + act["turn"] * turned) % 360

    def _ahead(self, act):
        """The node the robot reaches by turning and following the line."""
        heading = (self.heading + act["turn"]) % 360
        found = [m for m, _ in F.fleet_neighbors(self.node) if heading_between(self.node, m) == heading
                 and (m == PICK) == (act["until"] == "marker")]
        if len(found) > 1 and self.node == PICK:
            # Bay layout only: the line forks when leaving the pick point. Real robots will
            # need tape that settles this; virtual ones may peek at `to`.
            found = [m for m in found if list(m) == act["to"]]
        if len(found) != 1:
            raise RuntimeError(f"robot {self.rid} at {self.node} heading {heading} has no line to follow for {act}")
        return found[0]

    def _finish(self, run):
        if run != self._run:
            return
        self._since = self.left = None
        if self.jam:
            self.err, self.jam = self.jam, None
            seq = self.queue[0]["seq"]
            self.queue, self.going = [], False
            self.link.send(P.encode("err", seq=seq, why=self.err))
            return
        act = self.queue.pop(0)
        a = self.node
        if act["op"] == "move":
            self.node = self._ahead(act)
            self.heading = (self.heading + act["turn"]) % 360
        else:
            self.carrying = next(p for p, n in PODS.items() if n == a) if act["op"] == "lift" else None
        self.log.append(Did(self.rid, act["op"], a, self.node, self.started, self.clock.now(), act["seq"]))
        self.done = act["seq"]
        self.link.send(P.encode("done", seq=act["seq"]))
        self._work()


class Job:
    """What the picker is doing: a pod (`act`) or a ShelfPick (`shelf`). `prepared` is how many
    seconds of the work were done before the pod arrived."""

    def __init__(self, start, act=None, shelf=None, prepared=0.0):
        self.start, self.act, self.shelf, self.prepared = start, act, shelf, prepared
        self.extra = 0.0            # seconds for items that joined since it began
        self.run = 0                # how often it was timed from the start; only the last one counts


class VirtualPicker:
    """A person at the packing station who works at config.py's pace, more or less.

    One thing at a time: a waiting pod, or the station shelf if no pod is waiting or if an order
    for the shelf is older than the pod's oldest. Whatever was started gets finished. With `early_setup` a picker with nothing to do gets ready for the
    next pod (see Desk: "up next"), which saves up to SETUP_SECONDS once it arrives."""

    def __init__(self, clock, noise=NO_NOISE, seed=1, early_setup=True):
        self.clock, self.noise, self.early_setup = clock, noise, early_setup
        self.rng = random.Random(f"picker/{seed}")
        self.server = None
        self.at = None              # (x, y) of the pick spot used last
        self.docked = []            # pick actions of pods that are waiting
        self.job = None
        self.free_since = clock.now()
        self.last = {}              # about the pick just finished, for the log
        self.log = []

    def seconds(self, job):
        if job.act:
            s = C.PICK_SECONDS_BASE - job.prepared + C.PICK_SECONDS_PER_UNIT * job.act.units
        else:
            s = C.PICK_SECONDS_BASE + (C.PICK_SECONDS_PER_UNIT + C.REFILL_SECONDS_PER_UNIT) * job.shelf.units
        return self.noise.stretch(self.rng, s)

    def start(self, act):
        """A pod is ready."""
        self.docked.append(act)
        self.work()

    def more(self, act, units):
        """`units` more items are wanted from a pod that is already at the station."""
        if self.job and self.job.act is act:
            self.job.extra += self.noise.stretch(self.rng, C.PICK_SECONDS_PER_UNIT * units)

    def work(self):
        """Begin the next job, if there is one and the picker is free."""
        if self.job:
            return
        now = self.clock.now()
        if self.docked and not self._shelf_first(self.docked[0]):
            ready = min(C.SETUP_SECONDS, C.PICK_SECONDS_BASE, now - self.free_since) if self.early_setup else 0.0
            act = self.docked.pop(0)
            self.job = Job(now, act=act, prepared=ready - self._reach(act, now))
        elif self.server.ctl.shelf_queue:
            self.job = Job(now, shelf=self.server.ctl.start_shelf())
        else:
            return
        self._begin(self.job)

    def _shelf_first(self, act):
        """Has an order waited for the shelf longer than any has for this pod? Otherwise the
        shelf never gets its turn when the next pod is always there already."""
        queue, orders = self.server.ctl.shelf_queue, self.server.ctl.orders
        return bool(queue) and (orders[queue[0][0]]["arrive"]
                                < min(orders[oid]["arrive"] for oid, _, _ in act.trip.lines))

    def _reach(self, act, now):
        """Seconds to get to this pod from the one before, if they stand at different spots."""
        spot = F.node_xy(act.a)
        cells, self.at = math.dist(self.at or spot, spot), spot
        free = now - self.free_since if self.early_setup else 0.0
        return max(0.0, C.REACH_SECONDS_PER_CELL * cells - free)

    def _begin(self, job):
        job.run += 1
        self.clock.call_later(self.seconds(job), self._press, job, job.run)

    def _press(self, job, run):
        if run != job.run:
            return
        if job.extra:
            extra, job.extra = job.extra, 0.0
            self.clock.call_later(extra, self._press, job, run)
        else:
            self._finish(job)

    def _finish(self, job):
        now = self.clock.now()
        self.job, self.free_since = None, now
        if job.act:
            self.last = {"seconds": now - job.start, "prepared": job.prepared}
            self.log.append(Did(job.act.rid, "pick", job.act.a, job.act.a, job.start, now, None))
            self.server.picked(job.act.rid)
        else:
            self.log.append(Did(None, "shelf", None, None, job.start, now, None))
            self.server.ctl.shelf_done()
        self.work()


class MemoryNetwork:
    """Connections between virtual robots and a FleetServer without real sockets, so that
    they run in simulated time. Messages arrive late but in order, as with TCP."""

    def __init__(self, clock, server, noise=NO_NOISE, seed=1):
        self.clock, self.server, self.noise = clock, server, noise
        self.rng = random.Random(f"network/{seed}")
        self.drops = 0

    def connect(self, robot):
        at_robot, at_server = MemoryLink(self, robot), MemoryLink(self, self.server)
        at_robot.other, at_server.other = at_server, at_robot
        self.server.connected(at_server)
        robot.connected(at_robot)
        if self.noise.drops_per_hr:
            self.clock.call_later(self.rng.expovariate(self.noise.drops_per_hr / 3600), self._drop, at_robot)

    def _drop(self, link):
        if link.open:
            self.drops += 1
            link.cut()


class MemoryLink:
    """One end of a connection. `owner` gets what the other end sends."""

    def __init__(self, network, owner):
        self.network, self.owner, self.other = network, owner, None
        self.open, self._last = True, 0.0

    def cut(self):
        """Wi-Fi gone: nothing arrives any more and neither side is told."""
        self.open = self.other.open = False

    def _later(self, fn, *args):
        clock, net = self.network.clock, self.network
        self._last = max(self._last, clock.now() + net.rng.uniform(*net.noise.delay_s))
        clock.call_later(self._last - clock.now(), fn, *args)

    def send(self, line):
        if self.open:
            self._later(self.other._arrive, line)

    def _arrive(self, line):
        if self.open:
            self.owner.received(self, line)

    def close(self):
        if self.open:
            self.open = False
            self._later(self.other._hang_up)

    def _hang_up(self):
        if self.open:
            self.open = False
            self.owner.closed(self)
