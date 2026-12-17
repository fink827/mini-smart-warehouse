"""Connects the controller to the robots: who is online, what they still have to do,
and what happens when a connection or a robot fails.

It doesn't know about sockets. A `link` is anything with send(line) and close(); whoever
owns the link calls received(link, line) and closed(link). tcp.py does that for real
connections, virtual.py for simulated ones.

When something goes wrong
  * Connection lost: the robot stops by itself and reconnects. Its hello says what it has
    finished, the Mac repeats the rest, and it carries on where it stopped. Meanwhile it
    gets no new work, and other robots wait for it wherever their routes cross.
  * Robot restarted in the middle of a trip, or reports an error: nobody knows exactly
    where it is. It is marked as faulty until a person puts it back on the spot named in
    `faults` and calls resume().
"""
import random

from warehouse.layout import PICK
from . import protocol as P
from .adg import RELEASED
from .core import Controller

COMPASS = {0: "east (towards packing)", 90: "north (top of the board)", 180: "west", 270: "south (bottom of the board)"}


class Connection:
    def __init__(self, link, now, number):
        self.link, self.rid, self.heard, self.number = link, None, now, number


class FleetServer:
    def __init__(self, slotting, n_robots, clock, picker, on_event=None, **controller_options):
        self.clock, self.picker = clock, picker     # picker.start(action) is called when a pod is ready,
        self.on_event = on_event or (lambda kind, info: None)
        # and picker.work() when there is something to take from the station shelf
        self.ctl = Controller(slotting, n_robots, clock, self._send, on_event=self.on_event,
                              shelf_ready=lambda: self.picker.work(),
                              more=lambda act, units: self.picker.more(act, units), **controller_options)
        self.session = random.getrandbits(31)       # tells robots that the Mac was restarted
        self.conns = {}                             # link -> Connection
        self._accepted = 0                          # connections so far
        self._newest = {}                           # robot -> number of its latest connection
        self.online = {}                            # robot -> its current Connection
        self.faults = {}                            # robot -> what's wrong and what to do about it
        self.battery = {}                           # robot -> volts
        self.stopped = False
        for rid in range(n_robots):
            self.ctl.set_available(rid, False)
        self._heartbeat()

    # ------------------------------------------------------------ connections
    def connected(self, link):
        self._accepted += 1
        self.conns[link] = Connection(link, self.clock.now(), self._accepted)

    def closed(self, link):
        conn = self.conns.pop(link, None)
        if conn is not None and conn.rid is not None and self.online.get(conn.rid) is conn:
            del self.online[conn.rid]
            self.ctl.set_available(conn.rid, False)
            self.on_event("offline", {"robot": conn.rid})

    def _drop(self, link):
        self.closed(link)
        link.close()

    def _heartbeat(self):
        for conn in list(self.conns.values()):
            if self.clock.now() - conn.heard > P.OFFLINE_S:
                self._drop(conn.link)
            elif conn.rid is not None:
                conn.link.send(P.encode("ping"))
        self.clock.call_later(P.PING_S, self._heartbeat)

    def received(self, link, line):
        conn = self.conns.get(link)
        if conn is None:
            return                      # arrived after the link was given up
        conn.heard = self.clock.now()
        try:
            msg = P.decode(line, P.FROM_ROBOT)
            if (msg["t"] == "hello") != (conn.rid is None):
                raise P.ProtocolError("hello must be the first message, and only the first")
            getattr(self, "_on_" + msg["t"])(conn, msg)
        except P.ProtocolError as e:
            # Start over: after reconnecting, both sides compare notes again.
            self.on_event("protocol_error", {"robot": conn.rid, "why": str(e)})
            self._drop(link)

    # ------------------------------------------------------------ messages from robots
    def _on_hello(self, conn, msg):
        rid = msg["robot"]
        if not 0 <= rid < self.ctl.n_robots:
            raise P.ProtocolError(f"there is no robot {rid}")
        if conn.number < self._newest.get(rid, 0):
            self._drop(conn.link)       # delayed greeting from a connection the robot has given up
            return
        self._newest[rid] = conn.number
        old = self.online.get(rid)
        if old is not None:             # the robot noticed the broken connection before we did
            self._drop(old.link)
        if msg["session"] == self.session:
            for act in self._outstanding(rid):
                if act.seq <= msg["done"]:      # finished, but the message got lost
                    self.ctl.done(rid, act.seq)
        elif rid not in self.ctl.idle:
            self._fault(rid, "restarted in the middle of a trip")
        if msg["err"] is not None:
            self._fault(rid, msg["err"])
        conn.rid = rid
        self.online[rid] = conn
        conn.link.send(P.encode("welcome", session=self.session))
        self.on_event("online", {"robot": rid})
        if rid not in self.faults:
            self._start(rid)

    def _on_done(self, conn, msg):
        acts = self._outstanding(conn.rid)
        if not acts or acts[0].seq != msg["seq"]:
            raise P.ProtocolError(f"robot {conn.rid} finished #{msg['seq']}, expected {acts[:1]}")
        self.ctl.done(conn.rid, msg["seq"])

    def _on_err(self, conn, msg):
        self._fault(conn.rid, msg["why"])

    def _on_state(self, conn, msg):
        self.battery[conn.rid] = msg["battery"]

    # ------------------------------------------------------------ actions to robots
    def _send(self, rid, act):
        """Called by the controller. Only robots that are available get here."""
        if act.op == "pick":
            self.picker.start(act)
        else:
            self.online[rid].link.send(P.encode_action(act))

    def _outstanding(self, rid):
        """What the robot was told to do and hasn't confirmed, oldest first."""
        return [a for a in self.ctl.graph.todo[rid] if a.state == RELEASED and a.op != "pick"]

    def _start(self, rid):
        link = self.online[rid].link
        for act in self._outstanding(rid):
            link.send(P.encode_action(act))
        if not self.stopped:
            link.send(P.encode("go"))
        self.ctl.set_available(rid, True)

    def picked(self, rid):
        """The picker has taken everything from the pod robot `rid` is holding."""
        todo = self.ctl.graph.todo[rid]
        if not todo or todo[0].op != "pick" or todo[0].state != RELEASED:
            raise ValueError(f"robot {rid} isn't waiting at the packing station")
        self.ctl.done(rid, todo[0].seq)

    # ------------------------------------------------------------ for the operator
    def stop(self):
        """Stop every robot where it is."""
        self.stopped = True
        for conn in self.online.values():
            conn.link.send(P.encode("stop"))

    def go(self):
        """Carry on after stop()."""
        self.stopped = False
        for rid, conn in self.online.items():
            if rid not in self.faults:
                conn.link.send(P.encode("go"))

    def _fault(self, rid, why):
        act = self.ctl.graph.todo[rid][0] if self.ctl.graph.todo[rid] else None
        node, heading = (act.a, act.heading) if act else (self.ctl.here[rid], self.ctl.graph.heading[rid])
        pod = act.trip.pod if act and all(a.op != "lift" for a in self.ctl.graph.todo[rid]) else None
        where = "the pick point" if node == PICK else f"column {node[0]}, row {node[1]}"
        self.faults[rid] = {"why": why, "node": node, "heading": heading, "seq": act.seq if act else None,
                            "fix": f"put it on {where}, facing {COMPASS[heading]}"
                                   + (f", with pod {pod} on it" if pod else "") + ", then resume"}
        self.ctl.set_available(rid, False)
        self.on_event("fault", {"robot": rid, **self.faults[rid]})

    def resume(self, rid):
        """The operator has put a faulty robot back where `faults` says."""
        if rid not in self.faults:
            raise ValueError(f"robot {rid} has no fault")
        if rid not in self.online:
            raise ValueError(f"robot {rid} isn't connected")
        del self.faults[rid]
        self.on_event("resumed", {"robot": rid})
        self.online[rid].link.send(P.encode("clear"))
        self._start(rid)
