"""Action Dependency Graph: run planned routes safely on robots with imperfect timing.

fleet.plan() says where every robot is at every tick. Real robots run early, late
or get stuck, so replaying the plan by the clock would end in a crash. What has to
survive is not the timing but the ORDER in which robots use each intersection.
This module keeps that order and throws the timing away (Hoenig et al. 2019,
"Persistent and Robust Execution of MAPF Schedules in Warehouses").

  * Action: one move / lift / pick / lower. Planned waits are dropped; waiting
    happens by itself when an action isn't released yet.
  * Visit: one robot's stay at one node: plan-time enter and leave, plus the
    actions that cause them. A parked robot's visit has no end yet.
  * If two robots visit the same node (or two nodes too close together, see
    fleet.CLEARANCE), the action that ENTERS the later visit depends on the
    action that LEAVES the earlier one being complete.
  * With `apart`, the same goes for two loaded robots that turn at neighbouring
    crossings: the later one starts when the earlier one has turned and driven on.

Why it can't deadlock: every dependency points from an action to one that ends
strictly later in plan time, so there are no cycles and the earliest unfinished
action can always run. This relies on new plans starting at or after `frontier`,
the latest planned end among the actions already released: a robot that has its
orders can never be asked to give way to a plan made afterwards. add_plan()
checks this instead of trusting it.
"""
from collections import defaultdict

from warehouse import fleet as F
from .motion import compile_move, DOCK_HEADING

PLANNED, RELEASED, DONE = "planned", "released", "done"
INF = float("inf")


class Action:
    """One thing a robot does. `ts`/`te` are planned ticks; they only fix the order."""
    __slots__ = ("rid", "seq", "op", "a", "b", "ts", "te", "turn", "until", "heading", "up", "trip",
                 "units", "state", "sent", "deps", "blocks")

    def __init__(self, rid, seq, op, a, b, ts, te, trip):
        self.rid, self.seq, self.op, self.a, self.b = rid, seq, op, a, b
        self.ts, self.te, self.trip = ts, te, trip
        self.turn, self.until = 0, None     # moves only, see motion.py
        self.heading = None                 # which way the robot faces when it starts this
        self.up = False                     # carrying a pod while doing this
        self.units = None                   # picks only, known when the pick starts
        self.state = PLANNED
        self.sent = None                    # when it was released (seconds)
        self.deps = set()                   # other robots' actions that must finish first
        self.blocks = []                    # other robots' actions waiting for this one

    def __repr__(self):
        return f"<r{self.rid}#{self.seq} {self.op} {self.a}->{self.b} [{self.ts},{self.te}) {self.state}>"


class Visit:
    __slots__ = ("rid", "node", "enter", "leave", "enter_action", "leave_action")

    def __init__(self, rid, node, enter, enter_action):
        self.rid, self.node, self.enter, self.enter_action = rid, node, enter, enter_action
        self.leave, self.leave_action = INF, None


class Graph:
    def __init__(self, lookahead=3, apart=False):
        if lookahead < 1:
            raise ValueError("lookahead must be at least 1")
        self.lookahead = lookahead      # most actions a robot may hold at once
        self.apart = apart
        self.turning = defaultdict(list)    # fleet.beside() -> [(start, end, unfinished action)]
        self.frontier = 0               # latest planned end among released actions
        self.todo = {}                  # robot -> unfinished actions, in order
        self.heading = {}               # robot -> heading once `todo` is finished
        self.last = {}                  # robot -> its current open-ended visit
        self.visits = defaultdict(list)  # node -> visits that haven't ended yet
        self._seq = {}

    def add_robot(self, rid, node, heading=DOCK_HEADING):
        self.todo[rid], self.heading[rid], self._seq[rid] = [], heading, 0
        self.last[rid] = Visit(rid, node, 0, None)
        self.visits[node].append(self.last[rid])

    # ------------------------------------------------------------ plans in
    def add_plan(self, rid, steps, trip=None):
        """Turn a fleet.plan() result into actions and link them to other robots'."""
        if steps[0][3] < self.frontier:
            raise RuntimeError(f"plan for robot {rid} starts at tick {steps[0][3]}, before the "
                               f"released frontier {self.frontier}")
        visit, new, actions, up = self.last[rid], [], [], False
        if steps[0][1] != visit.node:
            raise RuntimeError(f"plan for robot {rid} starts at {steps[0][1]}, but it is at {visit.node}")
        for s in steps:
            kind, a, b, ts, te = s[:5]
            if kind == "wait":
                continue
            act = Action(rid, self._seq[rid], kind, a, b, ts, te, trip)
            act.heading, act.up = self.heading[rid], up
            if kind in ("lift", "lower"):
                up = kind == "lift"
            self._seq[rid] += 1
            actions.append(act)
            if kind == "move":
                act.turn, act.until, self.heading[rid] = compile_move(self.heading[rid], a, b)
                visit.leave, visit.leave_action = te, act
                visit = Visit(rid, b, ts + s[6], act)   # s[6]: ticks spent turning before it leaves a
                new.append(visit)
                if self.apart and up and s[6]:
                    self._link_turn(act, ts + s[6])
        self.last[rid] = visit
        for v in new:
            self._link(v)
            self.visits[v.node].append(v)
        self.todo[rid] += actions
        return actions

    def _link(self, v):
        for node in (v.node,) + tuple(F.CLEARANCE.get(v.node, ())):
            for w in self.visits[node]:
                if w.rid == v.rid:
                    continue
                if w.leave <= v.enter:
                    self._order(w.leave_action, v.enter_action)
                elif v.leave <= w.enter:
                    self._order(v.leave_action, w.enter_action)
                else:
                    raise RuntimeError(f"plans overlap: robot {v.rid} at {v.node} and robot {w.rid} at {w.node}")

    def _link_turn(self, act, end):
        for space in F.beside(act.a):
            for start, stop, other in self.turning[space]:
                if other.rid == act.rid:
                    continue
                if stop <= act.ts:
                    self._order(other, act)
                elif end <= start:
                    self._order(act, other)
                else:
                    raise RuntimeError(f"robots {act.rid} and {other.rid} would turn next to each other")
            self.turning[space].append((act.ts, end, act))

    @staticmethod
    def _order(first, then):
        if then.state != PLANNED or then.te <= first.te:
            raise RuntimeError(f"dependency points backwards: {first} -> {then}")
        if then not in first.blocks:
            first.blocks.append(then)
            then.deps.add(first)

    # ------------------------------------------------------------ execution
    def releasable(self, rid):
        """The next action robot `rid` may be given now, or None."""
        for i, act in enumerate(self.todo[rid][:self.lookahead]):
            if act.state == RELEASED:
                if act.op == "pick":
                    return None         # nothing goes out until a person has finished picking
                continue
            if act.deps or (act.op == "pick" and i > 0):
                return None             # a pick only starts once the robot is standing there
            return act
        return None

    def release(self, act):
        act.state = RELEASED
        self.frontier = max(self.frontier, act.te)

    def complete(self, rid, seq):
        """Robot `rid` reports action `seq` finished. Returns the action."""
        act = self.todo[rid][0] if self.todo[rid] else None
        if act is None or act.seq != seq or act.state != RELEASED:
            raise ValueError(f"robot {rid} reported #{seq} done, expected {act}")
        self.todo[rid].pop(0)
        act.state = DONE
        for other in act.blocks:
            other.deps.discard(act)
        if act.op == "move":            # it has left node a for good
            self.visits[act.a] = [v for v in self.visits[act.a] if v.leave_action is not act]
            if self.apart and act.up:
                for space in F.beside(act.a):
                    self.turning[space] = [x for x in self.turning[space] if x[2] is not act]
        return act

    def oldest_unfinished(self):
        """Planned start of the earliest action that hasn't finished (INF if none)."""
        return min((todo[0].ts for todo in self.todo.values() if todo), default=INF)
