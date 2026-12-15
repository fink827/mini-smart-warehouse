"""Messages between the Mac and the robots: one JSON object per line, over TCP.

The Mac listens on port 7070 and the robots connect to it.

Robot -> Mac
  hello  robot, session, done, err
                                first message on every connection. `session` is the one the
                                robot last worked in (null after power-up), `done` the last
                                action it finished in it (-1 if none), and `err` why it's
                                waiting for help (null if it isn't)
  done   seq                    finished an action
  err    seq, why               could not finish it and needs a person, see the rules below
  state  battery, queue         answer to ping: volts, and number of actions it still holds

Mac -> robot
  welcome  session              answer to hello. A robot that last worked in another session
                                forgets its queue and its `done`
  act      seq, op, turn, dist, up, until, to
                                add to the queue. op is move, lift or lower. A move first turns
                                by `turn` degrees (0, 90 = left, -90 = right, 180), then follows
                                the line until the next "intersection" or "marker", which is
                                `dist` cells away (1 or 0.5): a robot ignores anything that looks
                                like a crossing elsewhere. `up` is 1 if the lift has to be up for
                                this move, in case the robot restarted with a pod on it. `to` names the node, for displays; a
                                real robot doesn't need it
  go                            run the queue
  stop                          stop right away, even between two nodes, but keep the queue
  clear                         a person has put the robot back: forget the error
  ping                          sent every PING_S

Rules a robot must follow
  * it only moves after `go`, and stops by itself when nothing has arrived for FAILSAFE_S
    or the connection closes; after reconnecting it waits for `go` again
  * after an `err` it stops, empties its queue and ignores `act` and `go` until `clear`. It
    repeats the error in every hello, so a lost connection can't hide it
  * it ignores an `act` it has already finished or is still holding: after a reconnect
    the Mac repeats everything that isn't confirmed
There is no "pick" message: at the pick point the robot just has nothing to do until the
picker is finished and the Mac sends the next move.
"""
import json

from warehouse import fleet as F

PORT = 7070
PING_S = 0.5
FAILSAFE_S = 2.0        # robot: silence from the Mac before it stops
OFFLINE_S = 3.0         # Mac: silence from a robot before it counts as gone
MAX_LINE = 1024         # bytes

INT, NUM, STR = (int,), (int, float), (str,)
FROM_ROBOT = {
    "hello": {"robot": INT, "session": (int, type(None)), "done": INT, "err": (str, type(None))},
    "done": {"seq": INT},
    "err": {"seq": INT, "why": STR},
    "state": {"battery": NUM, "queue": INT},
}
FROM_MAC = {
    "welcome": {"session": INT},
    "act": {"seq": INT, "op": STR},
    "go": {}, "stop": {}, "clear": {}, "ping": {},
}


class ProtocolError(ValueError):
    pass


def encode(kind, **fields):
    return json.dumps({"t": kind, **fields}, separators=(",", ":"))


def decode(line, kinds):
    """Parse and check one line. `kinds` is FROM_ROBOT or FROM_MAC."""
    if len(line) > MAX_LINE:
        raise ProtocolError("line too long")
    try:
        msg = json.loads(line)
    except (ValueError, RecursionError):
        raise ProtocolError(f"not JSON: {line[:60]!r}") from None
    if not isinstance(msg, dict) or not isinstance(msg.get("t"), str) or msg["t"] not in kinds:
        raise ProtocolError(f"unknown message: {line[:60]!r}")
    for field, types in kinds[msg["t"]].items():
        value = msg.get(field, ...)
        if not isinstance(value, types) or isinstance(value, bool):
            raise ProtocolError(f"bad or missing {field!r}: {line[:60]!r}")
    return msg


def encode_action(act):
    if act.op == "move":
        return encode("act", seq=act.seq, op="move", turn=act.turn, dist=F.edge_ticks(act.a, act.b) / F.CELL,
                      up=int(act.up), until=act.until, to=act.b)
    return encode("act", seq=act.seq, op=act.op)
