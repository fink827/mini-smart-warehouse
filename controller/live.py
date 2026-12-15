"""Run the warehouse in real time, with robots connected over TCP.

    python3 -m controller.live --virtual                       # watch 2 virtual robots, 20 orders
    python3 -m controller.live --virtual --robots 4 --speed 5  # 4 robots, 5x faster
    python3 -m controller.live                                 # wait for real robots on port 7070

Robots must be on their docks, facing into the board, when this starts. Until the
dashboard exists, the picker at the packing station is simulated. Ctrl+C stops.
"""
import argparse
import asyncio

from warehouse.orders import get_slotting
from warehouse.twin import docks
from . import protocol as P
from .clock import LiveClock
from .server import FleetServer
from .simulate import print_report, results
from .source import PoissonSource
from .tcp import TcpNetwork
from .virtual import Noise, VirtualPicker, VirtualRobot


def describe(kind, info):
    """One line for the terminal, or None if the event isn't worth showing."""
    rid = info.get("robot")
    if kind == "order":
        return f"order {info['order']}: " + ", ".join(f"{u}x {s}" for s, u in info["lines"])
    if kind == "trip":
        return f"robot {rid} goes to fetch pod {info['pod']}"
    if kind == "pick_start":
        return f"robot {rid} is at packing with pod {info['pod']}: " + ", ".join(
            f"{u}x {s} (order {o})" for o, s, u in info["lines"])
    if kind == "order_done":
        return f"order {info['order']} complete"
    if kind in ("online", "offline", "resumed"):
        return f"robot {rid} {kind}"
    if kind == "fault":
        return f"ROBOT {rid} NEEDS HELP: {info['why']}; {info['fix']}"
    if kind == "protocol_error":
        return f"bad message from robot {rid}: {info['why']}"
    return None


async def run(n_robots=2, n_orders=20, rate_per_hr=200, seed=1, speed=1.0, station="aisle",
              virtual=True, noise=None, host="127.0.0.1", port=P.PORT, say=print):
    """Run until `n_orders` are finished. With virtual robots, returns what simulate.run() does."""
    noise = noise or Noise()
    clock = LiveClock(speed)
    loop = asyncio.get_running_loop()
    crashed = loop.create_future()

    def on_crash(_, context):
        # A bug must stop the run (robots stop when the connection closes), not just be logged.
        if not crashed.done():
            crashed.set_exception(context.get("exception") or RuntimeError(context["message"]))
    loop.set_exception_handler(on_crash)

    def on_event(kind, info):
        text = describe(kind, info)
        if text:
            say(f"{clock.now():7.1f}s  {text}")
    picker = VirtualPicker(clock, noise, seed)
    server = picker.server = FleetServer(get_slotting("abc", seed), n_robots, clock, picker, on_event,
                                         station=station)
    net = TcpNetwork(server)
    await net.listen(host, port)
    say(f"listening for robots on port {net.port}")
    robots = []
    try:
        if virtual:
            robots = [VirtualRobot(r, node, clock, net.connect, noise, seed)
                      for r, node in enumerate(docks(n_robots))]
            for robot in robots:
                net.connect(robot)
        source = PoissonSource(clock, server.ctl.add_order, rate_per_hr, seed, limit=n_orders)
        while source.sent < n_orders or not server.ctl.finished():
            await asyncio.wait([crashed], timeout=0.05)
            if crashed.done():
                crashed.result()
        return results(server, robots, picker) if virtual else None
    finally:
        await net.close()


def main():
    ap = argparse.ArgumentParser(description="Run the warehouse in real time.")
    ap.add_argument("--virtual", action="store_true", help="use virtual robots")
    ap.add_argument("--robots", type=int, default=2)
    ap.add_argument("--orders", type=int, default=20)
    ap.add_argument("--rate", type=float, default=200, help="orders per hour")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--station", choices=("aisle", "bay"), default="aisle")
    ap.add_argument("--speed", type=float, default=1, help="times faster than life, 1 to 10 (virtual robots only)")
    ap.add_argument("--port", type=int, default=P.PORT)
    a = ap.parse_args()
    if not 1 <= a.speed <= 10:
        ap.error("--speed must be between 1 and 10")
    if a.speed != 1 and not a.virtual:
        ap.error("real robots can't run faster than life: --speed needs --virtual")
    try:
        # Real robots need to reach this Mac over Wi-Fi; virtual ones are on the Mac itself.
        r = asyncio.run(run(a.robots, a.orders, a.rate, a.seed, a.speed, a.station, a.virtual,
                            host="127.0.0.1" if a.virtual else "0.0.0.0", port=a.port))
    except KeyboardInterrupt:
        print("\nstopped")
        return 0
    except OSError as e:
        print(f"can't listen on port {a.port}. Is another copy still running? ({e})")
        return 1
    if r is None:
        return 0
    print(f"\n{a.robots} robots, {r['orders']} orders over TCP")
    print_report(r)
    return 1 if r["collisions"] or r["shared_pods"] or r["problems"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
