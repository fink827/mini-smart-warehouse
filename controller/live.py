"""Run the warehouse in real time, with robots connected over TCP.

    python3 -m controller.live --virtual --dashboard           # 2 virtual robots, you do the picking
    python3 -m controller.live                                 # the same with real robots, on port 7070
    python3 -m controller.live --virtual --dashboard --shelf 3 # the 3 best sellers on a shelf at the station
    python3 -m controller.live --camera 0                      # real robots, with the overhead camera
    python3 -m controller.live --virtual --dashboard --camera virtual --push 20    # rehearse that
    python3 -m controller.live --virtual --robots 4 --speed 5  # no dashboard: 20 orders, then a report

Robots must be on their docks, facing into the board, when this starts. With the
dashboard (always on for real robots) nothing moves until you press Start, and it runs
until Ctrl+C.
"""
import argparse
import asyncio
import os
import sys
import time
import webbrowser

from warehouse.fleet import LAYOUTS
from warehouse.orders import MAX_ON_SHELF, slot_with_shelf
from warehouse.twin import docks
from . import protocol as P
from .clock import LiveClock
from .runlog import RunLog
from .dashboard import PORT as WEB_PORT, Dashboard
from .desk import MAX_RATE, Desk, StationPicker, facing, place
from .server import FleetServer
from .simulate import print_report, results
from .source import PoissonSource
from .tcp import TcpNetwork
from .virtual import Noise, VirtualPicker, VirtualRobot

COMPARE = f"To compare this run with the twin: {os.path.relpath(sys.executable)} -m controller.compare"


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
    if kind == "pick_more":
        return f"also from pod {info['pod']}: " + ", ".join(f"{u}x {s} (order {o})" for o, s, u in info["lines"])
    if kind == "shelf_start":
        return "picking from the shelf: " + ", ".join(f"{u}x {s} (order {o})" for o, s, u in info["lines"])
    if kind == "order_done":
        return f"order {info['order']} complete"
    if kind in ("online", "offline", "resumed"):
        return f"robot {rid} {kind}"
    if kind == "fault":
        return f"ROBOT {rid} NEEDS HELP: {info['why']}; {info['fix']}"
    if kind == "astray":
        way = "" if info["heading"] is None else f", facing {facing(info['heading'])}"
        return f"CHECK ROBOT {rid}: the camera sees it at {place(info['x'], info['y'])}{way}"
    if kind == "on_track":
        return f"robot {rid} is where it should be again"
    if kind == "protocol_error":
        return f"bad message from robot {rid}: {info['why']}"
    return None


async def run(n_robots=2, n_orders=20, rate_per_hr=200, seed=1, speed=1.0, station="column",
              virtual=True, noise=None, host="127.0.0.1", port=P.PORT, say=print, web_port=None, on_ready=None,
              log_dir=None, shelf=0, camera=None, push=None):
    """Run until `n_orders` are finished (None: forever). With virtual robots, returns what
    simulate.run() does. `web_port` turns on the dashboard; on_ready(dashboard) gets it.
    `log_dir` is where to write the run's log (None: don't). `shelf` best sellers are kept at the station.
    `camera` (with the dashboard only) is an open camera.feed.RealCamera, or "virtual". A virtual robot 0
    looks as if it was pushed aside `push` seconds after the first Start, for 10 seconds."""
    noise = noise or Noise()
    clock = LiveClock(speed)
    loop = asyncio.get_running_loop()
    crashed = loop.create_future()

    def on_crash(_, context):
        # A bug must stop the run (robots stop when the connection closes), not just be logged.
        if not crashed.done():
            crashed.set_exception(context.get("exception") or RuntimeError(context["message"]))
    loop.set_exception_handler(on_crash)

    desk = dash = log = feed = None

    def on_event(kind, info):
        if log:
            if kind == "picked":
                # The picker knows best how long it took: the pod may have had to wait for them.
                # A pick that the computer "pressed" says nothing about how fast people are.
                info = {**info, **picker.last, "auto": getattr(picker, "auto", True)}
            log.write(clock.now(), kind, info)
        text = describe(kind, info)
        if text:
            say(f"{clock.now():7.1f}s  {text}")
            if desk:
                desk.note(text, kind)
    picker = (VirtualPicker if web_port is None else StationPicker)(clock, noise, seed)
    server = picker.server = FleetServer(slot_with_shelf(shelf), n_robots, clock, picker, on_event,
                                         station=station)
    if log_dir:
        log = RunLog(log_dir, robots=n_robots, station=station, seed=seed, speed=speed, virtual=virtual, shelf=shelf)
        say(f"log: {log.path}")
    net = TcpNetwork(server)
    await net.listen(host, port)
    say(f"listening for robots on port {net.port}")
    robots = []
    source = PoissonSource(clock, server.ctl.add_order, 0, seed, limit=n_orders)
    try:
        if web_port is None:
            source.set_rate(rate_per_hr)
        else:
            def newest():
                return feed and feed.latest and (time.monotonic() - feed.latest[0], feed.latest[1])
            desk = Desk(server, picker, source, rate_per_hr, virtual, newest if camera else None)
            dash = Dashboard(desk, web_port)
            say(f"dashboard: {dash.url}")
            if on_ready:
                on_ready(dash)
        if virtual:
            robots = [VirtualRobot(r, node, clock, net.connect, noise, seed)
                      for r, node in enumerate(docks(n_robots))]
            for robot in robots:
                net.connect(robot)
        if camera:
            from camera.feed import Feed, VirtualCamera
            if camera == "virtual":
                camera = VirtualCamera(robots, loop)
                if push is not None:
                    on_start = server.go

                    def go():
                        server.go = on_start
                        on_start()
                        clock.call_later(push, camera.push.__setitem__, 0, (-0.9, -0.45))
                        clock.call_later(push + 10, camera.push.clear)
                    server.go = go
            feed = Feed(camera)
        while n_orders is None or source.sent < n_orders or not server.ctl.finished():
            await asyncio.wait([crashed], timeout=0.05)
            if crashed.done():
                crashed.result()
        return results(server, robots, picker) if virtual else None
    finally:
        if dash:
            dash.close()
        if feed:
            feed.stop()
        await net.close()
        if log:
            log.close()


def main():
    ap = argparse.ArgumentParser(description="Run the warehouse in real time.")
    ap.add_argument("--virtual", action="store_true", help="use virtual robots")
    ap.add_argument("--robots", type=int, default=2)
    ap.add_argument("--dashboard", action="store_true", help="open the dashboard (always on for real robots)")
    ap.add_argument("--no-browser", action="store_true", help="don't open the dashboard in a browser")
    ap.add_argument("--orders", type=int, default=20, help="number of orders, without the dashboard")
    ap.add_argument("--rate", type=float, default=200, help="orders per hour")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--station", choices=LAYOUTS, default="column",
                    help="where robots stand for picking, see warehouse/fleet.py")
    ap.add_argument("--shelf", type=int, default=0, choices=range(MAX_ON_SHELF + 1), metavar="N",
                    help=f"keep the N best sellers on a shelf at the station (0 to {MAX_ON_SHELF})")
    ap.add_argument("--speed", type=float, default=1, help="times faster than life, 1 to 10 (virtual robots only)")
    ap.add_argument("--port", type=int, default=P.PORT, help="port the robots connect to")
    ap.add_argument("--web-port", type=int, default=WEB_PORT, help="port of the dashboard")
    ap.add_argument("--camera", help="overhead camera: its number (0 is the first one), or \"virtual\" "
                                     "with virtual robots")
    ap.add_argument("--push", type=float, metavar="SECONDS",
                    help="virtual camera only: robot 0 seems to be pushed aside this long after Start")
    a = ap.parse_args()
    if not 1 <= a.speed <= 10:
        ap.error("--speed must be between 1 and 10")
    if a.speed != 1 and not a.virtual:
        ap.error("real robots can't run faster than life: --speed needs --virtual")
    web = a.dashboard or not a.virtual
    if a.camera is not None:
        if a.virtual != (a.camera == "virtual") or not (a.virtual or a.camera.isdecimal()):
            ap.error("--camera needs a number with real robots, and \"virtual\" with virtual ones")
        if not web or a.speed != 1:
            ap.error("--camera needs --dashboard, and no --speed")
    if a.push is not None and a.camera != "virtual":
        ap.error("--push needs --camera virtual")
    if web and not 0 <= a.rate <= MAX_RATE:
        ap.error(f"--rate must be between 0 and {MAX_RATE}")
    camera = a.camera
    try:
        if camera is not None:
            try:
                from camera.feed import RealCamera
            except ImportError:
                print("The camera needs OpenCV: .venv/bin/python3 -m pip install -r requirements-camera.txt")
                return 1
            if camera != "virtual":
                camera = RealCamera(int(camera))
        # Real robots need to reach this Mac over Wi-Fi; virtual ones are on the Mac itself.
        r = asyncio.run(run(a.robots, None if web else a.orders, a.rate, a.seed, a.speed, a.station, a.virtual,
                            host="127.0.0.1" if a.virtual else "0.0.0.0", port=a.port,
                            web_port=a.web_port if web else None, log_dir="logs", shelf=a.shelf, camera=camera, push=a.push,
                            on_ready=None if a.no_browser else lambda dash: webbrowser.open(dash.url)))
    except KeyboardInterrupt:
        print(f"\nstopped. {COMPARE}")
        return 0
    except OSError as e:
        print(e if "camera" in str(e) else f"can't open a network port. Is another copy still running? ({e})")
        return 1
    if r is None:
        return 0
    print(f"\n{a.robots} robots, {r['orders']} orders over TCP")
    print_report(r)
    print(f"\n{COMPARE}")
    return 1 if r["collisions"] or r["shared_pods"] or r["problems"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
