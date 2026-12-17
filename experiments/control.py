"""What each change to the station and the controller is worth.

    python3 -m experiments.control                    # about 10 minutes on 8 cores
    python3 -m experiments.control --slow             # with the robot timings used until December 2026
    python3 -m experiments.control --seeds 4 --orders 150

Runs the live controller (controller/simulate.py) with virtual robots that are uneven, stall
and lose their Wi-Fi now and then. Every case sees the same orders at the same times. Response
time is from an order's arrival to its last item being picked; the first tenth of the orders is
left out (warm-up). Every run is checked for collisions and shared pods.
"""
import argparse
import os
import statistics
from concurrent.futures import ProcessPoolExecutor
from itertools import product

from experiments.slotting import ci
from warehouse import config as C

SLOW = dict(SECONDS_PER_CELL=1.6, TURN_SECONDS=1.2, UTURN_SECONDS=2.4, LIFT_SECONDS=2.0, LOWER_SECONDS=2.0)
LOADS = ((2, 150), (2, 240), (4, 300), (4, 420))        # robots, orders per hour
FIRST = dict(station="aisle", pick_pooling=False, rule="fifo")
CASES = (("first design", FIRST),
         ("+ pick anywhere on column 6", {**FIRST, "station": "column"}),
         ("+ add items during a pick", {**FIRST, "station": "column", "pick_pooling": True}),
         ("+ most valuable trip first", {}),
         ("the last one, 4 pick spots", dict(station="column:4")),
         ("the last one, 2 pick spots", dict(station="column:2")),
         ("the last one, 3 on the shelf", dict(shelf=3)),
         ("the last one, random slotting", dict(slotting="random")))


def one(job):
    (robots, rate), (_, options), seed, n_orders, slow = job
    if slow:                        # before anything imports fleet.py, which reads them once
        for name, value in SLOW.items():
            setattr(C, name, value)
    from controller.simulate import run
    r = run(robots, n_orders, rate, seed, **options)
    if r["collisions"] or r["shared_pods"] or r["problems"]:
        raise RuntimeError(f"invalid run: {job}")
    resp = sorted(o["picked"] - o["arrive"] for i, o in r["controller"].orders.items() if i >= n_orders // 10)
    return statistics.mean(resp), resp[int(0.95 * (len(resp) - 1))], 100 * r["trips"] / n_orders


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--orders", type=int, default=300)
    ap.add_argument("--slow", action="store_true")
    ap.add_argument("--workers", type=int, default=os.cpu_count())
    a = ap.parse_args()
    seeds = range(1001, 1001 + a.seeds)         # not the ones used while choosing the settings
    jobs = list(product(LOADS, CASES, seeds, [a.orders], [a.slow]))
    with ProcessPoolExecutor(a.workers) as pool:
        out = dict(zip(((j[0], j[1][0], j[2]) for j in jobs), pool.map(one, jobs)))
    for load in LOADS:
        print(f"\n{load[0]} robots, {load[1]} orders/hr: average response, change (95% CI), 95th percentile, "
              f"pod trips per 100 orders")
        for name, _ in CASES:
            rows = [out[load, name, s] for s in seeds]
            change, margin = ci([100 * (x[0] / out[load, CASES[0][0], s][0] - 1) for s, x in zip(seeds, rows)])
            mean, p95, trips = (statistics.mean(c) for c in zip(*rows))
            print(f"  {name:30}{mean:6.1f} s  {change:+6.1f}% ± {margin:4.1f}  {p95:6.1f} s  {trips:5.1f}")


if __name__ == "__main__":
    main()
