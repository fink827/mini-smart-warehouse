"""Where should robots stand for picking?

  aisle   the first design: one pick point ON the column-6 tape. While a robot is
          there, column 6 is blocked, and robots can't wait right next to it.
  bay     one pick point one cell east of column 6: a slightly longer detour for
          every trip, but column 6 stays open.
  column  the current design: on any of the six intersections of column 6. Still
          one picker, who takes one pod at a time, but the next pods already wait there.

Static setup (Experiments 1-2): throughput, 1-4 robots, 20 seeds.
For streaming orders with 4 robots, see experiments/fleet4.py.

Run from the project folder:
    python -m experiments.station
"""
import argparse, csv, os, statistics
from multiprocessing import Pool

from warehouse.twin import run_static
from experiments.slotting import ci


STATIONS = ("aisle", "bay", "column")


def static_job(a):
    station, robots, seed, batch = a
    r = run_static("abc", seed, 50, robots, batch, station=station)
    return {"station": station, "robots": robots, "seed": seed, "batch": batch,
            "throughput": r["throughput_per_hr"], "wait_s": r["wait_s_per_trip"]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--part", choices=["static"], default="static")
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--workers", type=int, default=os.cpu_count())
    args = ap.parse_args()
    os.makedirs("results", exist_ok=True)

    if True:
        seeds = range(1, args.seeds + 1)
        jobs = [(st, k, s, b) for st in STATIONS for k in (1, 2, 3, 4) for b in (1, 5) for s in seeds]
        with Pool(args.workers) as p:
            rows = p.map(static_job, jobs, chunksize=4)
        with open("results/station_static_raw.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
        get = {(r["station"], r["robots"], r["batch"], r["seed"]): r for r in rows}
        print(f"\nStation layout, static: 50 orders, ABC slotting, {args.seeds} paired replications")
        print(f"{'robots':>6} {'batch':>5} | {'aisle':>7} {'bay':>7} {'column':>7} | {'bay vs aisle':>18} | {'column vs aisle':>18}")
        summary = []
        for b in (1, 5):
            for k in (1, 2, 3, 4):
                a, y, z = ([get[(st, k, b, s)]["throughput"] for s in seeds] for st in STATIONS)
                d, e = (ci([100 * (yy - aa) / aa for aa, yy in zip(a, x)]) for x in (y, z))
                print(f"{k:>6} {b:>5} | " + " ".join(f"{statistics.mean(x):7.1f}" for x in (a, y, z)) + " | "
                      + " | ".join(f"{m:+7.1f}% ± {h:4.1f}%{'*' if abs(m) > h else ' '}" for m, h in (d, e)))
                summary.append({"robots": k, "batch": b, "aisle": statistics.mean(a), "bay": statistics.mean(y),
                                "gain_pct": d[0], "gain_ci": d[1], "column": statistics.mean(z),
                                "column_gain_pct": e[0], "column_gain_ci": e[1]})
        with open("results/station_static_summary.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(summary[0])); w.writeheader(); w.writerows(summary)
        print("* = significant at the 5% level")

    print("\nSaved results/station_*.csv\n")


if __name__ == "__main__":
    main()
