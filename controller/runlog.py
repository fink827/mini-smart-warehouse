"""Logs of live runs: one JSON object per line, in logs/.

The first line describes the run, every other line is one event:
    {"kind": "run", "started": "2026-12-15T10:30:00", "virtual": false, "robots": 2, "timings": {...}, ...}
    {"t": 12.31, "kind": "order", "order": 0, "lines": [["SKU-01", 2]]}
`t` is in seconds since the run started. The events are the ones core.py and server.py report,
and "started" and "paused" for the dashboard's buttons. compare.py replays a log on the twin.
"""
import datetime
import json
from pathlib import Path

from warehouse import config as C

TIMINGS = ("SECONDS_PER_CELL", "TURN_SECONDS", "UTURN_SECONDS", "LIFT_SECONDS", "LOWER_SECONDS",
           "PICK_SECONDS_BASE", "PICK_SECONDS_PER_UNIT")


class RunLog:
    def __init__(self, folder, **about):
        Path(folder).mkdir(parents=True, exist_ok=True)
        now = datetime.datetime.now()
        n = 1
        while True:                     # two runs can start in the same second
            self.path = Path(folder) / f"run-{now:%Y%m%d-%H%M%S}{f'-{n}' if n > 1 else ''}.jsonl"
            try:
                self.file = open(self.path, "x")
                break
            except FileExistsError:
                n += 1
        self._line({"kind": "run", "started": now.isoformat(timespec="seconds"), **about,
                    "timings": {name: getattr(C, name) for name in TIMINGS}})

    def _line(self, data):
        self.file.write(json.dumps(data) + "\n")
        self.file.flush()               # so that a crash loses nothing

    def write(self, t, kind, info):
        self._line({"t": round(t, 3), "kind": kind, **info})

    def close(self):
        self.file.close()


def read(path):
    """-> (description, events). Skips a last line that was cut off by a crash."""
    lines = Path(path).read_text().splitlines()
    out = []
    for i, line in enumerate(lines):
        try:
            out.append(json.loads(line))
        except json.JSONDecodeError:
            if i < len(lines) - 1:
                raise ValueError(f"{path}, line {i + 1}: not a run log")
    if not out or out[0].get("kind") != "run":
        raise ValueError(f"{path}: not a run log")
    return out[0], out[1:]
