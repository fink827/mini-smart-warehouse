"""Set up the real camera: take a picture and say what it shows.

    python3 -m camera.check                      # camera 0
    python3 -m camera.check --camera 1           # another one (an iPhone counts too)
    python3 -m camera.check --picture board.jpg  # a picture you already have

Writes results/camera-check.jpg with the tape grid drawn over the picture: the green lines
must lie on the tape.
"""
import argparse
from pathlib import Path

import cv2
import numpy as np

from warehouse import config as C
from . import markers as M
from .feed import RealCamera
from .tracker import Tracker, to_board

WARM_UP = 30            # pictures: cameras need a moment to adjust to the light


def grab(index):
    camera = RealCamera(index)
    try:
        for _ in range(WARM_UP):
            image = camera.read()
    finally:
        camera.close()
    if image is None:
        raise OSError(f"camera {index} gives no pictures")
    return image


def annotate(image, tracker, found):
    """The picture with the grid and the names of everything found."""
    out = image.copy() if image.ndim == 3 else cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    if tracker.to_board is not None:
        c, r = C.GRID_COLS - 1, C.GRID_ROWS - 1
        for a, b in [((x, 0), (x, r)) for x in range(c + 1)] + [((0, y), (c, y)) for y in range(r + 1)]:
            p, q = np.round(to_board(tracker.to_image, [a, b])).astype(int).tolist()
            cv2.line(out, p, q, (60, 200, 60), 2, cv2.LINE_AA)
    names = {**{i: name for i, (name, _) in M.CORNERS.items()}, **{i: f"robot {r}" for i, r in M.ROBOTS.items()},
             **M.POD_IDS}
    for i, quad in found.items():
        if i in names:
            cv2.polylines(out, [np.round(quad).astype(np.int32)], True, (40, 40, 230), 2, cv2.LINE_AA)
            x, y = quad.min(axis=0).astype(int).tolist()
            cv2.putText(out, names[i], (x, y - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (40, 40, 230), 1, cv2.LINE_AA)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description="Check what the overhead camera sees.")
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--picture", help="use this picture instead of a camera")
    ap.add_argument("--out", default="results/camera-check.jpg")
    a = ap.parse_args(argv)
    try:
        image = cv2.imread(a.picture) if a.picture else grab(a.camera)
        if image is None:
            raise OSError(f"can't read {a.picture}")
    except OSError as e:
        print(e)
        return 1
    tracker = Tracker()
    found = tracker.find(image)
    seen = tracker.look(image)
    print(f"picture: {image.shape[1]} x {image.shape[0]} pixels")
    print(f"corner markers: {len(M.CORNERS) - len(seen.missing)} of {len(M.CORNERS)}")
    if seen.trouble:
        print(f"PROBLEM: {seen.trouble}")
    elif cut := tracker.cut_off((image.shape[1], image.shape[0])):
        print(f"PROBLEM: a pod would leave the picture at the {', '.join(cut)} of the grid. "
              "Hang the camera higher, or centre it better.")
    for kind, places in (("robot", seen.robots), ("pod", seen.pods)):
        for name, (x, y, heading) in sorted(places.items()):
            print(f"  {kind} {name}: column {x:.2f}, row {y:.2f}, facing {heading:.0f} degrees")
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(a.out, annotate(image, tracker, found))
    print(f"wrote {a.out}: the green lines must lie on the tape")
    return 1 if seen.trouble else 0


if __name__ == "__main__":
    raise SystemExit(main())
