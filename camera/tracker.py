"""From a camera picture to positions on the board.

The four corner markers say how the board lies in the picture (a homography), however the
camera is turned. That is only right for things flat on the board: the top of a pod is closer
to the camera, so it appears too far from the middle, by almost half a cell near the edge.
Knowing how high the camera hangs is enough to put that right.

Positions are in cells, (column, row), as everywhere else; headings as in controller/motion.py.
"""
from collections import namedtuple

import cv2
import numpy as np

from warehouse import config as C
from . import markers as M

MOVED = 0.1             # cells: a corner marker this far from where it was means that the camera moved

# What one picture shows. robots / pods: robot or pod -> (x, y, heading).
# `missing`: names of the corner markers it doesn't show. `trouble`: why there are no positions.
Seen = namedtuple("Seen", "robots pods missing trouble")


def to_board(h, points):
    """Apply a 3x3 homography to [[x, y], ...]."""
    p = np.column_stack([np.asarray(points, float), np.ones(len(points))]) @ h.T
    return p[:, :2] / p[:, 2:]


def center(quad):
    """Where the diagonals cross: the true middle of a square, also when seen at an angle."""
    a, b, c, d = np.asarray(quad, float)
    r, s = c - a, d - b
    t = ((b - a)[0] * s[1] - (b - a)[1] * s[0]) / (r[0] * s[1] - r[1] * s[0])
    return a + t * r


def camera_position(board_to_image, size, height):
    """Where the camera is above the board (x, y), in cells, if it hangs `height` cells high.

    From the homography and the height follows the focal length, and with that everything.
    Assumes square pixels and a lens centred on the picture, which is close enough here."""
    w, h = size

    def position(f):
        k_inv = np.linalg.inv(np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]]))
        a = k_inv @ board_to_image
        a = a / np.sqrt(np.linalg.norm(a[:, 0]) * np.linalg.norm(a[:, 1]))
        if a[2, 2] < 0:
            a = -a
        r1, r2, t = a.T
        return -np.linalg.solve(np.column_stack([r1, r2, np.cross(r1, r2)]), t)
    low, high = 0.2 * w, 20.0 * w
    for _ in range(40):
        f = (low * high) ** 0.5
        if abs(position(f)[2]) < height:
            low = f
        else:
            high = f
    return position(f)[:2]


class Tracker:
    """Remembers where the board is, so a hand over a corner marker doesn't matter."""

    def __init__(self, camera_mm=None, robot_mm=None, pod_mm=None):
        self.height = (camera_mm or C.CAMERA_HEIGHT_MM) / C.CELL_MM
        self.robot_height = (robot_mm or C.ROBOT_MARKER_MM) / C.CELL_MM
        self.pod_height = (pod_mm or C.POD_MARKER_MM) / C.CELL_MM
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(M.dictionary(), params)
        self.to_board = self.to_image = self.camera = None

    def find(self, image):
        """Every marker in the picture: {id: its 4 corners in pixels}."""
        if image.ndim == 3:
            image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        quads, ids, _ = self.detector.detectMarkers(image)
        return {} if ids is None else {int(i): q.reshape(4, 2) for i, q in zip(np.ravel(ids), quads)}

    def look(self, image):
        return self.locate(self.find(image), (image.shape[1], image.shape[0]))

    def locate(self, found, size):
        missing = [name for i, (name, _) in M.CORNERS.items() if i not in found]
        trouble = self._find_board(found, size, missing)
        if trouble:
            return Seen({}, {}, missing, trouble)
        robots = {M.ROBOTS[i]: self._place(q, self.robot_height) for i, q in found.items() if i in M.ROBOTS}
        pods = {M.POD_IDS[i]: self._place(q, self.pod_height) for i, q in found.items() if i in M.POD_IDS}
        return Seen(robots, pods, missing, None)

    def _find_board(self, found, size, missing):
        """Update the homography. Returns what's wrong, if anything."""
        middles = {i: center(found[i]) for i in M.CORNERS if i in found}
        if not missing:
            quad = np.array([middles[i] for i in M.CORNERS], np.float32)
            if not cv2.isContourConvex(quad) or cv2.contourArea(quad, oriented=True) <= 0:
                self.to_board = None
                return "the corner markers aren't in the right places"
            places = np.array([xy for _, xy in M.CORNERS.values()], np.float32)
            self.to_image = cv2.getPerspectiveTransform(places, quad)
            self.to_board = np.linalg.inv(self.to_image)
            self.camera = camera_position(self.to_image, size, self.height)
        elif self.to_board is None:
            return "can't see the corner marker" + ("s " if len(missing) > 1 else " ") + ", ".join(missing)
        else:
            for i, xy in middles.items():
                if np.linalg.norm(to_board(self.to_board, [xy])[0] - M.CORNERS[i][1]) > MOVED:
                    self.to_board = None
                    return "the camera has moved and can't see the corner marker " + ", ".join(missing)
        return None

    def cut_off(self, size):
        """Corners of the grid where a pod's marker would be outside the picture."""
        k = self.pod_height / self.height
        out = []
        for row, up in ((0, "top"), (C.GRID_ROWS - 1, "bottom")):
            for col, side in ((0, "left"), (C.GRID_COLS - 1, "right")):
                around = np.array([col, row]) + 0.2 * np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])
                pixels = to_board(self.to_image, (around - self.camera * k) / (1 - k))
                if (pixels < 0).any() or (pixels > np.array(size)).any():
                    out.append(f"{up} {side}")
        return out

    def _place(self, quad, height):
        """(x, y, heading) of a marker `height` cells above the board."""
        flat = to_board(self.to_board, quad)
        flat = flat + (self.camera - flat) * height / self.height
        x, y = flat.mean(axis=0)
        dx, dy = (flat[0] + flat[1] - flat[2] - flat[3]) / 2    # from its bottom edge to its top edge
        return float(x), float(y), float(np.degrees(np.arctan2(-dy, dx)) % 360)
