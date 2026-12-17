"""Pictures from a camera, and a thread that keeps looking at them."""
import threading
import time
from concurrent.futures import Future

import cv2
import numpy as np

from hardware import config as H
from warehouse import config as C
from warehouse.layout import PODS
from . import markers as M
from .tracker import Seen, Tracker

LOOK_S = 0.2            # time between two pictures that are looked at


class RealCamera:
    """Camera number `index` of this Mac. Open it on the main thread: macOS wants to ask for permission."""

    def __init__(self, index, size=(1920, 1080)):
        self.capture = cv2.VideoCapture(index)
        if not self.capture.isOpened():
            raise OSError(f"can't open camera {index}. Is it plugged in, and may Terminal use the camera "
                          "(System Settings > Privacy & Security > Camera)?")
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])

    def read(self):
        ok, image = self.capture.read()
        return image if ok else None

    def close(self):
        self.capture.release()


class Feed:
    """`latest` is always (when, Seen) of the newest picture, or None."""

    def __init__(self, camera, tracker=None):
        self.camera, self.tracker = camera, tracker or Tracker()
        self.latest, self._open = None, True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        due = 0.0
        while self._open:
            # Read every picture, or old ones pile up. Only look at some.
            try:
                image = self.camera.read()
                if image is None:
                    time.sleep(LOOK_S)
                elif time.monotonic() >= due:
                    due = time.monotonic() + LOOK_S
                    self.latest = due - LOOK_S, self.tracker.look(image)
            except Exception as e:      # the warehouse must go on without its camera
                if self._open:
                    self.latest = time.monotonic(), Seen({}, {}, [], f"the camera failed: {e}")
                    time.sleep(1)
        self.camera.close()

    def stop(self):
        """Doesn't wait: a virtual camera may be waiting for the caller's loop."""
        self._open = False


# ---------------------------------------------------------------- a virtual camera
class Scene:
    """Draws what a camera above the board would see."""

    def __init__(self, size=(1280, 720), height_mm=None, tilt=(1.5, -1.0, 2.0), off=(0.1, -0.1), noise=0):
        """`tilt`: degrees about the picture's two axes and the line of sight; `off`: cells from the middle."""
        self.size, self.noise = size, noise
        height = (height_mm or C.CAMERA_HEIGHT_MM) / C.CELL_MM
        f = np.hypot(*size) / 2 / np.tan(np.radians(H.CAMERA_VIEW / 2))
        self.k = np.array([[f, 0, size[0] / 2], [0, f, size[1] / 2], [0, 0, 1.0]])
        self.r = cv2.Rodrigues(np.radians(np.array(tilt, float)))[0]
        self.eye = np.array([(C.GRID_COLS - 1) / 2 + off[0], (C.GRID_ROWS - 1) / 2 + off[1], -height])
        self.pictures = {i: cv2.copyMakeBorder(M.picture(i, 60), 12, 12, 12, 12, cv2.BORDER_CONSTANT, value=255)
                         for i in [*M.CORNERS, *M.ROBOTS, *M.POD_IDS]}
        self.rng = np.random.default_rng(1)
        self.floor = self._floor()

    def project(self, points, height=0.0):
        """Board positions (cells) at a height (cells) -> pixels."""
        p = np.column_stack([np.asarray(points, float), np.full(len(points), -height)])
        q = (p - self.eye) @ self.r.T @ self.k.T
        return q[:, :2] / q[:, 2:]

    def _fill(self, image, points, height, gray):
        cv2.fillPoly(image, [np.round(self.project(points, height)).astype(np.int32)], gray, cv2.LINE_AA)

    @staticmethod
    def square(x, y, heading, side):
        """Corners in a marker's order, starting at its top left, when its top points along `heading`."""
        a = np.radians(heading)
        up, right = np.array([np.cos(a), -np.sin(a)]), np.array([np.sin(a), np.cos(a)])
        return np.array([x, y]) + side / 2 * np.array([up - right, up + right, right - up, -up - right])

    def _marker(self, image, marker, x, y, heading, height=0.0):
        picture = self.pictures[marker]
        side = M.SIZE_MM / C.CELL_MM * picture.shape[0] / 60
        to = self.project(self.square(x, y, heading, side), height)
        low = np.maximum(np.floor(to.min(axis=0)).astype(int) - 1, 0)
        high = np.minimum(np.ceil(to.max(axis=0)).astype(int) + 2, self.size)
        if (high <= low).any():
            return
        n = picture.shape[0]
        h = cv2.getPerspectiveTransform(np.float32([[0, 0], [n, 0], [n, n], [0, n]]), np.float32(to - low))
        size = tuple(int(v) for v in high - low)
        part = image[low[1]:high[1], low[0]:high[0]]
        mask = cv2.warpPerspective(np.full_like(picture, 255), h, size) > 127
        part[mask] = cv2.warpPerspective(picture, h, size, flags=cv2.INTER_AREA)[mask]

    def _floor(self):
        image = np.full(self.size[::-1], 120, np.uint8)
        c, r, t = C.GRID_COLS - 1, C.GRID_ROWS - 1, 0.06
        (x0, y0), (w, h) = ((v / H.CELL for v in pair) for pair in (H.FIRST_CROSSING, H.BOARD))
        self._fill(image, [(-x0, -y0), (w - x0, -y0), (w - x0, h - y0), (-x0, h - y0)], 0, 245)
        for x in range(c + 1):
            self._fill(image, [(x - t, 0), (x + t, 0), (x + t, r), (x - t, r)], 0, 30)
        for y in range(r + 1):
            self._fill(image, [(0, y - t), (c, y - t), (c, y + t), (0, y + t)], 0, 30)
        for i, (_, (x, y)) in M.CORNERS.items():
            self._marker(image, i, x, y, 90)
        return image

    def draw(self, robots, pods):
        """Both {robot or pod: (x, y, heading)}."""
        image = self.floor.copy()
        for ids, places, mm, side, gray in ((M.ROBOTS, robots, C.ROBOT_MARKER_MM, 0.49, 70),
                                            (M.POD_IDS, pods, C.POD_MARKER_MM, H.POD_SIDE / H.CELL, 170)):
            for i, name in ids.items():
                if name in places:
                    self._fill(image, self.square(*places[name], side), mm / C.CELL_MM, gray)
                    self._marker(image, i, *places[name], mm / C.CELL_MM)
        if self.noise:
            image = np.clip(image + self.rng.normal(0, self.noise, image.shape), 0, 255).astype(np.uint8)
        return image


class VirtualCamera:
    """Films virtual robots. `push[robot] = (dx, dy)` makes a robot appear pushed off its place."""

    def __init__(self, robots, loop, scene=None):
        self.robots, self.loop, self.scene = robots, loop, scene or Scene()
        self.push = {}

    def places(self):
        robots, pods = {}, {pod: (*node, 90) for pod, node in PODS.items()}
        for robot in self.robots:
            x, y, heading = robot.pose()
            dx, dy = self.push.get(robot.rid, (0, 0))
            robots[robot.rid] = x + dx, y + dy, heading
            if robot.carrying:
                pods[robot.carrying] = robots[robot.rid]
        return robots, pods

    def read(self):
        answer = Future()               # robots belong to the loop's thread
        self.loop.call_soon_threadsafe(lambda: answer.set_result(self.places()))
        return self.scene.draw(*answer.result(timeout=1))

    def close(self):
        pass
