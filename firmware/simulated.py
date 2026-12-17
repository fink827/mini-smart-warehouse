"""The real firmware in a simulated body (test/sim.h), for use from Python.

tests/test_firmware.py and hardware/fit.py drive these under the real controller."""
import ctypes
import subprocess
from pathlib import Path

from controller.motion import DOCK_HEADING

HERE = Path(__file__).resolve().parent
STEP = 0.02                 # seconds between exchanges with the firmware, which ticks every 5 ms


def load(folder):
    """Compile the firmware for this computer into `folder` and load it."""
    path = Path(folder) / "robot.so"
    subprocess.run(["g++", "-std=c++17", "-O2", "-shared", "-fPIC", "-o", str(path), str(HERE / "test/capi.cpp"),
                    *map(str, sorted((HERE / "robot/src").glob("*.cpp")))], check=True)
    lib = ctypes.CDLL(str(path))
    number, robot = ctypes.c_float, ctypes.c_void_p
    lib.robot_new.restype = robot
    lib.robot_new.argtypes = [ctypes.c_int, number, number, number, number, ctypes.c_uint]
    lib.robot_run.argtypes = [robot, number]
    lib.robot_received.argtypes = [robot, ctypes.c_char_p]
    lib.robot_place.argtypes = [robot, number, number, number]
    lib.robot_jam.argtypes = [robot, ctypes.c_int]
    lib.robot_state.argtypes = [robot, ctypes.POINTER(number)]
    lib.robot_pop.argtypes = [robot, ctypes.c_char_p, ctypes.c_int]
    lib.floor_tail.argtypes = [number]
    for name in ("robot_free", "robot_connected", "robot_disconnected", "robot_silent"):
        getattr(lib, name).argtypes = [robot]
    return lib


class FirmwareRobot:
    """The firmware in a simulated body, with the same connections as VirtualRobot."""

    def __init__(self, lib, rid, node, clock, connect, flaw=1.0, seed=1):
        self.lib, self.rid, self.clock, self.connect = lib, rid, clock, connect
        self.body = lib.robot_new(rid, *node, DOCK_HEADING, flaw, seed * 100 + rid)
        self.link = None
        self.errors = []
        self._buffer = ctypes.create_string_buffer(200)
        self.look()
        clock.call_later(STEP, self._step)

    def look(self):
        out = (ctypes.c_float * 5)()
        self.lib.robot_state(self.body, out)
        self.x, self.y, self.heading, self.lift, self.speed = out

    def connected(self, link):
        self.link = link
        self.lib.robot_connected(self.body)
        self._talk()

    def received(self, link, line):
        if link is self.link:
            self.lib.robot_received(self.body, line.encode())
            self._talk()

    def closed(self, link):
        if link is self.link:
            self.link = None
            self.lib.robot_disconnected(self.body)
            self.clock.call_later(1.0, self.connect, self)

    def _talk(self):
        while self.lib.robot_pop(self.body, self._buffer, len(self._buffer)):
            line = self._buffer.value.decode()
            if '"t":"err"' in line:
                self.errors.append(line)
            if self.link is not None:
                self.link.send(line)

    def _step(self):
        self.lib.robot_run(self.body, STEP)
        self.look()
        self._talk()
        if self.link is not None and self.lib.robot_silent(self.body):
            link = self.link
            link.close()
            self.closed(link)
        self.clock.call_later(STEP, self._step)
