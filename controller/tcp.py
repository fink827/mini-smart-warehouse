"""Real network connections for FleetServer (the Mac's side) and VirtualRobot."""
import asyncio

from . import protocol as P


class TcpLink:
    def __init__(self, writer):
        self.writer = writer

    def send(self, line):
        if not self.writer.is_closing():
            self.writer.write(line.encode() + b"\n")

    def close(self):
        self.writer.close()


async def _serve(owner, reader, writer):
    """Pass incoming lines to `owner` until the connection ends, for whatever reason."""
    link = TcpLink(writer)
    owner.connected(link)
    try:
        while not writer.is_closing():
            line = await reader.readline()
            if not line.endswith(b"\n"):
                break                       # closed, possibly in the middle of a line
            owner.received(link, line.decode(errors="replace").strip())
    except (ConnectionError, ValueError, TimeoutError):
        pass                                # ValueError: line longer than MAX_LINE
    finally:
        owner.closed(link)
        writer.close()


class TcpNetwork:
    """Listens for robots, and connects virtual robots to itself (see MemoryNetwork)."""

    def __init__(self, server):
        self.server, self.listener, self.port = server, None, None
        self._tasks = set()

    async def listen(self, host, port=P.PORT):
        async def accept(reader, writer):
            self._keep(asyncio.current_task())
            await _serve(self.server, reader, writer)
        self.listener = await asyncio.start_server(accept, host, port, limit=P.MAX_LINE)
        self.port = self.listener.sockets[0].getsockname()[1]

    def connect(self, robot):
        async def dial():
            try:
                reader, writer = await asyncio.open_connection("127.0.0.1", self.port, limit=P.MAX_LINE)
            except OSError:
                robot.clock.call_later(1.0, self.connect, robot)
                return
            await _serve(robot, reader, writer)
        self._keep(asyncio.get_running_loop().create_task(dial()))

    def _keep(self, task):
        """Hold on to a connection's task, and report it if it ends with a bug."""
        self._tasks.add(task)
        task.add_done_callback(self._ended)

    def _ended(self, task):
        self._tasks.discard(task)
        if not task.cancelled() and task.exception() is not None:
            task.get_loop().call_exception_handler({"message": "connection crashed", "exception": task.exception()})

    async def close(self):
        self.listener.close()
        for task in list(self._tasks):
            task.cancel()
        await asyncio.gather(*self._tasks, return_exceptions=True)
