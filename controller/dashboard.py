"""Web server for the dashboard (dashboard.html): the page, a live stream of
Desk.snapshot(), and the buttons. It only accepts connections from this Mac."""
import asyncio
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

PORT = 8000
PUSH_S = 0.2            # time between updates
PAGE = Path(__file__).with_name("dashboard.html")


class Dashboard:
    """The controller runs on the asyncio loop and the web server on threads of its own.
    Snapshots are handed over ready-made, and commands are sent to the loop, so nothing
    in the controller is ever touched by two threads."""

    def __init__(self, desk, port=PORT):
        self.desk, self.loop = desk, asyncio.get_running_loop()
        self.layout = json.dumps(desk.layout())
        self.news = threading.Condition()
        self.latest, self.count, self.open = None, 0, True
        self.httpd = ThreadingHTTPServer(("127.0.0.1", port), type("Handler", (Handler,), {"dash": self}))
        self.httpd.daemon_threads = True
        self.port = self.httpd.server_address[1]
        self.url = f"http://localhost:{self.port}"
        self._push()
        threading.Thread(target=self.httpd.serve_forever, kwargs={"poll_interval": 0.1}, daemon=True).start()

    def _push(self):
        if not self.open:
            return
        text = json.dumps(self.desk.snapshot())
        with self.news:
            self.latest, self.count = text, self.count + 1
            self.news.notify_all()
        self.loop.call_later(PUSH_S, self._push)

    def command(self, msg):
        """Called on a web thread: run the command on the controller's loop."""
        async def run():
            self.desk.command(msg)
        asyncio.run_coroutine_threadsafe(run(), self.loop).result(timeout=10)

    def close(self):
        with self.news:
            self.open = False
            self.news.notify_all()
        # shutdown() waits for the web thread, which may be waiting for this loop
        threading.Thread(target=lambda: (self.httpd.shutdown(), self.httpd.server_close()), daemon=True).start()


class Handler(BaseHTTPRequestHandler):
    dash = None
    protocol_version = "HTTP/1.1"
    timeout = 30

    def log_message(self, *args):
        pass

    def _reply(self, code, body, kind="application/json"):
        data = body.encode()
        self.send_response(code)
        self.send_header("Content-Type", kind + "; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _local(self):
        """Other websites open in the same browser must not be able to drive the robots."""
        hosts = {f"localhost:{self.dash.port}", f"127.0.0.1:{self.dash.port}"}
        origin = self.headers.get("Origin")
        return self.headers.get("Host") in hosts and (origin is None or origin.removeprefix("http://") in hosts)

    def do_GET(self):
        if not self._local():
            self._reply(403, '{"error":"only from this computer"}')
        elif self.path == "/":
            self._reply(200, PAGE.read_text(encoding="utf-8"), "text/html")
        elif self.path == "/layout":
            self._reply(200, self.dash.layout)
        elif self.path == "/events":
            self._stream()
        else:
            self._reply(404, '{"error":"not found"}')

    def _stream(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        seen = 0
        try:
            while True:
                with self.dash.news:
                    self.dash.news.wait_for(lambda: self.dash.count != seen or not self.dash.open)
                    if not self.dash.open:
                        return
                    seen, text = self.dash.count, self.dash.latest
                self.wfile.write(f"data: {text}\n\n".encode())
                self.wfile.flush()
        except OSError:
            pass                        # the page was closed

    def do_POST(self):
        self.close_connection = True    # an unread request body must not be taken for a new request
        if not self._local() or self.headers.get_content_type() != "application/json":
            self._reply(403, '{"error":"only from the dashboard"}')
            return
        if self.path != "/command":
            self._reply(404, '{"error":"not found"}')
            return
        try:
            size = int(self.headers.get("Content-Length", 0))
            if not 0 < size <= 10_000:
                raise ValueError("bad request size")
            self.dash.command(json.loads(self.rfile.read(size)))
        except (ValueError, RecursionError) as e:
            self._reply(400, json.dumps({"error": str(e)}))
        else:
            self._reply(200, '{"ok":true}')
