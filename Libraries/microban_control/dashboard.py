"""Read-only loopback viewer. The context owns the server and its worker.
The recorder supplies snapshots, never device handles or arbitrary file paths.
"""

from __future__ import annotations

import json
from collections.abc import Callable
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib.resources import files
from threading import Event, Thread
from types import TracebackType


def report_html(data: dict[str, object] | None) -> str:
    template = files("microban_control").joinpath("report.html").read_text(encoding="utf-8")
    payload = json.dumps(data, allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
    return template.replace("__RUN_DATA__", payload)


class LiveDashboard:
    """Serve a single short simulation. A missing browser never blocks the loop."""

    def __init__(self) -> None:
        self._read: Callable[[], dict[str, object] | None] = lambda: None
        self._connected = Event()
        self._delivered = Event()
        self._finished = False

    def watch(self, read: Callable[[], dict[str, object]]) -> None:
        self._read = read

    def finish(self, data: dict[str, object]) -> None:
        self._read = lambda: data
        self._finished = True

    def wait_for_viewer(self, timeout: float) -> bool:
        return self._connected.wait(timeout)

    @property
    def url(self) -> str:
        return f"http://127.0.0.1:{self._server.server_port}/"

    def __enter__(self) -> LiveDashboard:
        page = report_html(None).encode()
        view = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format: str, *args: object) -> None:
                pass

            def do_GET(self) -> None:
                if self.headers.get("Host") != f"127.0.0.1:{view._server.server_port}":
                    self.send_error(403)
                    return
                final = False
                if self.path == "/":
                    body, mime = page, "text/html"
                elif self.path == "/data":
                    view._connected.set()
                    final = view._finished
                    body = json.dumps(view._read(), allow_nan=False, separators=(",", ":")).encode()
                    mime = "application/json"
                else:
                    self.send_error(404)
                    return
                try:
                    self.send_response(200)
                    self.send_header("Content-Type", f"{mime}; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("X-Content-Type-Options", "nosniff")
                    self.send_header("X-Frame-Options", "DENY")
                    self.end_headers()
                    self.wfile.write(body)
                    if final:
                        view._delivered.set()
                except ConnectionError:
                    pass  # A tab was closed or reloaded.

        self._server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self._thread = Thread(target=self._server.serve_forever, args=(0.05,), daemon=True)
        try:
            self._thread.start()
        except BaseException:
            self._server.server_close()
            raise
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        tb: TracebackType | None,
    ) -> None:
        try:
            if self._connected.is_set() and self._finished:
                self._delivered.wait(timeout=1.0)
        finally:
            self._server.shutdown()
            self._server.server_close()
            self._thread.join()
