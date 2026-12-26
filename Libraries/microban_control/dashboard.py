"""Read-only loopback viewer. The context owns the server and its worker.
The recorder supplies data, never device handles or arbitrary file paths. To watch from
another computer use an SSH tunnel with the same port number on both ends.
"""

from __future__ import annotations

import json
from collections.abc import Callable, Iterator
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib.resources import files
from threading import Event, Thread
from types import TracebackType
from urllib.parse import parse_qs, urlsplit

from .profiles import integer


def report_html(data: dict[str, object] | None) -> str:
    template = files("microban_control").joinpath("report.html").read_text(encoding="utf-8")
    payload = json.dumps(data, allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
    return template.replace("__RUN_DATA__", payload)


def _encode(value: object, piece: int = 50) -> Iterator[str]:
    """JSON in small pieces. One big json.dumps would hold up every other thread."""
    if isinstance(value, dict):
        gap = "{"
        for key, item in value.items():
            yield f"{gap}{json.dumps(str(key))}:"
            yield from _encode(item, piece)
            gap = ","
        yield "{}" if gap == "{" else "}"
    elif isinstance(value, list) and len(value) > piece:
        for start in range(0, len(value), piece):
            text = json.dumps(value[start : start + piece], allow_nan=False, separators=(",", ":"))
            yield ("," if start else "[") + text[1:-1]
        yield "]"
    else:
        yield json.dumps(value, allow_nan=False, separators=(",", ":"))


class LiveDashboard:
    """Serve a single short simulation. A missing browser never blocks the loop."""

    def __init__(self, port: int = 0) -> None:
        """Port 0 picks a free one. Only this computer can connect either way."""
        integer(port, 0, 65535)
        self._port = port
        self._read: Callable[[str | None], dict[str, object] | None] = lambda after: None
        self._connected = Event()
        self._sending = Event()
        self._delivered = Event()
        self._finished = False

    def watch(self, read: Callable[[str | None], dict[str, object]]) -> None:
        """read gets the mark from the viewer's last answer, or None the first time."""
        self._read = read

    def finish(self, data: dict[str, object]) -> None:
        self._read = lambda after: data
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
                target = urlsplit(self.path)
                if target.path == "/":
                    body, mime = page, "text/html"
                elif target.path == "/data":
                    view._connected.set()
                    final = view._finished
                    if final:
                        view._sending.set()
                    after = parse_qs(target.query).get("after", [None])[0]
                    body = "".join(_encode(view._read(after))).encode()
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

        self._server = ThreadingHTTPServer(("127.0.0.1", self._port), Handler)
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
                # A whole run can take a while to cross Wi-Fi. Wait only if it is on its way.
                if self._sending.wait(timeout=1.0):
                    self._delivered.wait(timeout=30.0)
        finally:
            self._server.shutdown()
            self._server.server_close()
            self._thread.join()
