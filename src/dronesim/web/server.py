"""Serves the browser app to this computer only.

Plain `http.server`: one user, on the same machine, needs no web framework. Other web sites that are open in
the same browser must not be able to use it, so requests have to name this server as their host, and
everything that changes something has to be JSON, which browsers don't let other sites send.
"""

from __future__ import annotations

import json
import os
import webbrowser
from collections.abc import Callable
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

from dronesim.web.app import FleetApp, Refused

STATIC = Path(__file__).with_name("static")
TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8", ".css": "text/css; charset=utf-8",
         ".svg": "image/svg+xml"}
MAX_REQUEST = 10_000_000    # bytes
DEFAULT_PORT = 8000


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    app: FleetApp

    GET = {
        "/api/start": lambda app, q: app.start_page(),
        "/api/fleet": lambda app, q: app.open_fleet(q["file"]),
        "/api/job": lambda app, q: app.job_status(),
        "/api/recordings": lambda app, q: app.recordings(),
        "/api/flight": lambda app, q: app.flight(q["file"]),
        "/api/flight/states": lambda app, q: app.flight_states(q["file"]),
    }
    POST = {
        "/api/check": lambda app, b: app.check(b["form"]),
        "/api/drones": lambda app, b: app.set_drone_count(b["form"], b["count"]),
        "/api/save": lambda app, b: app.save(b["form"], b.get("overwrite") is True),
        "/api/simulate": lambda app, b: app.simulate(b["form"]),
        "/api/job/stop": lambda app, b: app.stop_job(b.get("cancel") is True),
    }

    def do_GET(self) -> None:
        url = urlsplit(self.path)
        if not self._from_here():
            return
        if url.path in self.GET:
            self._answer(self.GET[url.path], {k: v[0] for k, v in parse_qs(url.query).items()})
            return
        path = (STATIC / (url.path.lstrip("/") or "index.html")).resolve()
        if path.is_relative_to(STATIC.resolve()) and path.is_file() and path.suffix in TYPES:
            self._send(HTTPStatus.OK, path.read_bytes(), TYPES[path.suffix])
        else:
            self._send_json(HTTPStatus.NOT_FOUND, {"error": "not found"})

    def do_POST(self) -> None:
        self.close_connection = True    # a refused request may leave part of its body unread
        if not self._from_here():
            return
        action, length = self.POST.get(urlsplit(self.path).path), self.headers.get("Content-Length", "")
        if action is None:
            self._send_json(HTTPStatus.NOT_FOUND, {"error": "not found"})
        elif self.headers.get_content_type() != "application/json":
            self._send_json(HTTPStatus.UNSUPPORTED_MEDIA_TYPE, {"error": "expected JSON"})
        elif not length.isdecimal() or int(length) > MAX_REQUEST:
            self._send_json(HTTPStatus.REQUEST_ENTITY_TOO_LARGE, {"error": "the request is too large"})
        else:
            try:
                body = json.loads(self.rfile.read(int(length)))
            except (ValueError, RecursionError):
                body = None
            if isinstance(body, dict):
                self._answer(action, body)
            else:
                self._send_json(HTTPStatus.BAD_REQUEST, {"error": "expected a JSON object"})

    def _from_here(self) -> bool:
        port = self.server.server_address[1]
        if self.headers.get("Host") in (f"127.0.0.1:{port}", f"localhost:{port}"):
            return True
        self._send_json(HTTPStatus.FORBIDDEN, {"error": "this server only answers to localhost"})
        return False

    def _answer(self, action, request: dict) -> None:
        try:
            result = action(self.app, request)
        except Refused as e:
            self._send_json(HTTPStatus.CONFLICT, {"error": str(e)})
        except KeyError as e:
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": f"missing {e}"})
        else:
            if isinstance(result, bytes):
                self._send(HTTPStatus.OK, result, "application/octet-stream")
            else:
                self._send_json(HTTPStatus.OK, result)

    def _send_json(self, status: HTTPStatus, data) -> None:
        self._send(status, json.dumps(data).encode(), "application/json")

    def _send(self, status: HTTPStatus, body: bytes, content_type: str) -> None:
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        try:
            self.wfile.write(body)
        except ConnectionError:     # the page was closed or reloaded meanwhile
            self.close_connection = True

    def log_message(self, *args) -> None:
        pass


class Server(ThreadingHTTPServer):
    daemon_threads = True
    # Elsewhere this allows a restart right after stopping; on Windows it would let two servers share the port.
    allow_reuse_address = os.name != "nt"


def make_server(app: FleetApp, port: int = DEFAULT_PORT) -> Server:
    """port 0: any free one."""
    return Server(("127.0.0.1", port), type("AppHandler", (Handler,), {"app": app}))


def serve(app: FleetApp, port: int | None = None, open_browser: bool = True, begin: Callable | None = None) -> int:
    """Run until Ctrl+C. begin: called once the port is ours. Returns the exit code."""
    port = DEFAULT_PORT if port is None else port
    try:
        server = make_server(app, port)
    except (OSError, OverflowError) as e:
        print(f"cannot use port {port} ({e}). Is the app already running? Otherwise pick another with --port")
        return 2
    url = f"http://localhost:{server.server_address[1]}/"
    print(f"fleet simulator: {url}   (Ctrl+C stops it)", flush=True)
    if begin is not None:
        begin()
    if open_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0
