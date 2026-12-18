#!/usr/bin/env python3
"""Local browser UI and same-origin proxy for the Jetson's loopback API."""

from __future__ import annotations

import argparse
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit
from urllib.request import Request, urlopen


PAGE = Path(__file__).with_name("index.html")
GET_PATHS = {"/api/status", "/api/image.jpg", "/api/goal.jpg"}
POST_PATHS = {"/api/config", "/api/goal-image", "/api/capture-goal",
              "/api/inference", "/api/arm", "/api/stop", "/api/operator-heartbeat"}
MAX_BODY = 10 * 1024 * 1024


def make_handler(jetson_url: str):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def _send(self, code: int, payload: bytes, content_type: str) -> None:
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(payload)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(payload)

        def _proxy(self, method: str, path: str, body: bytes | None = None) -> None:
            headers = {}
            if method == "POST":
                headers["Content-Type"] = self.headers.get("Content-Type", "application/json")
            request = Request(jetson_url + path, data=body, headers=headers, method=method)
            try:
                with urlopen(request, timeout=3) as response:
                    self._send(response.status, response.read(),
                               response.headers.get("Content-Type", "application/octet-stream"))
            except HTTPError as exc:
                self._send(exc.code, exc.read(), exc.headers.get("Content-Type", "application/json"))
            except (OSError, URLError) as exc:
                self._send(502, json.dumps({"error": f"Jetson unavailable: {exc}"}).encode(),
                           "application/json")

        def do_GET(self):
            path = urlsplit(self.path).path
            if path == "/":
                self._send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
            elif path in GET_PATHS:
                self._proxy("GET", path)
            else:
                self._send(404, b"Not found", "text/plain")

        def do_POST(self):
            path = urlsplit(self.path).path
            if path not in POST_PATHS:
                self._send(404, b"Not found", "text/plain")
                return
            try:
                length = int(self.headers.get("Content-Length", "-1"))
                if length < 0 or length > MAX_BODY:
                    raise ValueError("Invalid or oversized request")
                body = self.rfile.read(length)
                if len(body) != length:
                    raise ValueError("Incomplete request")
                self._proxy("POST", path, body)
            except ValueError as exc:
                self._send(400, json.dumps({"error": str(exc)}).encode(), "application/json")

    return Handler


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jetson-url", default="http://127.0.0.1:8765")
    parser.add_argument("--port", type=int, default=8090)
    args = parser.parse_args()
    if urlsplit(args.jetson_url).scheme not in ("http", "https"):
        parser.error("--jetson-url must be an HTTP URL")
    server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(args.jetson_url.rstrip("/")))
    print(f"Operator UI: http://127.0.0.1:{args.port}", flush=True)
    try:
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
