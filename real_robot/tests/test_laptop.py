"""The laptop proxy serves the UI locally and forwards only operator endpoints."""

from __future__ import annotations

import json
import threading
from http.server import ThreadingHTTPServer
from urllib.error import HTTPError
from urllib.request import urlopen

from real_robot.jetson.model_service import ModelState, make_handler as model_handler
from real_robot.laptop.app import make_handler as laptop_handler


def test_laptop_ui_and_proxy():
    model = ThreadingHTTPServer(("127.0.0.1", 0), model_handler(ModelState(None)))
    model_thread = threading.Thread(target=model.serve_forever, daemon=True)
    model_thread.start()
    laptop = ThreadingHTTPServer(("127.0.0.1", 0),
                                laptop_handler(f"http://127.0.0.1:{model.server_port}"))
    laptop_thread = threading.Thread(target=laptop.serve_forever, daemon=True)
    laptop_thread.start()
    url = f"http://127.0.0.1:{laptop.server_port}"
    try:
        assert b"OmniVLA" in urlopen(url, timeout=2).read()
        with urlopen(url + "/api/status", timeout=2) as response:
            assert json.load(response)["armed"] is False
        try:
            urlopen(url + "/api/adapter", timeout=2)
        except HTTPError as exc:
            assert exc.code == 404
        else:
            raise AssertionError("Internal adapter API leaked through the laptop proxy")
    finally:
        laptop.shutdown()
        laptop.server_close()
        model.shutdown()
        model.server_close()
