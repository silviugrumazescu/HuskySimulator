#!/usr/bin/env python3
"""Feed a still image to the local model API for a no-robot integration test.

Run inside the model container. The odometry is synthetic and fixed at origin.
The script refuses a motion-capable service or a connected ROS adapter.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from urllib.request import Request, urlopen

from PIL import Image


def request(api_url: str, path: str, body: bytes | None = None,
            headers: dict | None = None) -> dict:
    method = "POST" if body is not None else "GET"
    with urlopen(Request(api_url + path, data=body, method=method,
                         headers=headers or {}), timeout=5) as response:
        return json.load(response)


def assert_offline(status: dict) -> None:
    if status.get("actuation_mode") != "observe":
        raise RuntimeError("Replay requires MODEL_ACTUATION_MODE=observe")
    adapter_age = status.get("adapter_age_s")
    if adapter_age is not None and adapter_age < 2.0:
        raise RuntimeError("ROS adapter is active; stop it before replaying an image")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--image", default="/opt/OmniVLA/inference/current_img.jpg")
    parser.add_argument("--api-url", default="http://127.0.0.1:8765")
    parser.add_argument("--rate", type=float, default=2.0, help="frames per second")
    parser.add_argument("--once", action="store_true", help="send one frame and exit")
    args = parser.parse_args()
    if not math.isfinite(args.rate) or args.rate <= 0:
        parser.error("--rate must be positive")
    with Image.open(args.image) as source:
        image = source.convert("RGB")
    width, height = image.size
    pixels = image.tobytes()
    metadata = {
        "width": width, "height": height, "step": width * 3,
        "encoding": "rgb8", "frame_id": "offline_replay",
        "source": "offline_replay", "odom": {"x": 0.0, "y": 0.0, "yaw": 0.0},
    }
    api_url = args.api_url.rstrip("/")
    assert_offline(request(api_url, "/api/status"))
    request(api_url, "/api/stop", b"{}")
    request(api_url, "/api/inference", b'{"paused":false}')
    print(f"Replaying {args.image} ({width}x{height}) at {args.rate:g} Hz; Ctrl+C to stop.",
          flush=True)
    try:
        while True:
            assert_offline(request(api_url, "/api/status"))
            status = request(api_url, "/api/observation", pixels,
                             {"X-Observation": json.dumps(metadata)})
            if args.once:
                print(f"Sent frame #{status['frame_seq']}", flush=True)
                break
            time.sleep(1.0 / args.rate)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
