#!/usr/bin/env python3
"""Persistent OmniVLA inference and HTTP API for the physical Husky.

The laptop uses the loopback API through an SSH tunnel. An optional second
listener on the Jetson Wi-Fi IP accepts observations from a Husky-local ROS
adapter, without exposing operator controls on that interface.
"""

from __future__ import annotations

import argparse
import io
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any
from urllib.parse import urlsplit

import numpy as np
from PIL import Image

if __package__:
    from .control import velocity_from_trajectory
else:
    from control import velocity_from_trajectory


MODES = {
    "language": (True, False, False),
    "pose": (False, True, False),
    "image": (False, False, True),
    "language_pose": (True, True, False),
    "pose_image": (False, True, True),
}
MAX_IMAGE_BYTES = 20 * 1024 * 1024


def _age(when: float | None, now: float) -> float | None:
    return None if when is None else max(0.0, now - when)


def _finite(value: Any, name: str) -> float:
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _relative_pose(goal_world: tuple[float, float, float], odom: dict) -> tuple[float, float, float]:
    delta_x = goal_world[0] - odom["x"]
    delta_y = goal_world[1] - odom["y"]
    yaw = odom["yaw"]
    return (
        math.cos(yaw) * delta_x + math.sin(yaw) * delta_y,
        -math.sin(yaw) * delta_x + math.cos(yaw) * delta_y,
        math.degrees(_wrap_angle(goal_world[2] - yaw)),
    )


def _decode_ros_image(meta: dict, payload: bytes) -> Image.Image:
    width = int(meta["width"])
    height = int(meta["height"])
    step = int(meta["step"])
    encoding = str(meta["encoding"]).lower()
    channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}.get(encoding)
    if channels is None:
        raise ValueError(f"Unsupported camera encoding: {encoding}")
    if width <= 0 or height <= 0 or step < width * channels or len(payload) != height * step:
        raise ValueError("Invalid image dimensions or byte length")
    rows = np.frombuffer(payload, dtype=np.uint8).reshape(height, step)
    pixels = rows[:, : width * channels].reshape(height, width, channels)
    if encoding in ("bgr8", "bgra8"):
        pixels = pixels[:, :, [2, 1, 0]]
    elif encoding == "rgba8":
        pixels = pixels[:, :, :3]
    elif encoding == "mono8":
        pixels = np.repeat(pixels, 3, axis=2)
    return Image.fromarray(np.ascontiguousarray(pixels), mode="RGB")


def _jpeg(image: Image.Image) -> bytes:
    stream = io.BytesIO()
    image.save(stream, format="JPEG", quality=80)
    return stream.getvalue()


class ModelState:
    def __init__(self, predictor: Any, *, period_s: float = 1.0,
                 image_timeout_s: float = 2.0, prediction_image_timeout_s: float = 3.0,
                 actuation_mode: str = "observe"):
        if actuation_mode not in ("observe", "drive"):
            raise ValueError("actuation_mode must be observe or drive")
        self.predictor = predictor
        self.actuation_mode = actuation_mode
        self.period_s = period_s
        self.image_timeout_s = image_timeout_s
        self.prediction_image_timeout_s = prediction_image_timeout_s
        self.lock = threading.RLock()
        self.wake = threading.Event()
        self.closed = False
        self.worker: threading.Thread | None = None

        self.mode = "language"
        self.instruction = ""
        self.goal_image: Image.Image | None = None
        self.goal_jpeg: bytes | None = None
        self.goal_world: tuple[float, float, float] | None = None
        self.revision = 0
        self.armed = False
        self.paused = False

        self.image: Image.Image | None = None
        self.image_jpeg: bytes | None = None
        self.image_at: float | None = None
        self.frame_id = ""
        self.observation_source = ""
        self.odom: dict | None = None
        self.odom_at: float | None = None
        self.frame_seq = 0

        self.adapter: dict = {}
        self.adapter_at: float | None = None
        self.operator_at: float | None = None
        self.prediction: dict | None = None
        self.prediction_at: float | None = None
        self.prediction_image_at: float | None = None
        self.prediction_seq = 0
        self.last_attempt_at: float | None = None
        self.last_attempt_frame = 0
        self.error = ""

    def start(self) -> None:
        self.worker = threading.Thread(target=self._loop, name="omnivla-inference", daemon=True)
        self.worker.start()

    def close(self) -> None:
        self.closed = True
        self.wake.set()
        if self.worker:
            self.worker.join(timeout=3)

    def _goal_ready(self) -> bool:
        language, pose, image = MODES[self.mode]
        return bool((not language or self.instruction) and
                    (not pose or self.goal_world is not None) and
                    (not image or self.goal_image is not None))

    def _readiness(self, now: float) -> tuple[bool, str]:
        if self.paused:
            return False, "Inference paused"
        if not self._goal_ready():
            return False, "Set the selected goal"
        if self.prediction is None or self.prediction_at is None:
            return False, "Waiting for prediction"
        if self.image_at is None or now - self.image_at > self.image_timeout_s:
            return False, "Camera stale"
        if (self.prediction_image_at is None or
                now - self.prediction_image_at > self.prediction_image_timeout_s):
            return False, "Prediction based on stale image"
        if self.odom_at is None or now - self.odom_at > self.image_timeout_s:
            return False, "Odometry unavailable or stale"
        if self.actuation_mode != "drive":
            return False, "Model service in observation-only mode"
        if self.adapter_at is None or now - self.adapter_at > 2.0:
            return False, "ROS adapter unavailable"
        if self.operator_at is None or now - self.operator_at > 1.5:
            return False, "Operator interface disconnected"
        if not self.adapter.get("actuation_enabled"):
            return False, "ROS adapter in observation-only mode"
        if int(self.adapter.get("cmd_subscribers", 0)) < 1:
            return False, "No ROS subscriber on command topic"
        return True, "Ready"

    def status(self) -> dict:
        with self.lock:
            now = time.monotonic()
            ready, reason = self._readiness(now)
            if self.armed and not ready:
                self.armed = False  # Never resume motion automatically after a dropout.
            prediction = self.prediction or {}
            return {
                "mode": self.mode,
                "actuation_mode": self.actuation_mode,
                "instruction": self.instruction,
                "goal_world": self.goal_world,
                "has_goal_image": self.goal_image is not None,
                "paused": self.paused,
                "armed": self.armed,
                "motion_allowed": self.armed and ready,
                "ready": ready,
                "reason": self.error or reason,
                "frame_seq": self.frame_seq,
                "frame_id": self.frame_id,
                "observation_source": self.observation_source,
                "image_age_s": _age(self.image_at, now),
                "prediction_image_age_s": _age(self.prediction_image_at, now),
                "prediction_image_timeout_s": self.prediction_image_timeout_s,
                "odom_age_s": _age(self.odom_at, now),
                "odom": self.odom,
                "adapter_age_s": _age(self.adapter_at, now),
                "operator_age_s": _age(self.operator_at, now),
                "adapter": self.adapter,
                "prediction_seq": self.prediction_seq,
                "prediction_age_s": _age(self.prediction_at, now),
                "inference_seconds": prediction.get("inference_seconds"),
                "trajectory_m": prediction.get("trajectory_m", []),
                "selected_waypoint_m": prediction.get("selected_waypoint_m"),
                "linear_mps": prediction.get("linear_mps", 0.0) if self.armed and ready else 0.0,
                "angular_rps": prediction.get("angular_rps", 0.0) if self.armed and ready else 0.0,
                "error": self.error,
            }

    def observe(self, meta: dict, payload: bytes) -> None:
        image = _decode_ros_image(meta, payload)
        odom_data = meta.get("odom")
        odom = None
        if odom_data is not None:
            odom = {key: _finite(odom_data[key], key) for key in ("x", "y", "yaw")}
        with self.lock:
            self.image = image
            self.image_jpeg = _jpeg(image)
            self.image_at = time.monotonic()
            self.frame_id = str(meta.get("frame_id", ""))
            self.observation_source = str(meta.get("source", "ros"))
            self.frame_seq += 1
            self.odom = odom
            self.odom_at = self.image_at if odom is not None else None
            self.wake.set()

    def set_goal_image(self, payload: bytes) -> None:
        image = Image.open(io.BytesIO(payload)).convert("RGB")
        image.load()
        with self.lock:
            self.goal_image = image
            self.goal_jpeg = _jpeg(image)
            self._invalidate()

    def capture_goal_image(self) -> None:
        with self.lock:
            if self.image is None:
                raise ValueError("No camera image available")
            self.goal_image = self.image.copy()
            self.goal_jpeg = _jpeg(self.goal_image)
            self._invalidate()

    def configure(self, data: dict) -> None:
        mode = str(data.get("mode", ""))
        if mode not in MODES:
            raise ValueError(f"mode must be one of {', '.join(MODES)}")
        instruction = str(data.get("instruction", "")).strip()
        needs_language, needs_pose, needs_image = MODES[mode]
        if needs_language and not instruction:
            raise ValueError("A language instruction is required")
        with self.lock:
            goal_world = None
            if needs_pose:
                pose = data.get("pose")
                if not isinstance(pose, dict):
                    raise ValueError("A robot-relative pose is required")
                if self.odom is None or self.odom_at is None or time.monotonic() - self.odom_at > self.image_timeout_s:
                    raise ValueError("Fresh odometry is required to set a pose goal")
                forward = _finite(pose["forward_m"], "forward_m")
                left = _finite(pose["left_m"], "left_m")
                yaw = math.radians(_finite(pose["yaw_deg"], "yaw_deg"))
                ox, oy, oyaw = (self.odom[key] for key in ("x", "y", "yaw"))
                goal_world = (ox + math.cos(oyaw) * forward - math.sin(oyaw) * left,
                              oy + math.sin(oyaw) * forward + math.cos(oyaw) * left,
                              _wrap_angle(oyaw + yaw))
            if needs_image and self.goal_image is None:
                raise ValueError("Upload or capture a goal image first")
            self.mode = mode
            self.instruction = instruction
            self.goal_world = goal_world
            self._invalidate()

    def _invalidate(self) -> None:
        self.revision += 1
        self.armed = False
        self.prediction = None
        self.prediction_at = None
        self.prediction_image_at = None
        self.error = ""
        self.wake.set()

    def pause(self, paused: bool) -> None:
        with self.lock:
            self.paused = paused
            self._invalidate()

    def stop(self) -> None:
        self.pause(True)

    def arm(self, enabled: bool) -> None:
        with self.lock:
            if enabled:
                ready, reason = self._readiness(time.monotonic())
                if not ready:
                    raise ValueError(reason)
            self.armed = enabled

    def adapter_heartbeat(self, data: dict) -> None:
        camera_rx_age = data.get("camera_rx_age_s")
        camera_stamp = data.get("camera_stamp_ns")
        with self.lock:
            self.adapter = {
                "actuation_enabled": data.get("actuation_enabled") is True,
                "cmd_subscribers": max(0, int(data.get("cmd_subscribers", 0))),
                "camera_topic": str(data.get("camera_topic", "")),
                "camera_rx_seq": max(0, int(data.get("camera_rx_seq", 0))),
                "camera_rx_age_s": (None if camera_rx_age is None else
                                    max(0.0, _finite(camera_rx_age, "camera_rx_age_s"))),
                "camera_stamp_ns": None if camera_stamp is None else int(camera_stamp),
                "camera_sent_seq": max(0, int(data.get("camera_sent_seq", 0))),
                "odom_topic": str(data.get("odom_topic", "")),
                "cmd_topic": str(data.get("cmd_topic", "")),
                "cmd_type": str(data.get("cmd_type", "")),
            }
            self.adapter_at = time.monotonic()

    def operator_heartbeat(self) -> None:
        with self.lock:
            self.operator_at = time.monotonic()

    def _loop(self) -> None:
        while not self.closed:
            with self.lock:
                now = time.monotonic()
                eligible = (not self.paused and self._goal_ready() and self.image is not None and
                            self.frame_seq != self.last_attempt_frame and
                            (self.last_attempt_at is None or now - self.last_attempt_at >= self.period_s))
                if eligible:
                    image = self.image.copy()
                    image_at = self.image_at
                    odom = dict(self.odom) if self.odom else None
                    mode = self.mode
                    language = self.instruction
                    goal_image = self.goal_image.copy() if self.goal_image else None
                    goal_world = self.goal_world
                    revision = self.revision
                    self.last_attempt_at = now
                    self.last_attempt_frame = self.frame_seq
            if not eligible:
                self.wake.wait(timeout=0.1)
                self.wake.clear()
                continue
            try:
                pose = None
                if MODES[mode][1]:
                    if odom is None or goal_world is None:
                        continue
                    forward, left, yaw_deg = _relative_pose(goal_world, odom)
                    pose = self.predictor.make_goal_pose(forward, left, yaw_deg)
                started = time.monotonic()
                result = self.predictor.predict(current_image=image, goal_image=goal_image,
                                                modality=mode, goal_pose=pose, language=language)
                infer_seconds = time.monotonic() - started
                trajectory = result.tolist() if hasattr(result, "tolist") else result
                if len(trajectory) != 8 or any(len(row) != 4 or
                                         not all(math.isfinite(float(v)) for v in row)
                                         for row in trajectory):
                    raise ValueError("Model did not return eight finite four-component waypoints")
                linear, angular = velocity_from_trajectory(trajectory)
                converted = [dict(forward_m=float(row[0]) * 0.1,
                                  left_m=float(row[1]) * 0.1,
                                  heading_x=float(row[2]), heading_y=float(row[3]))
                             for row in trajectory]
                with self.lock:
                    if revision != self.revision or self.paused:
                        continue  # Stop or goal change happened during inference.
                    self.prediction = dict(trajectory_m=converted,
                                           selected_waypoint_m=converted[4],
                                           linear_mps=linear, angular_rps=angular,
                                           inference_seconds=infer_seconds)
                    self.prediction_at = time.monotonic()
                    self.prediction_image_at = image_at
                    self.prediction_seq += 1
                    self.error = ""
            except Exception as exc:
                with self.lock:
                    if revision == self.revision:
                        self.armed = False
                        self.prediction = None
                        self.error = f"Inference failed: {exc}"


def make_handler(state: ModelState, *, robot_only: bool = False):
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

        def _json(self, code: int, obj: dict) -> None:
            self._send(code, json.dumps(obj, allow_nan=False).encode(), "application/json")

        def _body(self) -> bytes:
            length = int(self.headers.get("Content-Length", "-1"))
            if length < 0 or length > MAX_IMAGE_BYTES:
                raise ValueError("Request body missing or too large")
            body = self.rfile.read(length)
            if len(body) != length:
                raise ValueError("Incomplete request body")
            return body

        def do_GET(self):
            path = urlsplit(self.path).path
            if robot_only and path != "/api/status":
                self._json(403, {"error": "Operator endpoint unavailable on robot listener"})
                return
            if path == "/api/status":
                self._json(200, state.status())
            elif path in ("/api/image.jpg", "/api/goal.jpg"):
                with state.lock:
                    image = state.image_jpeg if path == "/api/image.jpg" else state.goal_jpeg
                if image is None:
                    self._json(404, {"error": "Image unavailable"})
                else:
                    self._send(200, image, "image/jpeg")
            else:
                self._json(404, {"error": "Unknown endpoint"})

        def do_POST(self):
            try:
                path = urlsplit(self.path).path
                if robot_only and path not in ("/api/observation", "/api/adapter"):
                    self._json(403, {"error": "Operator endpoint unavailable on robot listener"})
                    return
                body = self._body()
                if path == "/api/observation":
                    meta = json.loads(self.headers["X-Observation"])
                    state.observe(meta, body)
                elif path == "/api/goal-image":
                    state.set_goal_image(body)
                else:
                    data = json.loads(body or b"{}")
                    if path == "/api/config":
                        state.configure(data)
                    elif path == "/api/capture-goal":
                        state.capture_goal_image()
                    elif path == "/api/inference":
                        state.pause(data["paused"] is True)
                    elif path == "/api/arm":
                        state.arm(data["enabled"] is True)
                    elif path == "/api/stop":
                        state.stop()
                    elif path == "/api/adapter":
                        state.adapter_heartbeat(data)
                    elif path == "/api/operator-heartbeat":
                        state.operator_heartbeat()
                    else:
                        self._json(404, {"error": "Unknown endpoint"})
                        return
                self._json(200, state.status())
            except (ValueError, KeyError, TypeError, OSError) as exc:
                self._json(400, {"error": str(exc)})

    return Handler


def create_servers(state: ModelState, host: str, robot_host: str, port: int):
    """Bind both listeners to one port before accepting any requests."""
    server = ThreadingHTTPServer((host, port), make_handler(state))
    try:
        robot_server = (ThreadingHTTPServer((robot_host, server.server_port),
                                           make_handler(state, robot_only=True))
                        if robot_host else None)
    except Exception:
        server.server_close()
        raise
    return server, robot_server


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model-path", required=True)
    parser.add_argument("--resume-step", type=int, default=120000)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--robot-host", default="",
                        help="Jetson Wi-Fi IP for the Husky adapter; empty disables the second listener")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--inference-period", type=float, default=1.0)
    parser.add_argument("--prediction-image-timeout", type=float, default=3.0,
                        help="Maximum age in seconds of the image used for the latest prediction")
    parser.add_argument("--actuation-mode", choices=("observe", "drive"), default="observe")
    args = parser.parse_args()
    if not math.isfinite(args.inference_period) or args.inference_period <= 0:
        parser.error("--inference-period must be positive")
    if not math.isfinite(args.prediction_image_timeout) or args.prediction_image_timeout <= 0:
        parser.error("--prediction-image-timeout must be positive")
    if args.robot_host and (args.robot_host == args.host or args.host != "127.0.0.1"):
        parser.error("--robot-host requires a distinct address and loopback --host")

    # Delayed import keeps the API and controller testable without the GPU image.
    from inference.omnivla_predictor import OmniVLAPredictor

    print("Loading OmniVLA checkpoint once...", flush=True)
    state = ModelState(OmniVLAPredictor(args.model_path, args.resume_step),
                       period_s=args.inference_period,
                       prediction_image_timeout_s=args.prediction_image_timeout,
                       actuation_mode=args.actuation_mode)
    server, robot_server = create_servers(state, args.host, args.robot_host, args.port)
    state.start()
    robot_thread = None
    if robot_server is not None:
        robot_thread = threading.Thread(target=robot_server.serve_forever,
                                        kwargs={"poll_interval": 0.2}, daemon=True)
        robot_thread.start()
        print(f"Husky observation API listening on {args.robot_host}:{args.port}", flush=True)
    print(f"Real-robot model API listening on {args.host}:{args.port}", flush=True)
    try:
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        if robot_server is not None:
            robot_server.shutdown()
            robot_server.server_close()
        if robot_thread is not None:
            robot_thread.join(timeout=2)
        server.server_close()
        state.close()


if __name__ == "__main__":
    main()
