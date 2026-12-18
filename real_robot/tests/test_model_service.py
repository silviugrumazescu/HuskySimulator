"""Protocol and motion-gate checks with a fake predictor; no ROS or GPU needed."""

from __future__ import annotations

import json
import sys
import threading
import time
from contextlib import contextmanager
from http.server import ThreadingHTTPServer
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from PIL import Image

from real_robot.jetson.model_service import ModelState, create_servers, make_handler
from real_robot.jetson import replay_observation


class FakePredictor:
    def __init__(self):
        self.poses = []

    def make_goal_pose(self, forward, left, yaw_deg):
        return (forward / 0.1, left / 0.1, yaw_deg)

    def predict(self, **kwargs):
        self.poses.append(kwargs["goal_pose"])
        return [[float(i + 1), 0.0, 1.0, 0.0] for i in range(8)]


@contextmanager
def running_service(predictor=None, *, actuation_mode="observe"):
    state = ModelState(predictor or FakePredictor(), period_s=0.01,
                       actuation_mode=actuation_mode)
    state.start()
    server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(state))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        yield state, f"http://127.0.0.1:{server.server_port}"
    finally:
        server.shutdown()
        server.server_close()
        state.close()


def post(url, path, data=b"{}", headers=None):
    body = data if isinstance(data, bytes) else json.dumps(data).encode()
    request = Request(url + path, data=body, method="POST", headers=headers or {})
    with urlopen(request, timeout=2) as response:
        return json.load(response)


def observe(url, *, x=0.0):
    meta = {"width": 2, "height": 2, "step": 6, "encoding": "rgb8",
            "frame_id": "camera", "odom": {"x": x, "y": 0.0, "yaw": 0.0}}
    return post(url, "/api/observation", bytes([40, 80, 120] * 4),
                {"X-Observation": json.dumps(meta)})


def wait_for(predicate, timeout=2):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.01)
    raise AssertionError("Timed out waiting for condition")


def test_language_inference_requires_adapter_and_operator_before_motion():
    with running_service(actuation_mode="drive") as (state, url):
        post(url, "/api/config", {"mode": "language", "instruction": "approach the bin"})
        observe(url)
        wait_for(lambda: state.status()["prediction_seq"] >= 1)
        status = state.status()
        assert len(status["trajectory_m"]) == 8
        assert status["selected_waypoint_m"]["forward_m"] == 0.5
        assert not status["motion_allowed"]
        try:
            post(url, "/api/arm", {"enabled": True})
        except HTTPError as exc:
            assert exc.code == 400
        else:
            raise AssertionError("Arming succeeded without the ROS adapter")

        post(url, "/api/adapter", {"actuation_enabled": True, "cmd_subscribers": 1})
        post(url, "/api/operator-heartbeat")
        armed = post(url, "/api/arm", {"enabled": True})
        assert armed["motion_allowed"]
        assert armed["linear_mps"] == 0.1

        stopped = post(url, "/api/stop")
        assert stopped["paused"] and not stopped["armed"]
        assert not stopped["motion_allowed"] and stopped["linear_mps"] == 0


def test_pose_goal_stays_fixed_in_odometry_frame():
    predictor = FakePredictor()
    with running_service(predictor) as (state, url):
        observe(url, x=0.0)
        post(url, "/api/config", {"mode": "pose", "pose": {
            "forward_m": 1.0, "left_m": 0.0, "yaw_deg": 0.0}})
        wait_for(lambda: state.status()["prediction_seq"] >= 1)
        assert predictor.poses[-1][0] == 10.0

        observe(url, x=0.5)
        wait_for(lambda: state.status()["prediction_seq"] >= 2)
        assert predictor.poses[-1][0] == 5.0


def test_captured_image_goal_and_pause_clear_prediction():
    with running_service() as (state, url):
        observe(url)
        post(url, "/api/capture-goal")
        post(url, "/api/config", {"mode": "image"})
        wait_for(lambda: state.status()["prediction_seq"] >= 1)
        assert state.status()["has_goal_image"]
        paused = post(url, "/api/inference", {"paused": True})
        assert paused["paused"] and paused["trajectory_m"] == []
        post(url, "/api/inference", {"paused": False})
        observe(url)
        wait_for(lambda: state.status()["prediction_seq"] >= 2)


def test_stop_discards_inflight_prediction():
    started = threading.Event()
    release = threading.Event()

    class SlowPredictor(FakePredictor):
        def predict(self, **kwargs):
            started.set()
            assert release.wait(timeout=2)
            return super().predict(**kwargs)

    with running_service(SlowPredictor()) as (state, url):
        post(url, "/api/config", {"mode": "language", "instruction": "forward"})
        observe(url)
        assert started.wait(timeout=2)
        post(url, "/api/stop")
        release.set()
        time.sleep(0.05)
        assert state.status()["prediction_seq"] == 0
        assert not state.status()["motion_allowed"]


def test_operator_heartbeat_loss_disarms_without_automatic_restart():
    with running_service(actuation_mode="drive") as (state, url):
        post(url, "/api/config", {"mode": "language", "instruction": "forward"})
        observe(url)
        wait_for(lambda: state.status()["prediction_seq"] >= 1)
        post(url, "/api/adapter", {"actuation_enabled": True, "cmd_subscribers": 1})
        post(url, "/api/operator-heartbeat")
        post(url, "/api/arm", {"enabled": True})
        # Force an expired heartbeat without waiting for a wall-clock timeout.
        with state.lock:
            state.operator_at = time.monotonic() - 2.0
        assert not state.status()["armed"]
        post(url, "/api/operator-heartbeat")
        assert not state.status()["armed"]


def test_prediction_source_image_has_its_own_timeout():
    state = ModelState(FakePredictor(), actuation_mode="drive")
    now = time.monotonic()
    with state.lock:
        state.instruction = "forward"
        state.prediction = {"linear_mps": 0.1, "angular_rps": 0.0}
        state.prediction_at = now
        state.prediction_image_at = now - 2.5
        state.image_at = now
        state.odom_at = now
        state.adapter_at = now
        state.operator_at = now
        state.adapter = {"actuation_enabled": True, "cmd_subscribers": 1}
        state.armed = True

    status = state.status()
    assert status["motion_allowed"]
    assert status["prediction_image_timeout_s"] == 3.0
    assert 2.5 <= status["prediction_image_age_s"] < 3.0

    with state.lock:
        state.prediction_image_at = time.monotonic() - 3.1
    status = state.status()
    assert status["reason"] == "Prediction based on stale image"
    assert not status["armed"]

    with state.lock:
        state.prediction_image_at = time.monotonic()
        state.image_at = time.monotonic() - 2.1
    status = state.status()
    assert status["reason"] == "Camera stale"
    assert not status["armed"]


def test_offline_replay_produces_prediction_without_motion(tmp_path, monkeypatch):
    image_path = tmp_path / "camera.jpg"
    Image.new("RGB", (8, 6), (35, 80, 120)).save(image_path)
    with running_service() as (state, url):
        post(url, "/api/config", {"mode": "language", "instruction": "approach the bin"})
        monkeypatch.setattr(sys, "argv", ["replay_observation.py", "--image", str(image_path),
                                      "--api-url", url, "--once"])
        replay_observation.main()
        wait_for(lambda: state.status()["prediction_seq"] >= 1)
        status = state.status()
        assert status["observation_source"] == "offline_replay"
        assert status["frame_seq"] == 1
        assert len(status["trajectory_m"]) == 8
        assert status["actuation_mode"] == "observe"
        assert not status["motion_allowed"]
        post(url, "/api/adapter", {"actuation_enabled": True, "cmd_subscribers": 1})
        post(url, "/api/operator-heartbeat")
        try:
            post(url, "/api/arm", {"enabled": True})
        except HTTPError as exc:
            assert exc.code == 400
        else:
            raise AssertionError("Observation-only model service armed motion")


def test_robot_listener_accepts_observations_but_blocks_operator_controls(monkeypatch):
    monkeypatch.setenv("NO_PROXY", "127.0.0.1,127.0.0.2")
    state = ModelState(FakePredictor(), period_s=0.01)
    local, robot = create_servers(state, "127.0.0.1", "127.0.0.2", 0)
    threads = [threading.Thread(target=server.serve_forever, daemon=True)
               for server in (local, robot)]
    state.start()
    for thread in threads:
        thread.start()
    try:
        local_url = f"http://127.0.0.1:{local.server_port}"
        robot_url = f"http://127.0.0.2:{robot.server_port}"
        post(local_url, "/api/config", {"mode": "language", "instruction": "forward"})
        observe(robot_url)
        post(robot_url, "/api/adapter", {"actuation_enabled": False, "cmd_subscribers": 0})
        wait_for(lambda: state.status()["prediction_seq"] >= 1)
        with urlopen(robot_url + "/api/status", timeout=2) as response:
            assert json.load(response)["frame_seq"] == 1
        for path in ("/api/arm", "/api/config", "/api/stop"):
            try:
                post(robot_url, path, {"enabled": True})
            except HTTPError as exc:
                assert exc.code == 403
            else:
                raise AssertionError(f"Robot listener accepted {path}")
        assert state.status()["instruction"] == "forward"
    finally:
        for server in (local, robot):
            server.shutdown()
            server.server_close()
        for thread in threads:
            thread.join(timeout=2)
        state.close()
