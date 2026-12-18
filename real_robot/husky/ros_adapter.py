#!/usr/bin/env python3
"""ROS 2 edge adapter for a Husky A200; actuation is opt-in.

Only this process joins the robot's ROS graph. It sends the newest RGB image and
odometry to the model API, and reads fresh velocity decisions back. It can run
on the Husky PC with --api-url pointed at the Jetson's Wi-Fi address.
"""

from __future__ import annotations

import argparse
from concurrent.futures import Future, ThreadPoolExecutor
import json
import math
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def api_get(base_url: str) -> dict:
    with urlopen(base_url + "/api/status", timeout=0.35) as response:
        return json.load(response)


def api_post(base_url: str, path: str, payload: bytes, headers: dict | None = None,
             timeout: float = 1.0) -> dict:
    request = Request(base_url + path, data=payload, method="POST", headers=headers or {})
    try:
        with urlopen(request, timeout=timeout) as response:
            return json.load(response)
    except HTTPError as exc:
        raise RuntimeError(f"Model API {path}: HTTP {exc.code}: {exc.read(300)!r}") from exc


def yaw_from_quaternion(q) -> float:
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class RobotAdapter(Node):
    def __init__(self, args):
        super().__init__("omnivla_real_robot_adapter")
        self.args = args
        self.pool = ThreadPoolExecutor(max_workers=3)
        self.image: Image | None = None
        self.image_at = 0.0
        self.image_seq = 0
        self.image_stamp_ns: int | None = None
        self.sent_image_seq = 0
        self.last_obs_at = 0.0
        self.odom: dict | None = None
        self.odom_at = 0.0
        self.status: dict | None = None
        self.status_at = 0.0
        self.obs_job: Future | None = None
        self.status_job: Future | None = None
        self.heartbeat_job: Future | None = None
        self.heartbeat_at = 0.0
        self.last_sent_prediction_seq = -1
        self.was_driving = False

        self.create_subscription(Image, args.camera_topic, self.on_image, qos_profile_sensor_data)
        self.create_subscription(Odometry, args.odom_topic, self.on_odom, qos_profile_sensor_data)
        self.cmd_pub = None
        if args.enable_actuation:
            message_type = Twist if args.cmd_type == "twist" else TwistStamped
            self.cmd_pub = self.create_publisher(message_type, args.cmd_topic, 10)
        self.create_timer(1.0 / args.command_rate, self.tick)
        self.get_logger().info(
            f"camera={args.camera_topic} odom={args.odom_topic} "
            f"actuation={'enabled' if args.enable_actuation else 'DISABLED'} "
            f"cmd={args.cmd_topic or 'unconfigured'} [{args.cmd_type}]"
        )

    def on_image(self, msg: Image) -> None:
        self.image = msg
        self.image_at = time.monotonic()
        self.image_seq += 1
        self.image_stamp_ns = (int(msg.header.stamp.sec) * 1_000_000_000 +
                               int(msg.header.stamp.nanosec))

    def on_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        self.odom = {
            "x": float(msg.pose.pose.position.x),
            "y": float(msg.pose.pose.position.y),
            "yaw": yaw_from_quaternion(q),
        }
        self.odom_at = time.monotonic()

    def _send_observation(self, image: Image, odom: dict | None) -> dict:
        meta = {
            "width": image.width,
            "height": image.height,
            "step": image.step,
            "encoding": image.encoding,
            "frame_id": image.header.frame_id,
            "odom": odom,
        }
        return api_post(
            self.args.api_url, "/api/observation", bytes(image.data),
            {"Content-Type": "application/octet-stream", "X-Observation": json.dumps(meta)},
            timeout=2.0,
        )

    def _heartbeat(self) -> dict:
        now = time.monotonic()
        data = {
            "actuation_enabled": self.args.enable_actuation,
            "cmd_subscribers": self.cmd_pub.get_subscription_count() if self.cmd_pub else 0,
            "camera_topic": self.args.camera_topic,
            "camera_rx_seq": self.image_seq,
            "camera_rx_age_s": now - self.image_at if self.image_seq else None,
            "camera_stamp_ns": self.image_stamp_ns,
            "camera_sent_seq": self.sent_image_seq,
            "odom_topic": self.args.odom_topic,
            "cmd_topic": self.args.cmd_topic,
            "cmd_type": self.args.cmd_type,
        }
        return api_post(self.args.api_url, "/api/adapter", json.dumps(data).encode(),
                        {"Content-Type": "application/json"}, timeout=0.5)

    def _finish_job(self, name: str) -> None:
        job = getattr(self, name)
        if job is None or not job.done():
            return
        setattr(self, name, None)
        try:
            result = job.result()
            if name == "status_job":
                self.status = result
                self.status_at = time.monotonic()
        except Exception as exc:
            if name == "status_job":
                self.status = None
            self.get_logger().warning(f"{name} failed: {exc}")

    def _publish(self, linear: float, angular: float) -> None:
        if self.cmd_pub is None:
            return
        if self.args.cmd_type == "twist_stamped":
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            twist = msg.twist
        else:
            msg = Twist()
            twist = msg
        twist.linear.x = linear
        twist.angular.z = angular
        self.cmd_pub.publish(msg)

    def tick(self) -> None:
        now = time.monotonic()
        for name in ("obs_job", "status_job", "heartbeat_job"):
            self._finish_job(name)

        if self.status_job is None:
            self.status_job = self.pool.submit(api_get, self.args.api_url)
        if self.heartbeat_job is None and now - self.heartbeat_at > 1.0:
            self.heartbeat_at = now
            self.heartbeat_job = self.pool.submit(self._heartbeat)
        if (self.obs_job is None and self.image is not None and
                self.image_seq != self.sent_image_seq and
                now - self.image_at < 1.0 and now - self.last_obs_at >= 0.2):
            self.last_obs_at = now
            self.sent_image_seq = self.image_seq
            odom = dict(self.odom) if self.odom and now - self.odom_at < 0.5 else None
            self.obs_job = self.pool.submit(self._send_observation, self.image, odom)

        status = self.status or {}
        allowed = bool(
            self.args.enable_actuation and self.cmd_pub is not None and
            now - self.status_at < 0.4 and status.get("motion_allowed") is True and
            isinstance(status.get("prediction_seq"), int) and
            status.get("image_age_s") is not None and status["image_age_s"] < 1.5 and
            status.get("odom_age_s") is not None and status["odom_age_s"] < 1.5 and
            status.get("prediction_age_s") is not None and status["prediction_age_s"] < 1.5
        )
        if allowed:
            linear = float(status.get("linear_mps", 0))
            angular = float(status.get("angular_rps", 0))
            if all(math.isfinite(v) for v in (linear, angular)) and 0 <= linear <= 0.10 and abs(angular) <= 0.25:
                self._publish(linear, angular)
                self.was_driving = True
                if status["prediction_seq"] != self.last_sent_prediction_seq:
                    self.last_sent_prediction_seq = status["prediction_seq"]
                    self.get_logger().info(f"prediction {self.last_sent_prediction_seq}: v={linear:.3f}, w={angular:.3f}")
                return
        if self.was_driving:
            self._publish(0.0, 0.0)
            self.was_driving = False

    def destroy_node(self):
        try:
            if self.was_driving:
                self._publish(0.0, 0.0)
        finally:
            self.pool.shutdown(wait=False, cancel_futures=True)
            return super().destroy_node()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera-topic", required=True)
    parser.add_argument("--odom-topic", required=True)
    parser.add_argument("--cmd-topic", default="")
    parser.add_argument("--cmd-type", choices=("unknown", "twist", "twist_stamped"), default="unknown")
    parser.add_argument("--actuation-mode", choices=("observe", "drive"), default="observe")
    parser.add_argument("--api-url", default="http://127.0.0.1:8765")
    parser.add_argument("--command-rate", type=float, default=20.0)
    args, ros_args = parser.parse_known_args()
    args.enable_actuation = args.actuation_mode == "drive"
    if args.enable_actuation and (not args.cmd_topic or args.cmd_type == "unknown"):
        parser.error("Actuation requires the confirmed --cmd-topic and --cmd-type")
    if not math.isfinite(args.command_rate) or not 1 <= args.command_rate <= 50:
        parser.error("--command-rate must be in [1, 50] Hz")
    rclpy.init(args=ros_args)
    node = RobotAdapter(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
