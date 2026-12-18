# Install the Husky-side OmniVLA files

The Husky computer runs the D455 ROS camera node and
[ros_adapter.py](ros_adapter.py). The adapter subscribes to images and filtered
odometry locally and sends observations to the Jetson over HuskyWiFi. It
publishes velocity commands only when explicitly started in drive mode.
There is no colcon build for our files; the launch description is run by path
and the adapter is a Python ROS 2 node.

This guide assumes a working **stock Clearpath ROS 2 installation**. If
/etc/clearpath/setup.bash or platform odometry is missing, complete the
[official Clearpath robot installation](https://docs.clearpathrobotics.com/docs/ros/installation/robot/)
with the robot owner first. This repository does not recreate the robot YAML,
firmware, motor driver, or Clearpath services.

## 1. Inspect the base robot and camera package

On the Husky (replace its SSH address with the actual one):

~~~bash
ssh robot@HUSKY_WIFI_IP
source /etc/clearpath/setup.bash
echo "$ROS_DISTRO $ROS_DOMAIN_ID $RMW_IMPLEMENTATION"
ros2 topic list -t | grep -E 'platform/odom|cmd_vel'
ros2 pkg prefix realsense2_camera
python3 -c 'import rclpy; from sensor_msgs.msg import Image; from nav_msgs.msg import Odometry; from geometry_msgs.msg import TwistStamped'
~~~

The observed robot reported Jazzy, ROS_DOMAIN_ID=42,
rmw_fastrtps_cpp, /a200_0632/platform/odom/filtered
(nav_msgs/msg/Odometry), and /a200_0632/cmd_vel
(geometry_msgs/msg/TwistStamped). Confirm the target robot's actual names
and command subscriber before driving.

If realsense2_camera is absent and the Husky is Ubuntu 24.04 with the
Jazzy ROS apt repositories configured, install the upstream ROS package:

~~~bash
sudo apt update
sudo apt install ros-jazzy-realsense2-camera \
  ros-jazzy-realsense2-description
source /etc/clearpath/setup.bash
ros2 pkg prefix realsense2_camera
~~~

If the package is already in another workspace, source its
install/setup.bash in the camera shell instead of installing a second copy.
The [RealSense ROS README](https://github.com/realsenseai/realsense-ros/blob/ros2-master/README.md#installation-on-ubuntu)
documents both apt and source installation. Avoid mixing a source-built
wrapper and an incompatible librealsense version. Verify the D455 is attached
to the Husky and visible to the driver before changing USB permissions or
driver packages.

## 2. Copy the OmniVLA Husky files

From the repository root on the laptop:

~~~bash
ssh robot@HUSKY_WIFI_IP 'mkdir -p ~/ws_omnivla'
rsync -av real_robot/husky/ robot@HUSKY_WIFI_IP:~/ws_omnivla/
~~~

That copies local_ros_env.sh, ros_adapter.py and launch/sensors.launch.py.
Run all the following ROS commands on the Husky. In **each** new Husky shell:

~~~bash
source ~/ws_omnivla/local_ros_env.sh
echo "$ROS_DISTRO $ROS_DOMAIN_ID $RMW_IMPLEMENTATION $ROS_AUTOMATIC_DISCOVERY_RANGE"
~~~

The helper sources the existing Clearpath environment, keeps its ROS domain
and RMW choice, sets discovery to LOCALHOST, and removes stale Fast DDS
overrides from that shell. It changes no global robot configuration. If the
robot owner uses a different domain, set OMNIVLA_ROS_DOMAIN_ID in the shell
before sourcing; first verify the Clearpath platform nodes are on that domain.

## 3. Start and verify the D455 camera

Before starting another camera process, check for one already running:

~~~bash
pgrep -af 'sensors.launch.py|rs_launch.py|realsense2_camera_node'
ros2 topic info --no-daemon --spin-time 5 -v \
  /camera/camera/color/image_raw
~~~

Use an existing healthy publisher rather than opening the same camera twice.
If no color publisher exists, start our camera in **Husky terminal 1**:

~~~bash
source ~/ws_omnivla/local_ros_env.sh
ros2 launch ~/ws_omnivla/launch/sensors.launch.py launch_xsens:=false
~~~

The launch requests color only at 1280x720x15; it disables depth, infrared,
point cloud and camera IMU. It should log "RealSense Node Is Up!" and the
RGB8 profile. Keep the terminal open. In **Husky terminal 2**, check actual
messages, not just topic discovery:

~~~bash
source ~/ws_omnivla/local_ros_env.sh
ros2 node list --no-daemon --spin-time 5 | grep camera
ros2 topic info --no-daemon --spin-time 5 -v \
  /camera/camera/color/image_raw
timeout 15 ros2 topic hz /camera/camera/color/image_raw
timeout 10 ros2 topic echo --once --field encoding \
  /camera/camera/color/image_raw
~~~

Expect one publisher, a sustained frame rate, and rgb8 encoding. A topic
can appear because an adapter subscribes even when no camera publishes.
If the camera process says it is up but discovery or frames vanish, check
the process environment, duplicate camera launches, and USB kernel errors.
The observed robot briefly streamed about 12–15 frames/s locally but had
intermittent Fast DDS discovery before camera and adapter were kept on the
same host and domain.

Verify odometry separately:

~~~bash
ros2 topic info --no-daemon --spin-time 5 -v \
  /a200_0632/platform/odom/filtered
timeout 10 ros2 topic echo --once --field pose.pose \
  /a200_0632/platform/odom/filtered
~~~

Replace the odometry topic if this robot differs. The adapter does not read
the IMU directly. The optional Xsens branch in sensors.launch.py is disabled
by default and is not required for this integration. If using Xsens,
install its driver and identify its stable /dev/serial/by-id path with the
robot owner before setting launch_xsens:=true.

## 4. Start the adapter in observation mode

From the Husky, first confirm the Jetson service is reachable over Wi-Fi:

~~~bash
ip -4 route get JETSON_WIFI_IP
curl -fsS --max-time 5 http://JETSON_WIFI_IP:8765/api/status |
  python3 -m json.tool
~~~

In **Husky terminal 3**, run one adapter. Replace the three topic values
with those actually verified above:

~~~bash
source ~/ws_omnivla/local_ros_env.sh
python3 ~/ws_omnivla/ros_adapter.py \
  --api-url http://JETSON_WIFI_IP:8765 \
  --camera-topic /camera/camera/color/image_raw \
  --odom-topic /a200_0632/platform/odom/filtered \
  --cmd-topic /a200_0632/cmd_vel \
  --cmd-type twist_stamped \
  --actuation-mode observe
~~~

Keep this foreground process open. It creates **no velocity publisher** in
observe mode. Watch for HTTP errors. On the Jetson, /api/status should show
rising adapter.camera_rx_seq and frame_seq and fresh image_age_s and
odom_age_s. If the adapter receives images but the model does not, inspect
the HTTP listener and adapter log. Stop only our adapter with Ctrl+C.

## Drive mode

Only after [the observation checklist](../README.md#5-start-the-laptop-ui-and-verify-observation)
works, verify the command topic/type, twist_mux subscriber, joystick priority,
physical emergency stop, and Clearpath command timeout. Set
MODEL_ACTUATION_MODE=drive and recreate the Jetson model as described in the
main README. Stop the observe adapter with Ctrl+C and restart **one** adapter
with the same verified topics and --actuation-mode drive:

~~~bash
source ~/ws_omnivla/local_ros_env.sh
python3 ~/ws_omnivla/ros_adapter.py \
  --api-url http://JETSON_WIFI_IP:8765 \
  --camera-topic /camera/camera/color/image_raw \
  --odom-topic /a200_0632/platform/odom/filtered \
  --cmd-topic /a200_0632/cmd_vel \
  --cmd-type twist_stamped \
  --actuation-mode drive
~~~

The adapter now creates one TwistStamped publisher. Confirm the model status
reports adapter.actuation_enabled=true and cmd_subscribers>=1 before arming
from the laptop. The model and adapter both enforce freshness checks. A
dropout disarms and does not automatically resume. Keep a person at the
physical stop during movement tests. Ctrl+C on our adapter stops its process;
it does not stop Clearpath's base services.

## References

- [Clearpath robot installation](https://docs.clearpathrobotics.com/docs/ros/installation/robot/)
- [RealSense ROS installation](https://github.com/realsenseai/realsense-ros/blob/ros2-master/README.md#installation-on-ubuntu)
