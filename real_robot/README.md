# OmniVLA on the physical Husky A200

This is the real-robot path, separate from Isaac Sim and the simulation bridge.
It runs the **full** OmniVLA checkpoint on a Jetson AGX Orin 64 GB. The Husky
computer runs the D455 camera, filtered odometry, and a small ROS 2 adapter.
The laptop runs a local operator page and needs no ROS installation.

Validated lab setup: JetPack 6.2.1 / L4T R36.4.4, Clearpath ROS 2 Jazzy,
Husky A200, D455 color camera, and Ubuntu laptop. The observed ROS domain was
42. Topic names, command type, Wi-Fi addresses and robot safety behavior must
be checked on each installation.

~~~text
D455 + filtered odom -> Husky ROS adapter -- HTTP over HuskyWiFi -->
Jetson OmniVLA service -> bounded velocity decision -> Husky adapter -> cmd_vel
Laptop browser -> local UI -> SSH tunnel -> Jetson operator API
~~~

The camera and adapter run on the **same Husky computer**; only HTTP crosses
Wi-Fi. The Jetson operator API listens on 127.0.0.1:8765 and is reached through
SSH. A second listener on the Jetson's Wi-Fi IP accepts observations and status,
but not operator controls. That listener has no authentication: use a trusted
robot network and do not forward port 8765 from the router.

| Machine | Files | Purpose |
| --- | --- | --- |
| Jetson | [compose.jetson.yaml](compose.jetson.yaml), [model_service.py](jetson/model_service.py) | Load checkpoint once and run inference. |
| Husky | [sensors.launch.py](husky/launch/sensors.launch.py), [ros_adapter.py](husky/ros_adapter.py) | Publish color images, receive odometry, forward observations and optionally publish velocity. |
| Laptop | [app.py](laptop/app.py), [index.html](laptop/index.html) | Show camera, trajectory and pose goal; set goals and disarm. |

Weights, passwords, local IP settings and logs are not committed.

On a fresh Ubuntu laptop, install Git, SSH and rsync if needed, then clone
this branch. Run the laptop and file-copy commands below from that checkout:

~~~bash
sudo apt update
sudo apt install git openssh-client rsync python3
git clone --branch feature/omnivla-husky-real-robot \
  https://github.com/silviugrumazescu/HuskySimulator.git \
  ~/HuskySimulator
cd ~/HuskySimulator
~~~

## 1. Check the base Husky installation

This repository does not install the Clearpath OS, firmware, robot YAML, motor
driver, or platform services. If the Husky computer is genuinely blank, use
the [official Clearpath robot installation](https://docs.clearpathrobotics.com/docs/ros/installation/robot/)
and the robot owner's configuration first. Do not flash a shared robot just
to install OmniVLA. On the Husky:

~~~bash
test -f /etc/clearpath/setup.bash
source /etc/clearpath/setup.bash
echo "$ROS_DISTRO $ROS_DOMAIN_ID $RMW_IMPLEMENTATION"
ros2 topic list -t | grep -E 'platform/odom|cmd_vel'
~~~

The observed robot had /a200_0632/platform/odom/filtered and
/a200_0632/cmd_vel (geometry_msgs/msg/TwistStamped, subscribed by twist_mux).
Record the actual topics on the target robot before configuring the adapter.
The camera package and OmniVLA files can be absent at this point; the
[Husky install guide](husky/README.md) covers them. Xsens is optional for
OmniVLA; the adapter reads filtered odometry, not /imu/data directly.

## 2. Connect all three machines

Connect Husky, Jetson and laptop to HuskyWiFi. Keep the D455 plugged into the
Husky computer. USB-C from laptop to Jetson is optional for SSH and is a useful
backup; it is not the Husky data link. Discover the addresses:

~~~bash
# Husky
ip -br -4 addr
# Jetson
nmcli device status
ip -br -4 addr show wlP1p1s0
# Laptop
nmcli device status
ip -br -4 addr
~~~

Our Husky was 192.168.72.2 and Jetson Wi-Fi was 192.168.72.4; these are
**examples**, not fixed requirements. Reserve the Jetson Wi-Fi MAC in the
router's DHCP settings if a stable address is needed. The Jetson USB device
link is normally 192.168.55.1, a separate subnet. Follow the
[networking tutorial](NETWORKING.md) to join Wi-Fi, diagnose routes, SSH, VPN
and time problems. Both Husky and Jetson must be able to reach each other's
Wi-Fi IP. Wi-Fi client isolation on the access point prevents this topology.

## 3. Install on the Jetson

On a fresh Jetson, clone this branch:

~~~bash
git clone --branch feature/omnivla-husky-real-robot \
  https://github.com/silviugrumazescu/HuskySimulator.git \
  ~/OmniVLA-inference
cd ~/OmniVLA-inference
~~~

Follow [Jetson setup](../omnivla/JETSON.md) for initial device checks,
Docker/NVIDIA runtime validation, building omnivla:jetson-jp6 from
Dockerfile.jetson, and downloading the pinned full
NHirose/omnivla-original checkpoint into
omnivla/models/omnivla-original. The checkpoint is not in Git. The generic
desktop PyTorch image failed a CUDA BF16 operation on this Orin; use the
validated iGPU image with sm_87 support on the specified JetPack version.

Create a local environment file. Set MODEL_ROBOT_HOST to the Jetson's
**current HuskyWiFi IP**; set RUN_UID and RUN_GID from id -u/-g. Keep
MODEL_ACTUATION_MODE=observe for the first run.

~~~bash
cd ~/OmniVLA-inference
cp -n real_robot/jetson.env.example real_robot/jetson.env
id -u
id -g
ip -br -4 addr show wlP1p1s0
nano real_robot/jetson.env
docker compose --env-file real_robot/jetson.env \
  -f real_robot/compose.jetson.yaml config
docker compose --env-file real_robot/jetson.env \
  -f real_robot/compose.jetson.yaml up -d model
docker compose --env-file real_robot/jetson.env \
  -f real_robot/compose.jetson.yaml ps model
curl -fsS http://127.0.0.1:8765/api/status | python3 -m json.tool
~~~

The first start loads the model and can take tens of seconds. If curl refuses
immediately after startup, wait for a healthy container and inspect logs:

~~~bash
docker compose --env-file real_robot/jetson.env \
  -f real_robot/compose.jetson.yaml logs --tail=80 model
ss -ltn | grep 8765
~~~

Expect listeners on 127.0.0.1:8765 and the chosen Jetson Wi-Fi IP:8765.
If that IP changes, edit MODEL_ROBOT_HOST and recreate the model container.

## 4. Install and start the Husky adapter

Use the [Husky install guide](husky/README.md) to install or locate the
RealSense ROS package, copy real_robot/husky to ~/ws_omnivla, verify the
camera and odometry topics, and start the camera and adapter in separate
terminals. Start the adapter with --actuation-mode observe. Verify the Jetson
observation listener from the Husky:

~~~bash
curl -fsS http://JETSON_WIFI_IP:8765/api/status | python3 -m json.tool
~~~

The adapter sends the newest raw color frame at most every 0.2 s, together
with odometry received within 0.5 s. In observe mode it publishes no velocity
commands.

## 5. Start the laptop UI and verify observation

On the laptop, from a clone of this branch, keep this SSH tunnel open:

~~~bash
ssh -N -o ExitOnForwardFailure=yes \
  -L 8765:127.0.0.1:8765 orin@JETSON_USB_OR_WIFI_IP
~~~

Use 192.168.55.1 when the Jetson USB cable is connected; otherwise use its
HuskyWiFi IP. In another laptop terminal:

~~~bash
cd /path/to/HuskySimulator
python3 real_robot/laptop/app.py
~~~

Open http://127.0.0.1:8090/. Choose a language or relative pose goal and
press **Apply goal**. The UI should show the camera, eight predicted waypoints,
selected waypoint, and prediction time. Pose goals show a diamond in the same
plot, updated relative to the robot using odometry. **Enable motion** cannot
arm the model while it is in observe mode.

Check status on the Jetson:

~~~bash
curl -fsS http://127.0.0.1:8765/api/status |
  python3 -c 'import json,sys; s=json.load(sys.stdin); a=s.get("adapter") or {}; print({k:s.get(k) for k in ("frame_seq","image_age_s","odom","odom_age_s","prediction_seq","error")}); print({k:a.get(k) for k in ("camera_rx_seq","camera_rx_age_s","camera_sent_seq","cmd_subscribers")})'
~~~

frame_seq, camera_rx_seq and prediction_seq should rise after setting a goal;
image_age_s and odom_age_s should remain small. Diagnose a missing frame from
Husky camera publisher to local adapter to Jetson listener, in that order.
The [networking tutorial](NETWORKING.md) includes failure cases.

## 6. Enable motion after observation works

Confirm the actual command topic/type, twist_mux subscription, joystick
priority, command watchdog and physical emergency stop. Use an open test area.
Stop the observation adapter with Ctrl+C. On the Jetson set
MODEL_ACTUATION_MODE=drive in real_robot/jetson.env and recreate the model:

~~~bash
docker compose --env-file real_robot/jetson.env \
  -f real_robot/compose.jetson.yaml up -d --force-recreate model
curl -fsS http://127.0.0.1:8765/api/status | python3 -m json.tool
~~~

Restart the Husky adapter with the **verified** topics and
--actuation-mode drive; see [the exact command](husky/README.md#drive-mode).
The UI still starts disarmed. Apply a goal, wait for fresh predictions, and
press **Enable motion**. Press **Disable motion** to stop nonzero commands
while inference continues, or **STOP ROBOT + INFERENCE** to disarm and pause.
Changing a goal or losing any freshness/heartbeat condition disarms, and
motion never rearms automatically.

The prototype selects waypoint 5 of 8, scales model position by 0.1 m per
unit, converts it to forward/yaw velocity, and caps commands at 0.10 m/s and
0.25 rad/s. It does not follow all waypoints, avoid obstacles, or stop
automatically at a pose goal. A pose goal is fixed in the robot's odometry
frame when Apply goal is pressed and recalculated relative to the latest
odometry for each prediction. Disable motion when the test ends.

## Stop, update, and limits

Disable motion in the UI first. Stop our Husky adapter and camera with Ctrl+C
in their own terminals; keep Clearpath services running. On the Jetson:

~~~bash
cd ~/OmniVLA-inference
docker compose --env-file real_robot/jetson.env \
  -f real_robot/compose.jetson.yaml stop model
~~~

Stop the laptop UI and SSH tunnel with Ctrl+C. Before pulling newer code,
record local changes; ignored real_robot/jetson.env and model weights stay
local. A model_service.py or Compose change requires
docker compose up -d --force-recreate model. A Dockerfile.jetson or OmniVLA
source change requires rebuilding omnivla:jetson-jp6 first. Husky adapter
or launch changes must be copied again and their processes restarted.

This integration was exercised on one A200, Orin and D455, including observed
motion. A colleague still needs to verify camera orientation, odometry frame,
robot watchdog, network latency and model behavior on their robot. The shared
Wi-Fi observation API is intended only for a trusted lab network.
