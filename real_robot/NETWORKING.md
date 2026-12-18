# Network setup and troubleshooting

The deployed topology uses **HuskyWiFi for Husky ↔ Jetson HTTP**. The laptop
may use the same Wi-Fi for SSH, or its USB-C device link to the Jetson.
No ROS DDS traffic needs to cross between computers: camera, filtered odometry
and the adapter run together on the Husky. The laptop UI is local; it reaches
Jetson operator controls through an SSH tunnel.

~~~text
Husky Wi-Fi IP  <---- HuskyWiFi ---->  Jetson Wi-Fi IP
  camera, ROS adapter                 model observation API :8765
Laptop HuskyWiFi or USB-C ----------> Jetson SSH :22
Laptop browser :8090 -> SSH tunnel -> Jetson 127.0.0.1:8765
~~~

Our prior addresses were Husky 192.168.72.2, Jetson Wi-Fi 192.168.72.4,
laptop Wi-Fi 192.168.72.23, Jetson USB 192.168.55.1 and laptop USB
192.168.55.100. Only the USB device address is a Jetson default; treat
all others as examples and verify after every move or router change.

## Join HuskyWiFi

On the Jetson, identify its Wi-Fi interface and existing profiles:

~~~bash
nmcli device status
nmcli -f NAME,TYPE,DEVICE,AUTOCONNECT connection show
nmcli device wifi list ifname wlP1p1s0
~~~

If a HuskyWiFi profile already exists, reactivate it. Otherwise create it
without exposing the password in shell history:

~~~bash
sudo nmcli connection up HuskyWiFi ifname wlP1p1s0
~~~

If that says the profile does not exist, create it instead:

~~~bash
sudo nmcli --ask device wifi connect HuskyWiFi \
  ifname wlP1p1s0 name HuskyWiFi
~~~

Then enable reconnection on boot:

~~~bash
sudo nmcli connection modify HuskyWiFi connection.autoconnect yes
~~~

NetworkManager prompts for the password when creating the profile. Verify
the lease and route:

~~~bash
nmcli device status
ip -br -4 addr show wlP1p1s0
nmcli -f IP4.ADDRESS,IP4.GATEWAY,IP4.DNS device show wlP1p1s0
ip -4 route get 1.1.1.1
~~~

The Jetson Wi-Fi should have an address on the same subnet as the Husky.
For a stable address, prefer a **router DHCP reservation** for the Jetson
Wi-Fi MAC, rather than choosing an unverified static IP on the Jetson:

~~~bash
cat /sys/class/net/wlP1p1s0/address
~~~

After the router assigns the reserved address, put that address in
real_robot/jetson.env as MODEL_ROBOT_HOST and use it in the Husky adapter's
--api-url. If the Jetson's IP changes, recreate the model container so it
binds the new address. The laptop UI's SSH tunnel can use either the Wi-Fi
address or the USB device address.

On the Husky and laptop, use their normal Wi-Fi connection and inspect
ip -br -4 addr. Do not overwrite the robot owner's NetworkManager profiles.
The stock Clearpath robot may bring up its Wi-Fi automatically.

## USB-C backup for Jetson SSH

The AGX Orin developer kit's USB-C **device-mode** port is next to the
40-pin connector. With the Jetson powered separately, connecting that port
to the laptop creates a virtual Ethernet link. NVIDIA documents the Jetson's
usual address as 192.168.55.1. This is separate from HuskyWiFi.

On the laptop:

~~~bash
nmcli device status
ip -br -4 addr
ip -4 route get 192.168.55.1
ping -c 3 -W 2 192.168.55.1
ssh -o ConnectTimeout=5 orin@192.168.55.1
~~~

The USB Ethernet interface often has a generated name such as enx.... The
laptop commonly receives 192.168.55.100/24. That address belongs to the
**laptop**, not the Jetson: do not SSH to .100. If USB networking is absent,
check the cable, correct device-mode port, Jetson power, and nmcli device
status. The other Jetson USB-C port does not expose this virtual Ethernet
connection.

## Layer-by-layer connectivity check

Use actual Wi-Fi IPs in place of the placeholders:

~~~bash
# Jetson: check Wi-Fi, Husky reachability, and model listeners
ip -br -4 addr show wlP1p1s0
ip -4 route get HUSKY_WIFI_IP
ping -c 3 -W 2 HUSKY_WIFI_IP
ss -ltn | grep 8765
curl -fsS http://127.0.0.1:8765/api/status | python3 -m json.tool
curl -fsS http://JETSON_WIFI_IP:8765/api/status | python3 -m json.tool
~~~

~~~bash
# Husky: check its Wi-Fi path to the Jetson API
ip -br -4 addr
ip -4 route get JETSON_WIFI_IP
ping -c 3 -W 2 JETSON_WIFI_IP
curl -fsS --max-time 5 http://JETSON_WIFI_IP:8765/api/status |
  python3 -m json.tool
~~~

~~~bash
# Laptop: check access to both machines
ip -br -4 addr
ping -c 3 -W 2 HUSKY_WIFI_IP
ssh -o ConnectTimeout=5 robot@HUSKY_WIFI_IP
ssh -o ConnectTimeout=5 orin@JETSON_USB_OR_WIFI_IP
~~~

Ping success proves IP reachability, not that the model API or ROS camera
works. curl to the Jetson Wi-Fi address should return JSON. A successful
curl from Husky to Jetson followed by a rising adapter.camera_rx_seq and
frame_seq in /api/status proves the camera/adapter/HTTP path. Laptop
localhost:8765 is occupied by the SSH tunnel; localhost:8090 is the UI.

If ping fails between Wi-Fi clients even when both have addresses in the same
subnet, check the router's **client isolation / AP isolation** setting. If
ping works but curl is refused, check the model container's health, its
MODEL_ROBOT_HOST value, and ss -ltn. If curl times out, check routing and
firewall rules. Do not change the robot's Clearpath services to fix an
HTTP connection problem.

## Internet, DNS and device time

The Jetson needs Internet only for image/checkpoint download and updates.
The robot can run inference without Internet once everything is installed.
If the download fails, check in order:

~~~bash
ip -4 route get 1.1.1.1
ping -c 3 -W 2 1.1.1.1
getent ahostsv4 nvcr.io
date -Is
timedatectl status
curl -4 -I --connect-timeout 5 --max-time 15 https://nvcr.io/v2/
~~~

An HTTP **401 Unauthorized** from /v2/ is normal for the bare registry
endpoint and proves DNS, TCP, TLS and time are working. A TLS message saying
a certificate is not yet valid often means the Jetson clock reset to 1970.
Do not bypass TLS verification. Try network time synchronization first; if
the site blocks public NTP (UDP 123), obtain the UTC time from the laptop:

~~~bash
# Laptop: copy the resulting timestamp
date -u '+%Y-%m-%d %H:%M:%S'
# Jetson: paste that timestamp, then verify
sudo timedatectl set-ntp false
sudo date -u -s 'YYYY-MM-DD HH:MM:SS'
date -Is
~~~

This manual setting does not survive a bad RTC or every power cycle. Arrange
a reachable time source or fix the RTC with the device owner for long-term
operation. If the route to 1.1.1.1 unexpectedly uses the USB bridge l4tbr0,
check the Wi-Fi gateway/profile rather than changing the Husky adapter.

## Laptop VPN and SSH tunnel

A VPN can block local 192.168.x.x destinations even while the laptop has
the correct USB and Wi-Fi addresses. In our lab, Mullvad caused
"Destination Port Unreachable" and SSH failures on the USB link. The
[Mullvad LAN option](https://mullvad.net/en/help/how-use-mullvad-cli) is:

~~~bash
mullvad lan set allow
~~~

Use that only if local access through the VPN is intended; otherwise
disconnect the VPN while testing. Check ip -4 route get JETSON_IP and ping
again. Then start the tunnel:

~~~bash
ssh -N -o ExitOnForwardFailure=yes \
  -L 8765:127.0.0.1:8765 orin@JETSON_USB_OR_WIFI_IP
~~~

Leave this command open. In a separate terminal, check the tunnel with
curl -fsS http://127.0.0.1:8765/api/status. If port 8765 is already in
use on the laptop, inspect ss -ltnp before starting another tunnel. An
SSH tunnel failure is separate from Husky-to-Jetson HTTP reachability.

## References

- [NVIDIA AGX Orin USB device mode](https://docs.nvidia.com/jetson/agx-orin-devkit/user-guide/latest/howto.html)
- [NetworkManager nmcli reference](https://networkmanager.dev/docs/api/latest/nmcli.html)
- [Mullvad LAN access](https://mullvad.net/en/help/how-use-mullvad-cli)
