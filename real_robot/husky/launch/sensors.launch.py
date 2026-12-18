"""Start the Husky's RealSense color camera and Xsens MTi IMU drivers.

Launch directly by path; this file is not a ROS package. The Xsens port must
be specified explicitly so the driver cannot select another USB serial device.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _is_enabled(context, argument):
    value = LaunchConfiguration(argument).perform(context).strip().lower()
    if value not in {"true", "false", "1", "0", "yes", "no"}:
        raise RuntimeError(f"{argument} must be true or false, got {value!r}")
    return value in {"true", "1", "yes"}


def _start_sensors(context):
    actions = []

    if _is_enabled(context, "launch_realsense"):
        camera_launch = Path(get_package_share_directory("realsense2_camera")) / "launch" / "rs_launch.py"
        if not camera_launch.is_file():
            raise RuntimeError(f"RealSense launch file is missing: {camera_launch}")
        camera_arguments = {
            "camera_namespace": LaunchConfiguration("realsense_namespace"),
            "camera_name": LaunchConfiguration("realsense_name"),
            "base_frame_id": "link",
            "publish_tf": "true",
            "enable_color": "true",
            "rgb_camera.color_profile": "1280x720x15",
            "enable_depth": "false",
            "enable_infra1": "false",
            "enable_infra2": "false",
            "align_depth.enable": "false",
            "pointcloud.enable": "false",
            "enable_gyro": "false",
            "enable_accel": "false",
        }
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(camera_launch)),
                launch_arguments=camera_arguments.items(),
            )
        )

    if _is_enabled(context, "launch_xsens"):
        port_name = LaunchConfiguration("xsens_port").perform(context).strip()
        if not port_name:
            raise RuntimeError("Set xsens_port to the Xsens /dev/serial/by-id/... path")
        port = Path(port_name).expanduser()
        if not port.is_absolute() or not port.is_char_device():
            raise RuntimeError(f"xsens_port must name an existing serial device: {port}")

        config_name = LaunchConfiguration("xsens_config_file").perform(context).strip()
        if config_name:
            config_file = Path(config_name).expanduser()
        else:
            config_file = Path(get_package_share_directory("xsens_mti_ros2_driver")) / "param" / "xsens_mti_node.yaml"
        if not config_file.is_file():
            raise RuntimeError(f"Xsens parameter file is missing: {config_file}")

        actions.append(
            Node(
                package="xsens_mti_ros2_driver",
                executable="xsens_mti_node",
                name="xsens_mti_node",
                output="screen",
                parameters=[
                    str(config_file),
                    {
                        "frame_id": "imu_link",
                        "pub_transform": False,
                        "scan_for_devices": False,
                        "port": str(port),
                        "baudrate": 921600,
                        "config_baudrate": 0,
                    },
                ],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("launch_realsense", default_value="true"),
            DeclareLaunchArgument("launch_xsens", default_value="false"),
            DeclareLaunchArgument("realsense_namespace", default_value="camera"),
            DeclareLaunchArgument("realsense_name", default_value="camera"),
            DeclareLaunchArgument("xsens_port", default_value=""),
            DeclareLaunchArgument("xsens_config_file", default_value=""),
            OpaqueFunction(function=_start_sensors),
        ]
    )
