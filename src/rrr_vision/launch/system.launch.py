"""Everything at once: micro-ROS agent, camera, label reading and the HMI.

    ros2 launch rrr_vision system.launch.py                       # real arm, phone as camera
    ros2 launch rrr_vision system.launch.py camera:=webcam        # real arm, USB webcam
    ros2 launch rrr_vision system.launch.py sim:=true             # simulated arm instead

camera:= also takes /dev/videoN, part of a camera's name, or a stream address. With the phone, a
page with the QR code to scan opens in the browser. First join the arm's Wi-Fi: tools/arm.sh wifi
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

WEBCAM = "1080P Web Camera"
PHONE_PAGE = "http://127.0.0.1:8090"


def setup(context):
    get = lambda name: LaunchConfiguration(name).perform(context)
    sim, camera = get("sim").lower() == "true", get("camera")
    out = []
    if camera == "phone":
        server = Path(get("repo")).expanduser() / "tools/phone_camera/server.py"
        if not server.exists():
            raise RuntimeError(f"{server} not found: set repo:=<path of the repository>")
        out.append(ExecuteProcess(cmd=["python3", str(server), "--fps", get("phone_fps")], output="screen"))
        out.append(TimerAction(period=2.0, actions=[ExecuteProcess(cmd=["xdg-open", PHONE_PAGE], output="log")]))
        device = PHONE_PAGE + "/video"
    else:
        device = WEBCAM if camera == "webcam" else camera
    if not sim:
        out.append(Node(package="micro_ros_agent", executable="micro_ros_agent", name="micro_ros_agent",
                        arguments=["udp4", "--port", "8888"], output="screen"))
    launch_dir = os.path.join(get_package_share_directory("rrr_vision"), "launch")
    out.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "camera.launch.py")),
        launch_arguments={"device": device, "sim": str(sim).lower()}.items()))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("camera", default_value="phone",
                              description="phone, webcam, /dev/videoN, part of a camera name, or a stream address"),
        DeclareLaunchArgument("sim", default_value="false", description="simulated arm, no hardware"),
        DeclareLaunchArgument("phone_fps", default_value="10", description="most pictures per second from the phone"),
        DeclareLaunchArgument("repo", default_value="~/ros2_ws/src/CompVisionFinal"),
        OpaqueFunction(function=setup),
    ])
