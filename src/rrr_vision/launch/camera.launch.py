"""Overhead camera, shown in the HMI's camera panel.

    ros2 launch rrr_vision camera.launch.py                  # camera + HMI (real arm)
    ros2 launch rrr_vision camera.launch.py sim:=true        # camera + HMI + simulated arm
    ros2 launch rrr_vision camera.launch.py hmi:=false       # camera only
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    topic = LaunchConfiguration("topic")
    return LaunchDescription([
        DeclareLaunchArgument("device", default_value="1080P Web Camera",
                              description="/dev/videoN or part of the camera name"),
        DeclareLaunchArgument("topic", default_value="/camera/image_raw"),
        DeclareLaunchArgument("publish_width", default_value="480",
                              description="width of the published image (0 = full 1280); "
                                          "over ~0.5 MB per frame most frames are lost"),
        DeclareLaunchArgument("hmi", default_value="true"),
        DeclareLaunchArgument("sim", default_value="false", description="also start the simulated arm"),
        Node(package="rrr_vision", executable="camera_node", name="camera", output="screen",
             parameters=[{"device": LaunchConfiguration("device"), "topic": topic,
                          "publish_width": LaunchConfiguration("publish_width")}]),
        Node(package="rrr_arm_hmi", executable="arm_sim_node", output="screen",
             condition=IfCondition(LaunchConfiguration("sim"))),
        Node(package="rrr_arm_hmi", executable="hmi_node", name="rrr_arm_hmi", output="screen",
             parameters=[{"image_topic": topic}], condition=IfCondition(LaunchConfiguration("hmi"))),
    ])
