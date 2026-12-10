"""HMI for the real arm, optionally with the micro-ROS agent.

    ros2 launch rrr_arm_hmi hmi.launch.py                 # agent started elsewhere
    ros2 launch rrr_arm_hmi hmi.launch.py agent:=true     # also start micro_ros_agent udp4 :8888
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ns = LaunchConfiguration("arm_namespace")
    return LaunchDescription([
        DeclareLaunchArgument("agent", default_value="false",
                              description="start the micro-ROS agent (package micro_ros_agent)"),
        DeclareLaunchArgument("agent_port", default_value="8888"),
        DeclareLaunchArgument("arm_namespace", default_value="rrr_arm"),
        DeclareLaunchArgument("image_topic", default_value="/vision/image_annotated"),
        DeclareLaunchArgument("fullscreen", default_value="false"),
        Node(
            package="micro_ros_agent", executable="micro_ros_agent", name="micro_ros_agent",
            arguments=["udp4", "--port", LaunchConfiguration("agent_port")],
            output="screen", condition=IfCondition(LaunchConfiguration("agent")),
        ),
        Node(
            package="rrr_arm_hmi", executable="hmi_node", name="rrr_arm_hmi", output="screen",
            parameters=[{
                "arm_namespace": ns,
                "image_topic": LaunchConfiguration("image_topic"),
                "fullscreen": LaunchConfiguration("fullscreen"),
            }],
        ),
    ])
