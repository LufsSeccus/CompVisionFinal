"""Simulated arm + HMI, no hardware needed.

    ros2 launch rrr_arm_hmi sim.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="rrr_arm_hmi", executable="arm_sim_node", output="screen"),
        Node(package="rrr_arm_hmi", executable="hmi_node", name="rrr_arm_hmi", output="screen"),
    ])
