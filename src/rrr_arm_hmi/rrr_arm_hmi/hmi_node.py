"""ROS 2 node `rrr_arm_hmi`: the operator HMI.

    ros2 run rrr_arm_hmi hmi_node
    ros2 run rrr_arm_hmi hmi_node --ros-args -p arm_namespace:=rrr_arm -p fullscreen:=true

Parameters
  arm_namespace  (string, "rrr_arm")                 namespace of the arm topics
  image_topic    (string, "/vision/image_annotated")  sensor_msgs/Image shown in the camera panel
  fullscreen     (bool, false)                        operator-panel mode

The rclpy executor is spun from a Qt timer, so all ROS callbacks run in the
GUI thread (no locking needed in the widgets).
"""
from __future__ import annotations

import signal
import sys

import rclpy
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from . import config as C
from . import theme
from .arm_link import ArmLink
from .camera import RosImageSource
from .main_window import MainWindow


class HmiNode(Node):
    def __init__(self):
        super().__init__("rrr_arm_hmi")
        self.declare_parameter("arm_namespace", C.ARM_NAMESPACE)
        self.declare_parameter("image_topic", C.IMAGE_TOPIC)
        self.declare_parameter("fullscreen", False)


def main(args=None):
    rclpy.init(args=args)
    node = HmiNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setStyleSheet(theme.STYLESHEET)

    link = ArmLink(node, node.get_parameter("arm_namespace").value)
    camera = RosImageSource(node, node.get_parameter("image_topic").value)
    win = MainWindow(link, camera)
    win.showFullScreen() if node.get_parameter("fullscreen").value else win.show()

    def spin():
        # up to 5 callbacks per 10 ms tick = 500/s, far above the ~100/s we get
        for _ in range(5):
            if not rclpy.ok():
                app.quit()
                return
            executor.spin_once(timeout_sec=0)

    ros_timer = QTimer(interval=10, timeout=spin)
    ros_timer.start()
    signal.signal(signal.SIGINT, lambda *_: app.quit())    # Ctrl+C in the terminal

    try:
        app.exec_()
    finally:
        ros_timer.stop()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
