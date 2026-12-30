"""Camera / vision interface — the image-processing team plugs in here.

The HMI shows whatever arrives on the ``image_topic`` parameter
(default ``/vision/image_annotated``, sensor_msgs/Image, encodings rgb8 / bgr8 /
mono8). Until the vision node exists the panel shows "NO VIDEO SIGNAL".

Recommended vision node (separate package, by the vision team):
  subscribes  /camera/image_raw                (or opens the camera itself)
  runs        cv2.aruco detection + pose estimation + calibration
  publishes   /vision/image_annotated          sensor_msgs/Image (overlay drawn)
              /rrr_arm/goal_pose                geometry_msgs/Point [m]  or
              /rrr_arm/command                  std_msgs/String  ("MOVE x y z", "GRIP CLOSE")

Marker overlays in the HMI schematic: emit ``markers_ready`` from a subclass of
``FrameSource`` with ``Marker`` objects (positions in the arm base frame, mm).
"""
from __future__ import annotations

import time
from dataclasses import dataclass

from PyQt5.QtCore import QObject, QTimer, pyqtSignal
from PyQt5.QtGui import QImage


@dataclass
class Marker:
    id: int                 # ArUco ID (= product ID)
    x_mm: float             # position in the arm base frame
    y_mm: float
    theta_deg: float        # rotation about Z
    u_px: float = 0.0       # marker centre in the image (for overlay)
    v_px: float = 0.0
    corners_px: tuple = ()  # 4 (u, v) image corners, optional


class FrameSource(QObject):
    """Abstract video + detection source."""

    frame_ready = pyqtSignal(object)      # QImage
    markers_ready = pyqtSignal(list)      # list[Marker]
    status_changed = pyqtSignal(str)

    name = "base"

    def start(self):
        raise NotImplementedError

    def stop(self):
        raise NotImplementedError


class NullCameraSource(FrameSource):
    """No camera at all."""

    name = "none"

    def start(self):
        self.status_changed.emit("NOT INSTALLED")

    def stop(self):
        pass


class RosImageSource(FrameSource):
    """Shows sensor_msgs/Image frames from a ROS topic (best-effort QoS)."""

    TIMEOUT_S = 2.0

    def __init__(self, node, topic: str, parent=None):
        super().__init__(parent)
        self.node, self.topic = node, topic
        self.name = topic
        self._sub = None
        self._last = 0.0
        self._status = ""
        self._camera = ""                  # what camera_node says on /camera/status
        self._watch = QTimer(self, interval=500, timeout=self._check)

    def start(self):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
        from std_msgs.msg import String
        self._sub = self.node.create_subscription(Image, self.topic, self._on_image, qos_profile_sensor_data)
        self._status_sub = self.node.create_subscription(String, "/camera/status", self._on_camera, 10)
        self._watch.start()
        self._set_status("WAITING FOR TOPIC")

    def stop(self):
        self._watch.stop()
        if self._sub is not None:
            self.node.destroy_subscription(self._sub)
            self.node.destroy_subscription(self._status_sub)
            self._sub = None

    def _set_status(self, s: str):
        if s != self._status:
            self._status = s
            self.status_changed.emit(s)

    CAMERA_TEXT = {"NOT PLUGGED IN": "CAMERA NOT PLUGGED IN",
                   "OPENING": "CAMERA FOUND, OPENING…",
                   "NOT ANSWERING": "CAMERA NOT ANSWERING: unplug it, wait 5 s, plug it into another port"}

    def _on_camera(self, msg):
        self._camera = msg.data            # ROS thread; read by the Qt timer

    def _check(self):
        lost = not self._last or time.monotonic() - self._last > self.TIMEOUT_S
        if not lost:
            return
        cam = self.CAMERA_TEXT.get(self._camera)
        if cam:
            self._set_status(cam)
        elif self._last:
            self._set_status("STREAM LOST")
        if self._last:
            self._last = 0.0
            self.frame_ready.emit(None)

    def _on_image(self, msg):
        fmt = {"rgb8": (QImage.Format_RGB888, 3), "bgr8": (QImage.Format_BGR888, 3),
               "mono8": (QImage.Format_Grayscale8, 1)}.get(msg.encoding)
        if fmt is None:
            self._set_status(f"UNSUPPORTED ENCODING {msg.encoding}")
            return
        data = bytes(msg.data)
        img = QImage(data, msg.width, msg.height, msg.step, fmt[0]).copy()   # own the buffer
        self._last = time.monotonic()
        self._set_status("RUNNING")
        self.frame_ready.emit(img)
