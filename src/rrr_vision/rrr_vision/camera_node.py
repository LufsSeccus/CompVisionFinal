"""Overhead camera -> sensor_msgs/Image.

    ros2 run rrr_vision camera_node
    ros2 run rrr_vision camera_node --ros-args -p device:=/dev/video2

Parameters
  device   path (/dev/videoN) or part of the camera's name (default "1080P Web Camera");
           a name is looked up in /sys/class/video4linux, so the /dev number may change
           or a stream address from a phone app: rtsp://... or http://... (MJPEG). Streams are
           cropped and scaled to width x height, so the rest of the system sees the same size
  width, height, fourcc   capture mode, default 1280x720 MJPG
  topic    default /camera/image_raw (bgr8, sensor-data QoS like the HMI expects)
  publish_width   width of the published image, 0 = full size (default 480). Fast DDS sends
           local messages through shared memory only up to about 0.5 MB; bigger raw frames
           go over UDP and most are lost (1280x720: 3.5 of 23 fps arrived, 640x360: 5 fps,
           480x270 = 0.39 MB: all 25 fps). The camera still captures at full size.
  full_topic   full-size frames as JPEG (sensor_msgs/CompressedImage), default
           /camera/image_full/compressed: ~0.2 MB, so they arrive, and labels are ~2.7x larger
           than in the preview - the label detector and the photo capture tool read these
  full_fps     rate of full_topic (default 5, 0 = off; JPEG encoding costs CPU)
  jpeg_quality default 92
  autofocus    false (default): switch the webcam's autofocus off, so the lens values from
           lens_calib_node stay valid (refocusing changes the focal length); true = leave it on

Camera state on /camera/status (std_msgs/String, on every change and once a second; the HMI shows
it in the camera panel): RUNNING, NOT PLUGGED IN, OPENING, NOT ANSWERING. A watcher looks for the
device 4 times a second and opens it in a worker thread; a webcam that hangs (the USB timeouts
below block OpenCV for ever) is given up after STALL_S without a frame, reported at once, and
opened again when it is replugged.

The mode is set once, before the first frame, and never changed while streaming: the
project's cheap webcam crashed (USB timeouts, unplug needed) when modes were switched or when
it was asked for 640x480 or uncompressed YUYV.
"""
from __future__ import annotations

import os
import re
import threading
import time
from pathlib import Path

# RTSP over TCP (no smeared frames on weak Wi-Fi) and no read-ahead; read by OpenCV's FFmpeg
os.environ.setdefault("OPENCV_FFMPEG_CAPTURE_OPTIONS", "rtsp_transport;tcp|fflags;nobuffer")

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

WATCH_S = 0.25          # how often the watcher looks
STALL_S = 4.0           # no frame this long after opening / since the last one: hung
STALL_STREAM_S = 12.0   # phone streams take longer to start


def is_stream(spec: str) -> bool:
    return spec.lower().startswith(("rtsp://", "http://", "https://"))


def hide_login(text: str) -> str:
    """rtsp://user:password@host/... without the login, for the log."""
    return re.sub(r"//[^/@]*@", "//", text)


def fit_frame(frame, width: int, height: int):
    """Centre-crop to the wanted shape and scale to width x height."""
    h, w = frame.shape[:2]
    if (w, h) == (width, height):
        return frame
    cw, ch = min(w, round(h * width / height)), min(h, round(w * height / width))
    x, y = (w - cw) // 2, (h - ch) // 2
    return cv2.resize(frame[y:y + ch, x:x + cw], (width, height),
                      interpolation=cv2.INTER_AREA if cw > width else cv2.INTER_LINEAR)


def find_device(spec: str) -> str | None:
    """A stream address or '/dev/videoN' as given, or the capture device whose name contains
    spec."""
    if is_stream(spec):
        return spec
    if spec.startswith("/dev/"):
        return spec if Path(spec).exists() else None
    for d in sorted(Path("/sys/class/video4linux").glob("video*"), key=lambda p: int(p.name[5:])):
        try:
            name, index = (d / "name").read_text().strip(), int((d / "index").read_text())
        except (OSError, ValueError):
            continue
        if spec.lower() in name.lower() and index == 0:     # index 0 = image stream, 1 = metadata
            return f"/dev/{d.name}"
    return None


def device_id(dev: str):
    """Changes when the device is replugged (the /dev file is made again), even under the same name."""
    try:
        return dev, os.stat(dev).st_ctime_ns
    except OSError:
        return dev, None


class CameraNode(Node):
    def __init__(self):
        super().__init__("camera")
        self.declare_parameter("device", "1080P Web Camera")
        self.declare_parameter("width", 1280)
        self.declare_parameter("height", 720)
        self.declare_parameter("fourcc", "MJPG")
        self.declare_parameter("topic", "/camera/image_raw")
        self.declare_parameter("frame_id", "camera")
        self.declare_parameter("publish_width", 480)
        self.declare_parameter("full_topic", "/camera/image_full/compressed")
        self.declare_parameter("full_fps", 5.0)
        self.declare_parameter("jpeg_quality", 92)
        self.declare_parameter("autofocus", False)
        p = {n: self.get_parameter(n).value
             for n in ("device", "width", "height", "fourcc", "topic", "frame_id", "publish_width",
                       "full_topic", "full_fps", "jpeg_quality", "autofocus")}
        self.p = p
        self.pub = self.create_publisher(Image, p["topic"], qos_profile_sensor_data)
        self.full_pub = (self.create_publisher(CompressedImage, p["full_topic"], qos_profile_sensor_data)
                         if p["full_fps"] > 0 else None)
        self._full_next = 0.0
        self._stop = threading.Event()
        self._frames = 0
        self.status_pub = self.create_publisher(String, "/camera/status", 10)
        self._status, self._status_t = "", 0.0
        self._thread = threading.Thread(target=self._watch, daemon=True)
        self._thread.start()
        self.create_timer(5.0, self._report)

    def _open(self):
        dev = find_device(self.p["device"])
        if dev is None:
            return None
        cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if not cap.isOpened():
            self.get_logger().warn(f"cannot open {dev}, retrying", throttle_duration_sec=10)
            return None
        # set the whole mode before the first read; never change it afterwards
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.p["fourcc"]))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.p["width"])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.p["height"])
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.p["autofocus"]:              # a control, not a mode: safe before the first read
            off = cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
            self.get_logger().info(f"autofocus {'off' if off else 'cannot be switched off (fixed focus?)'}")
        got = int(cap.get(cv2.CAP_PROP_FOURCC)).to_bytes(4, "little").decode(errors="replace")
        self.get_logger().info(f"{dev}: {int(cap.get(3))}x{int(cap.get(4))} {got} -> {self.p['topic']}")
        return cap

    def _open_stream(self, url):
        cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG, [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 5000,
                                                     cv2.CAP_PROP_READ_TIMEOUT_MSEC, 8000])
        if not cap.isOpened():
            self.get_logger().warn(f"cannot open {hide_login(url)}: is the app streaming, and the "
                                   "phone on this network? retrying", throttle_duration_sec=10)
            return None
        w, h = int(cap.get(3)), int(cap.get(4))
        self.get_logger().info(f"{hide_login(url)}: {w}x{h}, used as "
                               f"{self.p['width']}x{self.p['height']} -> {self.p['topic']}")
        if h > w:
            self.get_logger().warn("the stream is upright: turn the phone (or the app) to landscape, "
                                   "most of the picture is being cropped")
        return cap

    def _say(self, status: str, log: str = "", error=False):
        """Publish the state (on change, and once a second so a late HMI gets it too)."""
        now = time.monotonic()
        if status != self._status and log:
            if error:                          # rclpy: one call site, one severity
                self.get_logger().error(log)
            else:
                self.get_logger().info(log)
        if status != self._status or now - self._status_t >= 1.0:
            self._status, self._status_t = status, now
            if rclpy.ok():
                self.status_pub.publish(String(data=status))

    def _watch(self):
        """Look for the device, run a capture worker, give up on a worker that hangs."""
        work, hung = None, None
        while not self._stop.is_set():
            dev = find_device(self.p["device"])
            stall = STALL_STREAM_S if is_stream(self.p["device"]) else STALL_S
            if work is not None and not work["thread"].is_alive():
                work = None                                    # ended by itself (unplugged, errors)
            if dev is None:
                hung = None
                if work is not None:
                    work["quit"].set()
                    work = None
                self._say("NOT PLUGGED IN", f"camera '{self.p['device']}' is not plugged in (looking 4x a second)")
            elif hung is not None and device_id(dev) == hung:
                self._say("NOT ANSWERING")                       # until it is replugged
            elif work is None:
                work = {"quit": threading.Event(), "t": time.monotonic(), "dev": dev}
                work["thread"] = threading.Thread(target=self._capture, args=(work,), daemon=True)
                work["thread"].start()
                self._say("OPENING", f"camera found at {hide_login(dev)}, opening")
            elif time.monotonic() - work["t"] > stall:
                work["quit"].set()                             # cannot be killed; it ends when unplugged
                hung, work = device_id(dev), None
                self._say("NOT ANSWERING",
                          f"camera at {hide_login(dev)} is plugged in but sends nothing for {stall:.0f} s "
                          "(USB timeout, see 'journalctl -k | grep uvc'). Unplug it, wait 5 s, plug it into "
                          "another port; it is opened again by itself" if not is_stream(dev) else
                          f"stream {hide_login(dev)} sends nothing: is the phone app streaming?", error=True)
            time.sleep(WATCH_S)
        if work is not None:
            work["quit"].set()

    def _capture(self, work):
        """Worker: open, then read and publish until told to quit or the camera fails."""
        cap = self._open_stream(work["dev"]) if is_stream(work["dev"]) else self._open()
        if cap is None:
            time.sleep(1.0)
            return
        failures = 0
        try:
            while not work["quit"].is_set() and not self._stop.is_set():
                ok, frame = cap.read()
                if not ok:
                    failures += 1
                    if failures >= 3:
                        self.get_logger().error("camera stopped sending frames; opening it again")
                        return
                    continue
                failures = 0
                if work["quit"].is_set() or self._stop.is_set() or not rclpy.ok():
                    return                              # shutting down: the publisher is gone
                work["t"] = time.monotonic()
                self._say("RUNNING", "camera running")
                if is_stream(self.p["device"]):
                    frame = fit_frame(frame, self.p["width"], self.p["height"])
                self._publish(frame)
        finally:
            cap.release()

    def _publish(self, frame):
        stamp = self.get_clock().now().to_msg()
        now = time.monotonic()
        if self.full_pub is not None and now >= self._full_next:
            self._full_next = now + 1.0 / self.p["full_fps"]
            ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, int(self.p["jpeg_quality"])])
            if ok:
                c = CompressedImage()
                c.header.stamp = stamp
                c.header.frame_id = self.p["frame_id"]
                c.format = "bgr8; jpeg compressed bgr8"
                c.data = jpg.tobytes()
                self.full_pub.publish(c)
        w = self.p["publish_width"]
        if 0 < w < frame.shape[1]:
            frame = cv2.resize(frame, (w, round(frame.shape[0] * w / frame.shape[1])), interpolation=cv2.INTER_AREA)
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = self.p["frame_id"]
        msg.height, msg.width = frame.shape[:2]
        msg.encoding = "bgr8"
        msg.step = msg.width * 3
        msg.data = frame.tobytes()
        self.pub.publish(msg)
        self._frames += 1

    def _report(self):
        if self._frames:
            self.get_logger().info(f"{self._frames / 5.0:.1f} fps", throttle_duration_sec=60)
        self._frames = 0

    def destroy_node(self):
        self._stop.set()
        self._thread.join(timeout=3.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
