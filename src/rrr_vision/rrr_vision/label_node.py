"""Find the labels in the camera image, read them with the CNN, locate them for the arm.

    ros2 run rrr_vision label_node
    ros2 run rrr_vision label_node --ros-args -p model:=/path/model.onnx

Subscribes  /camera/image_full/compressed   full-size JPEG frames from camera_node
Publishes   /vision/labels            std_msgs/String, JSON list, one entry per label:
                {"label": "A", "confidence": 0.97, "top": [["A", 0.97], ...],
                 "frame": [1280, 720], "u": 633.1, "v": 236.4,   # px in the full frame
                 "x_mm": 81.2, "y_mm": -4.5,          # arm base frame (null without calibration)
                 "angle": 6.0,                       # deg, rectangle in the image
                 "angle_arm": 12.0,                  # deg mod 90, block edge in the arm frame
                 "side_px": 75.0}
            /vision/image_annotated   sensor_msgs/Image (bgr8, publish_width wide): boxes and
                                      readings, shown by the HMI's camera panel

Parameters
  model           CNN (ONNX), default training/runs/v2/model.onnx in the repo
  rotations       read each label at this many angles and average (default 16, 1 = off)
  camera          camera model from lens_calib_node / the HMI arm check (default
                  ~/.ros/rrr_vision/camera.yaml). When it has a camera position, x/y come from it:
                  the ray through the label centre meets the plane z = label_z, right for any
                  place in the picture and any block height. Else the table map is used:
  calibration     table map from calibrate_node / automatic calibration (default
                  ~/.ros/rrr_vision/calibration.yaml), for x/y in mm on its own plane only
  label_z         height of the label tops in mm (default 20 = block height)
  side_px         expected label side in full-frame pixels (default 100; 60 to 150 px are
                  accepted: 72-91 px with the webcam, 77-132 px with the phone)
  side_from_calibration   derive side_px from label_mm and the calibration's scale instead
                  (default false: needs a good calibration)
  label_mm        label side in mm (default 20)
  min_confidence  readings below this are drawn as "?" (default 0.8; the sorter decides)
"""
from __future__ import annotations

import json
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from rrr_vision.cnn import DEFAULT_MODEL, Cnn
from rrr_vision.labels import find_labels
from rrr_vision.camera_model import DEFAULT_PATH as CAMERA_PATH, CameraModel
from rrr_vision.table_map import ARM_MODEL, DEFAULT_PATH, TableMap


class PlaneMap:
    """The camera model on one plane, with the same to_mm() as a TableMap."""

    def __init__(self, cam: CameraModel, z_mm: float):
        self.cam, self.z = cam, z_mm

    def to_mm(self, uv, image_size=None):
        return self.cam.to_plane(uv, self.z, image_size)


def draw(frame, labels, readings, min_conf, rejects=()):
    vis = frame.copy()
    for r in rejects:
        cv2.drawContours(vis, [np.int32(r["corners"])], -1, (90, 90, 90), 1)
    for lbl, rd in zip(labels, readings):
        sure = rd is not None and rd["confidence"] >= min_conf
        color = (60, 200, 60) if sure else (0, 200, 230)
        cv2.drawContours(vis, [np.int32(lbl.corners)], -1, color, 3)
        text = "empty" if rd is None else (f"{rd['label']} {rd['confidence']:.2f}" if sure
                                           else f"? {rd['label']} {rd['confidence']:.2f}")
        org = (int(lbl.corners[:, 0].min()), int(lbl.corners[:, 1].min()) - 8)
        cv2.putText(vis, text, org, cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 0), 5, cv2.LINE_AA)
        cv2.putText(vis, text, org, cv2.FONT_HERSHEY_SIMPLEX, 1.0, color, 2, cv2.LINE_AA)
    return vis


class LabelNode(Node):
    def __init__(self):
        super().__init__("labels")
        self.declare_parameter("model", str(DEFAULT_MODEL))
        self.declare_parameter("rotations", 16)
        self.declare_parameter("calibration", str(DEFAULT_PATH))
        self.declare_parameter("camera", str(CAMERA_PATH))
        self.declare_parameter("label_z", 20.0)
        self.declare_parameter("label_mm", 20.0)
        self.declare_parameter("side_px", 100.0)
        self.declare_parameter("side_from_calibration", False)
        self.declare_parameter("min_confidence", 0.8)
        self.declare_parameter("input_topic", "/camera/image_full/compressed")
        self.declare_parameter("publish_width", 480)
        gp = lambda n: self.get_parameter(n).value
        self.cnn = Cnn(gp("model"), gp("rotations"))
        self.min_conf = float(gp("min_confidence"))
        self.publish_width = int(gp("publish_width"))
        self.label_mm = float(gp("label_mm"))
        self.side_px_default = float(gp("side_px"))
        self.side_from_cal = bool(gp("side_from_calibration"))
        self.map, self.table, self.plane = None, None, None
        self.label_z = float(gp("label_z"))
        self.cal_path, self.cal_stamp = Path(gp("calibration")).expanduser(), -1
        self.cam_path, self.cam_stamp = Path(gp("camera")).expanduser(), -1
        self._load_calibration()
        self.create_timer(1.0, self._load_calibration)      # picks up a new calibration by itself
        self.get_logger().info(f"CNN {self.cnn.path}")
        self.pub_labels = self.create_publisher(String, "/vision/labels", 10)
        self.pub_image = self.create_publisher(Image, "/vision/image_annotated", qos_profile_sensor_data)
        self.create_subscription(CompressedImage, gp("input_topic"), self._on_frame,
                                 qos_profile_sensor_data)
        self._times = []

    def _load_calibration(self):
        """Load the camera model / table map when a file is new or has changed. The camera model
        wins when it has a camera position."""
        self._load_camera()
        self._load_table()
        was = self.map
        self.map = self.plane or self.table
        if self.map is not was:
            what = ("camera model" if self.map is self.plane else "table map" if self.map else "nothing")
            self.get_logger().info(f"label positions from: {what}")

    def _load_camera(self):
        stamp = self.cam_path.stat().st_mtime_ns if self.cam_path.exists() else 0
        if stamp == self.cam_stamp:
            return
        self.cam_stamp, self.plane = stamp, None
        if not stamp:
            return
        try:
            cam = CameraModel.load(self.cam_path)
        except Exception as e:
            self.get_logger().warn(f"cannot read {self.cam_path} ({e}), trying again")
            self.cam_stamp = -1
            return
        if not cam.placed:
            self.get_logger().info(f"{self.cam_path}: lens only, no camera position yet")
            return
        model = cam.info.get("arm_model")
        if model is not None and model != ARM_MODEL:      # placed by the arm: its mm need that geometry
            self.get_logger().error(f"{self.cam_path} was placed with another arm geometry ({model}, now "
                                    f"{ARM_MODEL}): not used")
            return
        self.plane = PlaneMap(cam, self.label_z)
        c = cam.centre
        self.get_logger().info(f"camera model {self.cam_path} ({cam.info.get('pose_from')}): camera at "
                               f"{c[0]:.0f}, {c[1]:.0f}, {c[2]:.0f} mm; labels at z {self.label_z:g}")

    def _load_table(self):
        stamp = self.cal_path.stat().st_mtime_ns if self.cal_path.exists() else 0
        if stamp == self.cal_stamp:
            return
        self.cal_stamp, self.table = stamp, None
        if not stamp:
            self.get_logger().warn(f"no calibration at {self.cal_path}")
            return
        try:
            m = TableMap.load(self.cal_path)
        except Exception as e:                              # e.g. read while it was being written
            self.get_logger().warn(f"cannot read {self.cal_path} ({e}), trying again")
            self.cal_stamp = -1
            return
        if m.info.get("arm_model") != ARM_MODEL:
            self.get_logger().error(
                f"this calibration was made with another arm geometry "
                f"({m.info.get('arm_model', 'before the platform/gripper lengths')}, now {ARM_MODEL}): "
                "its mm are wrong. Labels get pixels only - calibrate again")
            return
        self.table = m
        self.get_logger().info(f"calibration {self.cal_path} ({m.info.get('model', 'homography')}, "
                               f"leave-one-out {m.info.get('loo_rms_mm')} mm)")

    def side_px(self, size) -> float:
        """Expected label side in pixels of a frame of this size: from the calibration's scale
        at the image centre, else the parameter. Always from a placed camera model: a fixed
        size breaks whenever the camera moves (labels were ~100 px, at 350 mm they are ~60)."""
        if self.map is None or not (self.side_from_cal or self.map is self.plane):
            return self.side_px_default
        w, h = size
        c = np.array([[w / 2, h / 2], [w / 2 + 50, h / 2], [w / 2, h / 2 + 50]])
        mm = self.map.to_mm(c, (w, h))
        mm_per_px = (np.linalg.norm(mm[1] - mm[0]) + np.linalg.norm(mm[2] - mm[0])) / 100.0
        return self.label_mm / mm_per_px if mm_per_px > 0 else self.side_px_default

    def _right_size(self, lbl, size) -> bool:
        """With a placed camera: the label's sides, measured in mm on the label plane, must be about
        label_mm (20): 16-24 mm. Other bright squares (paper scraps, glare, parts) mostly fail."""
        if self.map is None or self.map is not self.plane:
            return True
        c = self.plane.to_mm(np.asarray(lbl.corners, float), size)
        sides = [float(np.linalg.norm(c[i] - c[(i + 1) % 4])) for i in range(4)]
        return 0.8 * self.label_mm <= min(sides) and max(sides) <= 1.2 * self.label_mm

    def _on_frame(self, msg: CompressedImage):
        t0 = time.monotonic()
        frame = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            return
        h, w = frame.shape[:2]
        labels, rejects = find_labels(frame, self.side_px((w, h)), with_rejects=True)
        labels = [l for l in labels if self._right_size(l, (w, h))]
        glyphs = [l.glyph28 for l in labels if l.glyph28 is not None]
        probs = iter(self.cnn.probabilities(glyphs)) if glyphs else iter(())
        readings, out = [], []
        for lbl in labels:
            rd = None
            if lbl.glyph28 is not None:
                p = next(probs)
                order = np.argsort(-p)
                rd = {"label": self.cnn.classes[order[0]], "confidence": round(float(p[order[0]]), 4),
                      "top": [[self.cnn.classes[i], round(float(p[i]), 4)] for i in order[:3]]}
            readings.append(rd)
            xy, ang_arm = (None, None), None
            if self.map is not None:
                # centre, and one paper edge, in the arm frame: the block's rotation there
                # (mod 90: a square looks the same every quarter turn)
                c0 = self.map.to_mm([lbl.center, *lbl.corners[:2]], (w, h))
                xy = c0[0]
                e = c0[2] - c0[1]
                ang_arm = float(np.degrees(np.arctan2(e[1], e[0])) % 90.0)
            out.append({**(rd or {"label": None, "confidence": 0.0, "top": []}),
                        "frame": [w, h], "u": round(lbl.center[0], 1), "v": round(lbl.center[1], 1),
                        "x_mm": None if xy[0] is None else round(float(xy[0]), 1),
                        "y_mm": None if xy[1] is None else round(float(xy[1]), 1),
                        "angle": round(lbl.angle, 1),
                        "angle_arm": None if ang_arm is None else round(ang_arm, 1),
                        "side_px": round(float(min(lbl.size)), 1)})
        self.pub_labels.publish(String(data=json.dumps(out)))

        if self.pub_image.get_subscription_count():
            vis = draw(frame, labels, readings, self.min_conf, rejects)
            if 0 < self.publish_width < w:
                vis = cv2.resize(vis, (self.publish_width, round(h * self.publish_width / w)),
                                 interpolation=cv2.INTER_AREA)
            img = Image()
            img.header = msg.header
            img.height, img.width = vis.shape[:2]
            img.encoding, img.step = "bgr8", vis.shape[1] * 3
            img.data = vis.tobytes()
            self.pub_image.publish(img)

        self._times.append(time.monotonic() - t0)
        if len(self._times) >= 50:
            self.get_logger().info(f"{np.mean(self._times) * 1000:.0f} ms per frame, "
                                   f"{len(labels)} labels in the last")
            self._times.clear()


def main(args=None):
    rclpy.init(args=args)
    node = LabelNode()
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
