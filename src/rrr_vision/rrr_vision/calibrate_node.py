"""Calibrate the overhead camera against the arm: pixel -> (x, y) mm in base_link.

    ros2 run rrr_vision calibrate_node
    ros2 run rrr_vision calibrate_node --ros-args -p output:=/path/calibration.yaml

Put 6-9 blocks (20 mm) with a small dot sticker on top, spread over the arm's reach. For each:
  1. jog the arm tip onto the dot centre (HMI), press  R  to record the tip position;
  2. jog the arm up / away so the dot is visible, left-click the dot centre in the window.
The two halves can come in either order; a pair is stored when both are there.

Keys  R record tip   U undo   S save   G test move (then click a spot, Enter = send)
      Q / Esc quit
From 3 pairs on the fit is redrawn after each pair (affine or homography, whichever predicts
left-out points better): per-point error (mm) next to each dot, RMS, and the leave-one-out RMS (each point predicted without itself - the honest
number). The mouse position is shown in mm, and the arm's reach is drawn on the image.

The arm publishes /rrr_arm/tcp_pose in metres; everything here is in mm.
"""
from __future__ import annotations

import math
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from rrr_vision.table_map import ARM_MODEL, DEFAULT_PATH, MIN_POINTS, TableMap, best, reach_at

WINDOW = "calibrate"
REACH_MM = reach_at(20.0)        # at the block tops
HOVER_MM = 15.0                 # test moves stop this far above the label plane
GOOD_MM, OK_MM = 2.0, 4.0       # colour thresholds for errors


class CalibrateNode(Node):
    def __init__(self):
        super().__init__("calibrate")
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("arm_namespace", "rrr_arm")
        self.declare_parameter("output", str(DEFAULT_PATH))
        self.declare_parameter("zoom", 2.0)
        ns = self.get_parameter("arm_namespace").value.strip("/")
        self.output = self.get_parameter("output").value
        self.zoom = float(self.get_parameter("zoom").value)

        self.frame = None
        self.tcp = None                 # (x, y, z) mm
        self.tcp_time = 0.0
        self.pairs: list[dict] = []
        self.pending_tcp = None
        self.pending_px = None
        self.fit = None                 # (TableMap, errors dict)
        self.mouse = None
        self.goto_armed = False
        self.goto_target = None
        self.ping_until = 0.0
        self.saved_as = None

        self.create_subscription(Image, self.get_parameter("image_topic").value,
                                 self._on_image, qos_profile_sensor_data)
        self.create_subscription(PointStamped, f"/{ns}/tcp_pose", self._on_tcp,
                                 qos_profile_sensor_data)
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.cmd = self.create_publisher(String, f"/{ns}/command", reliable)

    # --- inputs --------------------------------------------------------------------------
    def _on_image(self, msg: Image):
        if msg.encoding not in ("bgr8", "rgb8"):
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step // 3, 3)[:, :msg.width]
        self.frame = img if msg.encoding == "bgr8" else img[:, :, ::-1]

    def _on_tcp(self, msg: PointStamped):
        p = msg.point
        self.tcp = (p.x * 1000.0, p.y * 1000.0, p.z * 1000.0)
        self.tcp_time = time.monotonic()

    def on_mouse(self, event, x, y, flags, _):
        if self.frame is None:
            return
        u, v = x / self.zoom, y / self.zoom
        if v >= self.frame.shape[0]:            # on the text bar
            self.mouse = None
            return
        self.mouse = (u, v)
        if event != cv2.EVENT_LBUTTONDOWN:
            return
        if self.goto_armed:
            if self.fit:
                xy = self.fit[0].to_mm([(u, v)])[0]
                self.goto_target = (float(xy[0]), float(xy[1]), self.fit[0].label_z_mm + HOVER_MM)
            self.goto_armed = False
            return
        self.pending_px = (u, v)
        self._complete()

    def record_tcp(self):
        if self.tcp is None or time.monotonic() - self.tcp_time > 1.0:
            self.get_logger().warn("no fresh /tcp_pose - is the arm connected?")
            return
        for i, p in enumerate(self.pairs):
            if math.hypot(p["x"] - self.tcp[0], p["y"] - self.tcp[1]) < 5.0:
                # hobby servos have no position feedback: tcp_pose is where the arm was
                # *commanded* to go, so pushing the arm by hand does not change it
                self.get_logger().warn(
                    f"tip ({self.tcp[0]:.1f}, {self.tcp[1]:.1f}) is where pair {i + 1} was - "
                    "move the arm with the HMI (jog/MOVE), not by hand; not recorded")
                return
        self.pending_tcp = self.tcp
        self._complete()

    def _complete(self):
        if self.pending_tcp is None or self.pending_px is None:
            return
        (x, y, z), (u, v) = self.pending_tcp, self.pending_px
        self.pairs.append({"u": u, "v": v, "x": x, "y": y, "z": z})
        self.pending_tcp = self.pending_px = None
        self.get_logger().info(f"pair {len(self.pairs)}: pixel ({u:.1f}, {v:.1f}) "
                               f"<- arm ({x:.1f}, {y:.1f}, {z:.1f}) mm")
        self._refit()

    def undo(self):
        if self.pending_tcp is not None or self.pending_px is not None:
            self.pending_tcp = self.pending_px = None
        elif self.pairs:
            self.pairs.pop()
        self._refit()

    def _refit(self):
        self.fit = None
        self.saved_as = None
        if len(self.pairs) < min(MIN_POINTS.values()) or self.frame is None:
            return
        try:
            px = np.array([[p["u"], p["v"]] for p in self.pairs])
            mm = np.array([[p["x"], p["y"]] for p in self.pairs])
            err = best(px, mm)
            h, w = self.frame.shape[:2]
            self.fit = (TableMap(err["H"], (w, h), float(np.mean([p["z"] for p in self.pairs])),
                                 list(self.pairs)), err)
        except ValueError as e:
            self.get_logger().warn(str(e))
            return
        loo = f", leave-one-out {err['loo_rms']:.2f}" if err["loo_rms"] is not None else ""
        self.get_logger().info(f"{err['model']} fit on {len(self.pairs)} pairs: RMS "
                               f"{err['rms']:.2f} mm, max {err['max']:.2f}{loo}")
        if err["loo_each"] is not None:
            worst = int(np.argmax(err["loo_each"]))
            self.get_logger().info(f"  worst predicted: pair {worst + 1} "
                                   f"({err['loo_each'][worst]:.1f} mm off when left out)")

    def save(self):
        if not self.fit:
            self.get_logger().warn("need at least 3 pairs before saving")
            return
        tm, err = self.fit
        tm.info = {"arm_model": ARM_MODEL, "model": err["model"], "rms_mm": round(err["rms"], 3), "max_mm": round(err["max"], 3),
                   "loo_rms_mm": None if err["loo_rms"] is None else round(err["loo_rms"], 3),
                   "image_topic": self.get_parameter("image_topic").value}
        zs = [p["z"] for p in self.pairs]
        if max(zs) - min(zs) > 5.0:
            self.get_logger().warn(f"tip heights spread {min(zs):.1f}..{max(zs):.1f} mm - "
                                   "were all dots on top of blocks?")
        self.saved_as = tm.save(self.output)
        self.get_logger().info(f"saved {self.saved_as}")

    def send_goto(self):
        if not self.goto_target:
            return
        x, y, z = self.goto_target
        self.cmd.publish(String(data=f"MOVE {x:.1f} {y:.1f} {z:.1f}"))
        self.get_logger().info(f"sent MOVE {x:.1f} {y:.1f} {z:.1f}")
        self.ping_until = time.monotonic() + 15.0
        self.goto_target = None

    def heartbeat(self):
        # the arm stops a motion when its host goes quiet; the HMI pings too, this covers
        # test moves sent while the HMI is closed
        if time.monotonic() < self.ping_until:
            self.cmd.publish(String(data="PING"))

    # --- drawing -------------------------------------------------------------------------
    def draw(self) -> np.ndarray:
        img = cv2.resize(self.frame, None, fx=self.zoom, fy=self.zoom,
                         interpolation=cv2.INTER_LINEAR)
        z = self.zoom
        P = lambda uv: (int(round(uv[0] * z)), int(round(uv[1] * z)))
        tm, err = self.fit if self.fit else (None, None)

        if tm is not None:
            # reach (front half, J1 is +-90 deg) and base axes, projected into the image
            ang = np.linspace(-math.pi / 2, math.pi / 2, 60)
            for r in (REACH_MM, REACH_MM * 0.5):
                pts = tm.to_px(np.stack([r * np.cos(ang), r * np.sin(ang)], 1))
                cv2.polylines(img, [np.int32(pts * z)], False, (200, 200, 200), 1, cv2.LINE_AA)
            o, ex, ey = tm.to_px([(0, 0), (40, 0), (0, 40)])
            cv2.arrowedLine(img, P(o), P(ex), (0, 0, 220), 2, tipLength=0.2)
            cv2.arrowedLine(img, P(o), P(ey), (0, 160, 0), 2, tipLength=0.2)
            cv2.putText(img, "x", P(ex), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 220), 1)
            cv2.putText(img, "y", P(ey), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 160, 0), 1)

        for i, p in enumerate(self.pairs):
            c = (255, 255, 255)
            label = str(i + 1)
            if err is not None:
                e = err["each"][i]
                c = (60, 180, 60) if e < GOOD_MM else (0, 200, 230) if e < OK_MM else (40, 40, 230)
                label += f" {e:.1f}"
            cv2.circle(img, P((p["u"], p["v"])), 6, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.circle(img, P((p["u"], p["v"])), 6, c, 2, cv2.LINE_AA)
            cv2.putText(img, label, (P((p["u"], p["v"]))[0] + 9, P((p["u"], p["v"]))[1] - 7),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(img, label, (P((p["u"], p["v"]))[0] + 9, P((p["u"], p["v"]))[1] - 7),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, c, 1, cv2.LINE_AA)
            if tm is not None:   # where the fit puts the arm's point: the error as a line
                q = tm.to_px([(p["x"], p["y"])])[0]
                cv2.line(img, P((p["u"], p["v"])), P(q), c, 1, cv2.LINE_AA)
        if self.pending_px is not None:
            cv2.drawMarker(img, P(self.pending_px), (255, 0, 255), cv2.MARKER_CROSS, 16, 2)
        if self.goto_target and tm is not None:
            cv2.drawMarker(img, P(tm.to_px([self.goto_target[:2]])[0]), (255, 0, 255),
                           cv2.MARKER_TILTED_CROSS, 18, 2)

        lines = []
        fresh = self.tcp is not None and time.monotonic() - self.tcp_time < 1.0
        lines.append("tip " + (f"x {self.tcp[0]:6.1f}  y {self.tcp[1]:6.1f}  z {self.tcp[2]:6.1f} mm"
                               if fresh else "--- (no /tcp_pose)"))
        pend = []
        if self.pending_tcp is not None:
            pend.append("tip recorded - now click the dot")
        if self.pending_px is not None:
            pend.append("dot clicked - now put the tip on it and press R")
        lines.append(f"pairs {len(self.pairs)}" + ("   " + "; ".join(pend) if pend else ""))
        if err is not None:
            loo = f"  leave-one-out {err['loo_rms']:.2f}" if err["loo_rms"] is not None else \
                "  (more pairs for leave-one-out)"
            lines.append(f"{err['model']}  RMS {err['rms']:.2f}  max {err['max']:.2f} mm{loo}")
        if tm is not None and self.mouse is not None:
            m = tm.to_mm([self.mouse])[0]
            lines.append(f"mouse  x {m[0]:6.1f}  y {m[1]:6.1f} mm")
        if self.goto_armed:
            lines.append("TEST MOVE: click a spot (Esc cancels)")
        elif self.goto_target:
            x, y, zz = self.goto_target
            lines.append(f"Enter = MOVE {x:.0f} {y:.0f} {zz:.0f}   Esc = cancel")
        elif self.saved_as:
            lines.append(f"saved {self.saved_as}")
        else:
            lines.append("R record tip  click dot  U undo  S save  G test move  Q quit")

        # text in a bar below the image (fixed 5 lines so the window never resizes), keeping the
        # whole image - and the arm's work area at its top - visible
        bar = np.full((8 + 20 * 5, img.shape[1], 3), 30, np.uint8)
        for i, t in enumerate(lines):
            cv2.putText(bar, t, (8, 20 + 20 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (235, 235, 235), 1, cv2.LINE_AA)
        return np.vstack([img, bar])


def main():
    rclpy.init()
    node = CalibrateNode()
    cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(WINDOW, node.on_mouse)
    last_ping = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            if node.frame is not None:
                cv2.imshow(WINDOW, node.draw())
            key = cv2.waitKey(15) & 0xFF
            if time.monotonic() - last_ping > 0.4:
                node.heartbeat()
                last_ping = time.monotonic()
            if key in (ord("q"), ord("Q")):
                break
            if key == 27:                       # Esc: cancel a test move, else quit
                if node.goto_armed or node.goto_target:
                    node.goto_armed, node.goto_target = False, None
                else:
                    break
            elif key in (ord("r"), ord("R"), ord(" ")):
                node.record_tcp()
            elif key in (ord("u"), ord("U")):
                node.undo()
            elif key in (ord("s"), ord("S")):
                node.save()
            elif key in (ord("g"), ord("G")):
                if node.fit:
                    node.goto_armed, node.goto_target = True, None
                else:
                    node.get_logger().warn("test moves need a fit (3+ pairs)")
            elif key in (13, 10):
                node.send_goto()
            if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1 and node.frame is not None:
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
