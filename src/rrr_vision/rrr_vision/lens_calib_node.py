"""Camera model, part 1 and 2: the lens (checkerboard photos) and where the camera is (the same
board lying flat on the table at a measured spot). Result: ~/.ros/rrr_vision/camera.yaml.

    ros2 run rrr_vision lens_calib_node --ros-args -p square_mm:=25.0
    ros2 run rrr_vision lens_calib_node --ros-args -p square_mm:=25.0 -p board_x:=120.0 -p board_y:=-60.0

1. LENS. Hold the checkerboard under the camera in many ways: near the corners and edges of the
   picture, tilted up to ~40 deg in different directions, near and far. A view is kept by itself
   when the board is seen, sharp, and somewhere new (or press SPACE). From 12 views press C.
   Do not change the phone's zoom afterwards (the lens values belong to one zoom / resolution).
2. TABLE. With the ArUco paper lying at its measured spot (aruco_x / aruco_y: where the PAPER's
   corner nearest J1 is, arm frame; aruco_yaw: where the near edge points from it, 90 = to the
   arm's left), press P. The pattern starts aruco_margin_side along the near edge and
   aruco_margin_near in from it (default 9.5 / 14 = A4 with the grid centred; both 0 when
   measuring to the pattern itself). aruco_layout "grid" (default): 5 x 7 markers of
   aruco_marker_mm with aruco_gap_mm between, marker 0 in the far row (aruco_far_first);
   "charuco": the older sheet, 5 x 7 squares of aruco_square_mm with aruco_marker_mm markers in
   the white ones. camera_height_mm: your measured camera height, to cross-check. The RED circle and
   arrow show the corner and edge it assumes. Without the ChArUco paper in view, the checkerboard
   is used: lay it flat, RED arrow straight away from the arm (or set board_yaw), board_x /
   board_y = where the corner with the RED circle is. Check the drawn arm frame (the cross must
   sit on the base axis, the circles are 100/150/200 mm from it), S saves.

Keys  SPACE keep view   A auto-keep on/off   U drop last view   C calibrate lens
      H lens from the measured height instead (no checkerboard: ArUco paper in view and
        camera_height_mm set; centre in the middle, no distortion, focal length fitted)
      P place camera from the board on the table   S save   Q / Esc quit
square_mm (side of one square, measure it on the print!) only matters for step 2.
"""
from __future__ import annotations

import os
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

from rrr_vision.camera_model import (DEFAULT_PATH, CameraModel, CharucoLayout, GridLayout, board_to_world,
                                     calibrate_lens, find_board, focal_from_height, pose_from_board, pose_from_charuco)
from rrr_vision.markers import find_markers

WINDOW = "lens and camera position"
MIN_VIEWS = 12
SHOW_W = 1100


class LensCalibNode(Node):
    def __init__(self):
        super().__init__("lens_calib")
        for n, v in (("square_mm", 25.0), ("board_cols", 0), ("board_rows", 0), ("board_x", 0.0),
                     ("board_y", 0.0), ("board_yaw", 0.0), ("aruco_x", 26.0 if os.environ.get("RRR_ARM") == "so101" else 46.0),
                     ("aruco_y", -55.0 if os.environ.get("RRR_ARM") == "so101" else -65.0),
                     ("aruco_yaw", 90.0), ("aruco_layout", "grid"), ("aruco_marker_mm", 35.0),
                     ("aruco_gap_mm", 4.0), ("aruco_far_first", True), ("aruco_square_mm", 37.0),
                     ("aruco_margin_side", 9.5), ("aruco_margin_near", 14.0), ("camera_height_mm", 0.0),
                     ("output", str(DEFAULT_PATH)),
                     ("input_topic", "/camera/image_full/compressed")):
            self.declare_parameter(n, v)
        gp = self.p
        self.size = (gp("board_cols"), gp("board_rows")) if gp("board_cols") else None
        self.out = Path(gp("output")).expanduser()
        self.frame, self.gray, self.corners, self.aruco = None, None, None, []
        self.views, self.auto = [], True
        self.lens, self.model, self.msg = None, None, "Show the checkerboard to the camera"
        self.last_try = 0.0
        if self.out.exists():
            try:
                self.lens = CameraModel.load(self.out)
                self.msg = (f"Lens loaded from {self.out} ({self.lens.info.get('lens_rms_px', '?')} px). "
                            "Lay the board on the table and press P, or collect views and C for a new lens.")
            except Exception as e:
                self.get_logger().warn(f"cannot read {self.out}: {e}")
        self.create_subscription(CompressedImage, gp("input_topic"), self._on_frame, qos_profile_sensor_data)

    def p(self, name):
        return self.get_parameter(name).value

    def _on_frame(self, msg):
        f = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if f is not None:
            self.frame = f

    # ------------------------------------------------------------ finding and keeping views
    def look(self):
        if self.frame is None or time.monotonic() - self.last_try < 0.15:
            return
        self.last_try = time.monotonic()
        self.gray = cv2.cvtColor(self.frame, cv2.COLOR_BGR2GRAY)
        size, c = find_board(self.gray, self.size)
        if c is not None and self.size is None:
            self.size = size
            self.get_logger().info(f"board: {size[0]} x {size[1]} inner corners")
        self.corners = c
        lay = self.layout()
        self.aruco = find_markers(self.gray, [lay.dictionary])[1]
        if c is not None and self.auto and self._new_enough(c) and self._sharp(c):
            self.keep()

    def _sharp(self, c) -> bool:
        x0, y0 = np.int32(c.min(0))
        x1, y1 = np.int32(c.max(0))
        roi = self.gray[max(0, y0):y1, max(0, x0):x1]
        return roi.size > 0 and cv2.Laplacian(roi, cv2.CV_64F).var() > 60

    def _new_enough(self, c) -> bool:
        """Somewhere else in the picture, or a clearly different size or tilt, than every kept view."""
        def describe(k):
            w = np.linalg.norm(k[-1] - k[0])
            e = np.linalg.norm(k[self.size[0] - 1] - k[0]) / max(1.0, np.linalg.norm(k[-1] - k[-self.size[0]]))
            return np.r_[k.mean(0), w, 100 * e]
        d = describe(c)
        return all(np.linalg.norm(d[:2] - describe(k)[:2]) > 70 or abs(d[2] - describe(k)[2]) > 60
                   or abs(d[3] - describe(k)[3]) > 12 for k in self.views)

    def keep(self):
        if self.corners is None:
            self.msg = "No board in view"
            return
        self.views.append(self.corners.copy())
        self.msg = f"{len(self.views)} views" + ("" if len(self.views) >= MIN_VIEWS else
                                                 f" (C from {MIN_VIEWS}): cover the corners and tilt the board")

    def calibrate(self):
        if len(self.views) < MIN_VIEWS:
            self.msg = f"Need {MIN_VIEWS} views, have {len(self.views)}"
            return
        h, w = self.frame.shape[:2]
        r = calibrate_lens(self.views, self.size, self.p("square_mm"), (w, h))
        bad = [i + 1 for i, e in enumerate(r["each_px"]) if e > 3 * np.median(r["each_px"]) and e > 1.0]
        self.lens = CameraModel(r["K"], r["dist"], (w, h), info={
            "lens_rms_px": round(r["rms_px"], 3), "lens_views": len(self.views),
            "board": f"{self.size[0]}x{self.size[1]}", "lens_created": time.strftime("%Y-%m-%d %H:%M:%S")})
        self.model = None
        fx = r["K"][0, 0]
        tilted = sum(t >= 25 for t in r["tilt_deg"])
        sure = r["fx_std"] / fx <= 0.01 and tilted >= 4
        self.lens.info.update(lens_focal_std_px=round(r["fx_std"], 1), lens_views_tilted=tilted,
                              lens_focal_pinned=bool(sure))
        self.msg = (f"Lens: {r['rms_px']:.2f} px (good below 0.5), focal {fx:.0f} ± {r['fx_std']:.0f} px "
                    f"({100 * r['fx_std'] / fx:.1f} %), centre {r['K'][0, 2]:.0f},{r['K'][1, 2]:.0f}, "
                    f"{tilted} views tilted 25° or more (most {max(r['tilt_deg']):.0f}°)"
                    + (f". Blurry or moved views: {bad} - U drops the last ones" if bad else "")
                    + (". Now lay the ArUco paper on the table and press P." if sure else
                       ". FOCAL LENGTH NOT PINNED DOWN (want ± 1 % and 4+ tilted views): add views with the "
                       "board tilted 30-45° towards each side, then C again."))
        self.get_logger().info(self.msg)

    def layout(self):
        if self.p("aruco_layout") == "charuco":
            return CharucoLayout(square_mm=self.p("aruco_square_mm"), marker_mm=self.p("aruco_marker_mm"))
        return GridLayout(marker_mm=self.p("aruco_marker_mm"), gap_mm=self.p("aruco_gap_mm"),
                          far_first=self.p("aruco_far_first"))

    def place(self):
        if self.lens is None:
            self.msg = "Calibrate the lens first (C)"
            return
        if self.aruco:
            self.place_charuco()
            return
        if self.corners is None:
            self.msg = "The board must be in view, lying flat on the table"
            return
        sq, ox, oy, yaw = (self.p(n) for n in ("square_mm", "board_x", "board_y", "board_yaw"))
        best = None
        for flip in (False, True):            # which way the board's second axis points
            try:
                rv, tv, rms = pose_from_board(self.lens.K, self.lens.dist, self.corners, self.size, sq,
                                              (ox, oy), yaw, mirror=flip)
            except (ValueError, cv2.error):
                continue
            m = self.lens.placed_like(rv, tv)
            if m.centre[2] > 0 and (best is None or rms < best[1]):
                best = (m, rms, flip)
        if best is None:
            self.msg = "Cannot place the camera from this view"
            return
        m, rms, _ = best
        m.info.update(pose_from="board on the table", pose_rms_px=round(rms, 3), square_mm=sq,
                      board_origin_mm=[ox, oy], board_yaw_deg=yaw, pose_created=time.strftime("%Y-%m-%d %H:%M:%S"))
        self.model = m
        c = m.centre
        self.msg = (f"Camera at x {c[0]:.0f}  y {c[1]:.0f}  height {c[2]:.0f} mm, board fit {rms:.2f} px, "
                    f"{m.mm_per_px(20):.2f} mm/px on the blocks. Check the drawing, then S.")
        if not ox and not oy:
            self.msg = "board_x / board_y are 0 - set the measured corner position first. " + self.msg

    def lens_from_height(self):
        """H: no checkerboard - focal length from the ArUco paper and camera_height_mm."""
        h = self.p("camera_height_mm")
        if h <= 0:
            self.msg = "H needs your measured camera height: set camera_height_mm (lens to table, mm)"
            return
        if not self.aruco:
            self.msg = "H needs the ArUco paper in view"
            return
        lay, xy, yaw = self.layout(), self.pattern_corner(), self.p("aruco_yaw")
        size = (self.frame.shape[1], self.frame.shape[0])
        try:
            K, dist, rv, tv, rms, n = focal_from_height(self.aruco, lay, xy, yaw, size, h)
        except (ValueError, cv2.error) as e:
            self.msg = f"Cannot get the focal length from the height: {e}"
            return
        self.lens = CameraModel(K, dist, size, info={
            "lens_from": f"focal length from the ArUco paper and the measured height {h:g} mm "
                         "(centre in the middle, no distortion)",
            "lens_focal_pinned": True, "lens_created": time.strftime("%Y-%m-%d %H:%M:%S")})
        self.place_charuco()
        f = K[0, 0]
        fov = np.degrees(2 * np.arctan(size[0] / 2 / f))
        self.msg = (f"Focal length from the height: {f:.0f} px ({fov:.0f}° across; iPhone XR data sheet ~970 px "
                    f"without the video crop). " + self.msg)
        if rms > 2.0:
            self.msg += (f" The fit is poor ({rms:.1f} px): there is distortion left, or the paper is not flat - "
                         "the checkerboard lens (C) would be better.")

    def pattern_corner(self):
        """aruco_x / aruco_y are the PAPER's corner; the first marker starts aruco_margin_side
        along the near edge and aruco_margin_near in from it (both 0: measured to the pattern)."""
        yaw = np.radians(self.p("aruco_yaw"))
        a, b = self.p("aruco_margin_side"), -self.p("aruco_margin_near")      # board frame
        return (self.p("aruco_x") + a * np.cos(yaw) - b * np.sin(yaw),
                self.p("aruco_y") + a * np.sin(yaw) + b * np.cos(yaw))

    def place_charuco(self):
        lay, xy, yaw = self.layout(), self.pattern_corner(), self.p("aruco_yaw")
        try:
            rv, tv, rms, n = pose_from_charuco(self.lens.K, self.lens.dist, self.aruco, lay, xy, yaw)
        except (ValueError, cv2.error) as e:
            self.msg = f"Cannot place the camera from the ArUco paper: {e}"
            return
        m = self.lens.placed_like(rv, tv)
        m.info.update(pose_from="ArUco paper on the table", pose_rms_px=round(rms, 3), pose_markers=n,
                      aruco_paper=(f"grid {lay.cols}x{lay.rows} markers {lay.marker_mm:g} mm, gap {lay.gap_mm:g} mm"
                                   + (", marker 0 far" if lay.far_first else "")
                                   if isinstance(lay, GridLayout) else
                                   f"charuco {lay.cols}x{lay.rows} squares {lay.square_mm:g} mm, markers "
                                   f"{lay.marker_mm:g} mm") + f" {lay.dictionary}", board_origin_mm=[round(float(v), 2) for v in xy], board_yaw_deg=yaw,
                      paper_corner_mm=[self.p("aruco_x"), self.p("aruco_y")],
                      pose_created=time.strftime("%Y-%m-%d %H:%M:%S"))
        self.model = m
        c = m.centre
        self.msg = (f"ArUco paper, {n} markers: camera at x {c[0]:.0f}  y {c[1]:.0f}  height {c[2]:.0f} mm, fit "
                    f"{rms:.2f} px (good below 1), {m.mm_per_px(20):.2f} mm/px on the blocks. Check the drawing, then S.")
        if not self.lens.info.get("lens_focal_pinned", True):
            self.msg = ("LENS NOT TRUSTWORTHY (focal length not pinned down: add views tilted 30-45°, then C) - "
                        "do not save this. " + self.msg)
        h = self.p("camera_height_mm")
        if h <= 0 and not 100 < c[2] < 1200:
            self.msg += " That height cannot be right: the lens focal length is off."
        if h > 0 and abs(c[2] - h) > 0.05 * h:
            self.msg += (f" BUT you measured {h:.0f} mm: {100 * (c[2] / h - 1):+.0f} %. The lens focal length or "
                         "the marker size is off - redo the lens with more tilted views, or measure the markers.")

    def save(self):
        m = self.model or self.lens
        if m is None:
            self.msg = "Nothing to save yet"
            return
        m.save(self.out)
        self.msg = f"Saved {'lens + camera position' if m.placed else 'lens only'} to {self.out}"
        self.get_logger().info(self.msg)

    # ------------------------------------------------------------ drawing
    def draw(self):
        img = self.frame.copy()
        for k in self.views:
            for p in k[:: max(1, len(k) // 12)]:
                cv2.circle(img, tuple(np.int32(p)), 3, (0, 160, 255), -1)
        if self.corners is not None:
            cv2.drawChessboardCorners(img, self.size, self.corners.astype(np.float32).reshape(-1, 1, 2), True)
            o, x1 = self.corners[0], self.corners[self.size[0] - 1]
            cv2.circle(img, tuple(np.int32(o)), 14, (0, 0, 255), 3)
            cv2.arrowedLine(img, tuple(np.int32(o)), tuple(np.int32(o + (x1 - o) * 0.5)), (0, 0, 255), 4, tipLength=0.15)
        if self.aruco:
            for m in self.aruco:
                cv2.polylines(img, [np.int32(m["corners"])], True, (255, 200, 0), 2)
                cv2.putText(img, str(m["id"]), tuple(np.int32(m["corners"][0])), cv2.FONT_HERSHEY_SIMPLEX,
                            0.6, (255, 200, 0), 2)
        if self.model is not None:
            self._draw_arm_frame(img)
        s = SHOW_W / img.shape[1]
        img = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
        bar = np.full((64, img.shape[1], 3), 40, np.uint8)
        lines = [self.msg[i:i + 150] for i in range(0, len(self.msg), 150)][:2]
        lines.append(f"views {len(self.views)}  auto-keep {'ON' if self.auto else 'off'}  |  SPACE keep  A auto  U undo  "
                     "C lens  H lens from height  P place  S save  Q quit")
        for i, t in enumerate(lines[-3:]):
            cv2.putText(bar, t, (8, 18 + 20 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (235, 235, 235), 1, cv2.LINE_AA)
        return np.vstack([img, bar])

    def _draw_arm_frame(self, img):
        m, size = self.model, (img.shape[1], img.shape[0])
        P = lambda pts: [tuple(np.int32(q)) for q in m.to_px(pts, size)]
        for r in (100, 150, 200):
            a = np.radians(np.arange(-90, 91, 5))
            for z, col in ((0, (160, 160, 160)), (20, (80, 220, 80))):
                pts = P(np.c_[r * np.cos(a), r * np.sin(a), np.full(len(a), z)])
                cv2.polylines(img, [np.array(pts)], False, col, 1, cv2.LINE_AA)
        if self.model.info.get("pose_from", "").startswith("ArUco"):
            lay = self.layout()                          # the corner and top edge it assumed
            T = board_to_world(self.model.info["board_origin_mm"], self.model.info["board_yaw_deg"])
            paper = [*self.model.info.get("paper_corner_mm", T[:2, 3]), 0.0]
            c0, c1 = P([paper, np.r_[paper] + T[:3, 0] * lay.square_mm * 2])   # the corner you measured
            cv2.circle(img, c0, 14, (0, 0, 255), 3)
            cv2.arrowedLine(img, c0, c1, (0, 0, 255), 4, tipLength=0.15)
        o, x, y = P([[0, 0, 0], [60, 0, 0], [0, 60, 0]])
        cv2.arrowedLine(img, o, x, (0, 0, 255), 2)
        cv2.arrowedLine(img, o, y, (0, 255, 0), 2)
        cv2.drawMarker(img, o, (255, 255, 255), cv2.MARKER_CROSS, 30, 2)


def main():
    rclpy.init()
    node = LensCalibNode()
    cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            if node.frame is not None:
                node.look()
                cv2.imshow(WINDOW, node.draw())
            key = cv2.waitKey(15) & 0xFF
            if key in (ord("q"), ord("Q"), 27):
                break
            action = {ord(" "): node.keep, ord("c"): node.calibrate, ord("p"): node.place, ord("h"): node.lens_from_height,
                      ord("s"): node.save}.get(key | 0x20 if 65 <= key <= 90 else key)
            if action:
                action()
            elif key in (ord("a"), ord("A")):
                node.auto = not node.auto
            elif key in (ord("u"), ord("U")) and node.views:
                node.views.pop()
                node.msg = f"{len(node.views)} views"
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
