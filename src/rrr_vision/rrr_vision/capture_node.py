"""Collect real camera photos of labels for CNN v2 (the camera version of the tablet tool).

    ros2 run rrr_vision capture_node --ros-args -p writer:=lufs
    ros2 run rrr_vision capture_node --ros-args -p data_dir:=~/handwriting_data -p writer:=anna

The window shows the camera with every detected label boxed and the CNN's current reading.
Point at a label with the mouse (the nearest one is selected; a single label is selected
anyway) and press its class:

    1 2 3 4 A B C   save the selected label as that class
    X               save it as "none" (not a label: blank paper, scribble, half-covered ...)
    M               toggle ALL mode: the key saves every label in view with that class
    U               undo the last save          Q / Esc   quit

Saved per label (same layout as the tablet data, so training can read both):
    <data_dir>/camera/raw/<class>/<time>_<writer>.png     128x128 colour, straightened label
    <data_dir>/camera/mnist/<class>/<time>_<writer>.png   28x28 CNN input (labels.glyph28)
The raw image is kept so the preprocessing can change later without new photos.

The same label is not saved twice until it has moved (15 px) or turned (10 deg): identical
photos would end up on both sides of the train/validation split and inflate the score.
Move, turn and swap the labels between saves; vary position, angle and the writer.
"""
from __future__ import annotations

import math
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

from rrr_vision.cnn import DEFAULT_MODEL, Cnn
from rrr_vision.labels import find_labels

WINDOW = "label capture"
CLASSES = ["1", "2", "3", "4", "A", "B", "C", "none"]
KEYS = {ord(c.lower()): c for c in "1234ABC"} | {ord(c): c for c in "ABC"} | {ord("x"): "none",
                                                                             ord("X"): "none"}
MOVE_PX, TURN_DEG = 15.0, 10.0
PANEL_W = 300


def check_name(value: str) -> str:
    import re
    if not re.fullmatch(r"[\w-]{1,32}", value or ""):
        raise ValueError(f"writer {value!r}: use 1-32 letters, digits, _ or -")
    return value


class CaptureNode(Node):
    def __init__(self):
        super().__init__("label_capture")
        self.declare_parameter("data_dir", "~/handwriting_data")
        self.declare_parameter("writer", "anon")
        self.declare_parameter("model", str(DEFAULT_MODEL))
        self.declare_parameter("rotations", 16)
        self.declare_parameter("side_px", 100.0)
        self.declare_parameter("input_topic", "/camera/image_full/compressed")
        self.declare_parameter("scale", 0.75)
        gp = lambda n: self.get_parameter(n).value
        self.root = Path(gp("data_dir")).expanduser() / "camera"
        self.writer = check_name(gp("writer"))
        self.side_px = float(gp("side_px"))
        self.scale = float(gp("scale"))
        self.cnn = Cnn(gp("model"), gp("rotations"))
        self.frame = None
        self.labels = []
        self.readings = []
        self.mouse = None
        self.all_mode = False
        self.history = []            # saved (paths, label) for undo
        self.saved_at = []           # (u, v, angle) of everything saved this session
        self.message = ("", 0.0)
        self.counts = self._count()
        self.create_subscription(CompressedImage, gp("input_topic"), self._on_frame,
                                 qos_profile_sensor_data)
        self.get_logger().info(f"saving to {self.root} as writer '{self.writer}'")

    def _count(self) -> dict:
        return {c: len(list((self.root / "mnist" / c).glob("*.png"))) for c in CLASSES}

    def _on_frame(self, msg: CompressedImage):
        frame = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            return
        labels = find_labels(frame, self.side_px)
        glyphs = [l.glyph28 for l in labels if l.glyph28 is not None]
        probs = iter(self.cnn.probabilities(glyphs)) if glyphs else iter(())
        readings = []
        for l in labels:
            if l.glyph28 is None:
                readings.append(None)
                continue
            p = next(probs)
            k = int(np.argmax(p))
            readings.append((self.cnn.classes[k], float(p[k])))
        self.frame, self.labels, self.readings = frame, labels, readings

    # --- selection and saving -------------------------------------------------------------
    def selected(self) -> list[int]:
        if not self.labels:
            return []
        if self.all_mode:
            return list(range(len(self.labels)))
        if len(self.labels) == 1 or self.mouse is None:
            return [0] if len(self.labels) == 1 else []
        d = [math.dist(self.mouse, l.center) for l in self.labels]
        i = int(np.argmin(d))
        return [i] if d[i] < 2.0 * self.side_px else []

    def _seen(self, lbl) -> bool:
        for u, v, a in self.saved_at:
            turn = abs((lbl.angle - a + 45) % 90 - 45)     # rectangle angle is mod 90
            if math.dist((u, v), lbl.center) < MOVE_PX and turn < TURN_DEG:
                return True
        return False

    def save(self, cls: str):
        idx = self.selected()
        if not self.labels:
            self.say("no labels detected in view (too dark? label cut off by the image edge?)")
            return
        if not idx:
            self.say("no label selected - point at one (or M for all)")
            return
        saved, skipped, empty = 0, 0, 0
        for i in idx:
            lbl = self.labels[i]
            if self._seen(lbl):
                skipped += 1
                continue
            if lbl.glyph28 is None and cls != "none":
                empty += 1
                continue
            sid = f"{datetime.now():%Y%m%d_%H%M%S_%f}_{self.writer}"
            raw = self.root / "raw" / cls / f"{sid}.png"
            mn = self.root / "mnist" / cls / f"{sid}.png"
            raw.parent.mkdir(parents=True, exist_ok=True)
            mn.parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(raw), lbl.warp)
            cv2.imwrite(str(mn), lbl.glyph28 if lbl.glyph28 is not None
                        else np.zeros((28, 28), np.uint8))
            self.history.append(([raw, mn], cls, (lbl.center[0], lbl.center[1], lbl.angle)))
            self.saved_at.append((lbl.center[0], lbl.center[1], lbl.angle))
            self.counts[cls] += 1
            saved += 1
        parts = [f"saved {saved} as {cls}"]
        if skipped:
            parts.append(f"{skipped} not moved since last save - move/turn it first")
        if empty:
            parts.append(f"{empty} without ink (use X for blank labels)")
        self.say("; ".join(parts))

    def undo(self):
        if not self.history:
            self.say("nothing to undo")
            return
        paths, cls, where = self.history.pop()
        for p in paths:
            p.unlink(missing_ok=True)
        if where in self.saved_at:
            self.saved_at.remove(where)
        self.counts[cls] -= 1
        self.say(f"removed the last {cls}")

    def say(self, text: str):
        self.message = (text, time.monotonic())
        self.get_logger().info(text)

    # --- drawing ---------------------------------------------------------------------------
    def draw(self) -> np.ndarray:
        s = self.scale
        vis = cv2.resize(self.frame, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
        sel = set(self.selected())
        for i, (lbl, rd) in enumerate(zip(self.labels, self.readings)):
            c = np.int32(lbl.corners * s)
            color = (255, 160, 0) if i in sel else (200, 200, 200)
            cv2.drawContours(vis, [c], -1, color, 3 if i in sel else 1, cv2.LINE_AA)
            text = "empty" if rd is None else f"{rd[0]} {rd[1]:.2f}"
            if self._seen(lbl):
                text += "  saved"
            org = (int(c[:, 0].min()), int(c[:, 1].min()) - 6)
            cv2.putText(vis, text, org, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(vis, text, org, cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 1, cv2.LINE_AA)

        panel = np.full((vis.shape[0], PANEL_W, 3), 30, np.uint8)
        y = 24
        put = lambda t, yy, sc=0.55, col=(235, 235, 235): cv2.putText(
            panel, t, (12, yy), cv2.FONT_HERSHEY_SIMPLEX, sc, col, 1, cv2.LINE_AA)
        put(f"writer: {self.writer}", y)
        put(f"mode: {'ALL labels' if self.all_mode else 'selected label'}  (M)", y + 24)
        y += 60
        if len(sel) == 1:
            i = next(iter(sel))
            lbl = self.labels[i]
            panel[y:y + 128, 12:140] = lbl.warp
            g = lbl.glyph28 if lbl.glyph28 is not None else np.zeros((28, 28), np.uint8)
            panel[y:y + 128, 160:288] = cv2.cvtColor(cv2.resize(g, (128, 128),
                                                                interpolation=cv2.INTER_NEAREST),
                                                     cv2.COLOR_GRAY2BGR)
            rd = self.readings[i]
            put("CNN reads: " + ("-" if rd is None else f"{rd[0]}  ({rd[1]:.0%})"), y + 150)
            y += 175
        else:
            put("NO LABELS DETECTED" if not self.labels else
                "point at a label" if not self.all_mode else f"{len(sel)} labels selected", y + 20,
                0.55, (120, 220, 255) if not self.labels else (235, 235, 235))
            y += 50
        put("saved (all writers):", y + 10)
        for k, c in enumerate(CLASSES):
            put(f"{c:>4}: {self.counts[c]}", y + 36 + 22 * k)
        y += 36 + 22 * len(CLASSES) + 10
        for line in ("1-4 A B C save as class", "X  not a label", "U undo   Q quit"):
            put(line, y, 0.5, (170, 170, 170))
            y += 20
        text, t = self.message
        if text and time.monotonic() - t < 4.0:
            words, line = text.split(" "), ""
            for w in words:                      # wrap
                if len(line) + len(w) > 32:
                    put(line, y + 10, 0.5, (120, 220, 255))
                    y, line = y + 20, ""
                line += w + " "
            put(line, y + 10, 0.5, (120, 220, 255))
        return np.hstack([vis, panel])

    def on_mouse(self, event, x, y, flags, _):
        self.mouse = (x / self.scale, y / self.scale)


def main(args=None):
    rclpy.init(args=args)
    node = CaptureNode()
    cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(WINDOW, node.on_mouse)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            if node.frame is not None:
                cv2.imshow(WINDOW, node.draw())
            key = cv2.waitKey(15) & 0xFF
            if key in (ord("q"), ord("Q"), 27):
                break
            if key in KEYS:
                node.save(KEYS[key])
            elif key in (ord("u"), ord("U")):
                node.undo()
            elif key in (ord("m"), ord("M")):
                node.all_mode = not node.all_mode
            if node.frame is not None and cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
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
