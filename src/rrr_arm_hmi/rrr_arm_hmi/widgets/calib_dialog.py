"""Automatic camera calibration window. The plan is in auto_calibration.py, the fit in
rrr_vision.table_map; label_node finds the block and loads the saved result by itself."""
from __future__ import annotations

import json
import math
import time

import numpy as np
from PyQt5.QtCore import QPointF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QImage, QPainter, QPen
from PyQt5.QtWidgets import QDialog, QHBoxLayout, QLabel, QListWidget, QPushButton, QVBoxLayout, QWidget
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .. import auto_calibration as A
from .. import kinematics as K
from .. import theme as T
from ..alarms import AlarmManager
from ..arm_link import ArmLink
from ..pick_sequence import SPEED, Step, StepWatch

SETTLE_S = 1.0           # after the arm has moved aside
LOOK_S = 8.0             # longest wait for the block to be seen
NEED = 4                 # measurements per point
GRIP_PAUSE_MS = 600      # the servo arrives a little after the commanded angle


class Picture(QWidget):
    """Live camera picture with the measured points. clicked(u, v): a click, in picture (frame)
    coordinates."""
    clicked = pyqtSignal(float, float)

    def __init__(self):
        super().__init__()
        self._geo = None
        self.setMinimumSize(640, 360)
        self.img = None
        self.frame = (1280, 720)             # size the marks refer to
        self.marks = []                      # [(u, v, text, good)]
        self.now = []                        # labels seen right now: [(u, v)]

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#3A3A3A"))
        if self.img is None:
            p.setPen(QColor("#E0E0E0"))
            p.drawText(self.rect(), Qt.AlignCenter, "No camera picture")
            return
        s = min(self.width() / self.img.width(), self.height() / self.img.height())
        w, h = self.img.width() * s, self.img.height() * s
        x0, y0 = (self.width() - w) / 2, (self.height() - h) / 2
        p.drawImage(self.rect().adjusted(int(x0), int(y0), -int(x0), -int(y0)), self.img)
        self._geo = (x0, y0, w, h)
        at = lambda u, v: QPointF(x0 + u * w / self.frame[0], y0 + v * h / self.frame[1])
        p.setPen(QPen(QColor("#FFFFFF"), 1, Qt.DashLine))
        for u, v in self.now:
            p.drawEllipse(at(u, v), 16, 16)
        f = p.font()
        f.setBold(True)
        f.setPointSize(11)
        p.setFont(f)
        for u, v, text, good in self.marks:
            c = at(u, v)
            for pen in (QPen(QColor("#000000"), 5), QPen(QColor("#4CD964" if good else "#FF9F0A"), 2)):
                p.setPen(pen)
                p.drawLine(c + QPointF(-8, 0), c + QPointF(8, 0))
                p.drawLine(c + QPointF(0, -8), c + QPointF(0, 8))
            p.drawText(c + QPointF(10, -8), text)


    def mousePressEvent(self, ev):
        if self._geo is None:
            return
        x0, y0, w, h = self._geo
        u, v = (ev.x() - x0) * self.frame[0] / w, (ev.y() - y0) * self.frame[1] / h
        if 0 <= u < self.frame[0] and 0 <= v < self.frame[1]:
            self.clicked.emit(float(u), float(v))


class CalibDialog(QDialog):
    running_changed = pyqtSignal(bool)
    manual_requested = pyqtSignal()

    def __init__(self, link: ArmLink, alarms: AlarmManager, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Camera calibration")
        self.resize(980, 620)
        self.link, self.alarms = link, alarms
        self.phase = "idle"          # idle, fetch, hold, check, tour, result
        self.queue, self.watch, self.look = [], None, None
        self.points, self.pairs = [], {}
        self.labels, self.labels_t, self.background = [], 0.0, []
        self.result = None

        v = QVBoxLayout(self)
        top = QHBoxLayout()
        self.pic = Picture()
        top.addWidget(self.pic, 3)
        self.list = QListWidget()
        self.list.setFocusPolicy(Qt.NoFocus)
        top.addWidget(self.list, 1)
        v.addLayout(top, 1)
        self.msg = QLabel()
        self.msg.setWordWrap(True)
        self.msg.setMinimumHeight(48)
        v.addWidget(self.msg)
        row = QHBoxLayout()
        self.main_btn, self.alt_btn = QPushButton(), QPushButton()
        self.stop_btn, self.manual_btn = QPushButton("STOP"), QPushButton("BY HAND…")
        self.manual_btn.setToolTip("The old way: jog to each point, press R and click it")
        for b in (self.main_btn, self.alt_btn, self.stop_btn, self.manual_btn):
            b.setMinimumHeight(44)
            b.setAutoDefault(False)
            row.addWidget(b)
        v.addLayout(row)
        self.main_btn.clicked.connect(self._main)
        self.alt_btn.clicked.connect(self._alt)
        self.stop_btn.clicked.connect(lambda: self.abort("stopped by you"))
        self.manual_btn.clicked.connect(self.manual_requested.emit)

        n = link.node
        self.subs = [n.create_subscription(String, "/vision/labels", self._on_labels, 10),
                     n.create_subscription(Image, "/camera/image_raw", self._on_image, qos_profile_sensor_data)]
        link.telemetry.connect(self._on_telemetry)
        link.ack.connect(self._on_ack)
        link.state_changed.connect(lambda _: None if link.is_online else self.abort("connection to the arm lost"))
        self.timer = QTimer(self, interval=200, timeout=self._tick)
        self.timer.start()
        self._enter("idle")

    # ------------------------------------------------------------ inputs
    def _on_image(self, m: Image):
        if not self.isVisible() or m.encoding not in ("bgr8", "rgb8"):
            return
        q = QImage(bytes(m.data), m.width, m.height, m.step, QImage.Format_RGB888)
        self.pic.img = q.rgbSwapped() if m.encoding == "bgr8" else q.copy()
        self.pic.update()

    def _on_labels(self, m: String):
        try:
            labels = json.loads(m.data)
        except ValueError:
            return
        self.labels, self.labels_t = labels, time.monotonic()
        if labels and labels[0].get("frame"):
            self.pic.frame = tuple(labels[0]["frame"])
        self.pic.now = [(l["u"], l["v"]) for l in labels]
        if self.look is not None:
            self._measure()

    # ------------------------------------------------------------ what the buttons do
    TEXT = {
        "idle": ("START", "", "The arm carries one labelled block to 9 points and the camera measures each. Clear "
                 "everything in front of and beside the arm (it also swings 65° to both sides), and have one "
                 "labelled block ready, the label centred on it."),
        "hold": ("GRAB", "", "Put the labelled block between the jaws, label up and in the middle of the jaw tips. "
                 "Take your hand away, then press GRAB."),
        "check": ("YES, IT HOLDS", "NO, OPEN AGAIN", "Is the block held firmly? Pull on it gently. If yes, take your "
                  "hand away: the arm then starts moving by itself (about 3 minutes)."),
        "result": ("SAVE", "REPEAT", ""),
    }

    def _enter(self, phase: str, text: str = "", bad: bool = False):
        was, self.phase = self.phase, phase
        main, alt, default = self.TEXT.get(phase, ("", "", ""))
        self.main_btn.setText(main or "RUNNING…")
        self.alt_btn.setText(alt)
        self.alt_btn.setVisible(bool(alt))
        self.msg.setText(("✖ " if bad else "") + (text or default))
        self.msg.setStyleSheet(f"color: {T.TEXT};" + (" font-weight: bold;" if bad else ""))
        busy = lambda p: p in ("fetch", "hold", "check", "tour")
        if busy(was) != busy(phase):
            self.running_changed.emit(busy(phase))
        self._buttons()

    def _buttons(self):
        t = self.link.last
        ready = self.link.is_online and t is not None and t.state == "IDLE" and self.watch is None
        self.main_btn.setEnabled(ready if self.phase in ("idle", "hold", "check") else
                                 self.phase == "result" and self.result is not None)
        self.alt_btn.setEnabled(ready)
        self.stop_btn.setEnabled(self.phase in ("fetch", "hold", "check", "tour"))
        self.manual_btn.setEnabled(self.phase in ("idle", "result"))

    def _main(self):
        if self.phase == "idle":
            self._begin()
        elif self.phase == "hold":
            self._run([Step("Close the gripper", grip=self.link.close_angle)], "grab")
        elif self.phase == "check":
            self.queue = A.tour(self.points, self.link.grip_z, self.link.close_angle)
            self._enter("tour", "Starting…")
            self._next()
        elif self.phase == "result":
            self._save()

    def _alt(self):
        if self.phase == "check":
            self._run([Step("Open the gripper", grip=A.fetch(0)[0].grip)], "open")
        elif self.phase == "result":
            self._begin()

    def _begin(self):
        self.points, self.pairs, self.result = A.grid(), {}, None
        self.pic.marks = []
        self.list.clear()
        for i, (x, y) in enumerate(self.points):
            self.list.addItem(f"   {i + 1}.  x {x:.0f}  y {y:.0f}")
        if time.monotonic() - self.labels_t > 3.0:
            self._enter("idle", "Nothing comes from the camera. Start the camera and label reading first.", True)
            return
        plan = A.fetch(self.link.grip_z) + A.tour(self.points, self.link.grip_z, self.link.close_angle)
        why = A.lowest_on_the_way(plan, K.Joints(*self.link.last.q))[1]
        if why:
            self._enter("idle", f"Cannot run with pickup height {self.link.grip_z:.0f}: {why}.", True)
            return
        # whatever is already in view is not the block we carry
        self.background = [(l["u"], l["v"]) for l in self.labels]
        self.alarms.log("OPERATOR", "Automatic camera calibration started")
        self.queue = A.fetch(self.link.grip_z)
        self._enter("fetch", "Going to the start position…")
        self._next()

    # ------------------------------------------------------------ running
    def _run(self, steps, _why):
        self.queue = steps
        self.after = {"grab": "check", "open": "hold"}[_why]
        self._start(self.queue.pop(0))

    def _next(self):
        if not self.queue:
            if self.phase == "fetch":
                self._enter("hold")
            elif self.phase == "tour":
                self._finish()
            return
        item = self.queue.pop(0)
        if isinstance(item, A.Look):
            self.look = {"i": item.index, "t0": time.monotonic(), "got": []}
            self.msg.setText(f"Point {item.index + 1} of {len(self.points)}: the camera is looking for the block…")
        else:
            self._start(item)

    def _start(self, s: Step):
        if self.phase in ("fetch", "tour"):
            self.msg.setText(s.text)
        self.watch = StepWatch(s)
        ok = (self.link.grip(s.grip) if s.tip is None else
              self.link.move(*s.tip, SPEED) if s.straight else self.link.movej(*s.tip))
        self._buttons()
        if not ok:
            self.abort("no connection to the arm")

    def _on_telemetry(self, t):
        if self.watch is None:
            return
        res = self.watch.check(t)
        if res == "running":
            return
        if res != "done":
            self.abort(res)
            return
        grip, self.watch = self.watch.step.tip is None, None
        phase = self.phase
        QTimer.singleShot(GRIP_PAUSE_MS if grip else 0, lambda: self._stepped(phase))

    def _stepped(self, phase):
        if self.phase != phase or self.watch is not None:
            return                                   # stopped in between
        if phase in ("hold", "check"):
            self._enter(self.after)
        else:
            self._next()

    def _on_ack(self, a):
        if self.watch is not None and not a.ok:
            self.abort(f"the arm refused: {a.msg}")

    def abort(self, why: str):
        if self.phase not in ("fetch", "hold", "check", "tour"):
            return
        self.link.stop()
        self.queue, self.watch, self.look = [], None, None
        self.alarms.log("SYSTEM", f"Automatic calibration ended: {why}")
        self._enter("idle", f"Stopped: {why}. Nothing was saved. If the arm still holds the block, take it and press "
                    "OPEN in the main window.", True)

    # ------------------------------------------------------------ measuring
    def _measure(self):
        k = self.look
        if time.monotonic() - k["t0"] < SETTLE_S:
            return
        new = [l for l in self.labels if all(math.hypot(l["u"] - u, l["v"] - v) > 20 for u, v in self.background)]
        if len(new) > 1 and len(self.pairs) >= 4:    # enough to know roughly where it must be
            try:
                tm = self._fit(self.pairs)[0]
                e = tm.to_px([self.points[k["i"]]])[0]
                new = sorted(new, key=lambda l: math.hypot(l["u"] - e[0], l["v"] - e[1]))[:1]
            except ValueError:
                pass
        if len(new) == 1:
            k["got"].append((new[0]["u"], new[0]["v"]))
            last = np.array(k["got"][-NEED:])
            if len(last) == NEED and last.std(0).max() < 2.0:
                self._seen(k["i"], tuple(last.mean(0)))
                return
        k["many"] = len(new) > 1

    def _seen(self, i, uv):
        self.pairs[i] = uv
        self.pic.marks.append((*uv, str(i + 1), True))
        self.list.item(i).setText(f"✔  {i + 1}.  x {self.points[i][0]:.0f}  y {self.points[i][1]:.0f}")
        self._looked()

    def _looked(self):
        self.look = None
        self.pic.update()
        self._next()

    def _tick(self):
        self._buttons()
        if time.monotonic() - self.labels_t > 1.5:
            self.pic.now = []
        k = self.look
        if k is not None and time.monotonic() - k["t0"] > LOOK_S:
            i = k["i"]
            self.list.item(i).setText(f"✖  {i + 1}.  " + ("several new labels" if k.get("many") else "not seen"))
            self._looked()

    # ------------------------------------------------------------ result
    def _fit(self, pairs):
        from rrr_vision.table_map import TableMap, best
        idx = sorted(pairs)
        px = np.array([pairs[i] for i in idx])
        mm = np.array([self.points[i] for i in idx])
        err = best(px, mm)
        pts = [{"u": float(u), "v": float(v), "x": float(x), "y": float(y), "z": float(self.link.grip_z)}
               for (u, v), (x, y) in zip(px, mm)]
        return TableMap(err["H"], self.pic.frame, float(self.link.grip_z), pts), err, idx

    def _finish(self):
        n = len(self.pairs)
        if n < A.MIN_POINTS:
            self._enter("idle", f"Only {n} of {len(self.points)} points were seen, {A.MIN_POINTS} are needed. Is the whole "
                        "area in front of the arm in the picture? Nothing was saved.", True)
            return
        try:
            tm, err, idx = self._fit(self.pairs)
        except ValueError as e:
            self._enter("idle", f"No result: {e}. Nothing was saved.", True)
            return
        self.result, loo = (tm, err), err["loo_rms"]
        self.pic.marks = []
        for j, i in enumerate(idx):
            off = err["loo_each"][j]
            self.list.item(i).setText(f"{'✔' if off <= 2 * A.GOOD_MM else '!'}  {i + 1}.  {off:.1f} mm off")
            self.pic.marks.append((*self.pairs[i], f"{i + 1}: {off:.0f} mm", off <= 2 * A.GOOD_MM))
        self.pic.update()
        good = loo <= A.GOOD_MM
        self.alarms.log("SYSTEM", f"Automatic calibration: {n} points, {loo:.1f} mm")
        self._enter("result", f"{n} points. Expect blocks to be found within about {loo:.1f} mm "
                    + ("- good. Press SAVE." if good else f"- more than the {A.GOOD_MM:.0f} mm wanted. Check that the label "
                       "is centred and the block does not slip, then REPEAT; or SAVE it anyway."), not good)

    def _save(self):
        from rrr_vision.table_map import ARM_MODEL
        tm, err = self.result
        tm.info = {"arm_model": ARM_MODEL, "model": err["model"], "rms_mm": round(err["rms"], 3),
                   "max_mm": round(err["max"], 3), "loo_rms_mm": round(err["loo_rms"], 3), "method": "automatic"}
        path = tm.save()
        self.alarms.log("OPERATOR", f"Camera calibration saved ({err['loo_rms']:.1f} mm)")
        self.result = None
        self._enter("idle", f"Saved to {path} and in use. Do not move the phone or the robot from now on.")

    # ------------------------------------------------------------ closing
    def reject(self):                                # Esc: stop first, close only when nothing runs
        if self.phase in ("fetch", "hold", "check", "tour"):
            self.abort("stopped by you")
        else:
            super().reject()

    def closeEvent(self, ev):
        self.abort("window closed")
        super().closeEvent(ev)
