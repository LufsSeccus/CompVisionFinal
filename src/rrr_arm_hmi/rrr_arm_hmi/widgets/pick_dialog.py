"""Pick test window: choose a label the camera sees, then lift that block and put it back, one
confirmed step at a time or in one go. Steps and checks: pick_sequence.py.

Line-up steps close the loop with the camera: the X marks on the gripper show where the arm really
is; the jaws' offset from the label (pick_sequence.jaw_error) moves every later position of this
block the other way, and the move is sent again until the jaws are within LINE_UP_MM."""
from __future__ import annotations

import json
import math
import time

import cv2
import numpy as np

from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtWidgets import (QAbstractItemView, QDialog, QDoubleSpinBox, QGridLayout, QHBoxLayout,
                             QHeaderView, QLabel, QListWidget, QPushButton, QTableWidget,
                             QTableWidgetItem, QVBoxLayout)
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from .. import config as C
from .. import pick_sequence as S
from .. import theme as T
from ..alarms import AlarmManager
from ..arm_link import ArmLink
from .common import caption

COLUMNS = ("LABEL", "SURE", "X mm", "Y mm", "DISTANCE", "TURNED")
STALE_S = 2.0
LOOK_SETTLE_S = 1.2       # after arriving: servos stop shaking
LOOK_READINGS = 3
LOOK_TIMEOUT_S = 10.0     # 3 readings at ~0.6 s each (X search) after settling
WIDE_MM, ALONG_MM = 50.0, 60.0          # search for the X marks around FK (as the arm check)


class PickDialog(QDialog):
    running_changed = pyqtSignal(bool)        # True while a pick is in progress

    def __init__(self, link: ArmLink, alarms: AlarmManager, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Pick test")
        self.resize(620, 640)
        self.link, self.alarms = link, alarms
        self.labels, self.labels_t = [], 0.0
        self.steps: list[S.Step] = []
        self.target = None                    # (x, y) of the chosen label
        self.next = 0                         # index of the next step
        self.watch: S.StepWatch | None = None
        self.auto = False
        self.active = False
        self.show_result = False              # last pick's outcome stays until the next choice
        self.look = None                      # running line-up: {"t0", "got", "frame"}
        self.tries = {}                       # line-up step index -> corrections sent
        self.cam = None

        v = QVBoxLayout(self)
        v.setSpacing(8)
        v.addWidget(caption("1.  CHOOSE A BLOCK"))
        self.table = QTableWidget(0, len(COLUMNS))
        self.table.setHorizontalHeaderLabels(COLUMNS)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.verticalHeader().hide()
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.itemSelectionChanged.connect(self._choose)
        v.addWidget(self.table, 2)

        opts = QGridLayout()
        self.grip_z = self._spin(C.LOWEST_Z, 40, link.grip_z, " mm")
        self.grip_z.valueChanged.connect(link.set_grip_z)         # remembered
        self.grip_close = self._spin(C.GRIP_LIMITS[0], C.GRIP_CLOSE_MAX, link.close_angle, "°")
        # the same setting as SAVE AS CLOSE in the main window
        self.grip_close.valueChanged.connect(link.set_close_angle)
        link.close_angle_changed.connect(self.grip_close.setValue)
        opts.addWidget(caption("PICKUP HEIGHT (h)"), 0, 0)
        opts.addWidget(self.grip_z, 0, 1)
        opts.addWidget(caption("CLOSE THE GRIPPER TO"), 0, 2)
        opts.addWidget(self.grip_close, 0, 3)
        v.addLayout(opts)

        v.addWidget(caption("2.  RUN THE STEPS"))
        self.list = QListWidget()
        self.list.setSelectionMode(QAbstractItemView.NoSelection)
        self.list.setFocusPolicy(Qt.NoFocus)
        v.addWidget(self.list, 3)
        self.msg = QLabel()
        self.msg.setWordWrap(True)
        v.addWidget(self.msg)

        row = QHBoxLayout()
        self.step_btn = QPushButton("NEXT STEP")
        self.all_btn = QPushButton("RUN ALL")
        self.stop_btn = QPushButton("STOP")
        for b in (self.step_btn, self.all_btn, self.stop_btn):
            b.setMinimumHeight(44)
            b.setAutoDefault(False)           # Enter must not start a motion by accident
            row.addWidget(b)
        v.addLayout(row)
        self.step_btn.clicked.connect(lambda: self._go(auto=False))
        self.all_btn.clicked.connect(lambda: self._go(auto=True))
        self.stop_btn.clicked.connect(lambda: self.abort("stopped by you"))

        self.sub = link.node.create_subscription(String, "/vision/labels", self._on_labels, 10)
        self.sub_img = link.node.create_subscription(CompressedImage, "/camera/image_full/compressed",
                                                     self._on_full, qos_profile_sensor_data)
        self.link.telemetry.connect(self._on_telemetry)
        self.link.ack.connect(self._on_ack)
        self.link.state_changed.connect(self._on_link)
        self.timer = QTimer(self, interval=500, timeout=lambda: (self._refresh(), self._look_timeout()))
        self.timer.start()
        self._say("Put a labelled block in view and select it above.")
        self._refresh()

    def _spin(self, lo, hi, val, suffix):
        s = QDoubleSpinBox()
        s.setRange(lo, hi)
        s.setDecimals(0)
        s.setValue(val)
        s.setSuffix(suffix)
        s.valueChanged.connect(lambda _: self._plan())
        return s

    def _say(self, text: str, bad: bool = False):
        self.msg.setText(("✖ " if bad else "") + text)
        self.msg.setStyleSheet(f"color: {T.TEXT};" + (" font-weight: bold;" if bad else ""))

    # ------------------------------------------------------------ labels
    def _on_labels(self, msg: String):
        try:
            self.labels, self.labels_t = json.loads(msg.data), time.monotonic()
        except ValueError:
            pass

    def _refresh(self):
        self._buttons()
        if self.active or not self.isVisible():
            return                            # the list stays as it was while a pick runs
        fresh = self.labels if time.monotonic() - self.labels_t < STALE_S else []
        usable = [l for l in fresh if l.get("x_mm") is not None]
        self.table.blockSignals(True)
        self.table.setRowCount(len(usable))
        keep = None
        for i, l in enumerate(usable):
            x, y = l["x_mm"], l["y_mm"]
            turned = "–" if l.get("angle_arm") is None else f"{S.jaw_misalignment(x, y, l['angle_arm']):.0f}°"
            for j, text in enumerate((l.get("label") or "blank", f"{100 * l.get('confidence', 0):.0f} %", f"{x:.0f}",
                                      f"{y:.0f}", f"{math.hypot(x, y):.0f} mm", turned)):
                it = QTableWidgetItem(text)
                it.setTextAlignment(Qt.AlignCenter)
                it.setData(Qt.UserRole, (x, y, l.get("angle_arm")))
                self.table.setItem(i, j, it)
            if self.target and math.dist(self.target, (x, y)) < 8.0:
                keep = i                      # same block, measured again
        self.table.clearSelection()
        if keep is not None:
            self.table.selectRow(keep)
        self.table.blockSignals(False)
        if keep is not None and self.show_result:
            self.target = self.table.item(keep, 0).data(Qt.UserRole)[:2]
        elif keep is not None:
            self._choose()
        elif self.target is not None:
            self.target = None
            if self.show_result:
                self.steps = []               # block gone; keep showing how the pick went
            else:
                self._plan()
        if not usable and not self.show_result:
            self._say("No labels in view. Is the camera running?" if not fresh else
                      "The camera sees labels but has no valid calibration: run CALIBRATE CAMERA first.", True)

    def _choose(self):
        rows = self.table.selectionModel().selectedRows()
        if self.active or not rows:
            return
        self.show_result = False
        x, y, angle = self.table.item(rows[0].row(), 0).data(Qt.UserRole)
        self.target = (x, y)
        self._plan()
        if not self.steps:
            return
        off = 0.0 if angle is None else S.jaw_misalignment(x, y, angle)
        self._say(f"Block is turned {off:.0f}° from the jaws and may be gripped by its corners: turn one "
                  "edge towards the arm." if off > 20 else "Ready. Keep clear of the arm, E-STOP within reach.")

    def _plan(self):
        if self.active:
            return
        self.steps, self.next = [], 0
        self.list.clear()
        if self.target is not None:
            steps = S.build(*self.target, self.grip_z.value(), self.grip_close.value())
            why = S.unreachable(steps)
            if why:
                self._say(f"Block out of range: the arm {why}.", True)
            else:
                self.steps = steps
                for i, s in enumerate(steps):
                    self.list.addItem(f"   {i + 1}.  {s.text}")
        self._buttons()

    # ------------------------------------------------------------ running
    def _buttons(self):
        t = self.link.last
        ready = (bool(self.steps) and self.watch is None and self.look is None and self.link.is_online
                 and t is not None and t.state == "IDLE")
        self.step_btn.setEnabled(ready)
        self.all_btn.setEnabled(ready)
        self.stop_btn.setEnabled(self.active)
        for w in (self.table, self.grip_z, self.grip_close):
            w.setEnabled(not self.active)

    def _mark(self, i: int, sign: str):
        self.list.item(i).setText(f"{sign}  {i + 1}.  {self.steps[i].text}")
        self.list.scrollToItem(self.list.item(i))

    def _go(self, auto: bool):
        self.auto = auto
        if not self.active:
            self._plan()                      # from where the block was seen last
            if not self.steps:
                return
            if any(st.look for st in self.steps) and not self._load_camera():
                return
            self.show_result, self.active, self.tries = False, True, {}
            self.running_changed.emit(True)
            self.alarms.log("OPERATOR", f"Pick test at ({self.target[0]:.0f}, {self.target[1]:.0f}) mm")
        self._start_step()

    def _start_step(self):
        s = self.steps[self.next]
        self._mark(self.next, "▶")
        self._say(f"Step {self.next + 1} of {len(self.steps)}: {s.text}")
        if s.look:
            self.look = {"t0": time.monotonic(), "got": [], "frame": None}
            self._buttons()
            return
        self.watch = S.StepWatch(s)
        sent = (self.link.grip(s.grip) if s.tip is None else
                self.link.move(*s.tip, S.SPEED) if s.straight else self.link.movej(*s.tip))
        if not sent:
            self.abort("no connection to the arm")
        self._buttons()

    def _on_telemetry(self, t):
        if self.watch is None:
            return
        res = self.watch.check(t)
        if res == "running":
            return
        if res != "done":
            self.abort(res, park=True)
            return
        self.watch = None
        self._step_done()

    def _step_done(self, sign: str = "✔"):
        self._mark(self.next, sign)
        self.next += 1
        if self.next == len(self.steps):
            self._finish("Done: the block was lifted and put back.")
        elif self.auto:
            self._start_step()
        else:
            self._say(f"Step {self.next} done. Next: {self.steps[self.next].text}")
        self._buttons()

    # ------------------------------------------------------------ line up with the camera
    def _load_camera(self) -> bool:
        from rrr_vision.camera_model import DEFAULT_PATH, CameraModel
        try:
            self.cam = CameraModel.load(DEFAULT_PATH)
        except Exception as e:
            self.cam = None
            self._say(f"No camera model for the line-up ({e}). Place the camera in ARM CHECK first.", True)
            return False
        if not self.cam.placed:
            self._say("The camera is not placed: lay the ArUco paper and press H in the camera tool first.", True)
            return False
        return True

    def _on_full(self, m):
        k = self.look
        if k is None or not self.active or time.monotonic() - k["t0"] < LOOK_SETTLE_S or self.link.last is None:
            return
        from .. import arm_check as A
        from rrr_vision.bolts import find_marked_pair
        img = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        frame = (img.shape[1], img.shape[0])
        q = tuple(self.link.last.q)
        a, b = self.cam.to_px(A.bolts_fk(q), frame)
        mm = float(np.hypot(*(b - a))) / C.BOLT_GAP
        f = find_marked_pair(img, a, b, WIDE_MM * mm, ALONG_MM * mm)
        if f is None:
            return
        k["got"].append(f["mid"])
        k["frame"], k["q"] = frame, q
        if len(k["got"]) >= LOOK_READINGS:
            self._judge(tuple(np.mean(k["got"], axis=0)), k)

    def _judge(self, mid, k):
        self.look = None
        ex, ey = S.jaw_error(k["q"], mid, k["frame"], self.cam, self.target)
        off = math.hypot(ex, ey)
        n = self.tries.get(self.next, 0)
        if off <= S.LINE_UP_MM:
            self._say(f"Lined up: jaws {off:.1f} mm from the label.")
            self._step_done()
        elif n >= S.LINE_UP_TRIES:
            self.alarms.log("SYSTEM", f"Pick test: line-up left {off:.1f} mm after {n} corrections")
            self._say(f"Still {off:.1f} mm off after {n} corrections; going on.")
            self._step_done("!")
        else:
            self.tries[self.next] = n + 1
            S.shift(self.steps, self.next - 1, -ex, -ey)     # the move before and everything after
            self.alarms.log("SYSTEM", f"Pick test: jaws {off:.1f} mm off (x {ex:+.1f}, y {ey:+.1f}), correcting")
            self.next -= 1
            self._start_step()
            self._say(f"Jaws {off:.1f} mm off (x {ex:+.1f}, y {ey:+.1f} mm): moving back over the label "
                      f"(correction {n + 1} of {S.LINE_UP_TRIES})…")
        self._buttons()

    def _look_timeout(self):
        k = self.look
        if k is not None and self.active and time.monotonic() - k["t0"] > LOOK_TIMEOUT_S:
            self.look = None
            self.abort("the X marks on the gripper were not seen (papers on the gear bolts? arm in view?)", park=True)

    def _on_ack(self, a):
        if self.watch is not None and not a.ok:
            self.abort(f"the arm refused: {a.msg}", park=True)

    def _on_link(self, _state):
        if self.active and not self.link.is_online:
            self.abort("connection to the arm lost")

    def abort(self, why: str, park: bool = False):
        """park: the pick failed by itself (not STOP / E-STOP / window / link): after stopping, fold
        the arm to ARM UP, out of the picture and away from the blocks."""
        if not self.active:
            return
        self.link.stop()
        if self.next < len(self.steps):
            self._mark(self.next, "✖")
        where = "The arm holds its position."
        if park:
            QTimer.singleShot(600, lambda: self.link.joint(*C.UP_POSE))
            where = "The arm goes to ARM UP."
            self.alarms.log("SYSTEM", "Pick test failed: arm to ARM UP")
        self._finish(f"Stopped at step {min(self.next + 1, len(self.steps))}: {why}. {where}", bad=True)

    def _finish(self, text: str, bad: bool = False):
        self.active, self.auto, self.watch, self.show_result = False, False, None, True
        self.look = None
        self.next = 0
        self._say(text, bad)
        self.alarms.log("SYSTEM", f"Pick test: {text}")
        self.running_changed.emit(False)
        self._buttons()

    def reject(self):                         # Esc: stop first, close only when nothing runs
        if self.active:
            self.abort("stopped by you")
        else:
            super().reject()

    def closeEvent(self, ev):
        self.abort("window closed")
        super().closeEvent(ev)
