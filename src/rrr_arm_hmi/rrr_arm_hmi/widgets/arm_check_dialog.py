"""Arm check window: the arm visits poses, the camera finds the two pen X marks (on paper over the gear bolts)
(rrr_vision/bolts.py, near where FK and the camera model put them), and the window shows how far
forward kinematics is from what the camera sees (arm_check.py). Also opens the lens / camera
position tool (rrr_vision.lens_calib_node: checkerboard for the lens, ArUco paper for the position)."""
from __future__ import annotations

import sys
import time
from pathlib import Path

import cv2
import numpy as np
import yaml
from PyQt5.QtCore import QProcess, QSettings, Qt, QTimer, pyqtSignal
from PyQt5.QtWidgets import (QDialog, QDoubleSpinBox, QGridLayout, QGroupBox, QHBoxLayout, QLabel,
                             QListWidget, QPushButton, QVBoxLayout)
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image

from .. import arm_check as A
from .. import config as C
from .. import theme as T
from ..alarms import AlarmManager
from ..arm_link import ArmLink
from .calib_dialog import Picture

SETTLE_S = 1.2           # after arriving: servos stop shaking
LOOK_S = 8.0             # longest wait for steady bolt heads
NEED = 6                 # readings per pose
STEADY_PX = 1.0
NEAR_DEG = 1.5
MOVE_TIMEOUT_S = 25.0
SEARCH_MM = 50.0         # found midpoint this far from FK's at most across the arm, and
ALONG_MM = 60.0          # along it: ~32 mm seen at J1 +30. Safe this wide: the X marks are the only X shapes
TIGHT_MM = 7.0           # search once the bolts were pointed out: around FK + the offset seen nearby
FULL_TOPIC = "/camera/image_full/compressed"
REPORT = Path.home() / ".ros" / "rrr_vision" / "arm_check.yaml"


class ArmCheckDialog(QDialog):
    running_changed = pyqtSignal(bool)

    def __init__(self, link: ArmLink, alarms: AlarmManager, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Arm check with the X marks on the gripper")
        self.resize(1040, 680)
        self.link, self.alarms = link, alarms
        self.phase = "idle"                      # idle, running, result
        self.queue, self.target, self.look = [], None, None
        self.samples, self.rows, self.cam, self.fit = [], [], None, None
        self.found, self.full_t, self.frame = None, 0.0, (1280, 720)
        self.offsets = []                        # [(q, (outwards, left) mm, gap seen / gap FK)] vs FK
        self.clicks, self.waiting, self.gray = [], False, None
        self.settings = QSettings("rrr_arm", "hmi")

        v = QVBoxLayout(self)
        top = QHBoxLayout()
        self.pic = Picture()
        top.addWidget(self.pic, 3)
        self.list = QListWidget()
        self.list.setFocusPolicy(Qt.NoFocus)
        top.addWidget(self.list, 2)
        v.addLayout(top, 1)

        lens = QGroupBox("CAMERA MODEL (checkerboard for the lens, ArUco paper on the table for the position)")
        g = QGridLayout(lens)
        self.spins = {}
        for col, (key, text, lo, hi, dflt) in enumerate((
                ("square_mm", "checker square mm", 5, 100, 25.0),
                ("aruco_x", "paper corner: ahead of J1 mm", -300, 400, C.PAPER_CORNER[0]),
                ("aruco_y", "left mm (right −)", -300, 300, C.PAPER_CORNER[1]),
                ("aruco_yaw", "paper top edge turned left °", -180, 180, 90.0),
                ("camera_height_mm", "camera height mm (check)", 0, 2000, 350.0))):
            s = QDoubleSpinBox()
            s.setRange(lo, hi)
            s.setDecimals(1)
            name = f"board/{C.ARM}/{key}" if key.startswith("aruco_") else f"board/{key}"   # per arm
            s.setValue(float(self.settings.value(name, dflt)))
            s.valueChanged.connect(lambda val, n=name: self.settings.setValue(n, val))
            g.addWidget(QLabel(text), 0, col)
            g.addWidget(s, 1, col)
            self.spins[key] = s
        self.lens_btn = QPushButton("LENS AND CAMERA POSITION…")
        self.lens_btn.setToolTip("Opens the camera tool: lens from ~12 checkerboard views, then P with the ArUco "
                                 "paper flat on the table at the corner position above (red circle in the tool)")
        g.addWidget(self.lens_btn, 0, 5, 2, 1)
        v.addWidget(lens)
        self.lens_proc = QProcess(self)
        self.lens_proc.setProcessChannelMode(QProcess.ForwardedChannels)

        self.msg = QLabel()
        self.msg.setWordWrap(True)
        self.msg.setMinimumHeight(48)
        v.addWidget(self.msg)
        row = QHBoxLayout()
        self.start_btn = QPushButton("START CHECK")
        self.place_btn = QPushButton("PLACE CAMERA FROM THE ARM")
        self.place_btn.setToolTip("Use the X-mark poses to place the camera, so the camera and the arm agree "
                                  "(what picking needs). The paper's placement is replaced.")
        self.stop_btn = QPushButton("STOP")
        self.ok_btn = QPushButton("THESE ARE THE GEAR BOLTS")
        self.ok_btn.setToolTip("The circled pair is right (otherwise click the two X marks)")
        self.ok_btn.clicked.connect(self._confirm)
        for b in (self.start_btn, self.ok_btn, self.place_btn, self.stop_btn):
            b.setMinimumHeight(44)
            b.setAutoDefault(False)
            row.addWidget(b)
        v.addLayout(row)
        self.start_btn.clicked.connect(self._start)
        self.place_btn.clicked.connect(self._place)
        self.stop_btn.clicked.connect(lambda: self.abort("stopped by you"))
        self.lens_btn.clicked.connect(self._lens)
        self.pic.clicked.connect(self._on_click)
        self.lens_proc.finished.connect(lambda *_: self._load_camera(quiet=False))

        n = link.node
        self.subs = [n.create_subscription(CompressedImage, FULL_TOPIC, self._on_full, qos_profile_sensor_data),
                     n.create_subscription(Image, "/camera/image_raw", self._on_image, qos_profile_sensor_data)]
        link.telemetry.connect(self._on_telemetry)
        link.ack.connect(lambda a: None if a.ok or self.target is None else self.abort(f"the arm refused: {a.msg}"))
        link.state_changed.connect(lambda _: None if link.is_online else self.abort("connection to the arm lost"))
        self.timer = QTimer(self, interval=200, timeout=self._tick)
        self.timer.start()
        self._load_camera()
        self._say(self._intro())

    # ------------------------------------------------------------ inputs
    def _on_image(self, m):
        _show_image(self.pic, m, self.isVisible())

    def _on_full(self, m: CompressedImage):
        """Full-size frames (5 per second): decoded only while looking for the X marks."""
        self.full_t = time.monotonic()
        k = self.look
        if k is None or time.monotonic() - k["t0"] < SETTLE_S:
            return
        if self.waiting:
            return                                           # first pose: waiting for the operator
        img = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        self.gray = img
        self.frame = self.pic.frame = (img.shape[1], img.shape[0])
        self.found = self._find_bolts(img, k["q"])
        self.pic.now = [] if self.found is None else [self.found["a"], self.found["b"]]
        if not self.offsets:                                 # nothing to go by yet: ask
            self._ask(k)
            return
        self._measure()

    def _nearest(self, q):
        """(offset mm, gap ratio) seen at the nearest pose so far (FK errors change smoothly), or None."""
        if not self.offsets:
            return None
        return min(self.offsets, key=lambda o: max(abs(a - b) for a, b in zip(o[0], q)))[1:]

    def _gap_px(self, q, a, b):
        return float(np.hypot(*(np.asarray(b) - np.asarray(a))))

    def _find_bolts(self, img, q):
        """The pen X marks on paper over the two gear bolts (rrr_vision.bolts.find_marked_pair)."""
        from rrr_vision.bolts import find_marked_pair
        near = self._nearest(q)
        shift, ratio = near if near else ((0.0, 0.0), 1.0)
        a, b = self.cam.to_px(A.bolts_fk(q, shift=shift), self.frame)
        m = (a + b) / 2                                     # scale the pair as seen (FK height error)
        a, b = m + (a - m) * ratio, m + (b - m) * ratio
        mm = self._gap_px(q, a, b) / C.BOLT_GAP             # px per mm there
        if near is None:
            return find_marked_pair(img, a, b, SEARCH_MM * mm, ALONG_MM * mm)
        # around FK + the offset seen nearby; wider when that misses (the offset changes when the
        # base turns to the next angle). The X marks are the only X shapes, so wide is safe too.
        return (find_marked_pair(img, a, b, TIGHT_MM * mm, TIGHT_MM * mm, gap_tol=0.12)
                or find_marked_pair(img, a, b, SEARCH_MM * mm, ALONG_MM * mm, gap_tol=0.2))

    def _record(self, q, a, b):
        """Remember where the bolts were against FK at this pose."""
        mid = tuple((np.asarray(a) + np.asarray(b)) / 2)
        fa, fb = self.cam.to_px(A.bolts_fk(q), self.frame)
        self.offsets.append((tuple(q), A.offset_of(q, mid, self.frame, self.cam),
                             self._gap_px(q, a, b) / self._gap_px(q, fa, fb)))

    # ------------------------------------------------------------ first pose: the operator points
    def _ask(self, k):
        self.waiting, self.clicks = True, []
        self.pic.marks = [(*p, "", False) for p in self.cam.to_px(A.bolts_fk(k["q"]), self.frame)]
        self._say("Pose 1: are the two white circles on the X marks over the GEAR bolts? If yes press THESE ARE THE "
                  "GEAR BOLTS, otherwise click the two X marks in the picture. (Orange: where FK expects them.)")
        self.pic.update()
        self._buttons()

    def _on_click(self, u, v):
        if not self.waiting:
            return
        from rrr_vision.bolts import x_marks
        r = 70                                               # snap to the X mark under the click
        x0, y0 = max(int(u) - r, 0), max(int(v) - r, 0)
        near = [(hu + x0, hv + y0) for hu, hv in x_marks(self.gray[y0:int(v) + r, x0:int(u) + r], 18.0)]
        near = [p for p in near if np.hypot(p[0] - u, p[1] - v) < 25]
        self.clicks.append(min(near, key=lambda p: np.hypot(p[0] - u, p[1] - v)) if near else (u, v))
        self.pic.now = list(self.clicks)
        self.pic.update()
        if len(self.clicks) == 2:
            self._learn(*self.clicks)
        else:
            self._say("Now click the other X mark.")

    def _confirm(self):
        if self.waiting and self.found is not None:
            self._learn(self.found["a"], self.found["b"])

    def _learn(self, a, b):
        k = self.look
        self.waiting = False
        self._record(k["q"], a, b)
        o = self.offsets[-1][1]
        k["t0"] = time.monotonic() - SETTLE_S                # fresh time to get steady readings
        self.pic.marks = []
        self._say(f"Got them: {o[0]:+.0f} mm outwards, {o[1]:+.0f} mm to the left of FK. Following them from now on…")
        self._buttons()

    def _load_camera(self, quiet=True):
        from rrr_vision.camera_model import DEFAULT_PATH, CameraModel
        try:
            self.cam = CameraModel.load(DEFAULT_PATH) if DEFAULT_PATH.exists() else None
        except Exception as e:
            self.cam = None
            if not quiet:
                self._say(f"Cannot read {DEFAULT_PATH}: {e}", True)
            return
        if not quiet:
            self._say(self._intro())

    def _intro(self) -> str:
        if self.cam is None:
            return ("No camera model yet. Measure one square of the checkerboard, press LENS AND CAMERA POSITION… "
                    "and follow the window (lens first, then the ArUco paper on the table).")
        if not self.cam.placed:
            return ("Camera model: lens only, not placed. Lay the ArUco paper at its spot, open the tool and press P "
                    "(the check needs the camera position to know where to look for the bolts).")
        where = f"placed from the {self.cam.info.get('pose_from', '?')}, camera {self.cam.centre[2]:.0f} mm above the table"
        return (f"Camera model: {where}. START CHECK: the arm visits {len(A.poses())} poses (joint moves, up to "
                "30° to both sides; nothing may stand in front of the arm) and the camera finds the two X marks "
                "each time. Take the ArUco paper away first.")

    # ------------------------------------------------------------ lens tool
    def _lens(self):
        if self.lens_proc.state() != QProcess.NotRunning:
            return
        args = ["-m", "rrr_vision.lens_calib_node", "--ros-args"]
        for k, s in self.spins.items():
            args += ["-p", f"{k}:={s.value():.1f}"]
        self.alarms.log("OPERATOR", "Lens / camera position tool opened")
        self.lens_proc.start(sys.executable, args)

    # ------------------------------------------------------------ running
    def _say(self, text, bad=False):
        self.msg.setText(("✖ " if bad else "") + text)
        self.msg.setStyleSheet(f"color: {T.TEXT};" + (" font-weight: bold;" if bad else ""))

    def _set_phase(self, p):
        was, self.phase = self.phase, p
        if (was == "running") != (p == "running"):
            self.running_changed.emit(p == "running")
        self._buttons()

    def _buttons(self):
        t = self.link.last
        ready = self.link.is_online and t is not None and t.state == "IDLE"
        self.start_btn.setEnabled(self.phase != "running" and ready and self.cam is not None and self.cam.placed)
        self.place_btn.setEnabled(self.phase == "result" and len(self.samples) >= 6 and self.cam is not None)
        self.stop_btn.setEnabled(self.phase == "running")
        self.ok_btn.setEnabled(self.waiting and self.found is not None)
        self.lens_btn.setEnabled(self.phase != "running")

    def _start(self):
        self._load_camera()
        if self.cam is None or not self.cam.placed:
            self._say(self._intro(), True)
            return
        if time.monotonic() - self.full_t > 3.0:
            self._say(f"No pictures on {FULL_TOPIC}. Is the camera running (system.launch.py starts it)?", True)
            return
        self.queue, self.samples, self.rows, self.fit = list(A.poses()), [], [], None
        self.offsets, self.waiting, self.clicks = [], False, []
        self.pic.marks = []
        self.list.clear()
        for i, q in enumerate(self.queue):
            self.list.addItem(f"   {i + 1}.  J {q[0]:.0f} / {q[1]:.0f} / {q[2]:.0f}")
        self.n_poses = len(self.queue)
        self.alarms.log("OPERATOR", "Arm check started")
        self._set_phase("running")
        self._next()

    def _next(self):
        if not self.queue:
            self.link.home()
            self._finish()
            return
        q = self.queue.pop(0)
        self.target = {"q": q, "i": self.n_poses - len(self.queue) - 1, "t0": time.monotonic(), "moved": False,
                       "still": None}
        self._say(f"Pose {self.target['i'] + 1} of {self.n_poses}: moving…")
        if not self.link.joint(*q):
            self.abort("no connection to the arm")

    def _on_telemetry(self, t):
        k = self.target
        if k is None or self.look is not None:
            return
        if t.state not in ("IDLE", "MOVING"):
            self.abort(f"arm is in {t.state} ({t.fault})")
            return
        near = max(abs(a - b) for a, b in zip(t.q, k["q"])) < NEAR_DEG
        if t.state == "IDLE" and near:
            self.look = {"i": k["i"], "t0": time.monotonic(), "got": [], "q": tuple(t.q)}
            self._say(f"Pose {k['i'] + 1} of {self.n_poses}: looking for the X marks…")
        elif time.monotonic() - k["t0"] > MOVE_TIMEOUT_S:
            self.abort("the arm did not reach the pose")

    def _expected(self, q):
        if self.cam is None or not self.cam.placed:
            return None
        return self.cam.to_px([A.ref_fk(q)], self.frame)[0]

    def _measure(self):
        k = self.look
        if self.found is None:
            return
        e = self._expected(k["q"])
        k["got"].append(self.found["mid"])
        last = np.array(k["got"][-NEED:])
        if len(last) == NEED and last.std(0).max() < STEADY_PX:
            q = self.link.last.q if self.link.last else k["q"]
            self.samples.append(A.Sample(tuple(float(v) for v in q), tuple(float(v) for v in last.mean(0)),
                                         tuple(int(v) for v in self.frame)))
            self.rows.append(k["i"])
            self._record(q, self.found["a"], self.found["b"])
            self.pic.marks.append((*last.mean(0), str(k["i"] + 1), True))
            if e is not None:
                self.pic.marks.append((*e, "", False))
            self.list.item(k["i"]).setText(f"✔  {k['i'] + 1}.  J {q[0]:.0f} / {q[1]:.0f} / {q[2]:.0f}")
            self._done_pose()

    def _done_pose(self):
        self.look, self.target, self.found = None, None, None
        self.pic.update()
        self._next()

    def _tick(self):
        self._buttons()
        if self.look is None:
            self.pic.now = []
        k = self.look
        if k is not None and not self.waiting and time.monotonic() - k["t0"] > LOOK_S:
            self.list.item(k["i"]).setText(f"✖  {k['i'] + 1}.  X marks not found (steady)")
            self._done_pose()

    def abort(self, why: str):
        if self.phase != "running":
            return
        self.link.stop()
        self.queue, self.target, self.look = [], None, None
        self.waiting = False
        self.alarms.log("SYSTEM", f"Arm check ended: {why}")
        self._set_phase("idle")
        self._say(f"Stopped: {why}.", True)

    # ------------------------------------------------------------ result
    def _finish(self):
        self.target = self.look = None
        n = len(self.samples)
        self._set_phase("result" if n >= 6 else "idle")
        if n < 6:
            self._say(f"Only {n} poses with both X marks found; 6 are needed. Are both paper squares in the picture, flat and "
                      "not touching each other or covered by the jaws?", True)
            return
        lines = [f"{n} of {self.n_poses} poses."]
        report = {"created": time.strftime("%Y-%m-%d %H:%M:%S"), "reference": {"along_mm": A.Arm().along, "rise_mm": A.Arm().rise,
                                                                       "bolt_gap_mm": C.BOLT_GAP},
                  "camera_pose_from": self.cam.info.get("pose_from") if self.cam.placed else None,
                  "samples": [{"q": [round(v, 2) for v in s.q], "uv": [round(v, 2) for v in s.uv],
                               "frame": list(s.frame)} for s in self.samples]}
        if self.cam.placed:
            e = A.errors(self.samples, self.cam)
            for j, d in zip(self.rows, e):
                self.list.item(j).setText(f"{'✔' if np.hypot(*d) <= A.GOOD_MM else '!'}  {j + 1}.  "
                                          f"off {np.hypot(*d):.1f} mm  (x {d[0]:+.1f}, y {d[1]:+.1f})")
            s0 = A.summary(e)
            self.fit = A.fit_arm(self.samples, self.cam)
            lines.append(f"FK vs camera: {s0['rms']:.1f} mm rms, worst {s0['max']:.1f} mm, on average "
                         f"x {s0['mean_xy'][0]:+.1f} / y {s0['mean_xy'][1]:+.1f} mm.")
            lines.append("Best fit: " + ", ".join(f"{nm} {v:+.1f}{u} (±{sd:.1f})" for nm, v, sd, u in self.fit.change)
                         + f" → {self.fit.after['rms']:.1f} mm rms.")
            report.update(errors_mm=np.round(e, 2).tolist(), before=s0, after=self.fit.after,
                          fit={nm: [round(float(v), 3), round(float(sd), 3), u] for nm, v, sd, u in self.fit.change})
        else:
            lines.append("The camera is not placed, so there is nothing to compare with: PLACE CAMERA FROM THE ARM, "
                         "or place it with the ArUco paper and check again.")
        REPORT.parent.mkdir(parents=True, exist_ok=True)
        REPORT.write_text(yaml.safe_dump(report, sort_keys=False, allow_unicode=True))
        lines.append(f"Saved to {REPORT}.")
        self.alarms.log("SYSTEM", "Arm check: " + lines[1])
        self._say("  ".join(lines))

    def _place(self):
        from rrr_vision.table_map import ARM_MODEL
        try:
            cam, rms = A.camera_from_arm(self.samples, self.cam)
        except ValueError as e:
            self._say(f"Cannot place the camera: {e}", True)
            return
        err = A.summary(A.errors(self.samples, cam))
        cam.info.update(pose_from="arm (gripper bolts)", arm_model=ARM_MODEL, pose_rms_px=round(rms, 3),
                        pose_rms_mm=round(err["rms"], 2), pose_created=time.strftime("%Y-%m-%d %H:%M:%S"))
        path = cam.save()
        self.cam = cam
        self.alarms.log("OPERATOR", f"Camera placed from the arm ({err['rms']:.1f} mm)")
        self._say(f"Camera placed from the arm: {rms:.2f} px / {err['rms']:.1f} mm between camera and arm. Saved to "
                  f"{path}; label positions use it from now on.")

    # ------------------------------------------------------------ closing
    def reject(self):
        if self.phase == "running":
            self.abort("stopped by you")
        else:
            super().reject()

    def closeEvent(self, ev):
        self.abort("window closed")
        if self.lens_proc.state() != QProcess.NotRunning:
            self.lens_proc.terminate()
            self.lens_proc.waitForFinished(2000)
        super().closeEvent(ev)


def _show_image(pic: Picture, m, visible: bool):
    from PyQt5.QtGui import QImage
    if not visible or m.encoding not in ("bgr8", "rgb8"):
        return
    q = QImage(bytes(m.data), m.width, m.height, m.step, QImage.Format_RGB888)
    pic.img = q.rgbSwapped() if m.encoding == "bgr8" else q.copy()
    pic.update()
