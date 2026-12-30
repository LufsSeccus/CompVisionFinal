"""Operator controls: target move, hold-to-jog, gripper, speed, home/stop.

HMI rules applied:
* Controls are disabled (greyed) whenever the command would be refused:
  offline, FAULT or E-STOP. The reason is shown in a status line.
* Motion that the operator did not watch being prepared (MOVE, HOME) needs a
  confirmation dialog that states where the arm will go.
* Jog is hold-to-run (dead-man): motion stops when the button is released or
  the window loses focus.
* Targets are pre-checked against the kinematics; reachability is shown as
  text + symbol, never by colour alone.
"""
from __future__ import annotations

import math

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import (QButtonGroup, QDoubleSpinBox, QGridLayout, QGroupBox, QHBoxLayout,
                             QLabel, QMessageBox, QPushButton, QSizePolicy, QSlider, QVBoxLayout,
                             QWidget)

from .. import config as C
from .. import kinematics as K
from .. import theme as T
from ..alarms import AlarmManager
from ..arm_link import ArmLink
from .common import caption, unit_label

MOTION_STATES = ("IDLE", "MOVING")
# (label, mm per click for R and H, deg per click for theta); 0 = hold-to-run
# No finer steps: the cheap servos do not move at all for about a degree (dead band).
JOG_STEPS = (("HOLD", 0.0, 0.0), ("5 mm · 5°", 5.0, 5.0), ("10 mm · 10°", 10.0, 10.0))
JOINT_STEP_DEG = 5.0             # arrows of the typed joint angles
CONFIRM_ABOVE_DEG = 15.0         # typed joint moves bigger than this ask first


def _spin(lo, hi, val=0.0, step=1.0, dec=1, suffix=""):
    s = QDoubleSpinBox()
    s.setRange(lo, hi)
    s.setDecimals(dec)
    s.setSingleStep(step)
    s.setValue(val)
    s.setSuffix(suffix)
    s.setAlignment(Qt.AlignRight)
    s.setKeyboardTracking(False)
    return s


class ControlPanel(QGroupBox):
    def __init__(self, link: ArmLink, alarms: AlarmManager, parent=None):
        super().__init__("MANUAL CONTROL", parent)
        self.link, self.alarms = link, alarms
        self._online = False
        self._state = "UNKNOWN"
        self._jog_dir = (0, 0, 0)
        self._jog_r = None
        self._joint_goal = None          # last JOINT target, while the arm is still moving to it

        outer = QVBoxLayout(self)
        outer.setContentsMargins(6, 10, 6, 6)
        outer.setSpacing(8)

        # --- interlock status line -------------------------------------------
        self.lock_lbl = QLabel()
        self.lock_lbl.setWordWrap(True)
        outer.addWidget(self.lock_lbl)

        # --- target move -------------------------------------------------------
        tgt = QGridLayout()
        reach = C.LINK_A2 + C.LINK_A3
        self.tx = _spin(-reach, reach, 140.0)
        self.ty = _spin(-reach, reach, 0.0)
        self.tz = _spin(-50, C.LINK_D1 + reach, 80.0)
        for i, (name, sp) in enumerate((("X", self.tx), ("Y", self.ty), ("Z", self.tz))):
            tgt.addWidget(caption(f"TARGET {name}"), 0, i)
            tgt.addWidget(sp, 1, i)
            sp.valueChanged.connect(self._check_target)
        tgt.addWidget(unit_label("mm"), 1, 3)
        self.reach_lbl = QLabel()
        tgt.addWidget(self.reach_lbl, 2, 0, 1, 4)
        outer.addLayout(tgt)

        row = QHBoxLayout()
        self.copy_btn = QPushButton("COPY ACTUAL")
        self.copy_btn.setToolTip("Load the current TCP position into the target fields")
        self.lin_btn = QPushButton("MOVE LINEAR")
        self.lin_btn.setToolTip("Straight-line move of the gripper to the target")
        self.ptp_btn = QPushButton("MOVE PTP")
        self.ptp_btn.setToolTip("Joint-interpolated move (path not straight)")
        row.addWidget(self.copy_btn)
        row.addWidget(self.lin_btn)
        row.addWidget(self.ptp_btn)
        outer.addLayout(row)
        self.copy_btn.clicked.connect(self._copy_actual)
        self.lin_btn.clicked.connect(lambda: self._move(linear=True))
        self.ptp_btn.clicked.connect(lambda: self._move(linear=False))

        # --- typed joint angles --------------------------------------------------
        jt = QGridLayout()
        self.joint_spins = []
        for i, (lo, hi) in enumerate(C.JOINT_LIMITS):
            sp = _spin(lo, hi, (0.0, 30.0, 60.0)[i], JOINT_STEP_DEG, 0, "°")
            sp.setToolTip(f"Type an angle ({lo:.0f} to {hi:.0f}°) or use the arrows "
                          f"({JOINT_STEP_DEG:.0f}° steps), then MOVE JOINTS")
            jt.addWidget(caption(f"JOINT {i + 1}"), 0, i)
            jt.addWidget(sp, 1, i)
            sp.valueChanged.connect(self._check_joints)
            self.joint_spins.append(sp)
        self.joint_btn = QPushButton("MOVE JOINTS")
        self.joint_btn.clicked.connect(self._move_joints)
        jt.addWidget(self.joint_btn, 1, 3)
        self.joint_lbl = QLabel()
        jt.addWidget(self.joint_lbl, 2, 0, 1, 4)
        outer.addLayout(jt)

        # --- jog ---------------------------------------------------------------
        # HOLD: hold-to-run (dead-man). A step size: one click = one jog of that size, for
        # putting the tip precisely on a spot (camera calibration).
        jog_box = QWidget()
        jg = QGridLayout(jog_box)
        jg.setContentsMargins(0, 0, 0, 0)
        jg.setHorizontalSpacing(6)
        jg.setVerticalSpacing(6)
        for c in range(3):
            jg.setColumnStretch(c, 1)
        mode_row_cap = caption("JOG")
        mode_row = QHBoxLayout()
        mode_row.setSpacing(4)
        mode_row.addWidget(mode_row_cap)
        mode_row.addStretch(1)
        self.jog_mode = QButtonGroup(self)
        self.jog_mode_btns = []
        for i, (name, step, _) in enumerate(JOG_STEPS):
            b = QPushButton(name)
            b.setCheckable(True)
            b.setChecked(i == 1)
            b.setToolTip("Hold a jog button to move" if step == 0 else
                         f"Each click moves the tip {name.replace(' · ', ' (R, H) or ')} (θ)")
            self.jog_mode.addButton(b, i)
            self.jog_mode_btns.append(b)
            mode_row.addWidget(b)
        jg.addLayout(mode_row, 0, 0, 1, 3)
        # what the buttons move: the tip in (r, θ, h), or one joint at a time
        frame_row = QHBoxLayout()
        frame_row.setSpacing(4)
        frame_row.addWidget(caption("MOVE"))
        frame_row.addStretch(1)
        self.jog_frame = QButtonGroup(self)
        self.jog_frame_btns = []
        for i, name in enumerate(("TIP  R θ H", "JOINTS  J1 J2 J3")):
            b = QPushButton(name)
            b.setCheckable(True)
            b.setChecked(i == 0)
            self.jog_frame.addButton(b, i)
            self.jog_frame_btns.append(b)
            frame_row.addWidget(b)
        self.jog_frame.buttonClicked.connect(lambda _: self._relabel_jog())
        jg.addLayout(frame_row, 1, 0, 1, 3)
        # TIP: cylindrical jog, matching how the arm moves: R = reach out/in, θ = turn the base,
        # H = up/down; (r, θ, h) -> Cartesian JOG packets in kinematics.cylindrical_delta.
        # JOINTS: one joint at a time, sent as absolute JOINT targets.
        self.jog_btns = []
        for col in range(3):
            for row_i, sign in ((2, +1), (3, -1)):
                b = QPushButton()
                b.setAutoRepeat(False)
                b.setMinimumHeight(40)
                b.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
                b.setStyleSheet("font-size: 12pt; font-weight: bold;")
                d = tuple(sign if i == col else 0 for i in range(3))
                b.pressed.connect(lambda d=d: self._jog_press(d))
                b.released.connect(self._jog_release)
                jg.addWidget(b, row_i, col)
                self.jog_btns.append(b)
        self._relabel_jog()
        # live tip position, next to the buttons that move it
        self.tip_lbl = QLabel("TIP  r —   θ —   h —\nx —   y —\nJ1 —   J2 —   J3 —")
        self.tip_lbl.setStyleSheet("font-family: monospace; font-size: 12pt; font-weight: bold;")
        self.tip_lbl.setAlignment(Qt.AlignCenter)
        jg.addWidget(self.tip_lbl, 4, 0, 1, 3)
        outer.addWidget(jog_box)
        self._jog_timer = QTimer(self, interval=C.JOG_PERIOD_MS, timeout=self._jog_tick)

        # --- gripper -------------------------------------------------------------
        gr = QGridLayout()
        gr.addWidget(caption("GRIPPER"), 0, 0, 1, 4)
        self.open_btn = QPushButton("OPEN")
        self.close_btn = QPushButton("CLOSE")
        self.grip_slider = QSlider(Qt.Horizontal)
        self.grip_slider.setRange(int(C.GRIP_LIMITS[0]), int(C.GRIP_LIMITS[1]))
        self.grip_slider.setValue(int(C.GRIP_OPEN))
        self.grip_val = QLabel(f"{C.GRIP_OPEN:.0f}°")
        self.grip_val.setMinimumWidth(44)
        self.grip_set = QPushButton("SET")
        gr.addWidget(self.open_btn, 1, 0)
        gr.addWidget(self.close_btn, 1, 1)
        gr.addWidget(self.grip_slider, 2, 0, 1, 2)
        gr.addWidget(self.grip_val, 2, 2)
        gr.addWidget(self.grip_set, 2, 3)
        self.grip_save = QPushButton("SAVE AS CLOSE")
        self.grip_save.setToolTip("Use the slider's angle for CLOSE and for the pick test from now on")
        gr.addWidget(self.grip_save, 1, 2, 1, 2)
        outer.addLayout(gr)
        self.grip_save.clicked.connect(self._save_close)
        self.link.close_angle_changed.connect(self._show_close)
        self._show_close(self.link.close_angle)
        self.open_btn.clicked.connect(lambda: self._send_logged("Gripper OPEN", self.link.grip_open))
        self.close_btn.clicked.connect(lambda: self._send_logged(
            f"Gripper CLOSE {self.link.close_angle:.0f}°", self.link.grip_close))
        self.grip_slider.valueChanged.connect(lambda v: self.grip_val.setText(f"{v}°"))
        self.grip_set.clicked.connect(lambda: self._send_logged(
            f"Gripper SET {self.grip_slider.value()}°", lambda: self.link.grip(self.grip_slider.value())))

        # --- speed -----------------------------------------------------------------
        sp = QHBoxLayout()
        sp.addWidget(caption("SPEED"))
        self.speed = _spin(*C.SPEED_LIMITS, C.DEFAULT_SPEED, 5.0, 0, " mm/s")
        self.speed_set = QPushButton("SET")
        sp.addWidget(self.speed, 1)
        sp.addWidget(self.speed_set)
        outer.addLayout(sp)
        self.speed_set.clicked.connect(lambda: self._send_logged(
            f"Speed SET {self.speed.value():.0f} mm/s", lambda: self.link.set_speed(self.speed.value())))

        # --- home / stop ---------------------------------------------------------
        hs = QHBoxLayout()
        self.home_btn = QPushButton("HOME")
        self.up_btn = QPushButton("ARM UP")
        self.up_btn.setToolTip("Upright and turned to its left, out of the camera picture, so it hides no label")
        self.stop_btn = QPushButton("STOP  (Esc)")
        self.stop_btn.setToolTip("Controlled stop: the arm holds its current position")
        hs.addWidget(self.home_btn)
        hs.addWidget(self.up_btn)
        hs.addWidget(self.stop_btn)
        outer.addLayout(hs)
        self.home_btn.clicked.connect(self._home)
        self.up_btn.clicked.connect(self._up)
        self.stop_btn.clicked.connect(lambda: self._send_logged("STOP", self.link.stop))
        outer.addStretch(1)

        self._motion_widgets = [*self.joint_spins, self.joint_btn, self.tx, self.ty, self.tz, self.copy_btn, self.lin_btn, self.ptp_btn,
                                *self.jog_btns, *self.jog_mode_btns, *self.jog_frame_btns, self.open_btn, self.close_btn, self.grip_slider,
                                self.grip_set, self.grip_save, self.speed, self.speed_set, self.home_btn, self.up_btn]
        self._check_target()
        self._check_joints()
        self.set_interlock(False, "UNKNOWN")

    # ------------------------------------------------------------ interlocks
    def set_interlock(self, online: bool, state: str):
        self._online, self._state = online, state
        motion_ok = online and state in MOTION_STATES
        for w in self._motion_widgets:
            w.setEnabled(motion_ok)
        self.stop_btn.setEnabled(online)
        if motion_ok:
            self._check_target()
            self._check_joints()
        if not motion_ok:
            self._jog_stop(send=False)
        if not online:
            text, fg = "⛔ Controls locked: no connection to the arm controller.", T.TEXT_DIM
        elif state == "ESTOP":
            text, fg = "⛔ Controls locked: E-STOP active. Clear the cause, then press RESET.", T.TEXT
        elif state == "FAULT":
            text, fg = "⛔ Controls locked: arm FAULT. Acknowledge, then press RESET.", T.TEXT
        elif state not in MOTION_STATES:
            text, fg = f"⛔ Controls locked: arm state {state}.", T.TEXT_DIM
        else:
            text, fg = "✔ Controls enabled.", T.TEXT_DIM
        self.lock_lbl.setText(text)
        self.lock_lbl.setStyleSheet(f"color: {fg}; font-weight: bold;")

    # ------------------------------------------------------------ helpers
    def _send_logged(self, text: str, fn):
        if fn():
            self.alarms.log("OPERATOR", text)

    def _target(self):
        return self.tx.value(), self.ty.value(), self.tz.value()

    def _check_target(self):
        q, why = K.inverse(*self._target())
        if q is None:
            self.reach_lbl.setText(f"✖ Target not reachable ({why})")
            self.reach_lbl.setStyleSheet(f"color: {T.TEXT}; font-weight: bold;")
        else:
            self.reach_lbl.setText(f"✔ Reachable  J1 {q.j1:+.0f}°  J2 {q.j2:+.0f}°  J3 {q.j3:+.0f}°")
            self.reach_lbl.setStyleSheet(f"color: {T.TEXT_DIM};")
        ok = q is not None and self._online and self._state in MOTION_STATES
        self.lin_btn.setEnabled(ok)
        self.ptp_btn.setEnabled(ok)

    def _copy_actual(self):
        t = self.link.last
        if t:
            for sp, v in zip((self.tx, self.ty, self.tz), t.pos):
                sp.setValue(v)
            self._show_joints(t.q)

    def _show_joints(self, q):
        for sp, v in zip(self.joint_spins, q):
            sp.setValue(v)

    def _check_joints(self):
        """Where the typed angles put the jaw tips; refuse poses far below the table."""
        x, y, z = K.forward(K.Joints(*(sp.value() for sp in self.joint_spins)))
        r = math.hypot(x, y)
        low = z < C.LOWEST_Z
        self.joint_lbl.setText(f"✖ Tip would be {-z:.0f} mm below the table" if low else
                               f"✔ Tip goes to r {r:.0f}  h {z:.0f} mm")
        self.joint_lbl.setStyleSheet(f"color: {T.TEXT if low else T.TEXT_DIM};"
                                     + (" font-weight: bold;" if low else ""))
        self.joint_btn.setEnabled(not low and self._online and self._state in MOTION_STATES)

    def _move_joints(self):
        for sp in self.joint_spins:
            sp.interpretText()                   # take a number still being typed
        q = [sp.value() for sp in self.joint_spins]
        self._check_joints()
        t = self.link.last
        if t is None or not self.joint_btn.isEnabled():
            return
        big = max(abs(a - b) for a, b in zip(q, t.q))
        if big > CONFIRM_ABOVE_DEG and not self._confirm(
                "Confirm motion", "Move joints\n\nfrom  " + " / ".join(f"{v:.0f}°" for v in t.q)
                + "\nto    " + " / ".join(f"{v:.0f}°" for v in q) + "\n\nWorkspace clear?"):
            return
        self._send_logged("JOINT -> " + " / ".join(f"{v:.0f}°" for v in q), lambda: self._send_joint(q))

    def _send_joint(self, q):
        self._joint_goal = list(q)
        return self.link.joint(*q)

    def _confirm(self, title: str, text: str) -> bool:
        box = QMessageBox(QMessageBox.Question, title, text, QMessageBox.Yes | QMessageBox.Cancel, self)
        box.setDefaultButton(QMessageBox.Cancel)          # safe default
        box.button(QMessageBox.Yes).setText("EXECUTE")
        return box.exec_() == QMessageBox.Yes

    def _move(self, linear: bool):
        x, y, z = self._target()
        t = self.link.last
        frm = f"({t.pos[0]:.1f}, {t.pos[1]:.1f}, {t.pos[2]:.1f})" if t else "?"
        dist = math.dist(t.pos, (x, y, z)) if t else float("nan")
        kind = "LINEAR" if linear else "PTP (joint)"
        if not self._confirm("Confirm motion",
                             f"Move {kind}\n\nfrom  {frm} mm\nto    ({x:.1f}, {y:.1f}, {z:.1f}) mm\n"
                             f"distance {dist:.1f} mm\n\nWorkspace clear?"):
            return
        fn = (lambda: self.link.move(x, y, z)) if linear else (lambda: self.link.movej(x, y, z))
        self._send_logged(f"MOVE {kind} -> ({x:.1f}, {y:.1f}, {z:.1f})", fn)

    def _save_close(self):
        self.link.set_close_angle(self.grip_slider.value())
        self.alarms.log("OPERATOR", f"Gripper CLOSE is now {self.link.close_angle:.0f}°")

    def _show_close(self, angle: float):
        self.close_btn.setText(f"CLOSE  {angle:.0f}°")

    def _home(self):
        if self._confirm("Confirm motion", "Move the arm to the HOME pose?\n\nWorkspace clear?"):
            self._send_logged("HOME", self.link.home)

    def _up(self):
        if self._confirm("Confirm motion", "Move the arm upright and to its left, out of the camera picture?\n\n"
                                           "Workspace clear?"):
            self._send_logged("ARM UP (J " + " / ".join(f"{v:.0f}" for v in C.UP_POSE) + ")",
                              lambda: self.link.joint(*C.UP_POSE))

    JOG_LABELS = ((("R", "out", "in"), ("θ", "left", "right"), ("H", "up", "down")),
                  (("J1", "left", "right"), ("J2", "fwd", "back"), ("J3", "down", "up")))

    def _joint_frame(self) -> bool:
        return self.jog_frame.checkedId() == 1

    def _relabel_jog(self):
        if hasattr(self, "_jog_timer"):
            self._jog_stop()
        labels = self.JOG_LABELS[1 if self._joint_frame() else 0]
        for i, b in enumerate(self.jog_btns):
            name, plus, minus = labels[i // 2]
            b.setText(f"{name} {'+' if i % 2 == 0 else '−'}  {plus if i % 2 == 0 else minus}")

    def update_telemetry(self, t):
        if t.state != "MOVING":
            self._joint_goal = None
        x, y, z = t.pos
        r, th, h = K.to_cylindrical(x, y, z)
        j1, j2, j3 = t.q
        self.tip_lbl.setText(f"TIP  r {r:6.1f}   θ {th:+6.1f}°   h {h:6.1f}\n"
                             f"x {x:6.1f}   y {y:6.1f}  mm\n"
                             f"J1 {j1:+6.1f}°  J2 {j2:+6.1f}°  J3 {j3:+6.1f}°")

    # ------------------------------------------------------------ jog
    def _jog_steps(self):
        _, mm, deg = JOG_STEPS[max(self.jog_mode.checkedId(), 0)]
        return mm, deg

    def _jog_send(self, d, mm, deg, keep_r=None):
        """d = (r, θ, h) unit direction; mm for R/H and deg for θ."""
        if self.link.last is None:
            return
        self._joint_goal = None
        delta = K.cylindrical_delta(self.link.last.pos, d[0] * mm, d[1] * deg, d[2] * mm,
                                    keep_r=keep_r)
        if delta is None:                       # on the base axis: R/θ undefined
            if d[2] == 0:
                return
            delta = (0.0, 0.0, d[2] * mm)
        self.link.jog(*delta)

    def _joint_target(self, d, deg):
        """Current joints + deg on the jogged joint, clamped to the limits. deg None = go to
        the limit (hold mode: the arm runs at its joint speed until STOP on release)."""
        # quick clicks add up: count from where the arm is going, not from where it is now
        q = list(self._joint_goal or self.link.last.q)
        k = next(i for i, v in enumerate(d) if v)
        lo, hi = C.JOINT_LIMITS[k]
        q[k] = (hi if d[k] > 0 else lo) if deg is None else q[k] + d[k] * deg
        q[k] = min(max(q[k], lo), hi)
        return q

    def _jog_press(self, d):
        if not (self._online and self._state in MOTION_STATES) or self.link.last is None:
            return
        mm, deg = self._jog_steps()
        if self._joint_frame():
            if mm == 0:
                self._send_joint(self._joint_target(d, None))
                self._jog_dir = d
                self._jog_r = None
                self._jog_timer.start()        # marks the jog active: release sends STOP
            else:
                q = self._joint_target(d, deg)
                self._send_joint(q)
                self._show_joints(q)
        elif mm == 0:
            self._jog_start(d)
        elif d[1]:                             # θ step = J1 turns: exact, no 10 mm jog limit
            self._send_joint(self._joint_target((d[1], 0, 0), deg))
        else:
            self._jog_send(d, mm, deg)

    def _jog_release(self):
        if self._jog_steps()[0] == 0:
            self._jog_stop()

    # dead-man hold-to-run
    def _jog_start(self, d):
        if not (self._online and self._state in MOTION_STATES):
            return
        self._jog_dir = d
        # held θ: keep the radius the jog started at
        self._jog_r = (K.to_cylindrical(*self.link.last.pos)[0]
                       if self.link.last and d[1] else None)
        self._jog_tick()
        self._jog_timer.start()

    def _jog_tick(self):
        if self._joint_frame():
            return                             # one JOINT target was sent on press
        v = self.link.last.speed if self.link.last else C.DEFAULT_SPEED
        step = min(v * C.JOG_LOOKAHEAD_S, C.JOG_MAX_STEP_MM)
        # θ at the same tip speed along the arc: step mm of arc = step / r rad
        r = K.to_cylindrical(*self.link.last.pos)[0] if self.link.last else 100.0
        deg = math.degrees(step / max(r, 20.0))
        self._jog_send(self._jog_dir, step, deg, keep_r=self._jog_r)

    def _jog_stop(self, send: bool = True):
        was = self._jog_timer.isActive()
        self._jog_timer.stop()
        if was:
            self._joint_goal = None
        if was and send:
            self.link.stop()

    def release_all(self):
        """Called when the window loses focus (dead-man behaviour)."""
        self._jog_stop()
