"""Main HMI screen.

Layout (ISA-101: fixed, consistent positions; most important info top-left):

  +---------------------------------------------------------------------+
  | HEADER: title | LINK | ARM NAMESPACE | ARM STATE | FAULT | DATE/TIME|
  | ALARM BANNER (most important unacked alarm)            [ACK ALL]    |
  +------------------------------------------+--------------------------+
  | CAMERA (sensor_msgs/Image from vision)   | [OPERATION] [MANUAL]     |
  |                                          | OPERATION: camera/arm    |
  |                                          |  jobs, values, connection|
  |                                          | MANUAL: moves, jog, grip |
  +------------------------------------------+--------------------------+
  | ALARMS / EVENT JOURNAL                              | E-STOP | RESET |
  +---------------------------------------------------------------------+
"""
from __future__ import annotations

import sys

from PyQt5.QtCore import QProcess, Qt
from PyQt5.QtGui import QKeySequence
from PyQt5.QtWidgets import (QGridLayout, QApplication, QFrame, QGroupBox, QHBoxLayout, QMainWindow, QPushButton,
                             QScrollArea, QShortcut, QSplitter, QTabWidget, QVBoxLayout, QWidget)

from . import config as C
from .alarms import AlarmManager, Priority
from .arm_link import ArmLink, LinkState
from .camera import FrameSource, NullCameraSource
from .protocol import Ack, Telemetry
from .widgets.alarm_banner import AlarmBanner
from .widgets.alarm_table import AlarmTable
from .widgets.arm_check_dialog import ArmCheckDialog
from .widgets.calib_dialog import CalibDialog
from .widgets.camera_view import CameraView
from .widgets.connection_panel import ConnectionPanel
from .widgets.control_panel import ControlPanel
from .widgets.header_bar import HeaderBar
from .widgets.pick_dialog import PickDialog
from .widgets.process_panel import ProcessPanel


class MainWindow(QMainWindow):
    def __init__(self, link: ArmLink, camera: FrameSource | None = None):
        super().__init__()
        self.setWindowTitle("RRR Arm — Smart Warehouse HMI (ROS 2)")
        self.resize(1500, 920)

        self.alarms = AlarmManager(self)
        self.link = link
        self._last_state = None

        # ---------------------------------------------------------------- widgets
        self.header = HeaderBar()
        self.banner = AlarmBanner(self.alarms)
        self.camera_view = CameraView()
        self.conn = ConnectionPanel()
        self.conn.set_namespace(link.namespace)
        self.process = ProcessPanel()
        self.control = ControlPanel(self.link, self.alarms)
        self.alarm_table = AlarmTable(self.alarms)

        # camera jobs in their own windows, so jogging and E-STOP stay usable next to them
        self.tools = QGroupBox("CAMERA AND ARM")
        tl = QGridLayout(self.tools)
        tl.setContentsMargins(6, 10, 6, 6)
        self.calib_btn = QPushButton("CALIBRATE CAMERA")
        self.calib_btn.setToolTip("Match camera pixels to arm positions (opens its own window)")
        self.pick_btn = QPushButton("PICK TEST")
        self.pick_btn.setToolTip("Lift one labelled block and put it back, step by step")
        self.check_btn = QPushButton("ARM CHECK")
        self.check_btn.setToolTip("Camera model (checkerboard) and how far the arm is from its kinematics "
                                  "(ArUco marker on the forearm)")
        tl.addWidget(self.pick_btn, 0, 0, 1, 2)            # the one used most, full width
        tl.addWidget(self.calib_btn, 1, 0)
        tl.addWidget(self.check_btn, 1, 1)
        for b in (self.pick_btn, self.calib_btn, self.check_btn):
            b.setMinimumHeight(40)
        self.calib = QProcess(self)
        self.calib.setProcessChannelMode(QProcess.ForwardedChannels)
        self.pick = PickDialog(self.link, self.alarms, self)
        self.auto = CalibDialog(self.link, self.alarms, self)
        self.check = ArmCheckDialog(self.link, self.alarms, self)
        self.sequences = (self.pick, self.auto, self.check)

        self.estop_btn = QPushButton("E-STOP")
        self.estop_btn.setObjectName("estop")
        self.estop_btn.setToolTip("Software emergency stop (latched). Does NOT replace the hardware "
                                  "E-stop on the servo supply.")
        self.estop_btn.setMinimumWidth(170)
        self.reset_btn = QPushButton("RESET")
        self.reset_btn.setToolTip("Reset fault / release E-STOP (after the cause is cleared)")
        self.reset_btn.setMinimumHeight(40)

        # ---------------------------------------------------------------- layout
        left = QSplitter(Qt.Vertical)
        left.addWidget(self.camera_view)
        left.setStretchFactor(0, 1)

        # Right column in two tabs: OPERATION (the camera/arm jobs, the values, the connection) and
        # MANUAL (typed moves, jog, gripper, speed, home). E-STOP and RESET stay outside the tabs.
        # Each tab scrolls: in a plain layout Qt squeezes widgets below their size and they overlap.
        def scrolled(*widgets):
            page = QWidget()
            pl = QVBoxLayout(page)
            pl.setContentsMargins(0, 0, 0, 0)
            for w in widgets:
                pl.addWidget(w)
            pl.addStretch(1)
            area = QScrollArea()
            area.setWidget(page)
            area.setWidgetResizable(True)
            area.setFrameShape(QFrame.NoFrame)
            area.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
            return area

        right_scroll = QTabWidget()
        right_scroll.addTab(scrolled(self.tools, self.process, self.conn), "OPERATION")
        right_scroll.addTab(scrolled(self.control), "MANUAL")
        right_scroll.setMinimumWidth(450)
        right_scroll.setMaximumWidth(540)

        body = QHBoxLayout()
        body.addWidget(left, 1)
        body.addWidget(right_scroll)

        safety = QVBoxLayout()
        safety.addWidget(self.estop_btn, 1)
        safety.addWidget(self.reset_btn)
        bottom = QHBoxLayout()
        bottom.addWidget(self.alarm_table, 1)
        bottom.addLayout(safety)

        bottom_w = QWidget()
        bottom_w.setLayout(bottom)
        bottom_w.setFixedHeight(190)

        central = QWidget()
        v = QVBoxLayout(central)
        v.setContentsMargins(6, 0, 6, 6)
        v.setSpacing(6)
        v.addWidget(self.header)
        v.addWidget(self.banner)
        v.addLayout(body, 1)
        v.addWidget(bottom_w)
        self.setCentralWidget(central)

        # ---------------------------------------------------------------- wiring
        self.conn.namespace_requested.connect(self._set_namespace)
        self.link.graph_changed.connect(self.conn.set_nodes)
        self.link.state_changed.connect(self._on_link_state)
        self.link.telemetry.connect(self._on_telemetry)
        self.link.ack.connect(self._on_ack)
        self.link.controllers_changed.connect(lambda n: self.alarms.set_condition(
            "MULTI_CONTROLLER", n > 1,
            f"{n} arm controllers publish on {self.link.endpoint} (ESP32 + simulator?) — data unreliable",
            Priority.HIGH))

        self.banner.ack_all_clicked.connect(self.alarms.ack_all)
        self.estop_btn.clicked.connect(self._estop)
        self.reset_btn.clicked.connect(self._reset)
        self.calib_btn.clicked.connect(lambda: self._open(self.auto))
        self.auto.manual_requested.connect(self._calibrate)
        self.auto.running_changed.connect(self._on_sequence_running)
        self.calib.finished.connect(self._calibration_closed)
        self.pick_btn.clicked.connect(lambda: self._open(self.pick))
        self.pick.running_changed.connect(self._on_sequence_running)
        self.check_btn.clicked.connect(lambda: self._open(self.check))
        self.check.running_changed.connect(self._on_sequence_running)

        QShortcut(QKeySequence(Qt.Key_Escape), self, activated=self._stop_key)
        QShortcut(QKeySequence(Qt.Key_F9), self, activated=self.alarms.ack_all)
        QApplication.instance().applicationStateChanged.connect(self._on_app_state)

        # camera: ROS image topic from the vision node (empty until it exists)
        self.camera = camera or NullCameraSource()
        self.camera_view.attach(self.camera)
        self.camera.start()

        self.alarms.log("SYSTEM", f"HMI started, waiting for arm on {self.link.endpoint}")
        self._on_link_state(self.link.state)

    # ---------------------------------------------------------------- connection
    def _set_namespace(self, ns: str):
        self.alarms.log("OPERATOR", f"Arm namespace -> /{ns.strip('/')}")
        self.link.set_namespace(ns)
        self.conn.set_namespace(self.link.namespace)
        self._on_link_state(self.link.state)

    def _on_link_state(self, state: str):
        self.header.set_link(state, self.link.endpoint)
        online = state == LinkState.CONNECTED
        self.alarms.log("SYSTEM", f"Link {state} ({self.link.endpoint})")

        self.alarms.set_condition("COMM_LOSS", state == LinkState.COMM_LOSS,
                                  "No status from arm controller — arm stops by watchdog",
                                  Priority.HIGH)
        if not online:
            self._last_state = None
            self.header.set_arm_state("UNKNOWN", "NONE")
            self.process.clear()
        self._update_interlocks("UNKNOWN" if not online else (self._last_state or "UNKNOWN"))

    # ---------------------------------------------------------------- telemetry
    def _on_telemetry(self, t: Telemetry):
        self.header.set_arm_state(t.state, t.fault)
        self.process.update_telemetry(t)
        self.control.update_telemetry(t)

        self.alarms.set_condition("ESTOP", t.state == "ESTOP",
                                  "Emergency stop active — press RESET to release", Priority.HIGH)
        self.alarms.set_condition("ARM_FAULT", t.state == "FAULT",
                                  f"Arm fault: {t.fault}", Priority.HIGH)
        self.alarms.set_condition("WIFI_WEAK", t.rssi != 0 and t.rssi < C.RSSI_WEAK_DBM,
                                  f"Weak Wi-Fi signal ({t.rssi} dBm)", Priority.LOW)

        if t.state != self._last_state:
            if self._last_state is None:
                self.alarms.log("SYSTEM", f"Arm controller online (fw {t.fw})")
            else:
                self.alarms.log("SYSTEM", f"Arm state {self._last_state} -> {t.state}")
            self._last_state = t.state
            self._update_interlocks(t.state)

    def _on_ack(self, a: Ack):
        if not a.ok:
            self.alarms.pulse("CMD_REJECTED", f"{a.cmd} rejected: {a.msg}", Priority.LOW)

    def _update_interlocks(self, state: str):
        online = self.link.is_online
        self.control.set_interlock(online, state)
        # E-STOP stays usable during COMM LOSS: it may still get through.
        self.estop_btn.setEnabled(self.link.state in (LinkState.CONNECTED, LinkState.COMM_LOSS))
        self.reset_btn.setEnabled(online and state in ("FAULT", "ESTOP"))

    # ---------------------------------------------------------------- camera jobs
    def _calibrate(self):
        if self.calib.state() != QProcess.NotRunning:
            return
        self.alarms.log("OPERATOR", "Camera calibration opened")
        # same Python and environment as the HMI; -m avoids a leftover 'ros2 run' child process
        self.calib.start(sys.executable, ["-m", "rrr_vision.calibrate_node", "--ros-args", "-p",
                                          f"arm_namespace:={self.link.namespace}"])

    def _calibration_closed(self, code, _status):
        self.alarms.log("SYSTEM", "Camera calibration closed" if code == 0 else
                        f"Camera calibration ended with an error ({code}), see the terminal")

    @staticmethod
    def _open(window):
        window.show()
        window.raise_()
        window.activateWindow()

    def _on_sequence_running(self, running: bool):
        self.control.release_all()
        self.control.setEnabled(not running)    # no jogging into a running sequence; E-STOP and Esc work
        # only one of pick test, calibration and arm check at a time
        for b in (self.pick_btn, self.calib_btn, self.check_btn):
            b.setEnabled(not running)
        for d in self.sequences:
            if d is not self.sender():
                d.setEnabled(not running)

    # ---------------------------------------------------------------- safety
    def _estop(self):
        self.control.release_all()
        if self.link.estop():
            self.alarms.log("OPERATOR", "E-STOP pressed")
        for d in self.sequences:
            d.abort("E-STOP")

    def _reset(self):
        if self.link.reset():
            self.alarms.log("OPERATOR", "RESET")

    def _stop_key(self):
        self.control.release_all()
        if self.link.stop():
            self.alarms.log("OPERATOR", "STOP (Esc)")
        for d in self.sequences:
            d.abort("stopped by you")

    def _on_app_state(self, state):
        if state != Qt.ApplicationActive:
            self.control.release_all()          # dead-man: no jogging without focus

    def closeEvent(self, ev):
        self.control.release_all()
        for d in self.sequences:
            d.close()
        if self.calib.state() != QProcess.NotRunning:
            self.calib.terminate()
            self.calib.waitForFinished(2000)
        self.camera.stop()
        self.link.close()
        super().closeEvent(ev)
