"""Top status bar: identity, link status, arm state, clock.

Always visible, fixed position (ISA-101 level-1 overview information).
"""
from __future__ import annotations

from datetime import datetime

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import QFrame, QHBoxLayout, QLabel, QVBoxLayout

from .. import theme as T
from ..arm_link import LinkState

# Arm state -> (background, foreground). Normal states stay grey; only
# abnormal ones use the reserved alarm colours.
STATE_STYLE = {
    "IDLE": ("#E6E6E6", T.TEXT),
    "MOVING": ("#E6E6E6", T.INFO_BLUE),
    "BOOT": ("#E6E6E6", T.TEXT_DIM),
    "FAULT": (T.ALARM_HIGH, "#FFFFFF"),
    "ESTOP": (T.ALARM_HIGH, "#FFFFFF"),
    "UNKNOWN": ("#D2D2D2", T.TEXT_DIM),
}

LINK_STYLE = {
    LinkState.CONNECTED: ("#E6E6E6", T.OK_DIM, "● ONLINE"),
    LinkState.CONNECTING: ("#E6E6E6", T.TEXT_DIM, "○ CONNECTING"),
    LinkState.DISCONNECTED: ("#D2D2D2", T.TEXT_DIM, "○ NO ARM"),
    LinkState.COMM_LOSS: (T.ALARM_HIGH, "#FFFFFF", "■ COMM LOSS"),
}


def _box(title: str, min_w: int):
    frame = QFrame()
    frame.setFrameShape(QFrame.Box)
    frame.setStyleSheet(f"QFrame {{ border: 1px solid {T.BORDER}; background: #E6E6E6; }}"
                        "QLabel { border: none; background: transparent; }")
    lay = QVBoxLayout(frame)
    lay.setContentsMargins(8, 2, 8, 2)
    lay.setSpacing(0)
    cap = QLabel(title)
    cap.setStyleSheet(f"color: {T.TEXT_DIM}; font-size: 7pt; font-weight: bold;")
    val = QLabel("—")
    val.setStyleSheet("font-size: 13pt; font-weight: bold;")
    val.setMinimumWidth(min_w)
    lay.addWidget(cap)
    lay.addWidget(val)
    frame.caption = cap
    return frame, val


class HeaderBar(QFrame):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setStyleSheet(f"HeaderBar {{ background: #B4B4B4; border-bottom: 2px solid {T.BORDER}; }}")
        lay = QHBoxLayout(self)
        lay.setContentsMargins(8, 4, 8, 4)
        lay.setSpacing(8)

        title = QLabel("RRR ARM  │  SMART WAREHOUSE CELL")
        title.setStyleSheet("font-size: 14pt; font-weight: bold; background: transparent;")
        sub = QLabel("ArUco pick & place  ·  HMI v2.0 · ROS 2")
        sub.setStyleSheet(f"color: {T.TEXT_DIM}; background: transparent;")
        tbox = QVBoxLayout()
        tbox.setSpacing(0)
        tbox.addWidget(title)
        tbox.addWidget(sub)
        lay.addLayout(tbox)
        lay.addStretch(1)

        self._link_frame, self.link_val = _box("LINK", 150)
        self._ep_frame, self.ep_val = _box("ARM NAMESPACE", 170)
        self._state_frame, self.state_val = _box("ARM STATE", 120)
        self._fault_frame, self.fault_val = _box("FAULT", 140)
        self._clock_frame, self.clock_val = _box("DATE / TIME", 175)
        self.ep_val.setStyleSheet("font-size: 10pt; font-weight: bold; font-family: monospace;")
        self.clock_val.setStyleSheet("font-size: 10pt; font-weight: bold; font-family: monospace;")
        for f in (self._link_frame, self._ep_frame, self._state_frame, self._fault_frame, self._clock_frame):
            lay.addWidget(f)

        self._tick = QTimer(self, interval=1000, timeout=self._update_clock)
        self._tick.start()
        self._update_clock()
        self.set_link(LinkState.DISCONNECTED, "—")
        self.set_arm_state("UNKNOWN", "NONE")

    def _update_clock(self):
        self.clock_val.setText(datetime.now().strftime("%Y-%m-%d %H:%M:%S"))

    @staticmethod
    def _paint(frame: QFrame, bg: str, fg: str, val: QLabel):
        frame.setStyleSheet(f"QFrame {{ border: 1px solid {T.BORDER}; background: {bg}; }}"
                            "QLabel { border: none; background: transparent; }")
        val.setStyleSheet(f"font-size: 13pt; font-weight: bold; color: {fg};")
        cap_fg = fg if bg not in ("#E6E6E6", "#D2D2D2") else T.TEXT_DIM
        frame.caption.setStyleSheet(f"color: {cap_fg}; font-size: 7pt; font-weight: bold;")

    def set_link(self, state: str, endpoint: str):
        bg, fg, text = LINK_STYLE.get(state, LINK_STYLE[LinkState.DISCONNECTED])
        self._paint(self._link_frame, bg, fg, self.link_val)
        self.link_val.setText(text)
        self.ep_val.setText(endpoint)

    def set_arm_state(self, state: str, fault: str):
        bg, fg = STATE_STYLE.get(state, STATE_STYLE["UNKNOWN"])
        self._paint(self._state_frame, bg, fg, self.state_val)
        self.state_val.setText(state)
        if fault and fault != "NONE":
            self._paint(self._fault_frame, T.ALARM_HIGH, "#FFFFFF", self.fault_val)
            self.fault_val.setText(fault)
        else:
            self._paint(self._fault_frame, "#E6E6E6", T.TEXT_DIM, self.fault_val)
            self.fault_val.setText("NONE")
        self.fault_val.setAlignment(Qt.AlignLeft)
