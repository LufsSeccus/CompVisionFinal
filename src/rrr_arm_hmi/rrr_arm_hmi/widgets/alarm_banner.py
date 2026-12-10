"""Alarm banner: always shows the most important unacknowledged alarm.

Unacknowledged alarms flash (1 Hz), acknowledged ones are steady. When there
is no alarm the banner is plain grey — 'dark when normal'.
"""
from __future__ import annotations

from PyQt5.QtCore import QTimer, pyqtSignal
from PyQt5.QtWidgets import QFrame, QHBoxLayout, QLabel, QPushButton

from .. import theme as T
from ..alarms import AlarmManager, Priority
from .common import AlarmIcon


class AlarmBanner(QFrame):
    ack_all_clicked = pyqtSignal()

    def __init__(self, mgr: AlarmManager, parent=None):
        super().__init__(parent)
        self.mgr = mgr
        self.setFixedHeight(38)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(8, 3, 8, 3)

        self.icon = AlarmIcon(0, 24)
        self.text = QLabel("NO ACTIVE ALARMS")
        self.text.setStyleSheet("font-weight: bold; font-size: 11pt; background: transparent;")
        self.count = QLabel("")
        self.count.setStyleSheet("background: transparent;")
        self.ack_btn = QPushButton("ACK ALL")
        self.ack_btn.setToolTip("Acknowledge all alarms (F9)")
        self.ack_btn.clicked.connect(self.ack_all_clicked)

        lay.addWidget(self.icon)
        lay.addWidget(self.text, 1)
        lay.addWidget(self.count)
        lay.addWidget(self.ack_btn)

        self._phase = True
        self._blink = QTimer(self, interval=500, timeout=self._toggle)
        self._blink.start()
        mgr.alarms_changed.connect(self.refresh)
        self.refresh()

    def _style(self, bg: str, fg: str):
        self.setStyleSheet(f"AlarmBanner {{ background: {bg}; border: 1px solid {T.BORDER}; }}"
                           f"AlarmBanner QLabel {{ color: {fg}; }}")

    def _toggle(self):
        self._phase = not self._phase
        alarms = self.mgr.alarms()
        if alarms and not alarms[0].acked:
            self.icon.visible_phase = self._phase
            self.icon.update()

    def refresh(self):
        alarms = self.mgr.alarms()
        unacked = self.mgr.unacked_count()
        self.ack_btn.setEnabled(unacked > 0)
        if not alarms:
            self._style("#D2D2D2", T.TEXT_DIM)
            self.icon.set_priority(0)
            self.text.setText("NO ACTIVE ALARMS")
            self.count.setText("")
            return
        top = alarms[0]
        self._style("#E8E8E8", T.TEXT)
        self.icon.set_priority(top.priority)
        self.icon.visible_phase = True
        state = "" if top.active else "  (cleared — awaiting ACK)"
        self.text.setText(f"{top.t_in:%H:%M:%S}   {Priority.NAMES[top.priority]}   "
                          f"{top.tag}  —  {top.text}{state}")
        self.count.setText(f"{len(alarms)} alarm(s), {unacked} unacked")
