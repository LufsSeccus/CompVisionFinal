"""Alarm summary (active alarms with ACK) and event journal."""
from __future__ import annotations

from PyQt5.QtCore import QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QPainter
from PyQt5.QtWidgets import (QAbstractItemView, QHBoxLayout, QHeaderView, QPushButton,
                             QStyledItemDelegate, QTableWidget, QTableWidgetItem, QTabWidget,
                             QVBoxLayout, QWidget)

from .. import theme as T
from ..alarms import AlarmManager, Event, Priority
from .common import draw_alarm_shape

ROLE_PRIO = Qt.UserRole + 1
ROLE_BLINK = Qt.UserRole + 2


class _PriorityDelegate(QStyledItemDelegate):
    """Draws the priority symbol; unacked alarms blink."""

    def __init__(self, table):
        super().__init__(table)
        self.phase = True

    def paint(self, p: QPainter, opt, idx):
        super().paint(p, opt, idx)
        prio = idx.data(ROLE_PRIO)
        if not prio or (idx.data(ROLE_BLINK) and not self.phase):
            return
        s = min(opt.rect.height() - 4, 18)
        r = QRectF(opt.rect.left() + 4, opt.rect.center().y() - s / 2, s, s)
        draw_alarm_shape(p, r, prio)


def _table(headers):
    t = QTableWidget(0, len(headers))
    t.setHorizontalHeaderLabels(headers)
    t.verticalHeader().setVisible(False)
    t.setEditTriggers(QAbstractItemView.NoEditTriggers)
    t.setSelectionBehavior(QAbstractItemView.SelectRows)
    t.setSelectionMode(QAbstractItemView.SingleSelection)
    t.horizontalHeader().setStretchLastSection(True)
    t.verticalHeader().setDefaultSectionSize(22)
    return t


class AlarmTable(QTabWidget):
    def __init__(self, mgr: AlarmManager, parent=None):
        super().__init__(parent)
        self.mgr = mgr
        self.tabBar().setElideMode(Qt.ElideNone)
        self.tabBar().setStyleSheet("QTabBar::tab { min-width: 220px; }")

        # --- active alarms ----------------------------------------------------
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(4, 4, 4, 4)
        self.alarms = _table(["PRIO", "TIME IN", "TAG", "DESCRIPTION", "STATE"])
        self.delegate = _PriorityDelegate(self.alarms)
        self.alarms.setItemDelegateForColumn(0, self.delegate)
        h = self.alarms.horizontalHeader()
        h.setSectionResizeMode(0, QHeaderView.Fixed)
        self.alarms.setColumnWidth(0, 90)
        self.alarms.setColumnWidth(1, 80)
        self.alarms.setColumnWidth(2, 140)
        self.alarms.setColumnWidth(3, 420)
        lay.addWidget(self.alarms)
        row = QHBoxLayout()
        row.addStretch(1)
        self.ack_btn = QPushButton("ACK SELECTED")
        self.ack_all_btn = QPushButton("ACK ALL  (F9)")
        row.addWidget(self.ack_btn)
        row.addWidget(self.ack_all_btn)
        lay.addLayout(row)
        self.addTab(page, "ALARMS")
        self.ack_btn.clicked.connect(self._ack_selected)
        self.ack_all_btn.clicked.connect(mgr.ack_all)

        # --- event journal --------------------------------------------------------
        self.events = _table(["TIME", "TYPE", "EVENT"])
        self.events.setColumnWidth(0, 150)
        self.events.setColumnWidth(1, 90)
        self.addTab(self.events, "EVENT JOURNAL")

        mgr.alarms_changed.connect(self.refresh)
        mgr.event_added.connect(self.add_event)
        self._blink = QTimer(self, interval=500, timeout=self._toggle)
        self._blink.start()
        self.refresh()

    def _toggle(self):
        self.delegate.phase = not self.delegate.phase
        self.alarms.viewport().update()

    def refresh(self):
        alarms = self.mgr.alarms()
        self.alarms.setRowCount(len(alarms))
        for r, a in enumerate(alarms):
            prio = QTableWidgetItem(f"      {Priority.NAMES[a.priority]}")
            prio.setData(ROLE_PRIO, a.priority)
            prio.setData(ROLE_BLINK, not a.acked)
            cells = [prio, QTableWidgetItem(f"{a.t_in:%H:%M:%S}"), QTableWidgetItem(a.tag),
                     QTableWidgetItem(a.text + (f"  (x{a.count})" if a.count > 1 else "")),
                     QTableWidgetItem(a.state_text)]
            for c, it in enumerate(cells):
                it.setData(Qt.UserRole, a.tag)
                if not a.acked:
                    f = it.font()
                    f.setBold(True)
                    it.setFont(f)
                if not a.active:
                    it.setForeground(QColor(T.TEXT_DIM))
                self.alarms.setItem(r, c, it)
        self.ack_btn.setEnabled(bool(alarms))
        self.ack_all_btn.setEnabled(self.mgr.unacked_count() > 0)
        n = self.mgr.unacked_count()
        self.setTabText(0, f"ALARMS ({len(alarms)})" + (f"  \u2022  {n} UNACK" if n else ""))

    def _ack_selected(self):
        it = self.alarms.currentItem()
        if it:
            self.mgr.ack(it.data(Qt.UserRole))

    def add_event(self, ev: Event):
        self.events.insertRow(0)
        self.events.setItem(0, 0, QTableWidgetItem(f"{ev.time:%Y-%m-%d %H:%M:%S}"))
        self.events.setItem(0, 1, QTableWidgetItem(ev.kind))
        self.events.setItem(0, 2, QTableWidgetItem(ev.text))
        if self.events.rowCount() > 1000:
            self.events.setRowCount(1000)
