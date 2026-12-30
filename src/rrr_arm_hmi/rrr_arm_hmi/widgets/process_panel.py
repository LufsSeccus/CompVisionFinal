"""Process values: TCP position, target, joints (with range bars), gripper, speed."""
from __future__ import annotations

from PyQt5.QtWidgets import QGridLayout, QGroupBox, QProgressBar, QVBoxLayout, QWidget

from .. import config as C
from ..protocol import Telemetry
from .common import RangeBar, caption, unit_label, value_label

NA = "—"


class ProcessPanel(QGroupBox):
    def __init__(self, parent=None):
        super().__init__("PROCESS VALUES", parent)
        outer = QVBoxLayout(self)
        outer.setContentsMargins(6, 10, 6, 6)

        # --- TCP actual vs target -------------------------------------------
        g = QGridLayout()
        g.setHorizontalSpacing(6)
        g.addWidget(QWidget(), 0, 0)            # blank corner (an empty label could size itself wrongly)
        g.addWidget(caption("ACTUAL"), 0, 1)
        g.addWidget(caption("TARGET"), 0, 2)
        self.pos, self.tgt = [], []
        for i, ax in enumerate("XYZ"):
            g.addWidget(caption(f"TCP {ax}"), i + 1, 0)
            a, t = value_label(NA, 86), value_label(NA, 86)
            self.pos.append(a)
            self.tgt.append(t)
            g.addWidget(a, i + 1, 1)
            g.addWidget(t, i + 1, 2)
            g.addWidget(unit_label("mm"), i + 1, 3)
        outer.addLayout(g)

        # --- joints with analog range bars ----------------------------------
        j = QGridLayout()
        j.setHorizontalSpacing(6)
        self.jval, self.jbar, self.sval = [], [], []
        j.addWidget(caption("JOINT"), 0, 0)
        j.addWidget(caption("ANGLE"), 0, 1)
        j.addWidget(caption("RANGE (limits)"), 0, 3)
        j.addWidget(caption("SERVO"), 0, 4)
        for i, (lo, hi) in enumerate(C.JOINT_LIMITS):
            j.addWidget(caption(f"J{i + 1}"), i + 1, 0)
            v = value_label(NA, 70)
            b = RangeBar(lo, hi)
            s = value_label(NA, 54)
            self.jval.append(v)
            self.jbar.append(b)
            self.sval.append(s)
            j.addWidget(v, i + 1, 1)
            j.addWidget(unit_label("°"), i + 1, 2)
            j.addWidget(b, i + 1, 3)
            j.addWidget(s, i + 1, 4)
        j.setColumnStretch(3, 1)
        outer.addLayout(j)

        # --- gripper / speed / motion progress -------------------------------
        m = QGridLayout()
        m.setHorizontalSpacing(6)
        m.addWidget(caption("GRIPPER"), 0, 0)
        self.grip = value_label(NA, 70)
        m.addWidget(self.grip, 0, 1)
        m.addWidget(unit_label("°"), 0, 2)
        self.grip_bar = RangeBar(*C.GRIP_LIMITS, warn_band=0.0)
        m.addWidget(self.grip_bar, 0, 3)

        m.addWidget(caption("SPEED"), 1, 0)
        self.speed = value_label(NA, 70)
        m.addWidget(self.speed, 1, 1)
        m.addWidget(unit_label("mm/s"), 1, 2)

        m.addWidget(caption("MOTION"), 2, 0)
        self.prog = QProgressBar()
        self.prog.setRange(0, 100)
        self.prog.setFormat("%p %")
        m.addWidget(self.prog, 2, 1, 1, 3)

        m.addWidget(caption("WIFI RSSI"), 3, 0)
        self.rssi = value_label(NA, 70)
        m.addWidget(self.rssi, 3, 1)
        m.addWidget(unit_label("dBm"), 3, 2)
        m.setColumnStretch(3, 1)
        outer.addLayout(m)
        outer.addStretch(1)

    def update_telemetry(self, t: Telemetry):
        for i in range(3):
            self.pos[i].setText(f"{t.pos[i]:8.1f}")
            self.tgt[i].setText(f"{t.tgt[i]:8.1f}")
            self.jval[i].setText(f"{t.q[i]:+7.1f}")
            self.jbar[i].set_value(t.q[i])
            self.sval[i].setText(f"{t.servo[i]:5.1f}")
        self.grip.setText(f"{t.grip:6.1f}")
        self.grip_bar.set_value(t.grip)
        self.speed.setText(f"{t.speed:6.1f}")
        self.prog.setValue(int(t.progress * 100))
        self.rssi.setText(f"{t.rssi:4d}" if t.rssi else "AP")

    def clear(self):
        for lbl in self.pos + self.tgt + self.jval + self.sval + [self.grip, self.speed, self.rssi]:
            lbl.setText(NA)
        for b in self.jbar + [self.grip_bar]:
            b.set_value(None)
        self.prog.setValue(0)
