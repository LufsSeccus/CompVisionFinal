"""2-D schematic of the arm: TOP view (X-Y) and SIDE view (R-Z).

Equipment is drawn in greys; the operator target is a hollow blue marker;
the current TCP is a solid dark marker. Reach envelope is a dashed line.
"""
from __future__ import annotations

import math

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QPainter, QPen
from PyQt5.QtWidgets import QGroupBox, QHBoxLayout, QWidget

from .. import config as C
from .. import kinematics as K
from .. import theme as T

REACH = C.LINK_A2 + C.LINK_A3


class _View(QWidget):
    def __init__(self, mode: str, parent=None):
        super().__init__(parent)
        self.mode = mode                    # "top" | "side"
        self.q: K.Joints | None = None
        self.tcp = None
        self.target = None
        self.markers = []
        self.setMinimumSize(220, 180)

    # world -> screen
    def _frame(self):
        m = 22
        w, h = self.width() - 2 * m, self.height() - 2 * m
        if self.mode == "top":
            span_x, span_y = 2 * REACH + 20, REACH + 30      # x: -R..R, y: shown as forward
            s = min(w / span_x, h / span_y)
            cx = self.width() / 2
            cy = self.height() - m - 10 * s
            return s, cx, cy
        span_x, span_y = 2 * REACH + 20, REACH + C.LINK_D1 + 20
        s = min(w / span_x, h / span_y)
        cx = self.width() / 2
        cy = self.height() - m
        return s, cx, cy

    def _pt(self, a: float, b: float) -> QPointF:
        s, cx, cy = self._frame()
        return QPointF(cx + a * s, cy - b * s)

    def _project(self, p):
        """3-D point -> 2-D view coords (top: X right / Y up; side: signed R, Z)."""
        x, y, z = p
        if self.mode == "top":
            return -y, x            # robot X points 'up' the screen, +Y to the left
        r = math.hypot(x, y)
        if self.q is not None:      # sign of R relative to the current yaw
            yaw = math.radians(self.q.j1)
            r = x * math.cos(yaw) + y * math.sin(yaw)
        return r, z

    def paintEvent(self, _ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor(T.FIELD))
        s, cx, cy = self._frame()

        # grid
        p.setPen(QPen(QColor("#DDDDDD"), 1))
        step = 50
        for k in range(-4, 5):
            a = self._pt(k * step, 0)
            p.drawLine(QPointF(a.x(), 0), QPointF(a.x(), self.height()))
            b = self._pt(0, k * step)
            p.drawLine(QPointF(0, b.y()), QPointF(self.width(), b.y()))

        # reach envelope
        p.setPen(QPen(QColor(T.EQUIP_LIGHT), 1, Qt.DashLine))
        p.setBrush(Qt.NoBrush)
        if self.mode == "top":
            c = self._pt(0, 0)
            p.drawEllipse(c, REACH * s, REACH * s)
            # base Y axis (reference line through the base)
            p.drawLine(self._pt(-REACH, 0), self._pt(REACH, 0))
        else:
            c = self._pt(0, C.LINK_D1)
            p.drawEllipse(c, REACH * s, REACH * s)
            p.setPen(QPen(QColor(T.EQUIP), 2))
            p.drawLine(self._pt(-REACH - 10, 0), self._pt(REACH + 10, 0))   # table

        # axis labels
        p.setPen(QColor(T.TEXT_DIM))
        f = QFont(p.font())
        f.setPointSize(8)
        p.setFont(f)
        title = "TOP VIEW  (X↑  Y←)" if self.mode == "top" else "SIDE VIEW  (R→  Z↑)"
        p.drawText(QRectF(6, 4, self.width(), 14), Qt.AlignLeft, title)

        # vision markers (top view only)
        if self.mode == "top":
            for m in self.markers:
                c = self._pt(*self._project((m.x_mm, m.y_mm, 0)))
                p.setPen(QPen(QColor(T.EQUIP), 1))
                p.setBrush(QColor("#E0E0E0"))
                p.drawRect(QRectF(c.x() - 6, c.y() - 6, 12, 12))
                p.drawText(c + QPointF(8, 4), str(m.id))

        # target (hollow blue)
        if self.target is not None:
            t = self._pt(*self._project(self.target))
            p.setPen(QPen(QColor(T.INFO_BLUE), 2))
            p.setBrush(Qt.NoBrush)
            p.drawEllipse(t, 7, 7)
            p.drawLine(t + QPointF(-10, 0), t + QPointF(10, 0))
            p.drawLine(t + QPointF(0, -10), t + QPointF(0, 10))

        # arm
        if self.q is not None:
            pts = [self._pt(*self._project(c)) for c in K.chain_points(self.q)]
            p.setPen(QPen(QColor(T.EQUIP), 7, Qt.SolidLine, Qt.RoundCap))
            for a, b in zip(pts[1:], pts[2:]):
                p.drawLine(a, b)
            p.setPen(QPen(QColor(T.EQUIP), 9, Qt.SolidLine, Qt.FlatCap))
            p.drawLine(pts[0], pts[1])
            p.setPen(QPen(QColor("#000000"), 1))
            p.setBrush(QColor(T.EQUIP_LIGHT))
            for c in pts[1:3]:
                p.drawEllipse(c, 4.5, 4.5)
            # TCP
            p.setBrush(QColor(T.TEXT))
            p.drawEllipse(pts[3], 5, 5)


class WorkspaceView(QGroupBox):
    def __init__(self, parent=None):
        super().__init__("END-EFFECTOR POSITION  │  SCHEMATIC", parent)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(6, 10, 6, 6)
        self.top = _View("top")
        self.side = _View("side")
        lay.addWidget(self.top, 1)
        lay.addWidget(self.side, 1)

    def update_pose(self, q, tcp, target):
        for v in (self.top, self.side):
            v.q, v.tcp, v.target = q, tcp, target
            v.update()

    def set_markers(self, markers):
        self.top.markers = markers
        self.top.update()
