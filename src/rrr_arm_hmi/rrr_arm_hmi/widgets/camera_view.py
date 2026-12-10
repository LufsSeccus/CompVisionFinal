"""Camera panel: live video with ArUco overlay (placeholder until a camera exists)."""
from __future__ import annotations

import time

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QGroupBox, QHBoxLayout, QLabel, QVBoxLayout, QWidget

from .. import theme as T
from ..camera import FrameSource, Marker
from .common import caption


class _VideoCanvas(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.image: QImage | None = None
        self.markers: list[Marker] = []
        self.status = "NOT INSTALLED"
        self.setMinimumSize(320, 200)

    def paintEvent(self, _ev):
        p = QPainter(self)
        p.fillRect(self.rect(), QColor("#3A3A3A"))
        if self.image is None or self.image.isNull():
            self._paint_placeholder(p)
            return
        img = self.image.scaled(self.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
        ox = (self.width() - img.width()) / 2
        oy = (self.height() - img.height()) / 2
        p.drawImage(QPointF(ox, oy), img)
        sx = img.width() / self.image.width()
        sy = img.height() / self.image.height()
        p.setRenderHint(QPainter.Antialiasing)
        for m in self.markers:
            # Overlay in info blue: identification, not alarm.
            p.setPen(QPen(QColor("#4D8BFF"), 2))
            if len(m.corners_px) == 4:
                p.drawPolygon(QPolygonF([QPointF(ox + u * sx, oy + v * sy) for u, v in m.corners_px]))
            c = QPointF(ox + m.u_px * sx, oy + m.v_px * sy)
            p.drawEllipse(c, 3, 3)
            p.setPen(QColor("#FFFFFF"))
            p.drawText(c + QPointF(8, -8), f"ID {m.id}  {m.theta_deg:+.0f}°")

    def _paint_placeholder(self, p: QPainter):
        p.setRenderHint(QPainter.Antialiasing)
        r = QRectF(self.rect()).adjusted(12, 12, -12, -12)
        p.setPen(QPen(QColor("#5A5A5A"), 1, Qt.DashLine))
        p.drawRect(r)
        # crosshair suggesting the workspace
        p.drawLine(QPointF(r.center().x(), r.top()), QPointF(r.center().x(), r.bottom()))
        p.drawLine(QPointF(r.left(), r.center().y()), QPointF(r.right(), r.center().y()))
        p.setPen(QColor("#C8C8C8"))
        f = QFont(p.font())
        f.setPointSize(14)
        f.setBold(True)
        p.setFont(f)
        p.drawText(r, Qt.AlignCenter, "NO VIDEO SIGNAL")
        f.setPointSize(9)
        f.setBold(False)
        p.setFont(f)
        p.setPen(QColor("#9A9A9A"))
        p.drawText(r.adjusted(0, 50, 0, 0), Qt.AlignCenter,
                   f"{self.status}\nWaiting for the vision node")


class CameraView(QGroupBox):
    def __init__(self, parent=None):
        super().__init__("CAMERA  │  WORKSPACE VIEW", parent)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(6, 10, 6, 6)
        self.canvas = _VideoCanvas()
        lay.addWidget(self.canvas, 1)

        info = QHBoxLayout()
        self.src_lbl = QLabel("Source: none")
        self.fps_lbl = QLabel("FPS: —")
        self.mk_lbl = QLabel("Markers: —")
        for w in (self.src_lbl, self.fps_lbl, self.mk_lbl):
            w.setStyleSheet(f"color: {T.TEXT_DIM}; font-family: monospace;")
        info.addWidget(caption("VIDEO"))
        info.addWidget(self.src_lbl)
        info.addStretch(1)
        info.addWidget(self.mk_lbl)
        info.addWidget(self.fps_lbl)
        lay.addLayout(info)

        self._frames = 0
        self._t0 = time.monotonic()
        self.source: FrameSource | None = None

    def attach(self, source: FrameSource):
        self.source = source
        self.src_lbl.setText(f"Source: {source.name}")
        source.frame_ready.connect(self.set_frame)
        source.markers_ready.connect(self.set_markers)
        source.status_changed.connect(self.set_status)

    def set_status(self, s: str):
        self.canvas.status = s
        self.canvas.update()

    def set_frame(self, img):
        self.canvas.image = img
        self.canvas.update()
        if img is None:                 # stream lost -> placeholder again
            self.fps_lbl.setText("FPS: \u2014")
            return
        self._frames += 1
        dt = time.monotonic() - self._t0
        if dt >= 1.0:
            self.fps_lbl.setText(f"FPS: {self._frames / dt:4.1f}")
            self._frames, self._t0 = 0, time.monotonic()

    def set_markers(self, markers: list):
        self.canvas.markers = markers
        self.mk_lbl.setText(f"Markers: {len(markers)}")
        self.canvas.update()
