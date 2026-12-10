"""Small building blocks shared by the HMI panels."""
from __future__ import annotations

from PyQt5.QtCore import QPointF, QRectF, QSize, Qt
from PyQt5.QtGui import QColor, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import QLabel, QSizePolicy, QWidget

from .. import theme as T


def value_label(text: str = "—", width: int = 80) -> QLabel:
    lbl = QLabel(text)
    lbl.setProperty("role", "value")
    lbl.setMinimumWidth(width)
    return lbl


def unit_label(text: str) -> QLabel:
    lbl = QLabel(text)
    lbl.setProperty("role", "unit")
    return lbl


def caption(text: str) -> QLabel:
    lbl = QLabel(text)
    lbl.setProperty("role", "caption")
    return lbl


def draw_alarm_shape(p: QPainter, rect: QRectF, priority: int, mark: str = "!"):
    """ISA-101 redundant alarm coding: colour + shape + priority number."""
    color = QColor(T.ALARM_COLORS[priority])
    shape = T.ALARM_SHAPES[priority]
    p.save()
    p.setRenderHint(QPainter.Antialiasing)
    p.setPen(QPen(QColor("#000000"), 1))
    p.setBrush(color)
    if shape == "square":
        p.drawRect(rect.adjusted(1, 1, -1, -1))
    elif shape == "triangle":
        poly = QPolygonF([QPointF(rect.center().x(), rect.top()),
                          QPointF(rect.right(), rect.bottom()),
                          QPointF(rect.left(), rect.bottom())])
        p.drawPolygon(poly)
    else:
        p.drawEllipse(rect.adjusted(1, 1, -1, -1))
    p.setPen(QColor(T.ALARM_TEXT_ON[priority]))
    f = p.font()
    f.setBold(True)
    f.setPointSizeF(max(6.0, rect.height() * 0.42))
    p.setFont(f)
    text_rect = rect.adjusted(0, rect.height() * 0.18, 0, 0) if shape == "triangle" else rect
    p.drawText(text_rect, Qt.AlignCenter, str(priority) if mark == "!" else mark)
    p.restore()


class AlarmIcon(QWidget):
    def __init__(self, priority: int = 1, size: int = 20, parent=None):
        super().__init__(parent)
        self.priority = priority
        self.setFixedSize(size, size)
        self.visible_phase = True

    def set_priority(self, prio: int):
        self.priority = prio
        self.update()

    def paintEvent(self, _ev):
        if not self.priority or not self.visible_phase:
            return
        p = QPainter(self)
        draw_alarm_shape(p, QRectF(self.rect()), self.priority)


class RangeBar(QWidget):
    """ISA-101 analog indicator: grey range bar, limit ticks, moving pointer.

    The operator sees at a glance where a value sits inside its limits
    without reading digits. The pointer turns into an alarm colour only when
    it approaches a limit (inside ``warn_band`` of the span).
    """

    def __init__(self, lo: float, hi: float, warn_band: float = 0.08, parent=None):
        super().__init__(parent)
        self.lo, self.hi, self.warn_band = lo, hi, warn_band
        self.value: float | None = None
        self.setter: float | None = None
        self.setMinimumHeight(18)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

    def sizeHint(self):
        return QSize(120, 18)

    def set_value(self, v: float | None, setpoint: float | None = None):
        self.value, self.setter = v, setpoint
        self.update()

    def _x(self, v: float, r: QRectF) -> float:
        f = (v - self.lo) / (self.hi - self.lo)
        return r.left() + max(0.0, min(1.0, f)) * r.width()

    def paintEvent(self, _ev):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        r = QRectF(6, 5, self.width() - 12, self.height() - 10)
        p.setPen(QPen(QColor(T.BORDER), 1))
        p.setBrush(QColor(T.FIELD))
        p.drawRect(r)
        # warning zones near the limits
        band = r.width() * self.warn_band
        p.fillRect(QRectF(r.left(), r.top(), band, r.height()), QColor("#D6D6D6"))
        p.fillRect(QRectF(r.right() - band, r.top(), band, r.height()), QColor("#D6D6D6"))
        # zero tick
        if self.lo < 0 < self.hi:
            x0 = self._x(0, r)
            p.setPen(QPen(QColor(T.TEXT_DIM), 1, Qt.DotLine))
            p.drawLine(QPointF(x0, r.top()), QPointF(x0, r.bottom()))
        # setpoint (hollow blue triangle on top)
        if self.setter is not None:
            xs = self._x(self.setter, r)
            p.setPen(QPen(QColor(T.INFO_BLUE), 1.5))
            p.setBrush(Qt.NoBrush)
            p.drawPolygon(QPolygonF([QPointF(xs - 4, 0), QPointF(xs + 4, 0), QPointF(xs, r.top() + 3)]))
        if self.value is None:
            return
        xv = self._x(self.value, r)
        span = self.hi - self.lo
        near = (self.value - self.lo) < span * self.warn_band or (self.hi - self.value) < span * self.warn_band
        color = QColor(T.ALARM_MED) if near else QColor(T.TEXT)
        p.setPen(QPen(QColor("#000000"), 1))
        p.setBrush(color)
        p.drawPolygon(QPolygonF([QPointF(xv, r.top() + 2), QPointF(xv - 5, self.height()),
                                 QPointF(xv + 5, self.height())]))
