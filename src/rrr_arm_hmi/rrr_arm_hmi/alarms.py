"""Alarm and event management, following the ISA-18.2 / IEC 62682 alarm life cycle.

    NORMAL --(condition)--> ACTIVE / UNACK  (flashing)
    ACTIVE / UNACK --(ack)--> ACTIVE / ACKED  (steady)
    ACTIVE / UNACK --(clears)--> RTN / UNACK  (operator still has to ack)
    ACTIVE / ACKED --(clears)--> NORMAL       (removed from the list)
    RTN / UNACK --(ack)--> NORMAL

Every transition and every operator action is written to the event journal.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime

from PyQt5.QtCore import QObject, pyqtSignal


class Priority:
    HIGH = 1      # immediate operator action, arm stopped / unsafe
    MEDIUM = 2    # action needed soon
    LOW = 3       # awareness

    NAMES = {1: "HIGH", 2: "MEDIUM", 3: "LOW"}


@dataclass
class Alarm:
    tag: str
    text: str
    priority: int
    active: bool = True
    acked: bool = False
    t_in: datetime = field(default_factory=datetime.now)
    t_out: datetime | None = None
    count: int = 1

    @property
    def state_text(self) -> str:
        if self.active:
            return "ACTIVE ACK" if self.acked else "ACTIVE UNACK"
        return "RTN UNACK"


@dataclass
class Event:
    time: datetime
    kind: str     # ALARM | RTN | ACK | OPERATOR | SYSTEM
    text: str


class AlarmManager(QObject):
    alarms_changed = pyqtSignal()
    event_added = pyqtSignal(object)        # Event

    def __init__(self, parent=None):
        super().__init__(parent)
        self._alarms: dict[str, Alarm] = {}
        self.events: list[Event] = []

    # ------------------------------------------------------------ queries
    def alarms(self) -> list[Alarm]:
        """Sorted: unacked first, then by priority, newest first."""
        return sorted(self._alarms.values(),
                      key=lambda a: (a.acked, a.priority, -a.t_in.timestamp()))

    def unacked_count(self) -> int:
        return sum(1 for a in self._alarms.values() if not a.acked)

    def is_active(self, tag: str) -> bool:
        a = self._alarms.get(tag)
        return bool(a and a.active)

    # ------------------------------------------------------------ conditions
    def set_condition(self, tag: str, active: bool, text: str = "", priority: int = Priority.MEDIUM):
        """Level-type alarm: call on every update with the current condition."""
        if active:
            self.raise_alarm(tag, text, priority)
        else:
            self.clear(tag)

    def raise_alarm(self, tag: str, text: str, priority: int):
        a = self._alarms.get(tag)
        if a and a.active:
            return
        if a:                       # re-alarm while RTN-unack
            a.active, a.acked, a.t_in, a.t_out = True, False, datetime.now(), None
            a.text, a.priority = text, priority
            a.count += 1
        else:
            self._alarms[tag] = Alarm(tag, text, priority)
        self.log("ALARM", f"[{Priority.NAMES[priority]}] {tag}: {text}")
        self.alarms_changed.emit()

    def pulse(self, tag: str, text: str, priority: int = Priority.LOW):
        """Event-type alarm (e.g. command rejected): appears as RTN-unack."""
        self.raise_alarm(tag, text, priority)
        a = self._alarms[tag]
        a.text = text
        self.clear(tag, quiet=True)

    def clear(self, tag: str, quiet: bool = False):
        a = self._alarms.get(tag)
        if not a or not a.active:
            return
        a.active, a.t_out = False, datetime.now()
        if not quiet:
            self.log("RTN", f"{tag} returned to normal")
        if a.acked:
            del self._alarms[tag]
        self.alarms_changed.emit()

    # ------------------------------------------------------------ operator
    def ack(self, tag: str):
        a = self._alarms.get(tag)
        if not a or a.acked:
            return
        a.acked = True
        self.log("ACK", f"{tag} acknowledged")
        if not a.active:
            del self._alarms[tag]
        self.alarms_changed.emit()

    def ack_all(self):
        for tag in [a.tag for a in self._alarms.values() if not a.acked]:
            self.ack(tag)

    # ------------------------------------------------------------ journal
    def log(self, kind: str, text: str):
        ev = Event(datetime.now(), kind, text)
        self.events.append(ev)
        if len(self.events) > 2000:
            del self.events[:500]
        self.event_added.emit(ev)
