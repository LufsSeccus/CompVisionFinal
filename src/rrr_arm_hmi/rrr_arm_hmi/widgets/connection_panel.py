"""ROS 2 connection panel: arm namespace, nodes found on the ROS graph."""
from __future__ import annotations

import os

from PyQt5.QtCore import Qt, pyqtSignal
from PyQt5.QtWidgets import (QGroupBox, QHBoxLayout, QLineEdit, QListWidget, QListWidgetItem,
                             QPushButton, QVBoxLayout)

from .. import config as C
from .common import caption


class ConnectionPanel(QGroupBox):
    namespace_requested = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__("ROS 2 CONNECTION", parent)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(6, 10, 6, 6)

        domain = os.environ.get("ROS_DOMAIN_ID", "0")
        link = ("SO-101 on USB (so101_node)" if C.ARM == "so101" else f"micro-ROS agent udp4 :{C.AGENT_PORT}")
        info = caption(f"ROS_DOMAIN_ID {domain}   ·   {link}")
        info.setWordWrap(True)
        lay.addWidget(info)

        row = QHBoxLayout()
        row.addWidget(caption("ARM NAMESPACE  /"))
        self.ns = QLineEdit(C.ARM_NAMESPACE)
        self.ns.returnPressed.connect(self._apply)
        self.apply_btn = QPushButton("APPLY")
        self.apply_btn.clicked.connect(self._apply)
        row.addWidget(self.ns, 1)
        row.addWidget(self.apply_btn)
        lay.addLayout(row)

        lay.addWidget(caption("NODES IN NAMESPACE"))
        self.list = QListWidget()
        self.list.setMaximumHeight(58)
        lay.addWidget(self.list)
        self.set_nodes([])

    def set_namespace(self, ns: str):
        self.ns.setText(ns)

    def set_nodes(self, nodes):
        self.list.clear()
        if not nodes:
            it = QListWidgetItem("(none: is so101_node running, USB and servo power on?)" if C.ARM == "so101" else
                                 "(none: is the ESP32 / micro-ROS agent / simulator running?)")
            it.setFlags(Qt.NoItemFlags)
            self.list.addItem(it)
            return
        for n in nodes:
            mark = "  ← arm controller" if n.endswith("/" + C.CONTROLLER_NODE) else ""
            self.list.addItem(QListWidgetItem(n + mark))

    def _apply(self):
        self.namespace_requested.emit(self.ns.text())
