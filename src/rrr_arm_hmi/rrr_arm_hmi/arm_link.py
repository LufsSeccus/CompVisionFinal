"""ROS 2 client side of the arm, wrapped as a Qt object for the HMI.

Subscribes to the arm's status / tcp_pose / joint_states / command_result and
publishes text commands on <ns>/command. The rclpy node is spun from the Qt
event loop (see hmi_node.py), so every callback runs in the GUI thread.

Other ROS nodes (e.g. the vision node) do not need this class: they publish
directly on /rrr_arm/command (std_msgs/String) or /rrr_arm/goal_pose
(geometry_msgs/Point, metres).
"""
from __future__ import annotations

import math
import time

from geometry_msgs.msg import PointStamped
from PyQt5.QtCore import QObject, QSettings, QTimer, pyqtSignal
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from . import config as C
from . import protocol as P


class LinkState:
    DISCONNECTED = "NO ARM"          # no status received yet on this namespace
    CONNECTING = "CONNECTING"
    CONNECTED = "CONNECTED"
    COMM_LOSS = "COMM LOSS"          # status was received, then stopped


class ArmLink(QObject):
    state_changed = pyqtSignal(str)          # LinkState value
    telemetry = pyqtSignal(object)           # protocol.Telemetry
    ack = pyqtSignal(object)                 # protocol.Ack
    command_sent = pyqtSignal(str)
    graph_changed = pyqtSignal(list)         # node names found under the namespace
    controllers_changed = pyqtSignal(int)    # number of publishers on <ns>/status
    close_angle_changed = pyqtSignal(float)  # gripper angle used for CLOSE

    def __init__(self, node: Node, namespace: str = C.ARM_NAMESPACE, parent=None):
        super().__init__(parent)
        self.node = node
        self._ns = ""
        self._subs, self._cmd_pub = [], None
        self._state = LinkState.DISCONNECTED
        self._last_status = 0.0
        self._pos = (0.0, 0.0, 0.0)
        self._q = (0.0, 0.0, 0.0)
        self.last: P.Telemetry | None = None
        self._nodes: list[str] = []
        self._n_ctrl = -1
        # chosen in the HMI and kept between runs
        self._settings = QSettings("rrr_arm", "hmi")
        try:
            self.grip_z = float(self._settings.value(self._key("grip_z"), C.GRIP_Z))
        except (TypeError, ValueError):
            self.grip_z = C.GRIP_Z
        self.close_angle = self._valid_close(self._settings.value(self._key("grip_close"), C.GRIP_CLOSED))

        self._hb = QTimer(self, interval=C.HEARTBEAT_MS, timeout=self._heartbeat)
        self._watch = QTimer(self, interval=200, timeout=self._check_timeout)
        self._graph = QTimer(self, interval=C.GRAPH_POLL_MS, timeout=self._scan_graph)
        self.set_namespace(namespace)
        self._hb.start()
        self._watch.start()
        self._graph.start()

    # ------------------------------------------------------------ properties
    @property
    def state(self) -> str:
        return self._state

    @property
    def is_online(self) -> bool:
        return self._state == LinkState.CONNECTED

    @property
    def endpoint(self) -> str:
        return f"/{self._ns}"

    @property
    def namespace(self) -> str:
        return self._ns

    def _topic(self, name: str) -> str:
        return f"/{self._ns}/{name}"

    # ------------------------------------------------------------ gripper setting
    @staticmethod
    def _key(name: str) -> str:
        """Pick settings are kept per arm: the old arm's -20 mm and 40 made the SO-101 press on the
        table and barely close."""
        return name if C.ARM == "rrr" else f"{C.ARM}/{name}"

    @staticmethod
    def _valid_close(angle) -> float:
        try:
            angle = float(angle)
        except (TypeError, ValueError):
            return C.GRIP_CLOSED
        return min(max(angle, C.GRIP_LIMITS[0]), C.GRIP_CLOSE_MAX)

    def set_grip_z(self, z: float):
        self.grip_z = z
        self._settings.setValue(self._key("grip_z"), z)

    def set_close_angle(self, angle: float):
        angle = self._valid_close(angle)
        if angle != self.close_angle:
            self.close_angle = angle
            self._settings.setValue(self._key("grip_close"), angle)
            self.close_angle_changed.emit(angle)

    # ------------------------------------------------------------ (re)wiring
    def set_namespace(self, ns: str):
        ns = ns.strip().strip("/") or C.ARM_NAMESPACE
        if ns == self._ns:
            return
        for s in self._subs:
            self.node.destroy_subscription(s)
        if self._cmd_pub is not None:
            self.node.destroy_publisher(self._cmd_pub)
        self._ns = ns
        self.last = None
        self._n_ctrl = -1
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._subs = [
            self.node.create_subscription(String, self._topic(P.T_STATUS), self._on_status, qos_profile_sensor_data),
            self.node.create_subscription(PointStamped, self._topic(P.T_TCP), self._on_tcp, qos_profile_sensor_data),
            self.node.create_subscription(JointState, self._topic(P.T_JOINTS), self._on_joints, qos_profile_sensor_data),
            self.node.create_subscription(String, self._topic(P.T_RESULT), self._on_result, reliable),
        ]
        self._cmd_pub = self.node.create_publisher(String, self._topic(P.T_COMMAND), reliable)
        self.node.get_logger().info(f"HMI bound to arm namespace /{ns}")
        self._set_state(LinkState.DISCONNECTED)
        self._scan_graph()

    def _set_state(self, s: str):
        if s != self._state:
            self._state = s
            self.state_changed.emit(s)

    # ------------------------------------------------------------ rx
    def _on_tcp(self, msg: PointStamped):
        p = msg.point
        self._pos = (p.x * 1000.0, p.y * 1000.0, p.z * 1000.0)

    def _on_joints(self, msg: JointState):
        named = dict(zip(msg.name, msg.position))
        try:
            self._q = tuple(math.degrees(named[n]) for n in P.JOINT_NAMES[:3])
        except KeyError:
            if len(msg.position) >= 3:
                self._q = tuple(math.degrees(v) for v in msg.position[:3])

    def _on_status(self, msg: String):
        t = P.parse_status(msg.data, self._pos, self._q)
        if t is None:
            return
        self._last_status = time.monotonic()
        self.last = t
        self._set_state(LinkState.CONNECTED)
        self.telemetry.emit(t)

    def _on_result(self, msg: String):
        a = P.parse_ack(msg.data)
        if a:
            self.ack.emit(a)

    def _check_timeout(self):
        if self._state == LinkState.CONNECTED and \
                (time.monotonic() - self._last_status) * 1000 > C.STATUS_TIMEOUT_MS:
            self._set_state(LinkState.COMM_LOSS)

    def _scan_graph(self):
        want = f"/{self._ns}"
        nodes = sorted(f"{ns.rstrip('/')}/{name}" for name, ns in self.node.get_node_names_and_namespaces()
                       if ns == want)
        if nodes != self._nodes:
            self._nodes = nodes
            self.graph_changed.emit(nodes)
        n = self.node.count_publishers(self._topic(P.T_STATUS))
        if n != self._n_ctrl:
            self._n_ctrl = n
            self.controllers_changed.emit(n)

    # ------------------------------------------------------------ tx
    def _heartbeat(self):
        self.send(P.cmd_ping(), log=False)

    def send(self, line: str, log: bool = True, force: bool = False) -> bool:
        """force: send even when the arm looks offline (STOP / E-STOP / RESET)."""
        if self._cmd_pub is None:
            return False
        if log and not force and not self.is_online:
            return False                 # never queue motion commands for an absent arm
        self._cmd_pub.publish(String(data=line))
        if log:
            self.command_sent.emit(line)
        return True

    # convenience API
    def move(self, x, y, z, speed=None):  return self.send(P.cmd_move(x, y, z, speed))
    def movej(self, x, y, z):             return self.send(P.cmd_movej(x, y, z))
    def joint(self, *q):                  return self.send(P.cmd_joint(*q))
    def jog(self, dx, dy, dz):            return self.send(P.cmd_jog(dx, dy, dz), log=False)
    def grip(self, angle):                return self.send(P.cmd_grip(angle))
    def grip_open(self):                  return self.grip(C.GRIP_OPEN)
    def grip_close(self):                 return self.grip(self.close_angle)
    def set_speed(self, v):               return self.send(P.cmd_speed(v))
    def home(self):                       return self.send(P.cmd_home())
    def stop(self):                       return self.send(P.cmd_stop(), force=True)
    def estop(self):                      return self.send(P.cmd_estop(), force=True)
    def reset(self):                      return self.send(P.cmd_reset(), force=True)

    def close(self):
        self._hb.stop()
        self._watch.stop()
        self._graph.stop()
