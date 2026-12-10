"""ROS 2 node that stands in for the ESP32: same node name, same topics.

    ros2 run rrr_arm_hmi arm_sim_node

Lets the HMI and the vision team work without the real arm. Behaviour
mirrors firmware MotionController: smoothstep linear/joint moves,
constant-speed jog, gripper rate limit, ESTOP/FAULT latching, host watchdog.
"""
from __future__ import annotations

import json
import math
import threading
import time

import rclpy
import rclpy.executors
from geometry_msgs.msg import Point, PointStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from . import config as C
from . import kinematics as K
from . import protocol as P

HOME = K.Joints(0.0, 30.0, 60.0)
JOINT_SPEED = 60.0
GRIP_SPEED = 120.0
WATCHDOG_S = 1.5
OFFSETS = ((100.0, -1), (85.0, 1), (105.0, -1))


def smoothstep(u):
    u = max(0.0, min(1.0, u))
    return u * u * (3 - 2 * u)


class Arm:
    def __init__(self):
        self.lock = threading.Lock()
        self.q = HOME
        self.pos = K.forward(HOME)
        self.tgt = self.pos
        self.grip = self.grip_tgt = C.GRIP_OPEN
        self.speed = C.DEFAULT_SPEED
        self.state, self.fault = "IDLE", "NONE"
        self.mode = None
        self.progress = 1.0
        self.last_rx = time.monotonic()

    # -------------------------------------------------------------- commands
    def _accepts(self):
        return self.state in ("IDLE", "MOVING")

    def _start_linear(self, goal, speed, ramp):
        q, why = K.inverse(*goal)
        if q is None:
            return False, "JOINT_LIMIT" if why == "joint limit" else "UNREACHABLE", f"target {why}"
        length = math.dist(self.pos, goal)
        self.mode = ("lin", self.pos, goal, ramp)
        self.tgt = goal
        self.t0 = time.monotonic()
        self.dur = max((1.5 if ramp else 1.0) * length / speed, 0.02)
        self.state, self.progress = "MOVING", 0.0
        return True, "NONE", "ok"

    def _start_joint(self, q1):
        if not all(lo <= v <= hi for v, (lo, hi) in zip((q1.j1, q1.j2, q1.j3), C.JOINT_LIMITS)):
            return False, "JOINT_LIMIT", "target violates joint limits"
        d = max(abs(q1.j1 - self.q.j1), abs(q1.j2 - self.q.j2), abs(q1.j3 - self.q.j3))
        self.mode = ("joint", self.q, q1, True)
        self.tgt = K.forward(q1)
        self.t0 = time.monotonic()
        self.dur = max(1.5 * d / JOINT_SPEED, 0.02)
        self.state, self.progress = "MOVING", 0.0
        return True, "NONE", "ok"

    def _halt(self):
        self.mode, self.tgt, self.grip_tgt, self.progress = None, self.pos, self.grip, 1.0

    def execute(self, line: str):
        parts = line.replace(",", " ").split()
        if not parts:
            return None
        cmd = parts[0].upper()
        try:
            args = [C.GRIP_OPEN if a.upper() == "OPEN" else C.GRIP_CLOSED if a.upper() == "CLOSE"
                    else float(a) for a in parts[1:]]
        except ValueError:
            return "?", False, "BAD_COMMAND", "bad number"
        need = {"PING": 0, "STATUS": 0, "MOVE": 3, "MOVEJ": 3, "JOINT": 3, "JOG": 3, "GRIP": 1,
                "SPEED": 1, "HOME": 0, "STOP": 0, "ESTOP": 0, "RESET": 0}
        if cmd not in need:
            return "?", False, "BAD_COMMAND", "unknown command"
        if len(args) < need[cmd]:
            return "?", False, "BAD_COMMAND", "missing arguments"
        with self.lock:
            self.last_rx = time.monotonic()
            if cmd == "PING":
                return None
            if cmd == "STATUS":
                return cmd, True, "NONE", "ok"
            if cmd == "STOP":
                self._halt()
                if self.state == "MOVING":
                    self.state = "IDLE"
                return cmd, True, "NONE", "ok"
            if cmd == "ESTOP":
                self._halt()
                self.state = "ESTOP"
                return cmd, True, "NONE", "ok"
            if cmd == "RESET":
                if self.state in ("FAULT", "ESTOP"):
                    self.state, self.fault = "IDLE", "NONE"
                return cmd, True, "NONE", "ok"
            if cmd == "SPEED":
                if not C.SPEED_LIMITS[0] <= args[0] <= C.SPEED_LIMITS[1]:
                    return cmd, False, "BAD_COMMAND", "speed out of range"
                self.speed = args[0]
                return cmd, True, "NONE", "ok"
            if not self._accepts():
                return cmd, False, "NONE", "motion locked: RESET required"
            if cmd == "GRIP":
                self.grip_tgt = max(C.GRIP_LIMITS[0], min(C.GRIP_LIMITS[1], args[0]))
                return cmd, True, "NONE", "ok"
            if cmd == "MOVE":
                sp = args[3] if len(args) > 3 else self.speed
                return (cmd, *self._start_linear(tuple(args[:3]), max(C.SPEED_LIMITS[0], min(C.SPEED_LIMITS[1], sp)), True))
            if cmd == "JOG":
                if any(abs(a) > C.JOG_MAX_STEP_MM for a in args[:3]):
                    return cmd, False, "BAD_COMMAND", "jog step too large"
                goal = tuple(p + d for p, d in zip(self.pos, args[:3]))
                return (cmd, *self._start_linear(goal, self.speed, False))
            if cmd == "MOVEJ":
                q, why = K.inverse(*args[:3])
                if q is None:
                    return cmd, False, "UNREACHABLE", f"target {why}"
                return (cmd, *self._start_joint(q))
            if cmd == "JOINT":
                return (cmd, *self._start_joint(K.Joints(*args[:3])))
            if cmd == "HOME":
                return (cmd, *self._start_joint(HOME))
        return None

    # -------------------------------------------------------------- update
    def step(self, dt):
        with self.lock:
            if self.state == "MOVING" and time.monotonic() - self.last_rx > WATCHDOG_S:
                self._halt()
                self.state, self.fault = "FAULT", "HOST_TIMEOUT"
                pass  # watchdog -> FAULT (logged by the HMI)
            if self._accepts() and self.grip != self.grip_tgt:
                stepg = GRIP_SPEED * dt
                err = self.grip_tgt - self.grip
                self.grip = self.grip_tgt if abs(err) <= stepg else self.grip + math.copysign(stepg, err)
            if self.state != "MOVING" or not self.mode:
                return
            kind, a, b, ramp = self.mode
            u = (time.monotonic() - self.t0) / self.dur
            s = smoothstep(u) if ramp else max(0.0, min(1.0, u))
            self.progress = max(0.0, min(1.0, u))
            if kind == "lin":
                p = tuple(pa + s * (pb - pa) for pa, pb in zip(a, b))
                q, _ = K.inverse(*p)
                if q is None:
                    self._halt()
                    self.state, self.fault = "FAULT", "PATH_BLOCKED"
                    return
            else:
                q = K.Joints(a.j1 + s * (b.j1 - a.j1), a.j2 + s * (b.j2 - a.j2), a.j3 + s * (b.j3 - a.j3))
            self.q, self.pos = q, K.forward(q)
            if u >= 1.0:
                self.mode, self.progress, self.state = None, 1.0, "IDLE"

    def snapshot(self):
        with self.lock:
            servo = [max(0, min(180, off + d * v)) for (off, d), v in zip(OFFSETS, (self.q.j1, self.q.j2, self.q.j3))]
            return {
                "q": (self.q.j1, self.q.j2, self.q.j3), "pos": self.pos, "grip": self.grip,
                "status": {
                    "state": self.state, "fault": self.fault,
                    "tgt": [round(v, 2) for v in self.tgt],
                    "servo": [round(v, 1) for v in servo] + [round(self.grip, 1)],
                    "grip": round(self.grip, 1), "speed": self.speed, "prog": round(self.progress, 3),
                    "rssi": -55, "t": int(time.monotonic() * 1000) & 0xFFFFFFFF, "fw": "sim-2.0",
                },
            }


class ArmSimNode(Node):
    def __init__(self):
        super().__init__(C.CONTROLLER_NODE, namespace=C.ARM_NAMESPACE)
        self.arm = Arm()
        self.frame = "base_link"
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        # same QoS as the micro-ROS firmware: telemetry best effort, commands reliable
        self.pub_joints = self.create_publisher(JointState, P.T_JOINTS, qos_profile_sensor_data)
        self.pub_tcp = self.create_publisher(PointStamped, P.T_TCP, qos_profile_sensor_data)
        self.pub_status = self.create_publisher(String, P.T_STATUS, qos_profile_sensor_data)
        self.pub_result = self.create_publisher(String, P.T_RESULT, reliable)
        self.create_subscription(String, P.T_COMMAND, self._on_command, reliable)
        self.create_subscription(Point, P.T_GOAL, self._on_goal, reliable)
        self._last = time.monotonic()
        self.create_timer(0.02, self._step)
        self.create_timer(0.05, self._publish)
        self.get_logger().info(f"simulated arm up as {self.get_fully_qualified_name()}")

    def _handle(self, line: str):
        r = self.arm.execute(line)
        if line.strip().upper() != "PING":
            self.get_logger().info(f"<- {line}")
        if r:
            cmd, ok, code, msg = r
            self.pub_result.publish(String(data=json.dumps({"cmd": cmd, "ok": ok, "code": code, "msg": msg})))

    def _on_command(self, msg: String):
        self._handle(msg.data)

    def _on_goal(self, msg: Point):
        self._handle(f"MOVE {msg.x * 1000:.2f} {msg.y * 1000:.2f} {msg.z * 1000:.2f}")

    def _step(self):
        now = time.monotonic()
        self.arm.step(now - self._last)
        self._last = now

    def _publish(self):
        s = self.arm.snapshot()
        stamp = self.get_clock().now().to_msg()
        js = JointState()
        js.header.stamp, js.header.frame_id = stamp, self.frame
        js.name = list(P.JOINT_NAMES)
        js.position = [math.radians(v) for v in s["q"]] + [math.radians(s["grip"])]
        self.pub_joints.publish(js)
        tcp = PointStamped()
        tcp.header.stamp, tcp.header.frame_id = stamp, self.frame
        tcp.point.x, tcp.point.y, tcp.point.z = (v / 1000.0 for v in s["pos"])
        self.pub_tcp.publish(tcp)
        self.pub_status.publish(String(data=json.dumps(s["status"])))


def main(args=None):
    rclpy.init(args=args)
    node = ArmSimNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
