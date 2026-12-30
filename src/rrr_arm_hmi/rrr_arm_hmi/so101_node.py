"""SO-101 driver: speaks the same ROS interface as the ESP32 arm's firmware, so the HMI, the pick
test and the label reading work with either arm (system.launch.py arm:=so101).

    ros2 run rrr_arm_hmi so101_node --ros-args -r __ns:=/rrr_arm -p port:=/dev/ttyUSB0

Topics (in the arm namespace, as protocol.py):
  command (String, reliable) <- MOVE x y z [v] | MOVEJ x y z | JOINT a b c [d e] | JOG dx dy dz |
                                GRIP g | SPEED v | HOME | STOP | ESTOP | RESET | PING | STATUS
  command_result (String JSON), status (String JSON), joint_states, tcp_pose   ->

Units as the old arm: mm in the project frame (origin on the table under the turning axis, x
ahead, y left, z up; so101.py), joint angles in lerobot's calibrated degrees (pan, lift, elbow
first; JOINT with 3 values keeps the wrist). GRIP g: 0 = closed .. grip_open (140, the old
arm's OPEN) = fully open, scaled onto the SO-101 gripper's calibrated 0..100 %.

Motion: MOVE = straight line at the set speed (inverse kinematics every 4 mm, joints blended in
between), MOVEJ / JOINT / HOME = joints together, smooth start and stop. The gripper is kept
pointing down where it can be (so101.Arm.inverse). STOP holds where the arm is; ESTOP also
refuses motion until RESET. Torque stays on when the node stops (the arm would fall otherwise).

Threads: the 50 Hz servo loop and the status run on their own thread, commands are worked
through one after another on another (a straight move solves inverse kinematics every 4 mm,
which can take seconds), so the status never stops and the HMI never sees COMM LOSS. STOP,
E-STOP, RESET and PING act at once; of the hold-to-jog stream only the newest JOG is kept.
"""
from __future__ import annotations

import json
import math
import queue
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from . import feetech as F
from . import so101 as S

RATE_HZ = 50.0
PATH_STEP_MM = 4.0
TRIM_GAIN = 4.0           # 1/s: standing still, goals are nudged until the joints read what was asked
SETTLE_MM, SETTLE_S = 1.0, 3.0   # after a path: still MOVING until the gripper is this close (or this long):
                                 # the HMI's checks want "IDLE" to mean "there" (within 2 mm)
TRIM_MAX = 5.0            # deg (the servos stop 1-2 deg short under the arm's weight)
TRIM_LIMIT_GAP = 5.0      # no correction this close to a joint's limit: it would push into the end stop,
                          # stall at full current and sag the 5 V supply (servos then drop out)


def smooth(u: float) -> float:
    u = min(max(u, 0.0), 1.0)
    return u * u * (3 - 2 * u)


class So101Node(Node):
    def __init__(self):
        super().__init__("so101")
        for n, v in (("port", "auto"), ("calibration", str(S.CALIBRATION)), ("urdf", str(S.URDF)),
                     ("base_z", 0.0), ("speed", 30.0), ("joint_speed", 35.0), ("p_gain", 32),
                     ("home", [0.0, -50.0, 30.0, 80.0, 0.0]), ("grip_open", 140.0),
                     ("up", [0.0, 0.0, -90.0, 0.0, 0.0]), ("acceleration", 40)):
            self.declare_parameter(n, v)
        p = lambda n: self.get_parameter(n).value
        self.cal = S.Calibration.load(p("calibration"))
        self.arm = S.Arm(S.load_chain(p("urdf")), self.cal.limits(), float(p("base_z")))
        self.ids = self.cal.ids()
        self.speed, self.joint_speed = float(p("speed")), float(p("joint_speed"))
        self.home_q, self.grip_open = [float(v) for v in p("home")], float(p("grip_open"))
        self.up_q = [float(v) for v in p("up")]        # ARM UP (config.UP_POSE): where a fault sends the arm

        self.bus = self._open(p("port"))
        self.q = self._read_q()                      # 5 joints, deg
        self.grip_pct = self.cal.grip_pct(self.bus.read(self.ids[S.GRIPPER], F.PRESENT_POSITION, 2))
        for name, i in self.ids.items():
            self.bus.write(i, F.GOAL_POSITION, self.bus.read(i, F.PRESENT_POSITION, 2), 2)   # no jump
            if name != S.GRIPPER:
                self.bus.write(i, F.P_GAIN, int(p("p_gain")), 1)    # lerobot's 16 is too soft to lift the arm
                self.bus.write(i, F.D_GAIN, 32, 1)
                self.bus.write(i, F.I_GAIN, 0, 1)
                # soft starts and stops in the servo itself (lerobot sets 254 = instant): lower current
                # peaks; a 5 V 3 A supply sagged to 4.1 V and the servos dropped out when lifting
                self.bus.write(i, F.ACCELERATION, int(p("acceleration")), 1)
            self.bus.write(i, F.TORQUE_ENABLE, 1, 1)

        self.state, self.fault, self.estop = "IDLE", "NONE", False
        self.path = None                             # {"t0", "dur", "qs": [(u, q)], "joint": bool}
        self.grip_move = None                        # (t0, from %, to %, commanded value)
        self.grip_cmd = self.grip_pct * self.grip_open / 100.0
        self.tgt = self.arm.forward(self.q)
        self.bus_errors = 0
        self.goal = list(self.q)                     # where the joints should be
        self.trim = np.zeros(5)                      # added to the goals sent (servo steady-state error)

        rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_status = self.create_publisher(String, "status", qos_profile_sensor_data)
        self.pub_result = self.create_publisher(String, "command_result", rel)
        self.pub_joints = self.create_publisher(JointState, "joint_states", qos_profile_sensor_data)
        self.pub_tcp = self.create_publisher(PointStamped, "tcp_pose", qos_profile_sensor_data)
        self.create_subscription(String, "command", self._on_command, rel)
        self.lock = threading.RLock()                # bus and motion state
        self.gen = 0                                 # bumped by STOP / E-STOP: moves planned before are dropped
        self.cmds: queue.Queue = queue.Queue()
        self.running = True
        self.threads = [threading.Thread(target=self._loop, daemon=True),
                        threading.Thread(target=self._worker, daemon=True)]
        for t in self.threads:
            t.start()
        self.get_logger().info(f"SO-101 on {self.bus.s.port}: motors {sorted(self.ids.values())}, gripper at "
                               f"{self.arm.forward(self.q)} mm, torque on")

    # ------------------------------------------------------------ bus
    def _open(self, port: str) -> F.Bus:
        """The servo bus; "auto" = the USB serial port where servo 1 answers. Waits (and says so)
        until the arm is there instead of quitting: it may be plugged in after the launch."""
        while rclpy.ok():
            found = F.find_port(self.ids["shoulder_pan"]) if port == "auto" else port
            if found:
                try:
                    bus = F.Bus(found)
                    if bus.ping(self.ids["shoulder_pan"]):
                        return bus
                    bus.close()
                except OSError:
                    pass
            self.get_logger().warn(f"no SO-101 answering on {port} (USB cable, servo power?); trying again",
                                   throttle_duration_sec=10.0)
            time.sleep(2.0)
        raise SystemExit(0)

    def _read_q(self) -> list:
        return [self.cal.to_deg(n, self.bus.read(self.ids[n], F.PRESENT_POSITION, 2)) for n in S.JOINTS]

    def _write(self, q, grip_pct=None):
        goals = {self.ids[n]: self.cal.to_raw(n, v + t) for n, v, t in zip(S.JOINTS, q, self.trim)}
        if grip_pct is not None:
            goals[self.ids[S.GRIPPER]] = self.cal.grip_raw(grip_pct)
        self.bus.sync_goal(goals)

    # ------------------------------------------------------------ commands
    def _ack(self, cmd, ok=True, code="NONE", msg="ok"):
        self.pub_result.publish(String(data=json.dumps({"cmd": cmd, "ok": ok, "code": code, "msg": msg})))

    def _on_command(self, m: String):
        parts = m.data.strip().split()
        if not parts:
            return
        cmd = parts[0].upper()
        if cmd in ("STOP", "ESTOP", "RESET", "PING", "STATUS"):    # at once, not behind a slow move
            if cmd in ("STOP", "ESTOP"):
                self._drain()
                self.gen += 1
            with self.lock:
                self._handle(cmd, parts)
            return
        if cmd == "JOG":
            self._drain(only="JOG")                  # hold-to-jog: the newest step only
        self.cmds.put((cmd, parts))

    def _drain(self, only=None):
        keep = []
        while True:
            try:
                item = self.cmds.get_nowait()
            except queue.Empty:
                break
            if only is not None and item[0] != only:
                keep.append(item)
        for item in keep:
            self.cmds.put(item)

    def _worker(self):
        while self.running:
            try:
                cmd, parts = self.cmds.get(timeout=0.2)
            except queue.Empty:
                continue
            self.planning_gen = self.gen
            self._handle(cmd, parts)

    def _handle(self, cmd, parts):
        try:
            args = [float(v) for v in parts[1:] if v.upper() not in ("OPEN", "CLOSE")]
        except ValueError:
            self._ack(cmd, False, "BAD_ARGS", "numbers expected")
            return
        if cmd == "GRIP" and len(parts) > 1 and parts[1].upper() == "OPEN":
            args = [self.grip_open]
        try:
            self._run(cmd, args)
        except Exception as e:                        # keep the node alive; tell the HMI
            self._ack(cmd, False, "ERROR", str(e))

    def _run(self, cmd, a):
        if cmd in ("PING", "STATUS"):
            return self._ack(cmd)
        if cmd == "STOP":
            self.path = None
            self._hold()
            return self._ack(cmd)
        if cmd == "ESTOP":
            self.path, self.estop, self.state, self.fault = None, True, "ESTOP", "ESTOP"
            self._hold()
            return self._ack(cmd)
        if cmd == "RESET":
            self.estop, self.state, self.fault = False, "IDLE", "NONE"
            return self._ack(cmd)
        if self.estop:
            return self._ack(cmd, False, "ESTOP", "E-STOP is active: RESET first")
        if cmd == "SPEED" and a:
            self.speed = min(max(a[0], 5.0), 150.0)
            return self._ack(cmd)
        if cmd == "GRIP" and a:
            to = min(max(a[0] / self.grip_open * 100.0, 0.0), 100.0)
            self.grip_move = (time.monotonic(), self.grip_pct, to, a[0])
            return self._ack(cmd)
        if cmd == "HOME":
            return self._joint_move(cmd, self.home_q)
        if cmd == "JOINT" and len(a) in (3, 5):
            q = list(a) + (self.q[3:] if len(a) == 3 else [])
            return self._joint_move(cmd, q)
        if cmd == "MOVEJ" and len(a) == 3:
            q = self.arm.inverse(a, seed=self.q)
            if q is None:
                return self._ack(cmd, False, "OUT_OF_REACH", f"cannot reach {a}")
            return self._joint_move(cmd, q, tgt=a)
        if cmd in ("MOVE", "JOG") and len(a) in (3, 4):
            start = np.array(self.arm.forward(self.q))
            end = start + a[:3] if cmd == "JOG" else np.array(a[:3])
            v = a[3] if len(a) == 4 and a[3] > 0 else self.speed
            return self._line(cmd, start, end, v)
        self._ack(cmd, False, "BAD_ARGS", f"unknown command or wrong number of values: {cmd} {a}")

    def _hold(self):
        with self.lock:
            self._hold_locked()

    def _hold_locked(self):
        self.q = self._read_q()
        self.trim[:] = 0.0
        self.goal = list(self.q)
        self._write(self.q)
        self.tgt = self.arm.forward(self.q)
        if not self.estop:
            self.state = "IDLE"

    def _go_up(self):
        """Joint move to ARM UP (wrist kept), without a command: after a fault."""
        q = list(self.up_q) + list(self.goal[len(self.up_q):])
        lim = self.arm.limits
        q = [min(max(v, lim[n][0] + 0.5), lim[n][1] - 0.5) for n, v in zip(S.JOINTS, q)]
        dq = max(abs(b - c) for b, c in zip(q, self.goal))
        self.path = {"t0": time.monotonic(), "dur": max(0.8, 1.5 * dq / self.joint_speed),
                     "qs": [(0.0, list(self.goal)), (1.0, q)]}
        self.tgt, self.state = self.arm.forward(q), "MOVING"
        self.get_logger().warn("fault cleared: arm to ARM UP")

    def _joint_move(self, cmd, q, tgt=None):
        lim = self.arm.limits
        if any(not (lim[n][0] <= v <= lim[n][1]) for n, v in zip(S.JOINTS, q)):
            return self._ack(cmd, False, "JOINT_LIMIT", "outside the calibrated range")
        with self.lock:
            if self.estop:
                return self._ack(cmd, False, "ESTOP", "E-STOP is active: RESET first")
            if getattr(self, "planning_gen", self.gen) != self.gen:
                return self._ack(cmd, False, "STOPPED", "stopped while it was being planned")
            dq = max(abs(b - c) for b, c in zip(q, self.goal))
            self.path = {"t0": time.monotonic(), "dur": max(0.6, 1.5 * dq / self.joint_speed),
                         "qs": [(0.0, list(self.goal)), (1.0, list(q))]}
            self.tgt = tuple(tgt) if tgt is not None else self.arm.forward(q)
            self.state = "MOVING"
        self._ack(cmd)

    def _line(self, cmd, start, end, v):
        length = float(np.linalg.norm(end - start))
        n = max(1, int(math.ceil(length / PATH_STEP_MM)))
        qs, seed = [(0.0, list(self.goal))], self.q
        for k in range(1, n + 1):
            q = self.arm.inverse(start + (end - start) * k / n, seed=seed)
            if q is None:
                return self._ack(cmd, False, "OUT_OF_REACH",
                                 f"the straight line leaves the reach at {np.round(start + (end - start) * k / n)}")
            qs.append((k / n, q))
            seed = q
        with self.lock:
            if self.estop:
                return self._ack(cmd, False, "ESTOP", "E-STOP is active: RESET first")
            if getattr(self, "planning_gen", self.gen) != self.gen:
                return self._ack(cmd, False, "STOPPED", "stopped while it was being planned")
            qs[0] = (0.0, list(self.goal))          # start from where the joints are told to be now
            self.path = {"t0": time.monotonic(), "dur": max(0.4, length / v), "qs": qs}
            self.tgt = tuple(float(x) for x in end)
            self.state = "MOVING"
        self._ack(cmd)

    # ------------------------------------------------------------ loop
    def _loop(self):
        period, n = 1.0 / RATE_HZ, 0
        nxt = time.monotonic()
        while self.running and rclpy.ok():
            try:
                with self.lock:
                    self._tick()
                n += 1
                if n % 5 == 0:
                    self._publish()
            except Exception as e:                   # never let the loop die: the arm would go silent
                self.get_logger().error(f"servo loop: {e}", throttle_duration_sec=5.0)
            nxt += period
            time.sleep(max(0.0, nxt - time.monotonic()))
            if time.monotonic() - nxt > 0.5:
                nxt = time.monotonic()

    def _tick(self):
        now = time.monotonic()
        try:
            q_cmd, grip = None, None
            if self.path is not None:
                u = smooth((now - self.path["t0"]) / self.path["dur"])
                qs = self.path["qs"]
                k = min(int(u * (len(qs) - 1)), len(qs) - 2)
                (u0, a), (u1, b) = qs[k], qs[k + 1]
                w = 0.0 if u1 == u0 else (u - u0) / (u1 - u0)
                q_cmd = [x + (y - x) * w for x, y in zip(a, b)]
                if now - self.path["t0"] >= self.path["dur"]:
                    q_cmd, self.path = list(qs[-1][1]), None
                    self.settle_until = now + SETTLE_S         # state stays MOVING while it settles
            if self.grip_move is not None:
                t0, g0, g1, val = self.grip_move
                u = smooth((now - t0) / 0.6)
                grip = g0 + (g1 - g0) * u
                if u >= 1.0:
                    self.grip_move, self.grip_cmd = None, val
            if q_cmd is not None:
                self.goal = q_cmd
            elif self.path is None and not self.estop:         # standing: close the remaining gap
                err = np.array(self.goal) - np.array(self.q)
                err[np.abs(err) < 0.2] = 0.0                    # inside the servos' own dead band: leave it,
                for i, n in enumerate(S.JOINTS):                # and never push towards an end stop
                    lo, hi = self.arm.limits[n]
                    if self.goal[i] < lo + TRIM_LIMIT_GAP or self.goal[i] > hi - TRIM_LIMIT_GAP:
                        err[i], self.trim[i] = 0.0, 0.0
                self.trim = np.clip(self.trim + TRIM_GAIN * err / RATE_HZ, -TRIM_MAX, TRIM_MAX)  # or they hunt
                if self.state == "MOVING" and self.path is None:
                    off = float(np.linalg.norm(np.array(self.arm.forward(self.q)) - np.array(self.arm.forward(self.goal))))
                    if off < SETTLE_MM or now > getattr(self, "settle_until", 0.0):
                        self.state = "IDLE"
            self._write(self.goal, grip)
            self.q = self._read_q()
            self.grip_pct = self.cal.grip_pct(self.bus.read(self.ids[S.GRIPPER], F.PRESENT_POSITION, 2))
            self.ticks = getattr(self, "ticks", 0) + 1
            if self.ticks % 25 == 0:                            # supply voltage, twice a second
                self.volt = self.bus.read(self.ids["shoulder_lift"], F.PRESENT_VOLTAGE, 1) / 10.0
                self.volt_min = min(getattr(self, "volt_min", 99.0), self.volt)
            if self.bus_errors >= 10 and self.fault == "BUS":   # answering again: hold here, carry on
                self.get_logger().warn(f"servo bus back after {self.bus_errors} missed cycles; holding "
                                       f"position (supply {getattr(self, 'volt', 0):.1f} V, lowest seen "
                                       f"{getattr(self, 'volt_min', 0):.1f} V)")
                self.path, self.fault = None, "NONE"
                self._hold_locked()
                if not self.estop:                              # then fold out of the way (ARM UP)
                    self._go_up()
            self.bus_errors = 0
        except F.BusError as e:
            self.bus_errors += 1
            if self.bus_errors == 10:
                self.state, self.fault = "FAULT", "BUS"
                self.get_logger().error(f"servo bus not answering: {e} (supply was {getattr(self, 'volt', 0):.1f} V, "
                                        f"lowest {getattr(self, 'volt_min', 0):.1f} V: a sagging 5 V supply "
                                        "makes the servos drop out when they lift)")

    def _publish(self):
        pos = self.arm.forward(self.q)
        prog = 1.0 if self.path is None else min(1.0, (time.monotonic() - self.path["t0"]) / self.path["dur"])
        st = {"state": self.state, "fault": self.fault, "tgt": [round(v, 2) for v in self.tgt],
              "servo": [round(v, 1) for v in self.q[:3]] + [round(self.grip_pct, 1)],
              "grip": round(self.grip_cmd, 1), "speed": self.speed, "prog": round(prog, 3),
              "t": int(time.monotonic() * 1000), "fw": "so101",
              "volt": round(getattr(self, "volt", 0.0), 1), "volt_min": round(getattr(self, "volt_min", 0.0), 1)}
        self.pub_status.publish(String(data=json.dumps(st)))
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ["j1", "j2", "j3", "gripper", "j4", "j5"]
        js.position = [math.radians(v) for v in self.q[:3]] + [self.grip_pct / 100.0] + \
                      [math.radians(v) for v in self.q[3:]]
        self.pub_joints.publish(js)
        pt = PointStamped()
        pt.header.stamp, pt.header.frame_id = js.header.stamp, "base_link"
        pt.point.x, pt.point.y, pt.point.z = (v / 1000.0 for v in pos)
        self.pub_tcp.publish(pt)

    def destroy_node(self):
        self.running = False
        for t in self.threads:
            t.join(timeout=1.0)
        try:
            self.bus.close()                         # torque stays on: the arm holds its pose
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = So101Node()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
