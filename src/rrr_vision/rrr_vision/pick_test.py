"""Pick test: take one labelled block from the camera, lift it and put it back, step by step.

    ros2 run rrr_vision pick_test
    ros2 run rrr_vision pick_test --ros-args -p grip_z:=10.0 -p hover_z:=60.0

Needs camera_node + label_node (camera.launch.py), the arm (micro-ROS agent) and a
calibration. Runs in the terminal:

    the labels the camera sees are listed with their reading and arm position
    type a number to pick that label, or "x y" in mm for a spot of your own, q to quit

The pick, one step at a time; each step is printed and waits for Enter
(a = do the rest without asking, s = skip this step, q = stop the arm and abort):

    1 open the gripper              GRIP OPEN
    2 above the block               MOVE x y hover_z
    3 down to the grip height       MOVE x y grip_z        (straight down)
    4 close                         GRIP CLOSE  (or grip_close degrees)
    5 lift                          MOVE x y hover_z
    6 down again                    MOVE x y grip_z + place_gap
    7 open                          GRIP OPEN
    8 up                            MOVE x y hover_z

The gripper jaws turn with the base (no wrist), so they close along the base direction
theta = atan2(y, x). A square block whose edges are far from that direction (up to 45 deg)
is gripped across its corners; the misalignment is printed (from label_node's angle_arm).

Safety: E-STOP within reach. A step only starts once the previous one has finished; a rejected
command, a FAULT/ESTOP or a timeout aborts the sequence and sends STOP. The tool also pings the
arm while it runs (the arm stops a motion when its host goes quiet).
"""
from __future__ import annotations

import json
import math
import threading
import time

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String

from rrr_vision.table_map import reach_at


class Aborted(Exception):
    pass


class PickTest(Node):
    def __init__(self):
        super().__init__("pick_test")
        self.declare_parameter("arm_namespace", "rrr_arm")
        self.declare_parameter("hover_z", 60.0)     # mm, travel height above the blocks
        self.declare_parameter("grip_z", 10.0)      # mm, tip height when closing (block 20 mm)
        self.declare_parameter("place_gap", 2.0)    # mm above grip_z when putting it back
        self.declare_parameter("grip_close", -1.0)  # deg; < 0 = the firmware's GRIP CLOSE
        self.declare_parameter("speed", 30.0)       # mm/s for the moves
        self.declare_parameter("timeout", 15.0)     # s per step
        gp = lambda n: self.get_parameter(n).value
        self.p = {n: gp(n) for n in ("hover_z", "grip_z", "place_gap", "grip_close", "speed",
                                     "timeout")}
        ns = gp("arm_namespace").strip("/")
        self.labels, self.labels_t = [], 0.0
        self.status, self.status_t = {}, 0.0
        self.tcp = None
        self.acks = []
        self.lock = threading.Lock()
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.cmd = self.create_publisher(String, f"/{ns}/command", reliable)
        self.create_subscription(String, "/vision/labels", self._on_labels, 10)
        self.create_subscription(String, f"/{ns}/status", self._on_status, qos_profile_sensor_data)
        self.create_subscription(PointStamped, f"/{ns}/tcp_pose", self._on_tcp, qos_profile_sensor_data)
        self.create_subscription(String, f"/{ns}/command_result", self._on_ack, reliable)
        self.create_timer(0.4, lambda: self.send("PING", quiet=True))

    # --- inputs -------------------------------------------------------------------------
    def _on_labels(self, msg):
        try:
            self.labels, self.labels_t = json.loads(msg.data), time.monotonic()
        except ValueError:
            pass

    def _on_status(self, msg):
        try:
            self.status, self.status_t = json.loads(msg.data), time.monotonic()
        except ValueError:
            pass

    def _on_tcp(self, msg):
        p = msg.point
        self.tcp = (p.x * 1000.0, p.y * 1000.0, p.z * 1000.0)

    def _on_ack(self, msg):
        try:
            a = json.loads(msg.data)
        except ValueError:
            return
        if a.get("cmd") != "PING":
            with self.lock:
                self.acks.append(a)

    def send(self, text: str, quiet: bool = False):
        self.cmd.publish(String(data=text))
        if not quiet:
            self.get_logger().info(f"-> {text}")

    # --- waiting --------------------------------------------------------------------------
    def _check_state(self):
        st = self.status.get("state")
        if st in ("FAULT", "ESTOP"):
            raise Aborted(f"arm is in {st} ({self.status.get('fault')})")
        with self.lock:
            bad = [a for a in self.acks if not a.get("ok", True)]
            self.acks.clear()
        if bad:
            raise Aborted(f"arm refused {bad[0].get('cmd')}: {bad[0].get('msg')} ({bad[0].get('code')})")

    def wait_move(self, target):
        t0 = time.monotonic()
        while time.monotonic() - t0 < self.p["timeout"]:
            time.sleep(0.05)
            self._check_state()
            if (self.status.get("state") == "IDLE" and self.tcp is not None
                    and math.dist(self.tcp, target) < 2.0):
                return
        raise Aborted(f"not at {fmt(target)} after {self.p['timeout']:.0f} s (tip {fmt(self.tcp)})")

    def wait_grip(self, angle):
        t0 = time.monotonic()
        while time.monotonic() - t0 < self.p["timeout"]:
            time.sleep(0.05)
            self._check_state()
            g = self.status.get("grip")
            if angle is None:        # GRIP OPEN / CLOSE: wait until it stops changing
                g1 = g
                time.sleep(0.3)
                g2 = self.status.get("grip")
                if g1 is not None and g1 == g2 and time.monotonic() - t0 > 0.5:
                    return
            elif g is not None and abs(g - angle) < 1.0:
                return
        raise Aborted("gripper did not get there")

    # --- the sequence ---------------------------------------------------------------------
    def steps(self, x, y):
        hz, gz = self.p["hover_z"], self.p["grip_z"]
        close = self.p["grip_close"]
        close_cmd = "GRIP CLOSE" if close < 0 else f"GRIP {close:.0f}"
        close_ang = None if close < 0 else close
        v = self.p["speed"]
        mv = lambda z: (f"MOVE {x:.1f} {y:.1f} {z:.1f} {v:.0f}", lambda: self.wait_move((x, y, z)))
        return [
            ("open the gripper", "GRIP OPEN", lambda: self.wait_grip(None)),
            (f"above the block (z {hz:.0f})", *mv(hz)),
            (f"down to grip height (z {gz:.0f})", *mv(gz)),
            ("close the gripper", close_cmd, lambda: self.wait_grip(close_ang)),
            (f"lift (z {hz:.0f})", *mv(hz)),
            (f"down again (z {gz + self.p['place_gap']:.0f})", *mv(gz + self.p["place_gap"])),
            ("open the gripper", "GRIP OPEN", lambda: self.wait_grip(None)),
            (f"up (z {hz:.0f})", *mv(hz)),
        ]


def fmt(p):
    return "?" if p is None else "(" + ", ".join(f"{v:.1f}" for v in p) + ")"


def jaw_misalignment(x, y, angle_arm):
    """Angle between the jaw closing direction (the base direction) and the nearest block
    edge direction, 0..45 deg."""
    theta = math.degrees(math.atan2(y, x))
    d = (theta - angle_arm) % 90.0
    return min(d, 90.0 - d)


def ask(prompt: str) -> str:
    try:
        return input(prompt).strip().lower()
    except EOFError:
        return "q"


def choose(node: PickTest):
    """Returns (x, y, info) or None to quit."""
    while True:
        age = time.monotonic() - node.labels_t
        labels = [l for l in node.labels if l.get("x_mm") is not None] if age < 2.0 else []
        print("\nlabels in view" + ("" if labels else ": none (is label_node running, with a calibration?)"))
        for i, l in enumerate(labels):
            r = math.hypot(l["x_mm"], l["y_mm"])
            mis = (f"  jaws {jaw_misalignment(l['x_mm'], l['y_mm'], l['angle_arm']):.0f} deg off"
                   if l.get("angle_arm") is not None else "")
            print(f"  [{i}] {l.get('label') or 'empty'} {l.get('confidence', 0):.2f}   "
                  f"x {l['x_mm']:6.1f}  y {l['y_mm']:6.1f}  r {r:5.1f} mm{mis}"
                  + ("   OUT OF REACH" if r > reach_at(node.p["grip_z"]) - 5 else ""))
        a = ask("pick [number], or 'x y' mm, Enter = refresh, q = quit: ")
        if a in ("q", "quit"):
            return None
        if not a:
            continue
        parts = a.replace(",", " ").split()
        try:
            if len(parts) == 1:
                l = labels[int(parts[0])]
                return l["x_mm"], l["y_mm"], l
            if len(parts) == 2:
                return float(parts[0]), float(parts[1]), None
        except (ValueError, IndexError):
            pass
        print("  ?")


def run(node: PickTest, x, y):
    auto = False
    print(f"\npick at x {x:.1f} y {y:.1f}  (E-STOP within reach)")
    for i, (what, cmd, wait) in enumerate(node.steps(x, y), 1):
        if not auto:
            a = ask(f"  step {i}: {what:28s} [{cmd}]  Enter / a(ll) / s(kip) / q: ")
            if a == "q":
                raise Aborted("stopped by you")
            if a == "s":
                continue
            auto = a == "a"
        else:
            print(f"  step {i}: {what}  [{cmd}]")
        node.send(cmd)
        wait()
    print("done: block lifted and put back")


def main(args=None):
    rclpy.init(args=args)
    node = PickTest()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    print(__doc__.split("Safety:")[0].split("\n\n", 2)[2])
    time.sleep(1.5)
    if time.monotonic() - node.status_t > 2.0:
        print("WARNING: no /status from the arm - is the micro-ROS agent running?")
    if node.p["grip_close"] < 0:
        print("NOTE: closing uses the firmware's GRIP CLOSE (provisional 60 deg until the gripper "
              "is measured); -p grip_close:=<deg> to override")
    try:
        while True:
            target = choose(node)
            if target is None:
                break
            x, y, info = target
            if info and info.get("angle_arm") is not None:
                mis = jaw_misalignment(x, y, info["angle_arm"])
                if mis > 20:
                    print(f"  the block is turned {mis:.0f} deg from the jaws: it may be gripped "
                          f"across its corners (turn it to line up with the arm)")
            try:
                run(node, x, y)
            except Aborted as e:
                node.send("STOP")
                print(f"ABORTED: {e}. Sent STOP; the arm holds where it is.")
    except (KeyboardInterrupt, ExternalShutdownException):
        node.send("STOP")
    finally:
        ex.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
