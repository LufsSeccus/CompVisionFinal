"""ROS 2 interface of the arm (see firmware RosInterface.hpp).

Topics under the arm namespace (default /rrr_arm):

  joint_states    sensor_msgs/JointState      j1 j2 j3 gripper [rad]       (best effort)
  tcp_pose        geometry_msgs/PointStamped  TCP in base_link [m]         (best effort)
  status          std_msgs/String  JSON  state, fault, tgt[mm], servo...  (best effort)
  command_result  std_msgs/String  JSON  ack per command                   (reliable)
  command         std_msgs/String  text command, mm / deg                  (reliable)  <- PC
  goal_pose       geometry_msgs/Point straight-line target [m]             (reliable)  <- PC

This module holds the HMI-side data classes and the text command builders.
"""
from __future__ import annotations

import json
from dataclasses import dataclass

# topic names relative to the arm namespace
T_JOINTS = "joint_states"
T_TCP = "tcp_pose"
T_STATUS = "status"
T_RESULT = "command_result"
T_COMMAND = "command"
T_GOAL = "goal_pose"
JOINT_NAMES = ("j1", "j2", "j3", "gripper")


@dataclass
class Telemetry:
    """Merged view of status + tcp_pose + joint_states (HMI units: mm, deg)."""
    t_ms: int = 0
    state: str = "UNKNOWN"
    fault: str = "NONE"
    pos: tuple = (0.0, 0.0, 0.0)
    tgt: tuple = (0.0, 0.0, 0.0)
    q: tuple = (0.0, 0.0, 0.0)
    servo: tuple = (0.0, 0.0, 0.0, 0.0)
    grip: float = 0.0
    speed: float = 0.0
    progress: float = 1.0
    rssi: int = 0
    fw: str = ""


@dataclass
class Ack:
    cmd: str
    ok: bool
    code: str = "NONE"
    msg: str = ""


def parse_status(text: str, pos, q) -> Telemetry | None:
    try:
        d = json.loads(text)
    except (ValueError, TypeError):
        return None
    if not isinstance(d, dict):
        return None
    return Telemetry(
        t_ms=int(d.get("t", 0)),
        state=str(d.get("state", "UNKNOWN")),
        fault=str(d.get("fault", "NONE")),
        pos=tuple(pos),
        tgt=tuple(d.get("tgt", (0, 0, 0))),
        q=tuple(q),
        servo=tuple(d.get("servo", (0, 0, 0, 0))),
        grip=float(d.get("grip", 0)),
        speed=float(d.get("speed", 0)),
        progress=float(d.get("prog", 1)),
        rssi=int(d.get("rssi", 0)),
        fw=str(d.get("fw", "")),
    )


def parse_ack(text: str) -> Ack | None:
    try:
        d = json.loads(text)
    except (ValueError, TypeError):
        return None
    if not isinstance(d, dict):
        return None
    return Ack(str(d.get("cmd", "?")), bool(d.get("ok", False)), str(d.get("code", "NONE")), str(d.get("msg", "")))


# ---- text command builders (payload of std_msgs/String on /command) --------
def _f(v: float) -> str:
    return f"{v:.2f}"


def cmd_ping() -> str:
    return "PING"


def cmd_move(x, y, z, speed=None) -> str:
    s = f" {_f(speed)}" if speed else ""
    return f"MOVE {_f(x)} {_f(y)} {_f(z)}{s}"


def cmd_movej(x, y, z) -> str:
    return f"MOVEJ {_f(x)} {_f(y)} {_f(z)}"


def cmd_joint(*q) -> str:
    """3 joints (ESP32 arm; the SO-101 keeps its wrist) or 5 (SO-101: pan, lift, elbow, wrist, roll)."""
    return "JOINT " + " ".join(_f(v) for v in q)


def cmd_jog(dx, dy, dz) -> str:
    return f"JOG {_f(dx)} {_f(dy)} {_f(dz)}"


def cmd_grip(angle) -> str:
    return f"GRIP {_f(angle)}"


def cmd_speed(v) -> str:
    return f"SPEED {_f(v)}"


def cmd_home() -> str:
    return "HOME"


def cmd_stop() -> str:
    return "STOP"


def cmd_estop() -> str:
    return "ESTOP"


def cmd_reset() -> str:
    return "RESET"
