"""Static configuration of the HMI. Must match firmware/RRR_Warehouse/Config.hpp."""

# --- ROS 2 -------------------------------------------------------------------
ARM_NAMESPACE = "rrr_arm"       # /rrr_arm/joint_states, /rrr_arm/command, ...
CONTROLLER_NODE = "rrr_arm_controller"
IMAGE_TOPIC = "/vision/image_annotated"   # published by the vision node (later)
HEARTBEAT_MS = 500              # PING on /command (keeps the arm's host watchdog alive)
STATUS_TIMEOUT_MS = 2500        # COMM LOSS after this; a phone hotspot can pause for over a second
GRAPH_POLL_MS = 1000            # ROS graph scan for the connection panel
AGENT_PORT = 8888               # micro-ROS agent UDP port (informational)

# --- arm geometry (mm) -------------------------------------------------------
# Same numbers as firmware Config.hpp. z = 0 is the table; the tip is the gripper's jaw tips.
PLATFORM_H, SHOULDER_H = 40.0, 42.0     # table -> robot base -> shoulder axis
FOREARM, GRIPPER = 78.0, 60.0           # elbow -> gripper mount -> jaw tips (78: arm checks + hover, was 71 by hand)
TOOL_RISE = 20.0                        # jaws on top of the forearm line when it is horizontal
# Arm check reference: the midpoint of the two Phillips bolt heads furthest from the jaw tips
# (they hold the jaws and stay put when the gripper opens), side by side across the gripper,
# BOLT_GAP apart. The midpoint is 10 mm short of the forearm's end (towards J3) and MARKER_RISE
# above the forearm line. BOLT_HEAD: a head's diameter (~4 mm on the camera picture), only sets the search scale.
MARKER_ALONG, MARKER_RISE = FOREARM - 10.0, 25.0
BOLT_GAP, BOLT_HEAD = 18.0, 4.0
LINK_D1 = PLATFORM_H + SHOULDER_H
LINK_A2 = 75.0
LINK_A3 = FOREARM + GRIPPER
JOINT_LIMITS = ((-57.0, 57.0), (25.0, 120.0), (0.0, 150.0))   # J2 = J3 = 0 would be straight up
SERVO_MAP = ((98.8, 1), (-24.4, 1), (180.0, -1))   # servo = offset + dir * gain * joint (firmware Config.hpp)
SERVO_GAIN = (1.414, 1.0, 1.0)                       # J1: the base turns 0.707 deg per servo deg (arm check)
GRIP_LIMITS = (0.0, 180.0)       # firmware GRIP_MIN/MAX; pushing against a block stalls the servo
GRIP_OPEN = 140.0                # firmware Config.hpp
GRIP_CLOSED = 50.0               # first value of CLOSE; changed in the HMI (SAVE AS CLOSE). 30 burned a servo
GRIP_CLOSE_MAX = GRIP_OPEN - 5.0 # CLOSE must stay below OPEN
# Height readings are not exact (servo horns, sag): on the arm the jaws are at the middle of a
# 20 mm block when the reading is about -10, not +10 (tried on the arm with 2.1.10; -2 was too
# high). Changed in the pick test window.
GRIP_Z = -20.0                   # jaw tips this "low" to grip a block: closes ~20 mm low in practice (pick test 2026-12-27)
LOWEST_Z = -25.0                 # typed joint moves and grip heights below this are refused

# --- motion ------------------------------------------------------------------
SPEED_LIMITS = (2.0, 120.0)     # mm/s
DEFAULT_SPEED = 40.0
JOG_PERIOD_MS = 100             # hold-to-jog packet period
JOG_LOOKAHEAD_S = 0.2           # each jog packet = speed * lookahead
JOG_MAX_STEP_MM = 10.0          # firmware rejects bigger jog steps

# --- alarms ------------------------------------------------------------------
RSSI_WEAK_DBM = -80

# "ARM UP": as upright as J2 allows (25) and turned to its left, out of the camera picture (checked
# with the camera model: no part of the arm in view; the phone's tripod arm is on the other side)
UP_POSE = (57.0, 25.0, 0.0)

# --- which arm ---------------------------------------------------------------------------------
# system.launch.py arm:=so101 sets RRR_ARM for the HMI: the SO-101 (so101_node, Feetech servos,
# 5 joints) instead of the ESP32 RRR arm. Same topics and units; these values differ.
import os as _os

ARM = _os.environ.get("RRR_ARM", "rrr").lower()
# ArUco paper's corner nearest the turning axis: (ahead, left) mm, its near edge pointing to the
# arm's left (camera tool: aruco_x / aruco_y / aruco_yaw 90). Measured per arm.
PAPER_CORNER = (46.0, -65.0)
if ARM == "so101":
    PAPER_CORNER = (26.0, -55.0)             # measured 2026-12-30 from the SO-101's shoulder_pan axis
    try:
        from .so101 import Calibration as _Cal
        _lim = _Cal.load().limits()
        JOINT_LIMITS = tuple(_lim[n] for n in ("shoulder_pan", "shoulder_lift", "elbow_flex"))
    except (OSError, ValueError, KeyError):
        JOINT_LIMITS = ((-110.0, 110.0), (-100.0, 100.0), (-95.0, 95.0))
    GRIP_Z = 10.0                # grasp point (between the jaws) at the middle of a 20 mm block
    GRIP_CLOSED = 5.0            # of 140: nearly shut; the block stops the jaws (torque limited to 50 %)
    LOWEST_Z = 0.0
    # ARM UP: the arm straightened out, pointing straight up, base in the middle (gripper ~520 mm
    # high, out of the picture; ~11 cm sideways from the phone's lens). Upright, the joints carry
    # almost no load (easy on the 5 V supply).
    UP_POSE = (0.0, 0.0, -90.0, 0.0, 0.0)
