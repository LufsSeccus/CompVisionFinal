"""Static configuration of the HMI. Must match firmware/RRR_Warehouse/Config.hpp."""

# --- ROS 2 -------------------------------------------------------------------
ARM_NAMESPACE = "rrr_arm"       # /rrr_arm/joint_states, /rrr_arm/command, ...
CONTROLLER_NODE = "rrr_arm_controller"
IMAGE_TOPIC = "/vision/image_annotated"   # published by the vision node (later)
HEARTBEAT_MS = 500              # PING on /command (keeps the arm's host watchdog alive)
STATUS_TIMEOUT_MS = 1000        # no /status for this long -> COMM LOSS alarm
GRAPH_POLL_MS = 1000            # ROS graph scan for the connection panel
AGENT_PORT = 8888               # micro-ROS agent UDP port (informational)

# --- arm geometry (mm) -------------------------------------------------------
# Same numbers as firmware Config.hpp. z = 0 is the table; the tip is the gripper's jaw tips.
PLATFORM_H, SHOULDER_H = 40.0, 38.5     # table -> robot base -> shoulder axis
FOREARM, GRIPPER = 71.0, 60.0           # elbow -> gripper mount -> jaw tips
TOOL_RISE = 10.0                        # jaws on top of the forearm line when it is horizontal
LINK_D1 = PLATFORM_H + SHOULDER_H
LINK_A2 = 75.0
LINK_A3 = FOREARM + GRIPPER
JOINT_LIMITS = ((-90.0, 90.0), (0.0, 120.0), (0.0, 150.0))   # J2 = J3 = 0: straight up
SERVO_MAP = ((90.0, -1), (0.0, 1), (180.0, -1))   # servo = offset + dir * joint (firmware Config.hpp)
GRIP_LIMITS = (60.0, 180.0)      # firmware GRIP_MIN/MAX: below 60 the closed jaws stall the servo
GRIP_OPEN = 140.0                # firmware Config.hpp
GRIP_CLOSED = 60.0               # was 30: burned a servo

# --- motion ------------------------------------------------------------------
SPEED_LIMITS = (2.0, 120.0)     # mm/s
DEFAULT_SPEED = 40.0
JOG_PERIOD_MS = 100             # hold-to-jog packet period
JOG_LOOKAHEAD_S = 0.2           # each jog packet = speed * lookahead
JOG_MAX_STEP_MM = 10.0          # firmware rejects bigger jog steps

# --- alarms ------------------------------------------------------------------
RSSI_WEAK_DBM = -80
