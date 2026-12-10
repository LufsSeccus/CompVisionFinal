# RRR Arm: Smart Warehouse (ArUco) on ROS 2

The arm is controlled by an ESP32 that runs inverse kinematics and servo control
and is itself a **ROS 2 node** (micro-ROS over Wi-Fi). The PC runs an industrial-style
**HMI node** (PyQt5, ISA-101 / ISA-18.2) and an optional **simulator node** that stands
in for the arm. The vision (ArUco) node is left for the image-processing team.
See *Vision hook* below.

```
 ESP32 (micro-ROS)                PC (ROS 2 Jazzy)
 /rrr_arm/rrr_arm_controller  <-- UDP 8888 -->  micro_ros_agent  <== DDS ==>  /rrr_arm_hmi
   IK + servo control                                                         (vision node, later)
```

## Repository layout

```
firmware/RRR_Warehouse/       ESP32 sketch (Arduino core 3.x + micro_ros_arduino), COLCON_IGNOREd
  RRR_Warehouse.ino             entry point -> Application
  Config.hpp                    ALL constants: links, pins, servo offsets, limits, ROS names
  Secrets.hpp.example           Wi-Fi + agent IP template -> copy to Secrets.hpp
  Types / Kinematics            FK + IK (pure C++, PC-testable)
  ServoDriver                   LEDC 50 Hz PWM, joint -> servo calibration
  MotionController              state machine, linear / joint / jog trajectories, gripper
  CommandParser                 text command language (PC-testable)
  Mailbox                       thread-safe queues between the two cores
  RosInterface                  micro-ROS node: pubs/subs, agent reconnect (core 0)
  Application                   wiring, host watchdog, 50 Hz control loop (core 1)
  WifiService, SerialConsole, Telemetry
firmware/test/                host unit tests (g++)
src/rrr_arm_hmi/              ROS 2 ament_python package
  rrr_arm_hmi/hmi_node.py       HMI node (Qt + rclpy)
  rrr_arm_hmi/arm_sim_node.py   simulated arm, same node name and topics as the ESP32
  rrr_arm_hmi/arm_link.py       ROS <-> Qt bridge used by the HMI
  rrr_arm_hmi/camera.py         camera panel source (sensor_msgs/Image topic)
  rrr_arm_hmi/widgets/          header, alarm banner, camera, schematic, panels
  launch/hmi.launch.py          HMI (+ optional micro-ROS agent)
  launch/sim.launch.py          simulator + HMI
```

## ROS 2 interface

Namespace `/rrr_arm`, node `rrr_arm_controller` (the ESP32, or `arm_sim_node`):

| Topic | Type | Dir | Content |
|---|---|---|---|
| `joint_states` | `sensor_msgs/JointState` | arm → | `j1 j2 j3 gripper` in rad, 20 Hz, best effort |
| `tcp_pose` | `geometry_msgs/PointStamped` | arm → | end-effector in `base_link`, **m**, 20 Hz |
| `status` | `std_msgs/String` (JSON) | arm → | `state`, `fault`, `tgt` [mm], `servo`, `grip`, `speed`, `prog`, `rssi` |
| `command_result` | `std_msgs/String` (JSON) | arm → | `{"cmd","ok","code","msg"}` for every command |
| `command` | `std_msgs/String` | → arm | text command (mm / deg), see below |
| `goal_pose` | `geometry_msgs/Point` | → arm | straight-line move target in **m** |

Only standard message types are used. Custom `.msg` files would need a rebuilt
micro-ROS library.

Text commands on `/rrr_arm/command` (case-insensitive; mm, deg, mm/s):

| Command | Meaning |
|---|---|
| `MOVE x y z [v]` | straight-line move of the gripper |
| `MOVEJ x y z` | joint-interpolated move to the Cartesian target |
| `JOINT j1 j2 j3` | joint-space move |
| `JOG dx dy dz` | relative constant-speed move (≤ 10 mm per message) |
| `GRIP a` / `GRIP OPEN` / `GRIP CLOSE` | gripper angle |
| `SPEED v` | default linear speed (2 to 120 mm/s) |
| `HOME`, `STOP`, `ESTOP`, `RESET`, `PING` | |

Examples:

```bash
ros2 topic pub --once /rrr_arm/command std_msgs/msg/String "{data: 'MOVE 120 0 60'}"
ros2 topic pub --once /rrr_arm/goal_pose geometry_msgs/msg/Point "{x: 0.12, y: 0.0, z: 0.06}"
ros2 topic echo /rrr_arm/tcp_pose
```

Safety behaviour (firmware and simulator):
* Each target is IK-checked before motion starts. If a straight line leaves the
  workspace mid-move, the arm holds and latches `PATH_BLOCKED`.
* Host watchdog: the arm stops with `HOST_TIMEOUT` if it is moving and no command
  arrives for 1.5 s. The HMI sends `PING` every 0.5 s; other command sources must
  do the same while they want motion. Losing the micro-ROS agent also stops the arm.
* `ESTOP` latches until `RESET`. The servos hold their position.
* ⚠ The software E-STOP is **not** a safety function. A real setup needs a hardware
  E-stop that cuts servo power (IEC 60204-1 / ISO 13850).

## 1. PC side (ROS 2 Jazzy)

```bash
cd CompVisionFinal                       # the repo is a colcon workspace
sudo apt install python3-pyqt5
colcon build && source install/setup.bash
ros2 launch rrr_arm_hmi sim.launch.py    # try everything with the simulated arm
```

### micro-ROS agent (needed for the real ESP32)

Pick one:

```bash
sudo snap install micro-ros-agent && micro-ros-agent udp4 --port 8888
# or build it into a workspace (micro_ros_setup):
#   https://github.com/micro-ROS/micro_ros_setup#building-micro-ros-agent
#   then: ros2 launch rrr_arm_hmi hmi.launch.py agent:=true
```

Then start the HMI: `ros2 launch rrr_arm_hmi hmi.launch.py`
(launch arguments: `arm_namespace`, `image_topic`, `fullscreen`, `agent`, `agent_port`).

## 2. ESP32 firmware

1. Install the **micro_ros_arduino** library, release `v2.0.8-jazzy`
   (it must match the PC's ROS distro):
   ```bash
   cd ~/Arduino/libraries
   curl -L https://github.com/micro-ROS/micro_ros_arduino/archive/refs/tags/v2.0.8-jazzy.zip -o mra.zip
   unzip mra.zip && mv micro_ros_arduino-2.0.8-jazzy micro_ros_arduino && rm mra.zip
   ```
   Tested to compile and link with arduino-esp32 core **3.3.12**. micro-ROS officially
   lists core 2.0.x, so if you hit linker issues, use core 2.0.17.
2. `cp firmware/RRR_Warehouse/Secrets.hpp.example firmware/RRR_Warehouse/Secrets.hpp`
   and set `WIFI_SSID`, `WIFI_PASSWORD` and `AGENT_IP` (the PC's IP on that Wi-Fi).
3. Check `Config.hpp`: pins J1=5, J2=16, J3=17, gripper=18, servo offsets and
   `ROS_DOMAIN_ID` (must match the PC, default 0).
4. Build and flash:
   ```bash
   arduino-cli compile --upload -p /dev/ttyUSB0 --fqbn esp32:esp32:esp32 firmware/RRR_Warehouse
   ```
5. Serial monitor at 115200 shows Wi-Fi and agent status. The same text commands
   also work over USB serial, without Wi-Fi.

Architecture: motion control (IK, trajectories, servos) runs in `loop()` on
**core 1** at 50 Hz. micro-ROS runs in its own FreeRTOS task on **core 0**. The two
only exchange data through `Mailbox` (queues and a spinlock-protected snapshot), so
Wi-Fi hiccups and agent reconnects never stall the servos.

## HMI design rules (ISA-101 high-performance HMI, ISA-18.2 alarms)

* Grey, low-contrast screen when normal. Colour is reserved for abnormal states.
  Red, yellow and magenta are used only for alarm priorities 1, 2 and 3 (plus the E-STOP).
* Alarm priority is shown three ways: colour, shape (■ ▲ ●) and number/text.
  This stays readable for colour-blind operators.
* Alarm life cycle: active-unack (flashing) → ack (steady) → RTN. An alarm that
  clears before anyone acknowledges it stays visible until it is acknowledged.
  Alarms, state changes and operator actions go to the event journal.
* Alarms: `COMM_LOSS` (no status for 1 s), `ESTOP`, `ARM_FAULT`, `MULTI_CONTROLLER`
  (two nodes publish the arm status, e.g. the ESP32 and a forgotten simulator),
  `CMD_REJECTED`, `WIFI_WEAK`.
* Fixed layout: header (link, namespace, arm state, fault, clock) → alarm banner →
  work area → alarm list, with E-STOP/RESET always visible at the bottom right.
* Live values have units. Joints use analog range bars with limit zones.
* Interlocks: controls are greyed when a command would be refused (no arm,
  FAULT, E-STOP), and the reason is printed.
* MOVE and HOME open a confirmation with from → to and distance. The default
  button is Cancel.
* Jog is hold-to-run (dead-man): it stops on release or when the window loses focus.
* Keys: `Esc` = STOP, `F9` = acknowledge all.

## Vision hook (for the image-processing team)

Write a separate ROS 2 node (e.g. package `rrr_vision`) that:
* reads the camera and runs `cv2.aruco` detection, pose estimation and calibration,
* publishes the annotated video on `/vision/image_annotated` (`sensor_msgs/Image`,
  `rgb8`/`bgr8`/`mono8`). The HMI camera panel shows it automatically and shows
  "NO VIDEO SIGNAL" until then,
* commands the arm on `/rrr_arm/goal_pose` (m) or `/rrr_arm/command`
  (`MOVE …`, `GRIP CLOSE`, …), and watches `/rrr_arm/command_result` and `/rrr_arm/status`.

## Tests

```bash
# firmware logic on the PC
cd firmware/test && g++ -std=c++17 -I../RRR_Warehouse test_host.cpp stub_servo.cpp \
    ../RRR_Warehouse/{Kinematics,CommandParser,MotionController,Types}.cpp -o test_host && ./test_host
# HMI package
colcon test --packages-select rrr_arm_hmi   # or: cd src/rrr_arm_hmi && python3 -m pytest test
```
