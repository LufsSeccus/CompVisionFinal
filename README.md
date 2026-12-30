# RRR Arm: Handwritten-Label Warehouse Sorting on ROS 2

**Goal.** Each block carries a handwritten label, a digit (`1 2 3 4`) or a letter
(`A B C`), which may be tilted or blurry. A camera sees the block, a lightweight CNN
reads the label, and the robot arm puts the block in the matching warehouse bin, or in
a reject bin if the label cannot be read.
Unlike printed QR/ArUco codes, the labels vary with every writer, so reading them is
a learning problem.

```
 TRAINING (offline, no ROS)
   MNIST / EMNIST + tablet drawings + real camera photos --> train CNN --> model file
                                                                              |
 RUNTIME (ROS 2 Jazzy)                                                        v
   camera --> vision node: find label -> preprocess -> CNN -> class -> bin, block position
                  |  /rrr_arm/command, /rrr_arm/goal_pose         | /vision/image_annotated
                  v                                               v
   ESP32 arm controller  <-- micro-ROS agent (UDP 8888) -->  operator HMI
   (IK + servo control)
```

## Status

| Part | Where | State |
|---|---|---|
| Arm control: IK, trajectories, gripper, safety | `firmware/` | done |
| Operator HMI and arm simulator | `src/rrr_arm_hmi/` | done |
| Tablet capture of handwriting | `tools/handwriting/` | done |
| Dataset: MNIST/EMNIST subset, tablet drawings, camera photos | outside git | collected; more camera photos needed |
| CNN design, training, evaluation | `training/` | v1, v1-rot and v2 trained (see `docs/DEVLOG.md`) |
| Vision node: camera, label detection, CNN inference | `src/rrr_vision/` | camera, label detection and reading work; calibration to redo |
| Sorting logic: class → bin, pick and place | `src/rrr_vision/` | single-block pick test written, not yet run on the arm; sorting to do |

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
tools/handwriting/            training-data capture for the CNN (plain Python, not a ROS node)
  server.py                     web server: tablet page, PC page
  imaging.py                    strokes -> 280x280 and MNIST-style 28x28 images
  dataset.py                    labelled image folders
training/                     CNN model, training and evaluation, not a ROS package
  model.py, data.py             CNN v1, dataset (MNIST + EMNIST + tablet drawings)
  augment.py, train.py          augmentation, training, ONNX export, metrics
  figures.py                    report figures -> training/runs/<run>/
  cnn_diagram.py                draws docs/cnn_diagram.png/.pdf
  recognizer.py                 runs a trained model with OpenCV only (tablet server, vision node)
  stress.txt                    tablet drawings kept out of training (stress test, junk)
  runs/v1, runs/v1-rot          trained models: upright (±25°) and any angle (default)
src/rrr_vision/               ROS 2 package: camera node (label detection, CNN, sorting to come)
  launch/camera.launch.py       camera + HMI showing it (sim:=true adds the simulated arm)
docs/ros_topics.pdf           ROS topic tree and node graph (rebuild: docs/build.sh)
docs/cnn_diagram.png/.pdf     the CNN with a real drawing flowing through it (training/cnn_diagram.py)
docs/CODE_GUIDE.md            what every file does
docs/DEVLOG.md                dev log: progress, decisions, background notes for the report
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

## Everything at once

```bash
tools/arm.sh wifi                                        # join the arm's own Wi-Fi (RRR-ARM)
ros2 launch rrr_vision system.launch.py                  # agent + phone camera + labels + HMI
ros2 launch rrr_vision system.launch.py camera:=webcam   # USB webcam instead of the phone
ros2 launch rrr_vision system.launch.py sim:=true        # simulated arm, no hardware
```

The HMI has a button for the camera calibration and one for the pick test. On the arm's own Wi-Fi the
PC has no internet unless it also has a cable or USB tether. Pictures from a phone then pass through
the ESP32, which shares its small Wi-Fi bandwidth with the arm's commands: prefer the webcam there,
or use the phone's hotspot for everything: `OWN_WIFI 0`, the hotspot's name and password, and
`AGENT_IP "auto"`, with which the arm finds the PC by itself.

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
   and set `OWN_WIFI_PASSWORD` and `OTA_PASSWORD` (8+ characters). With `OWN_WIFI 0` the arm joins
   `WIFI_SSID` instead and needs `WIFI_PASSWORD` and `AGENT_IP` (the PC's IP on that Wi-Fi, or `auto`).
3. Check `Config.hpp`: pins J1=5, J2=16, J3=17, gripper=18, servo offsets and
   `ROS_DOMAIN_ID` (must match the PC, default 0).
4. Build and flash:
   ```bash
   arduino-cli compile --upload -p /dev/ttyUSB0 --fqbn esp32:esp32:esp32 firmware/RRR_Warehouse
   ```
   or `tools/arm.sh flash usb`, and from firmware 2.1.0 on, without a cable: `tools/arm.sh flash wifi`.
   The update is written next to the running program and only started if it arrived intact. The arm
   is in E-STOP meanwhile, then restarts and moves to HOME: keep clear.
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

## Recognition plan

**Classes.** `1 2 3 4 A B C`, seven in total. The label decides the bin: seven bins plus one
reject bin.

**Data.** Three sources, from most plentiful to most realistic:

| Source | Use | Watch out for |
|---|---|---|
| MNIST (1-4), EMNIST Balanced (A, B, C) | pre-training | EMNIST images are stored transposed; its `C` class also contains lowercase `c` |
| Tablet drawings (`tools/handwriting`) | own writing styles | strokes are cleaner than ink on paper |
| Photos of real labels from the robot's camera | fine-tuning and the final test | needs the preprocessing below |

Augment with rotation, blur, noise, contrast and small shifts, because the real labels
are tilted and blurry. Use the same number of images per class.

**Preprocessing.** Find the label on the block, crop it, convert it to grey, threshold it
to white ink on black, then apply `to_mnist()` from `tools/handwriting/imaging.py`
(28x28, centred). Training and runtime must use the same steps.

**Model.** Baseline: a small self-designed CNN, e.g. 2 blocks of convolution + ReLU +
max-pooling, then a fully connected layer with dropout and a 7-way softmax. It is light
enough for a CPU and simple to explain in the report. YOLO is the alternative if finding
the label with classical OpenCV turns out to be unreliable; it finds and reads the label
in one step but needs photos with bounding boxes.

**Evaluation.** Test on real camera photos from writers who are not in the training set.
For the report:
* accuracy and confusion matrix,
* accuracy against tilt angle and blur level,
* pre-trained only vs fine-tuned on own data,
* end-to-end result: blocks placed in the correct bin out of N attempts.

**Decisions**
* The camera is fixed above the table, so it is calibrated to the arm's `base_link` once
  (again only if the camera or the arm base moves).
* If the CNN's confidence is below a threshold, the label is read once more from a new
  image. If it is still too low, the block goes to the reject bin.

**Still open**
* Positions of the eight bins and the pick area, all inside the arm's reach. The arm
  must not block the camera's view of the pick area while a label is read.
* The confidence threshold, chosen on validation photos.

## Vision node interface

The planned `rrr_vision` package connects to the existing system like this:
* publishes the camera image with the detected label, class and confidence drawn on it on
  `/vision/image_annotated` (`sensor_msgs/Image`, `rgb8`/`bgr8`/`mono8`). The HMI camera
  panel shows it automatically and shows "NO VIDEO SIGNAL" until then,
* commands the arm on `/rrr_arm/goal_pose` (m) or `/rrr_arm/command`
  (`MOVE …`, `GRIP CLOSE`, …), and watches `/rrr_arm/command_result` and `/rrr_arm/status`,
* sorts one block at a time: open gripper → above block → down → close gripper → up →
  above the bin → down → open gripper → up → home. It waits for each step to finish
  before sending the next,
* sends `PING` while the arm moves if the HMI is not running (see the host watchdog above).

## Handwriting capture (tablet → PC)

Draw on a tablet's browser and collect labelled images on the PC,
to train the recognition CNN later. This is a plain Python tool, not a ROS node. No app is needed
on the tablet; it only has to be on the same network as the PC.

```bash
sudo apt install python3-aiohttp python3-opencv
python3 tools/handwriting/server.py --labels 1,2,3,4,A,B,C
```

1. On the PC open `http://localhost:8080/pc`: live preview, sample counts and a
   QR code with the tablet address.
2. On the tablet scan the QR code, pick a label, draw, press **Send**.
   Once a stylus has been used, finger and palm touches on the canvas are ignored.
   The **Pen** slider sets the line width. The tablet remembers it, and the saved image
   uses the same width. Varying it between writers gives the CNN more varied training data.
   Hold the tablet sideways for the biggest drawing area; **Full screen** hides the browser bars.
3. With a trained model (default `training/runs/v1-rot/model.onnx`, `--model` to change,
   `--model ''` for none), the tablet and the PC page show what the CNN reads.
4. **Save** on the tablet saves the drawing straight away. **Send** only shows it on the
   PC: check it there and press **Space** to save it. *Label folder* starts at the
   label picked on the tablet; change it to correct a wrong label (this also moves a drawing
   that is already saved). *Dataset folder* sets where the files go, e.g. separate folders
   for training and test data.

Only the last drawing can be saved from the PC, so save it before the next one is sent.
With **Auto-save** on (PC page), Send saves too.

| Option | Meaning |
|---|---|
| `--save` | start with auto-save ON (default OFF: Save on the tablet or Space on the PC) |
| `--data-dir DIR` | dataset folder at start, default `~/handwriting_data` |
| `--labels 1,2,3,4,A,B,C` | classes shown on the tablet; the default is 0-9, so pass the project's classes |
| `--port`, `--ip` | port (8080) and the address shown to the tablet |

Files are `<data-dir>/{raw,mnist}/<label>/<time>_<writer>.png`, white on black.
Either folder loads with torchvision `ImageFolder`. The writer name lets you keep
different people in the training and test sets. At inference time, preprocess with the
same `imaging.to_mnist()`.

The tablet page has no password, so anyone on the network can send drawings; use it on a
trusted network. The PC page only opens on the PC itself.

## Camera

The overhead camera is a generic USB "1080P Web Camera" (`2bdf:0280`, UVC driver). Build in the
workspace that your shell sources (`~/ros2_ws`), then:

```bash
cd ~/ros2_ws && colcon build --packages-select rrr_vision && source install/setup.zsh
ros2 launch rrr_vision camera.launch.py             # camera + HMI (camera panel shows it)
ros2 launch rrr_vision camera.launch.py sim:=true   # + simulated arm
```

`camera_node` finds the camera by name, captures 1280x720 MJPG and publishes
`/camera/image_raw` (bgr8) at 480x270 by default (`publish_width`, 0 = full size). Larger raw
frames exceed Fast DDS's ~0.5 MB shared-memory limit and most get lost.

This webcam is fragile: switching modes while streaming, asking for 640x480 or uncompressed
YUYV, or opening and closing it many times in a row makes it stop answering on USB
(`Failed to set UVC probe control : -110` in `journalctl -k`). Then only unplugging helps.
The cause was USB power saving: Linux suspends the idle camera and it does not wake up. Keep it
awake with a udev rule (once, then replug):

```bash
echo 'ACTION=="add", SUBSYSTEM=="usb", ATTR{idVendor}=="2bdf", ATTR{idProduct}=="0280", ATTR{power/control}="on"' \
  | sudo tee /etc/udev/rules.d/50-webcam-no-autosuspend.rules && sudo udevadm control --reload-rules
```

It also draws 500 mA (USB 2 maximum); if it hangs again, use a powered USB hub.

### Phone as the camera

No app needed: the PC hosts a page and the phone's browser sends its camera picture to it.

```bash
python3 tools/phone_camera/server.py      # then open http://127.0.0.1:8090/ on the PC
ros2 launch rrr_vision camera.launch.py device:=http://127.0.0.1:8090/video
```

Scan the QR code with the phone (same Wi-Fi), accept the certificate warning (the PC makes its
own certificate, browsers only open the camera over https) and press Start. Hold the phone in
landscape, set Auto-Lock to Never, keep it charging. A browser cannot lock focus or exposure.
Switching the camera means recalibrating.

`device` also takes the RTSP or HTTP/MJPEG address of a streaming app. Pictures are cropped and
scaled to 1280x720, and the node reconnects after dropouts.

### Calibration (pixel → arm position)

The camera looks down at a flat table, so a pixel and a position on one plane are linked by a
3×3 homography. `calibrate_node` fits it from pairs of (pixel, arm tip position) taken **on top
of the 20 mm blocks**, i.e. at label height: the block tops are closer to the camera than the
table, so a table-level calibration would be off by several mm (parallax).

Fix the camera's mount, height and focus first: moving it afterwards invalidates the result.
With the arm connected (micro-ROS agent running) and the camera publishing:

```bash
ros2 run rrr_vision calibrate_node        # -p output:=... (default ~/.ros/rrr_vision/calibration.yaml)
```

The mm are in the arm's frame: origin on the base axis, **z = 0 at the table**. The geometry
(platform 40 + shoulder 42, upper arm 75, forearm 71 + gripper 60 mm, jaws 20 mm on top
of the forearm line) is in `Config.hpp`,
`rrr_arm_hmi/config.py` and `rrr_vision/table_map.py`; change all three together, reflash and
recalibrate. `label_node` ignores a calibration made with other lengths.

**Automatic (HMI button CALIBRATE CAMERA):** hand the arm one labelled block, confirm that it holds, and it
carries the block to 9 points while the camera measures each (about 3 minutes). Keep the area in front of
the arm and 65° to both sides clear. Save when the expected error is under 5 mm.

**By hand** (button BY HAND…, or `calibrate_node`):

1. Put 6–9 blocks with a small dot sticker on top, spread over the arm's reach (edges too).
2. For each: jog the tip onto the dot centre in the HMI and press **R** (records
   `/rrr_arm/tcp_pose`), jog away, then click the dot centre in the window (shown 2× for precise
   clicks). Either order works. **U** undoes.
   Move the arm **only with the HMI**: the servos have no position feedback, so `/tcp_pose` is
   the commanded position and pushing the arm by hand does not change it.
3. Two models are fitted and the one that predicts left-out points better is kept: **affine**
   (camera straight down, 6 parameters, from 3 pairs) or **homography** (tilted camera, 8
   parameters, from 4). Spread the blocks in distance from the base as well as sideways.
   The fit is shown: error per point (mm) next to each dot, RMS, and from 5 pairs the
   leave-one-out RMS (each point predicted by a fit without it). Aim for < 3 mm. Errors growing
   towards the image edges mean lens distortion: then do a checkerboard calibration first.
4. **S** saves. **G**, click a spot, **Enter** sends the arm to hover 15 mm above it: a check on
   new spots.

`rrr_vision.table_map.TableMap.load()` gives `to_mm(pixels, image_size)` and `to_px(mm)`.

### Label reading

`label_node` (started by `camera.launch.py`, `labels:=false` to skip) reads
`/camera/image_full/compressed`, finds the paper labels (`rrr_vision/labels.py`), reads each
with the CNN and publishes `/vision/labels` (JSON: label, confidence, top 3, pixel, x/y mm,
angle) and `/vision/image_annotated`, which the HMI's camera panel shows. Green box = sure
(≥ `min_confidence`, 0.8), yellow `?` = unsure. Parameters: `model`, `calibration`, `side_px`
(expected label side in full-frame px, 85), `min_confidence`.

### Photo capture for CNN v2

```bash
ros2 run rrr_vision capture_node --ros-args -p writer:=<name>
```

Live view with the detected labels and the CNN's reading. Point at a label, press its class
(`1 2 3 4 A B C`, `X` = not a label), `M` = save every label in view with that class, `U` =
undo, `Q` = quit. Saves the straightened colour label (128×128) and the 28×28 CNN input to
`~/handwriting_data/camera/{raw,mnist}/<class>/<time>_<writer>.png`. A label is saved again
only after it moved 15 px or turned 10°, so no duplicate photos end up on both sides of the
train/validation split.

### Pick test

HMI button **PICK TEST**: choose a label the camera sees, then NEXT STEP or RUN ALL: open, above the
block, down, close, lift, lower, open, up. Out-of-range blocks are refused before anything moves. A
refused command, fault, stopped move or timeout ends the test with STOP; Esc and E-STOP work
throughout. The jaws turn with the base (no wrist): turn one edge of the block towards the arm.
Needs a valid calibration and a measured closing angle.

## Training the CNN

```bash
python3 -m venv --system-site-packages ~/venvs/cv          # once
~/venvs/cv/bin/pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
~/venvs/cv/bin/pip install "onnx==1.17.*" "numpy<2"         # numpy 2 breaks the system OpenCV
source ~/venvs/cv/bin/activate
python -c "import torchvision as tv; tv.datasets.MNIST('$HOME/datasets', download=True); tv.datasets.MNIST('$HOME/datasets', train=False, download=True); tv.datasets.EMNIST('$HOME/datasets', split='byclass', download=True)"   # once, ~560 MB
python training/train.py --max-angle 180 --out training/runs/v1-rot   # the default model
python training/train.py --help     # data folders, held-out writer, epochs, learning rate
```

A run writes
to `training/runs/v1/`: `best.pt` (PyTorch weights), `model.onnx` (also loads in OpenCV's
`cv2.dnn`), `metrics.json`, `history.csv` and figures: training curves, confusion matrices,
reject threshold, layer-1 filters, feature maps, wrong predictions and `suspects` (tablet
drawings least like their label, worth checking). The model expects 28x28 white-on-black
images prepared with `tools/handwriting/imaging.to_mnist()`, values 0..1.


### The model and its parameters

CNN v1 architecture (`training/model.py`, used by every run): 4 convolution layers in two
VGG-style blocks, then 2 fully connected layers. Input 28x28x1 (white ink on black, normalised
inside the model), output 7 scores (1 2 3 4 A B C; softmax outside). **467,623 trained
parameters** (about 1.8 MB as float32), plus 384 BatchNorm running statistics (measured, not trained).

| Layer | Output | Parameters | How |
|---|---|---|---|
| Conv 3x3, 32 filters + BatchNorm + ReLU | 28x28x32 | 288 + 64 | 32x1x3x3; no conv bias (BatchNorm removes it) |
| Conv 3x3, 32 + BatchNorm + ReLU | 28x28x32 | 9,216 + 64 | 32x32x3x3 |
| Max-pool 2x2 | 14x14x32 | 0 | |
| Conv 3x3, 64 + BatchNorm + ReLU | 14x14x64 | 18,432 + 128 | 64x32x3x3 |
| Conv 3x3, 64 + BatchNorm + ReLU | 14x14x64 | 36,864 + 128 | 64x64x3x3 |
| Max-pool 2x2 | 7x7x64 | 0 | |
| Fully connected 3,136 -> 128 + ReLU, Dropout 0.5 | 128 | 401,536 | 3136x128 + 128 |
| Fully connected 128 -> 7 | 7 | 903 | 128x7 + 7 |
| **Total** | | **467,623** | |

The convolutions hold 64,800 (14 %), the first fully connected layer 401,536 (86 %): that layer
is where the model can memorise, hence the dropout.

### Training method (`training/train.py`, `data.py`, `augment.py`)

- **Data sources:** MNIST digits 1-4, EMNIST ByClass capital A-C (public); tablet drawings from the
  drawing server (`~/handwriting_data/mnist`, writers listed per run); camera photos of real labels
  saved by `capture_node` (`~/handwriting_data/camera/mnist`, `training/camera_junk.txt` lists
  unusable ones). Decorated and lowercase drawings (`training/stress.txt`) are never trained on.
- **Same framing for every source:** `tools/handwriting/imaging.to_mnist()` crops the ink, fits it in
  20x20, puts its centre of mass in the middle of 28x28 (as MNIST), values 0..1.
- **Mixing:** each epoch = the public images + the tablet drawings repeated `--tablet-repeat` times +
  the training photos repeated `--camera-repeat` times; `--camera-mix 0.5` sets that repeat so photos
  make up half of every epoch.
- **Augmentation, new for every batch:** rotation (+-25 deg, or +-180 with `--max-angle 180`: labels
  lie at any angle and the node reads 16 rotations), shear +-0.2, scale 0.8-1.1, shift +-2 px; pen
  thicker (15 %) or thinner (15 %); blur on half the images (sigma 0.3-1.2); faded ink (x0.6-1.0);
  sensor noise on half (sd up to 0.08).
- **Optimisation:** Adam, learning rate 1e-3 (3e-4 when fine-tuning from `--init`), cosine decay to 0
  over all steps, batch 128, cross-entropy loss, `--epochs` (20 by default). CPU only, ~25-30 s per
  epoch of ~30,000 images.
- **Export:** best epoch's weights to `best.pt` and `model.onnx`, checked against OpenCV's `cv2.dnn`
  (difference ~1e-5); the label node loads the ONNX file.

### Validation method

- **Validation sets, never trained on:** public = MNIST / EMNIST *test* sets (`--per-class-val`, 500
  per class); tablet = 20 % of each class's drawings; camera = `--camera-val-share` of each class's
  photos (random per class; `capture_node` never saves the same label twice without moving it).
- **Held-out writer** (`--holdout`): all drawings of one person, never used for training *or* model
  selection: the honest test of a new handwriting. **Stress set:** decorated / lowercase, reported only.
- **Model selection:** after every epoch, the mean of the validation accuracies (public, tablet,
  camera) - so 50 camera photos count as much as 3,500 MNIST images; the best epoch is kept. This makes
  the chosen epoch's validation numbers slightly optimistic; the held-out writer is not.
- **Reject threshold:** the lowest confidence at which the accepted *camera* validation labels reach
  `--target-acc` (99 %); below it a label goes to the reject bin (or is read again).
- **Reported per run** (`metrics.json`, figures): accuracy and confusion matrix per set, accuracy
  vs. threshold, training curves, the wrong predictions, layer-1 filters and feature maps.

### Runs so far

| Run | Trained on | Camera photos in validation | Camera accuracy | Public | Tablet | Held-out writer |
|---|---|---|---|---|---|---|
| v1-rot | public + tablet, +-180 deg | - | - | 96.8 % | 88.7 % | 92.3 % |
| v2 | v1-rot fine-tuned + 72 photos | 30 | 76.7 % | 96.7 % | 91.5 % | 94.2 % |
| v3-public | public only | all 102 | 68.6 % (swung 38-69 %) | 94.6 % | 76.6 % | 92.3 % |
| **v4 (in use)** | public + 52 photos, every epoch half public / half photos (no tablet) | other 50 | **86.0 %** (steady 80-90 % from epoch 6) | 96.1 % | 90.4 % | **96.2 %** |

v3-public showed the domain gap: scanned pen strokes do not teach the model marker on ruled paper
seen by a phone at ~42 px (1 read as 4, B as A/4/3). See docs/DEVLOG.md. v4: the photos fix most of it (1, 2, 4, C all right; 3 4/7, A 7/9, B
5/7 on the unseen half). Its 99 % reject threshold is 0.999 and rejects 60 % of the validation
photos: with 50 photos a few confident mistakes set it; more photos will bring it down.

## Tests

```bash
# firmware logic on the PC
cd firmware/test && g++ -std=c++17 -I../RRR_Warehouse test_host.cpp stub_servo.cpp \
    ../RRR_Warehouse/{Kinematics,CommandParser,MotionController,Types}.cpp -o test_host && ./test_host
# HMI package
colcon test --packages-select rrr_arm_hmi   # or: cd src/rrr_arm_hmi && python3 -m pytest test
# handwriting tool
python3 -m pytest tools/handwriting
```
