# Code guide

What every file does, grouped by part. Progress and decisions are in `DEVLOG.md`, commands in the
README.

## How the parts work together

```
phone / webcam -> camera_node -> label_node (find label -> 28x28 -> CNN -> x, y in mm)
                                     |                                  |
                                     v                                  v
                                HMI camera panel              HMI pick test (sorting node later)
                                                                        |  MOVE / GRIP commands
HMI (jog, typed moves, STOP) ----------------------------------------->  v
                                         micro-ROS agent <-- Wi-Fi --> ESP32 (IK, trajectories, servos)

tablet drawings + camera photos + MNIST/EMNIST -> training/ -> model.onnx -> label_node
```

## 1. Firmware on the ESP32 (`firmware/RRR_Warehouse/`, C++)

| File | What it does |
|---|---|
| `RRR_Warehouse.ino` | Entry point: starts `Application` |
| `Application` | Connects all modules; runs the 50 Hz control loop and stops a motion when the PC goes silent |
| `Config.hpp` | All settings: arm lengths, pins, servo offsets, joint limits, speeds, HOME, gripper angles |
| `Secrets.hpp` | Wi-Fi names, passwords, PC address (not in git; `.example` is the template) |
| `Types` | Shared data types: position, joint angles, states, fault codes |
| `Kinematics` | Joint angles -> tip position (FK) and tip position -> joint angles (IK), with limits |
| `MotionController` | State machine (idle, moving, fault, E-stop); straight-line, joint and jog moves with smooth speed; gripper |
| `ServoDriver` | Joint angle -> servo angle -> 50 Hz PWM pulse |
| `CommandParser` | Reads text commands such as `MOVE 120 30 60`, `JOINT 0 30 60`, `GRIP CLOSE` |
| `RosInterface` | The ESP32's ROS 2 node (micro-ROS): receives commands, publishes joints, tip position and status |
| `MicroRosClock.cpp` | Correct clock for the prebuilt micro-ROS library, which misreads the new time format |
| `AgentSearch.hpp` | Finds the PC on a phone hotspot, where addresses change |
| `Mailbox` | Passes commands and status safely between the two processor cores |
| `Telemetry` | Builds the JSON status and command replies |
| `WifiService` | Makes the arm's own Wi-Fi network, or joins an existing one |
| `OtaService` | Firmware updates over Wi-Fi, protected by a password |
| `SerialConsole` | The same text commands over USB, without Wi-Fi |
| `../test/test_host.cpp`, `stub_servo.cpp` | Tests of IK, parser and motion on the PC, with a fake servo driver |

## 2. Operator screen and simulator (`src/rrr_arm_hmi/`, Python, ROS 2 + Qt)

| File | What it does |
|---|---|
| `hmi_node.py` | Starts the HMI as a ROS 2 node |
| `main_window.py` | Window layout; connects the panels to the arm |
| `arm_link.py` | ROS side of the HMI: receives the arm's state, sends commands, detects a lost connection |
| `protocol.py` | Topic names, command texts, reading the JSON messages |
| `kinematics.py` | Same FK/IK as the firmware, to draw the arm and check targets before sending |
| `so101.py` | SO-101 kinematics from its official URDF (`data/so101_new_calib.urdf`): forward, and inverse that reaches the position and prefers the gripper pointing down; lerobot calibration units |
| `feetech.py` | Feetech STS servo bus (the SO-101's STS3215s): ping, read, write, sync write |
| `so101_node.py` | SO-101 driver with the ESP32 arm's ROS interface (`arm:=so101`): straight and joint moves, gripper, STOP/E-STOP, standing-still correction of the servos' 1-2 deg shortfall |
| `config.py` | Arm lengths, limits and HMI settings (arm values must match `Config.hpp`) |
| `alarms.py` | Alarm life cycle and event journal (ISA-18.2) |
| `camera.py` | Receives the camera image from ROS |
| `theme.py` | Colours and style (ISA-101) |
| `arm_sim_node.py` | Simulated arm with the same topics as the ESP32, for testing without hardware |
| `widgets/control_panel.py` | Manual control: targets, typed joint angles, jog, gripper, speed, HOME, STOP |
| `pick_sequence.py`, `widgets/pick_dialog.py` | Pick test: the steps and their checks; the window that runs them |
| `auto_calibration.py`, `widgets/calib_dialog.py` | Automatic camera calibration: the plan of moves; the window with picture, points and result |
| `arm_check.py`, `widgets/arm_check_dialog.py` | Arm check: poses for the gripper bolts, FK of their midpoint, errors against the camera, fit of joint offsets and link lengths; the window (also opens the lens tool) |
| `widgets/process_panel.py` | Live values: position, joints, servos, gripper, Wi-Fi signal |
| `widgets/workspace_view.py` | Drawing of the arm from above and from the side |
| `widgets/camera_view.py` | Camera picture |
| `widgets/header_bar.py`, `alarm_banner.py`, `alarm_table.py`, `connection_panel.py`, `common.py` | Status bar, top alarm, alarm list and journal, connection info, shared pieces |
| `launch/hmi.launch.py`, `sim.launch.py` | Start the HMI with the real arm, or with the simulated one |
| `test/` | Tests of FK/IK, jogging, message reading and the pick steps |

## 3. Vision (`src/rrr_vision/`, Python, ROS 2 + OpenCV)

| File | What it does |
|---|---|
| `camera_node.py` | Reads the webcam or phone stream; publishes a 480-px preview and full 1280x720 frames; reconnects |
| `labels.py` | Finds the paper labels, straightens them, keeps only the pen ink, makes the CNN's 28x28 input |
| `cnn.py` | Runs the trained CNN with OpenCV; reads each label at 16 angles and averages |
| `label_node.py` | Runs `labels.py`, `cnn.py` and `table_map.py` on every frame; publishes each label's class, confidence and position in mm, and the annotated picture |
| `table_map.py` | Converts pixels to mm on the table (affine or homography); saves and loads the calibration |
| `camera_model.py` | Full camera model: lens and camera position; pixel → 3-D ray → point at any height |
| `lens_calib_node.py` | Window: lens from checkerboard views, then camera position from the ArUco paper on the table |
| `markers.py` | Finds the ArUco markers of the paper on the table (for the camera position) |
| `bolts.py` | Finds the two Phillips bolt heads on the gripper near where FK says (arm check reference) |
| `calibrate_node.py` | Window to calibrate: touch a point with the arm, click it in the picture, see the error |
| `capture_node.py` | Window to collect labelled camera photos for training |
| `launch/system.launch.py` | Starts everything: micro-ROS agent, camera (phone or webcam), label reading, HMI |
| `launch/camera.launch.py` | Starts camera, label reading and HMI together |
| `test/` | Tests of the camera helpers, label detection and calibration maths |

## 4. Training the CNN (`training/`, Python, PyTorch)

| File | What it does |
|---|---|
| `model.py` | The CNN: 4 convolution layers (32, 32, 64, 64) + 2 fully connected, 467,623 parameters, 7 classes |
| `data.py` | Builds the dataset: MNIST digits, EMNIST letters, tablet drawings, camera photos; splits train/validation/test |
| `augment.py` | Random rotation, scale, stroke width, blur and noise during training |
| `train.py` | Trains or fine-tunes, picks the best epoch and reject threshold, exports `model.onnx`, writes the metrics |
| `figures.py` | Figures for the report: curves, confusion matrices, filters, mistakes |
| `recognizer.py` | Runs a trained model in the tablet server |
| `cnn_diagram.py` | Draws the CNN diagram in `docs/` |
| `stress.txt`, `camera_junk.txt` | Samples kept out of training: stress test and broken images |
| `runs/v1`, `v1-rot`, `v2` | Results of each training run; `v2` is in use |

## 5. Tools (`tools/`, Python web servers)

| File | What it does |
|---|---|
| `handwriting/server.py` | Page for drawing characters on the tablet, and a PC page to label and save them |
| `handwriting/imaging.py` | Pen strokes -> picture -> 28x28, the same preparation as for training |
| `handwriting/dataset.py` | Saves the drawings into one folder per class |
| `handwriting/web/`, `test_handwriting.py` | The two web pages; tests |
| `arm.sh` | Joins the arm's Wi-Fi; flashes the firmware over USB or Wi-Fi |
| `phone_camera/server.py`, `web/` | Uses a phone as the camera through its browser |

## 6. Documents (`docs/`)

`DEVLOG.md` (progress, decisions, theory notes), `CODE_GUIDE.md` (this file), `cnn_diagram.png/.pdf`,
`ros_topics.pdf` (topics and nodes; built from the `.dot` files by `build.sh`).
