# Dev log

Newest entry first. Each entry: what was done, decisions and why, and what is next.
Background notes for the report are at the end.

---

## 2026-12-30 (night): CNN v4, public data + camera photos, 50/50

- **Run** `training/runs/v4`: the camera photos split 50/50 per class (52 train, 50 validation, never
  trained on), and every epoch half public images (14,000: 2,000 per class) and half photos (each
  training photo used 269 times per epoch, augmented anew each time: rotation up to 180 deg, shear,
  scale, shift, pen width, blur, fading, noise). No tablet drawings. From scratch, 20 epochs, 7.7 min.
- **Result (best epoch 11):** camera photos **86.0 %** (v2: 76.7 % on its 30, public-only: 68.6 %),
  steady between 80 and 90 % from epoch 6 instead of swinging; held-out writer **96.2 %** (best so far,
  without any tablet drawings in training); public 96.1 %; tablet 90.4 %; stress set 52 % (v2: 26 %).
  On the unseen photos 1, 2, 4 and C were all right; 3 4/7, A 7/9, B 5/7.
- **Caveat:** 50 validation photos (2 % each) from one writer, and they also picked the epoch. The 99 %
  reject threshold came out at 0.999 and would reject 60 % of them: more photos needed for a usable one.
- **Now in use** by the label node (cnn.DEFAULT_MODEL). Training/validation method and parameter
  counts written up in the README ("Training the CNN").

## 2026-12-30 (late): CNN trained on public data only, camera photos as validation

- **Run** `training/runs/v3-public`: MNIST 1-4 + EMNIST A-C only (33,878 images, rotations up to
  180 deg), no tablet drawings, no camera photos in training; all 102 usable camera photos as
  validation (6 junk left out). 25 epochs, 11.7 min on the CPU.
- **Result:** public validation 94.6 %, but camera photos only **68.6 %** at the best epoch (7), and
  that is optimistic: the camera photos also picked the epoch. Across epochs the camera score swung
  between 38 % and 69 % while the public score climbed steadily: the model learns MNIST, not our
  labels. Per class on the photos: 2 15/16, C 16/17, 4 6/6, but 1 9/17 (8 read as 4), A 12/18,
  B **3/14** (read as A, 4, 3). CNN v2, fine-tuned with 72 of the photos, read its 30 unseen photos
  at 76.7 %.
- **Why:** domain gap. Scanned pen strokes on clean backgrounds versus phone crops of marker on ruled
  paper, blurred, at ~42 px a label (camera ~48 cm up). Public data alone is not enough; v2 stays in use.
- **Next:** lower the camera (~35 cm: labels ~58 px), collect more camera photos (B and 1 above all)
  and train with them; augmentation closer to the camera (blur, ruled lines, marker thickness).

## 2026-12-30: SO-101 arm (branch `test`)

- **Why:** the 3-joint ESP32 arm needed camera feedback and still missed (J1 play, height error).
  The SO-101 (Hugging Face / TheRobotStudio, 5 joints + gripper, Feetech STS3215 servos on one
  bus) has a published model and better servos, so positions come from its kinematics alone.
- **Hardware check:** CH340 adapter at /dev/ttyUSB0; motors 1-6 answer (STS3215, 5 V, IDs set).
  lerobot (in ~/lerobot-venv) calibration: ranges 233 / 220 / 193 / 141 / 360 / 131 deg. First
  run left two joints unmoved, the second barely moved anything: the range step must take every
  joint end to end.
- **First moves:** lerobot's 5-degree step limit with its default position gain (P 16) let the
  shoulder creep (the goal was always 5 deg from where it was and that was too little to lift the
  arm). With our own slow path and P 32 it followed; joints stop 1-2 deg short (~8 mm at the
  gripper), so the driver now nudges the goals while standing until the joints read right.
- **Kinematics:** lerobot's are placo + the URDF; ours (so101.py) read the same URDF with numpy so
  the driver runs in the ROS Python, and match lerobot to 0.1 mm. Inverse: position first, gripper
  down where possible (0-11 deg from vertical at the test points), 0.1-0.3 s.
- **Integration:** so101_node speaks the ESP32 arm's topics and commands, so the HMI, pick test and
  label reading are unchanged; `system.launch.py arm:=so101` starts it instead of the micro-ROS
  agent and switches the HMI's limits and grip height (RRR_ARM). Not done yet: the camera placement
  for the new base position (paper corner from the SO-101's turning axis), a ruler check of the
  model, and drawing the 5-joint arm in the HMI (it still draws the old arm).

## 2026-12-23: webcam again, ArUco paper on the table, gripper bolts instead of a marker

- **Back to the USB webcam** (the professor counts it for the grade); the phone stays possible with
  `camera:=phone`. `camera_node` switches autofocus off: a lens that refocuses changes its focal
  length and breaks the lens calibration. The lens is calibrated once with the checkerboard; it
  does not depend on the camera's height, only the camera position does.
- **Camera position from a ChArUco-style paper** lying on the table at a measured spot: 5 × 7
  squares of 37 mm, 17 ArUco markers (6×6 dictionary, 22 mm) in the white squares. Its top-left
  pattern corner is 46 mm ahead of J1 and 65 mm to its right, top edge pointing to the arm's left,
  long side in line with the robot base. Each marker gives 4 known corners, so a marker hidden
  under a ruler or a cable does not matter (checked on a photo: 16 of 17 seen, 37 mm fits at
  1.8 px rms against 3.5 px for 35 mm and 3.8 px for 39 mm). The paper is taken away afterwards:
  its white squares are about label size.
- **No marker on the arm.** The reference point is the midpoint of the two Phillips bolt heads
  that hold the jaws, the pair furthest from the tips (they do not move when the gripper opens):
  18 mm apart side by side, 61 mm from J3 along the forearm (10 mm short of its end) and 25 mm
  above the forearm line (`MARKER_ALONG`, `MARKER_RISE`, `BOLT_GAP` in config.py).
- **Finding the bolts** (`bolts.py`): FK and the camera model say where both heads should be in
  the picture, so the search is local. Round spots of a head's size come from a difference of
  Gaussians (works for a bright head on a dark gripper and the other way round; the Phillips cross
  blurs away), then every pair is scored: distance close to the predicted one (±20 %), turned the
  same way (±25°), midpoint within 15 mm of FK's. 15 mm covers the FK error being measured but
  stays under the distance to the next bolts on the jaws, so the wrong pair cannot win. The check
  uses the full-size frames (1280 × 720, 5 per second), where a head is only about 12 px wide.
- **Tested** on drawn pictures: the right pair is found among a second pair and a lone screw with
  FK 6 px off, to 0.5 px; with only one head it gives nothing rather than a guess. Drawn at the
  poses of an arm with J2 3° off, the check reads the same error as from exact points (< 0.3 mm).

- **Later the same day (phone camera, webcam hardware failing):** the bare bolt heads were not
  reliable to find: gear teeth and the black servo parts make the same round spots, and FK's
  sideways error (~11 mm) is about half the spacing of the bolt row, so position alone picks a
  pair half a step off. Now a small white paper square with a pen X sits on each gear bolt, the X
  on the bolt centre. The paper is the brightest thing on the gripper; the X (a few percent ink,
  two strokes ~90° apart, crossing found by Hough lines refined with line fits) separates it from
  glare. Only the two marks are found in the whole picture, steady to 0.3–0.5 px over 10 frames.
  Pose 1 asks the operator to confirm (or click) the pair; after that each pose is predicted from
  FK plus the offset seen at the nearest pose done, and searched only ±7 mm.
- **Lens without the checkerboard (H in the camera tool):** 12–15 checkerboard views that were not
  tilted enough gave focal lengths of 1465 and even ~5600 px with a fine-looking 0.35 px error
  (distance and focal length trade off). The tool now prints focal ± its uncertainty and the number
  of tilted views. H instead takes the ArUco paper and the measured camera height: centre in the
  middle, no distortion (iOS straightens its video), one focal length fitted to the height:
  968–984 px, iPhone XR data sheet ~970. The placement reproduced the A4 paper's outline and J1.

- **First real arm check (23 of 24 poses, X marks):** FK 22 mm rms off, worst 35 mm, and the
  sideways part followed the base angle: +11 mm at J1 -30, -33 mm at J1 +30. Seen from J1 the arm
  pointed at -24 deg when told -30 and +16.5 deg when told +30: **the base turns 0.707 deg per
  commanded deg** (+-0.012), centred 4.8 deg right. Joint offsets alone left 13.7 mm; with the J1
  gain 9.5 mm; + J2/J3 offsets 4.6 mm; + the marks' distance 3.3 mm rms (worst 6.5). Fixed in the
  firmware: servo 1 = 98.8 + 1.414 * J1, J1 limits now -57..57 (the servo's 0..180), flashed over
  Wi-Fi. J2/J3 (+5 / -5 deg, correlated) wait for the next check.
- **Second arm check (24 of 24, after the J1 gain):** 22 -> 10 mm rms, J1 now turns 1.035 (+-0.031)
  per degree. The rest points outwards (+5 to +18 mm). Fit: J2 +5.4 deg (+-1.7), J3 -1 (+-3), marks
  +7.4 mm further out (+-1.7) -> 4.7 mm rms; the first check gave J2 +5.4 and +6.3 mm too. J2 fixed:
  servo 2 = -24.4 + J2, J2 >= 25 (nearest pick now 113 mm). Whether the +7 mm is the forearm (then
  the jaws too) or only the marks: the pick test decides. ~+-3 deg of J1 play stays.
- **Picks landed ~1 cm too far out.** Hover test: the closed gripper went 45 mm above 3 detected
  labels; the camera located the jaw pads at the pads' height: +12.0, +9.5, +1.2 mm too far out
  (mean +7.6), sideways +12.5 / +0.7 / -2.1 mm (J1 play). With both arm checks (+6.3, +7.4 mm for
  the marks on the forearm) the forearm is 78 mm, not 71 by hand: tips 138 mm from J3. Changed in
  firmware and HMI, flashed. Pick area now 124-193 mm (drawn on the camera view). The label size is
  now taken from the camera model (labels were missed at 59 px against a fixed 100 px), and an ARM UP
  button (J 57 / 25 / 0) takes the arm out of the picture.

Next: lens with the webcam, paper on the table, then the arm check on the real arm. If the heads
are lost in glare, a dark pen dot on each keeps the same reference point.

## 2026-12-21: camera model and arm check with an ArUco marker

Suggested by the professor: put a marker on the end effector and compare where the camera sees it
with where forward kinematics (FK) says it is.

- **Why the table map was not enough.** The calibration so far is one homography for one plane
  (the label tops, z = 20). That is exact for labels anywhere in the picture, including off to
  the side, because the calibration blocks and the picked blocks lie on the same plane. But the
  marker on the arm is at 40–155 mm: read on the label plane it would be off by
  d·Δh / H (d = distance from the point under the camera, H ≈ 350 mm camera height), e.g. 200 mm
  off-centre and 100 mm higher → about 60 mm. So a full camera model was needed.
- **Camera model** (`camera_model.py`): pinhole + lens distortion (k1, k2, p1, p2) from about
  12 checkerboard views (`cv2.calibrateCamera`), and the camera's position in the arm frame from
  the same board lying flat on the table at a measured spot (`solvePnP`). Each pixel becomes a
  3-D ray; a label is where the ray meets z = 20, the marker where it meets the FK height.
  `label_node` uses it instead of the table map once the camera is placed.
- **Independent of the arm.** The camera is placed with the board, not with the arm. If the arm
  placed the camera, the camera would soak up part of the FK error (a J1 offset looks exactly
  like a turned camera) and the check would see less than there is.
- **Marker** (`markers.py`, `marker_node.py`): printed ArUco (dictionary found automatically),
  centre taken where the diagonals cross (the mean of the corners is pulled towards the nearer
  side in perspective). It sits at the old end effector: 71 mm along the forearm from J3, 2 mm
  above the forearm line (`MARKER_ALONG`, `MARKER_RISE` in config.py). The jaw opening does not
  matter.
- **Arm check** (`arm_check.py`, `widgets/arm_check_dialog.py`, button ARM CHECK): 24 joint poses,
  4 base angles × 6 poses spread over reach and height, forearm at most 40° from horizontal (the
  marker must face the camera), jaw tips at least 25 mm up. At each pose: wait 1.2 s, 6 steady
  readings (< 1 px spread). Error = camera (x, y) at FK's height − FK (x, y).
- **Limit:** a top camera sees sideways errors, not height: a height error moves the marker
  along the ray. Height still needs the touch test.
- **Kinematic calibration:** least squares over J1/J2/J3 offsets, upper-arm length and
  forearm-to-marker length, gently pulled towards the measured values (±5° / ±5 mm) so numbers
  the poses cannot see stay put. The result says how far each is off, with ±.
- **Tested in simulation:** fake camera at 360 mm, slightly tilted, with lens distortion, drawing
  the marker where an arm with J2 3° off would put it. The check showed 2.1 mm rms (worst
  3.6 mm); the fit found J2 +2.9° and the error fell to 0.06 mm. Note: 3° on J2 only shows as about
  2 mm sideways because most of it is in height.
- **PLACE CAMERA FROM THE ARM:** after a check, the arm's marker poses can place the camera
  instead (camera and arm then agree by construction, which is what picking needs).

Next: lens calibration with the printed board, board on the table, run the check on the real
arm, then put the fitted offsets into Config.hpp if they are clearly larger than their ±.

## 2026-12-20: platform and gripper length, typed joint angles

- **Geometry.** The robot stands on a 40 mm platform and the gripper's length was not in the model.
  Measured: robot base to shoulder 38.5 mm, gripper 60 mm, jaws 10 mm on top of the forearm line.
  Now z = 0 is the table and the TCP is the point between the jaw tips. The offset keeps the IK
  closed form: elbow to tips is a straight link of sqrt(131² + 10²) = 131.4 mm, turned
  atan(10/131) = 4.4° up from the forearm. Reach: r 57–197 mm at block height (z 20), 93–205 mm at
  travel height (z 60).
- **Shoulder horn 30° off.** `JOINT 0 0 0` showed the upper arm leaning 30° from vertical with the last
  link in line. Remounted the J2 horn; correcting it in code would have limited picks to 139–194 mm from
  the base instead of 93–194 mm. The last link was first misread as bent 30° at the elbow and J3_OFFSET
  changed to 150 (2.1.4): J3 was then 30° off, so it went back to 180 (2.1.5). The points recorded on
  12-17 do not fit a 30° error, so the horn may have slipped since: keep its screw tight.
- **Both horns remounted, rest corrected in code (2.1.6).** A side photo at servo 2 = 0, servo 3 = 180 shows
  the upper arm 20.1° and the last link 22.5° from vertical in the picture; allowing for a camera looking
  down 10–30°, about 19° ± 2° and an elbow straight within 2–3°. J2_OFFSET −19. Without it a pick at
  130 mm would have gone 30 mm below the table. J2 now starts at 19°, so the pick test travels at 45 mm
  instead of 60 and reaches 105–194 mm from the base.
- **Gripper close angle** is now set in the HMI (SAVE AS CLOSE), used by CLOSE and the pick test, and kept
  between runs. Neither 60° nor 50° gripped a block, so the lower limit is 0° (2.1.8): the firmware no
  longer protects the gripper servo from stalling.
- **Remeasured (2.1.9):** base to shoulder 42 mm (table to shoulder 82), jaws 20 mm on top of the last link.
  J1 pointed 2° to its right at 0 (photo from above, corrected for perspective): J1_OFFSET 92. HOME now
  predicts the tips at 167 mm above the table.
- **Grip height.** Should be z = 10 mm, the centre of the 20 mm cube; on the arm the jaws are there at a
  reading of about −10 mm (tried with 2.1.10; −2 was too high). Adjustable and remembered in the pick test.
  The remaining ~20 mm are probably angle errors, so they may change with distance.
- **J1 was mirrored** (2.1.10): the calibration points show the arm going right when it reported left, so
  J1_DIR is +1, not −1. A first correction with the wrong sign (2.1.9) had doubled the 2° error. Picks were
  not affected, as the calibration absorbs a mirrored axis, but the jog labels and the jaw angle were wrong.
- **First approach by joint move.** A straight line from HOME to the spot above a block left the shoulder's
  range for 155 of 273 block positions and would have ended in a fault; the pick test now turns the
  joints there directly and moves straight only down and up.
- Calibrations now store the arm geometry; `label_node` refuses one made with other lengths.
- **Coarse servos.** The servos ignore very small moves, so the 1 and 0.5 mm steps are gone: jog
  steps are 5 mm / 5° and 10 mm / 10°. Joint angles can be typed (5° arrows, MOVE JOINTS); the
  panel shows where the tip will go and refuses poses below the table. Quick clicks add up, and
  a θ click turns J1 directly.
- **Phone camera.** An iPhone XR has no USB webcam mode, so the PC hosts an https page
  (`tools/phone_camera/`): the phone's browser posts JPEGs, the next one only after the previous
  arrived (no growing delay), and the server offers them to `camera_node` as an MJPEG stream on
  127.0.0.1. Works with the iPhone XR; stop and restart tested with Firefox and a fake camera.

- **Arm's own Wi-Fi and updates over Wi-Fi (firmware 2.1.0).** The ESP32 can be the access point with
  fixed addresses, so the PC address no longer changes from place to place. Updates go to the second
  of two program slots and start only if complete; the arm is in E-STOP meanwhile. Both modes compile
  (81 % of a slot); not yet run on the ESP32. The first flash of this version needs the cable.
- **Phone as hotspot and camera (the chosen setup).** Laptop and arm join the iPhone's hotspot, so the
  laptop keeps its internet and the pictures do not pass through the ESP32. The hotspot's addresses
  change, so with `AGENT_IP "auto"` the arm asks each of its 13 addresses until the agent answers.
- **First run on the hotspot (evening).** The arm joined (172.20.10.2). The phone stream managed only
  0.8 fps: the phone is camera and 2.4 GHz access point at once, where the earlier run used the
  home router's 5 GHz. Every gap over 2 s also counted as a lost stream and cost a reconnect. Now 6 s,
  and the page lowers the JPEG quality on a slow network. To try: the laptop on the iPhone by cable.
- **HMI connection kept dropping; the firmware was at fault.** (1) Each agent connection took one of the
  micro-ROS library's 3 init-option slots and never freed it, so the arm could not connect again after
  about three: now freed. (2) /status came at 1 Hz instead of 20:
  the arm's own timing report showed the receive call waiting up to 1 s instead of 1 ms. Cause: the
  prebuilt micro-ROS library (GCC 8.4) assumes a 4-byte time_t, ESP32 core 3.x has 8, so the library's
  clock only showed whole seconds. `MicroRosClock.cpp` gives it a correct clock (2.1.3). The network
  itself was fine (10-20 ms ping); reconnecting worked 5 of 5 times with 2.1.2.
- **First update over Wi-Fi failed** at ~90 % (timeout), then the arm left the network. The ROS task now
  pauses during an update to keep the radio free.
- **Commands typed over USB** stopped after 1.5 s: the host watchdog expects the HMI's heartbeat, then
  latches HOST_TIMEOUT and refuses moves until RESET. It no longer applies to USB commands (2.1.1).
- **One launch file, HMI buttons.** `system.launch.py` starts agent, camera, label reading and HMI.
  Calibration and pick test are HMI buttons; the pick test window replaces the terminal tool.
  `label_node` loads a new calibration by itself. Tested with the simulated arm and a simulated phone.
- **Labels missed on the desk mat.** On a dark mat with printed white text only 1 of 5 labels was found:
  the paper limits came from the whole picture's colours (made for a plain wooden table) and the text
  touched the labels. The finder now tries nine limits on a half-size picture, removes thin print, and
  compares each candidate with what is directly around it: 5 of 5, ~45 ms. Expected label size 100 px
  (60–150 accepted). The phone's sharper picture also showed the notebook ruling as ink; printed lines are
  now recognised by running straight across the whole label. On that picture 2, A and C then read
  correctly (89–100 %), two 4s as 4 but unsure (~55 %). Saved photos unchanged: 86 of 102 right (most of
  them were used to train v2, so this only shows nothing got worse).
- **Automatic calibration.** The calibration by hand had 4 points at similar distances and 13 mm left-out error.
  Now the arm carries one labelled block to 9 points (115/145/175 mm, −25/0/+25°). At each it puts the block
  down, turns 65° aside, the camera measures the label (4 steady readings), and the arm fetches the block
  again. The user hands over the block and confirms the grip before anything moves; at least 6 points are
  needed. Rehearsed with a simulated arm and camera (1.5 mm placing error): 9 points in 3 min, 2.8 mm
  left-out error; E-STOP saves nothing. Not yet run on the arm.
- **Next:** `JOINT 0 0 0` check, flash, calibrate with the phone camera, pick test; more camera
  photos from several writers for CNN v3; then the sorting node.

## 2026-12-17 (evening): CNN v2

- **Data:** tablet drawings now include writer Bao (201); 108 camera photos from capture_node
  (writer lufs), 6 of them with a broken 28×28 input (shadow blob, ruling kept as ink,
  fragments) listed in `training/camera_junk.txt` and left out. An attempt to filter those in
  the detector (drop wide blobs, erase long straight lines) also erased real strokes (a long
  "1", thick pen), so it was reverted: fix the data, not the detector, for now.
- **Training:** fine-tune v1-rot (`--init`), any angle, lr 3e-4, 10 epochs; camera photos
  70/30 per class, each photo used 30× per epoch with augmentation. Best epoch by the *mean* of
  the MNIST, tablet and camera validation accuracies (pooled, 30 photos would vanish among
  3,500 MNIST images). Reject threshold chosen on the camera photos.
- **Result (best epoch 7):**

  | | v1-rot | v2 |
  |---|---|---|
  | camera photos (30) | 66.7 % | 76.7 % |
  | tablet validation (94) | 87.2 % | 91.5 % |
  | held-out writer (52) | 92.3 % | 94.2 % |
  | MNIST/EMNIST (3,500) | 96.8 % | 96.7 % |

  30 photos make the camera number coarse (3.3 % each; it moved 67–77 % between epochs). The
  camera mistakes are confident (85 % correct above 0.9), so a threshold cannot sort them out.
- **Why:** most camera mistakes are rotated glyphs (2 on its side → 1, A turned → 4/5). The
  detector straightens a label to its paper square but which side ends up on top is arbitrary,
  and the labels may lie at any angle (decided), so the CNN must read at any angle.
- **Test-time rotation:** average the probabilities over 16 turned copies. Same accuracy on
  the photos, but confident readings more often right (85 → 89 % above 0.9), tablet 91.5 →
  94.7 %, held-out writer 94.2 → 96.2 %. Now on in `label_node` / `capture_node`
  (`rotations`, default 16), and v2 is their default model.
- **Pick test tool** (`pick_test`): terminal, step-by-step pick of a label from
  `/vision/labels` (open → above → down → close → lift → down → open → up), each step waiting
  for the previous one to finish (state IDLE and tip at the target, or the gripper settled).
  `label_node` now also gives the block's edge angle in the arm frame: the 3-DOF arm has no
  wrist, so the jaws close along the base direction and a block turned up to 45° from it is
  gripped across its corners. Checked against the simulator: full sequence, and an
  unreachable target aborts with STOP.
- **Next:** more photos is the lever — several writers, any angle, more light, ~50 per class
  and ~50 "not a label" — then retrain (v3) and choose the threshold on a larger photo set.

## 2026-12-17 (afternoon): label detection on the camera image

- **Labels in practice:** hand-cut white squares (~20 mm, some from ruled notebook paper) on the
  block tops, thin pen. In the 480-px preview a label is ~30 px and a stroke 1 px, too little,
  so `camera_node` also publishes the full 1280×720 frame as JPEG
  (`/camera/image_full/compressed`, ~160 KB, 5 fps): labels are 72–91 px there.
- **Detector** (`rrr_vision/labels.py`), measured on the real frame: paper S ≈ 13, ruling
  S ≈ 23, wood S ≈ 183, so `S < 60 and V > 90` separates paper from table. Touching labels
  are split by watershed from distance-transform seeds (> 0.3 × label side deep). Shape test:
  short side > 0.6 × side, long < 1.5 ×, aspect < 1.6, fill > 75 %. Each label is warped to
  128 × 128; ink = darker than the local paper level by max(25, 40 % of the darkest): the pen
  is ~80 grey levels darker than the paper, the ruling only 10–15, so the ruling disappears.
  Ink blobs touching the border (paper edges, block corners) are dropped — before that, the
  dark top edge of the A label was read as part of the letter (A → 4 at 0.97).
- **Stroke width:** MNIST strokes are 2.24 px wide in 28×28, the tablet drawings 1.96. A thin
  pen gives ~1 px, so the ink is dilated to ~2.1 px after scaling (measured 2.3).
- **First live result** (`label_node`, 38 ms per frame): all 3 labels found, nothing false on
  the clutter (plastic bag, paper pile, camera stand). CNN v1-rot: 2 → 2 at 0.998; A → 4 at
  0.68; 1 → 1 at 0.36. Both wrong/unsure readings are below the 0.8 threshold, so they would be
  re-read or rejected, not mis-sorted. Real photos for CNN v2 are the next step.
- **Capture tool** (`capture_node`): the camera version of the tablet tool, for CNN v2 data.
  Keeps the 128×128 colour label as well as the 28×28 input, so the preprocessing can be
  changed and re-run without photographing again. Refuses to save a label that has not
  moved or turned since its last save: near-identical photos in both training and
  validation would make the validation score meaningless.
- **Lighting broke detection** after ~60 photos: the room got darker and the paper went from
  V 149 / S 9 to V 85 / S 70 (dim, bluish), outside the fixed limits (V > 90, S < 60), so
  nothing was found. The limits now come from the table in each frame (its median: paper
  S < 0.5 × table S, V > 1.15 × table V), plus a whole-region check that a label is > 1.35×
  as bright as the table (labels 2.2–2.6× in daylight, 1.5× dim; a grey surface that
  passed the pixel test was 1.2×). The capture tool now says "no labels detected".
- The calibration's scale gave 66 px for a 20 mm label (real 72–91): the arm-offset error again,
  so the label size is a fixed parameter (85 px) until the calibration is redone.

## 2026-12-17: arm flashed, camera mounted, calibration tool

- **ESP32 flashed.** The toolchain was already in place (arduino-cli, esp32 core 3.3.12,
  micro_ros_arduino v2.0.8-jazzy; firmware compiles to 76 % of flash). First flash used the
  unedited `Secrets.hpp` (placeholder SSID, agent at 192.168.1.100), so the board never joined
  the Wi-Fi: serial showed `[NET] not connected yet`. Fixed by setting the lab SSID (2.4 GHz)
  and the PC's address. USB-serial chip is a CH340 (`1a86:7523`, `/dev/ttyUSB0`); the quick
  connect/disconnect bursts in `journalctl -k` were the plug being seated, not a power fault.
- **Camera mounted.** One USB drop right after mounting (cable pulled); `camera_node` reopened
  it by itself. First view covers ~70 cm of table while the arm reaches ~15 cm, so a 20 mm
  block is ~15 px wide in the 480-px image: too small for a 28×28 crop. The camera has to come
  lower so the work area fills the frame.
- **Calibration method.** Overhead camera + flat work plane → a homography (8 unknowns, ≥ 4
  point pairs) maps pixels to arm coordinates. Pairs come from the arm itself: the tip touches
  a dot on a block, `/rrr_arm/tcp_pose` gives (x, y, z), and the dot is clicked in the image.
  Taken on the block tops (label plane), not the table: with the camera ~50 cm up, a 20 mm
  height difference scales positions by 50/48 about the image centre, several mm at the edges.
  Quality is judged by the leave-one-out RMS (each pair predicted by a fit that did not see it),
  since the plain fit error shrinks just by fitting.
- **Joint zero moved, workspace fixed.** With joint 0 = servo 90 and limits ±90°, the elbow
  could bend only 90°, so the tip could not come closer than ~103 mm to the shoulder: at block
  height (z 20 mm) only a ring r 102–143 mm was reachable. Now J2/J3 = 0 (arm straight up) is
  servo 0°, so the full servo travel goes to leaning forward / folding down. Limits J2 0–120°,
  J3 0–150° (links and table): reach at z 20 mm is now r 33–144 mm. A `static_assert` checks
  the limits stay inside the servo travel. Also fixed an IK wrap-around (shoulder angle came
  out as −176° instead of +184° for tips below and behind the shoulder) that the old limits
  never reached. Host tests: 8900/8900 poses round-trip.
  Direction check with `JOINT 0 30 0` / `JOINT 0 30 40`: J1 and J2 right, the elbow servo
  turned the other way, so J3 is mirrored: straight up = servo 180°, servo = 180 − J3.
- **HMI.** The window needs ~1380 px of height but the laptop screen is 1080 px, so Qt squeezed
  the manual-control widgets on top of each other. The right column now scrolls instead, the
  manual controls are at its top, jog has step sizes (10 / 1 / 0.5 mm per click) and a large
  live tip read-out for putting the tip on a calibration dot.
- **Cylindrical jog.** The arm is a turntable with a 2-link arm on it, so jogging in x/y moved
  two joints at once and was hard to aim. Jog is now R (reach out/in), θ (turn the base) and
  H (up/down), turned into x/y/z JOG packets in the HMI (`kinematics.cylindrical_delta`), so
  the firmware is unchanged. Held θ steers back to the starting radius (the arm follows
  straight chords, which crept outwards 0.6 mm per 30° before, 0.1 mm after).
- **Joint jog.** A MOVE switch picks TIP (R θ H) or JOINTS (J1 J2 J3). Joint steps send an
  absolute `JOINT` target (current angle ± step, clamped to the limits); hold sends the
  joint's limit as target and STOP on release, so it runs at the firmware's joint speed.
- **Gripper burned a servo.** CLOSE was 30°, past the point where the jaws touch, so the servo
  stalled at full current and burned out (hobby servos have no current limit; a stalled one
  overheats in seconds to minutes). Now `GRIP_MIN` = 60° (provisional) is a hard floor in
  the firmware and the HMI slider, CLOSE = 60°, and a `static_assert` keeps
  MIN ≤ CLOSED < OPEN ≤ MAX. To measure: MIN = jaws just touching when empty, CLOSED = a few
  degrees past touching a 20 mm block.
- **Calibration attempt 2.** Camera now overhead, tip on the block tops (z 20.2 mm), but all 5
  points at r 72–89 mm (only spread sideways): homography leave-one-out 84 mm, as its two
  perspective terms were free to explain the noise. Added an affine model (no perspective,
  right for a straight-down camera) and pick the model by leave-one-out: 22 mm on the same
  points. Still ~10 mm per point, so the pairs themselves disagree (clicks, or the arm not
  being where it reports).
- New: `rrr_vision/table_map.py` (fit, errors, save/load, rescaling for other frame sizes),
  `calibrate_node` (live window, R/click pairs, overlay of errors, reach and base axes, test
  move), `test/test_table_map.py` (4 tests).

## 2026-12-16: camera connected to ROS and the HMI

**Camera:** generic USB "1080P Web Camera" (`2bdf:0280`, UVC). Works in MJPG at 1280x720
(~25 fps) and 1920x1080 (~16 fps). No focus or exposure control through OpenCV.

**Problem: the camera hangs.** It stopped answering on USB three times (kernel:
`Failed to set UVC probe control : -110`, then device resets; only unplugging helps).
Triggers seen: switching modes while streaming; asking for 640x480 or YUYV; opening and
closing it about six times within a minute, even in the safe mode. The first port also gave a
warning when plugged in. Rule: open once in MJPG 1280x720, set the mode before the first
frame, keep it running. If it keeps hanging: powered USB hub, or another camera.

**`src/rrr_vision`** (new ROS 2 package):
- `camera_node`: finds the camera by name in `/sys/class/video4linux`, captures 1280x720
  MJPG, publishes `/camera/image_raw` (bgr8, sensor-data QoS). Reopens after 3 failed reads.
- `launch/camera.launch.py`: camera + HMI with its camera panel on that topic
  (`sim:=true` adds the simulated arm, `hmi:=false` camera only).
- Build it in `~/ros2_ws` (the workspace the shell sources), not inside the repo.

**Frame-rate finding:** the node captured 23 fps but a subscriber received only 3.5 fps at
1280x720 (2.7 MB per frame) and 5 fps at 640x360 (0.69 MB); at 480x270 (0.39 MB) all 25 fps
arrived. Fast DDS passes local messages through shared memory only up to about 0.5 MB; larger
ones go over UDP and are dropped (best-effort). So the node publishes 480 wide by default
(`publish_width`, 0 = full) while still capturing at full size. For label detection the vision
node should work on the full-size frame in the same process and publish only the smaller
annotated image (or Fast DDS's shared-memory segment can be enlarged with an XML profile).

**Fixed:** Ctrl+C made the capture thread publish after ROS had shut down (error at exit).

**Root cause of the hangs: USB power saving.** Linux suspended the idle camera after 2 s
(`power/control = auto`) and it did not wake up properly. Fix, a udev rule that keeps this
camera model awake on any port:
`/etc/udev/rules.d/50-webcam-no-autosuspend.rules`:
`ACTION=="add", SUBSYSTEM=="usb", ATTR{idVendor}=="2bdf", ATTR{idProduct}=="0280", ATTR{power/control}="on"`
(then `sudo udevadm control --reload-rules` and replug). Since then it streams steadily:
25 fps received on `/camera/image_raw`, shown in the HMI's camera panel. Also checked: the
same node with the laptop's built-in camera (15 fps), and a clean Ctrl+C exit.
The camera asks for 500 mA (the USB 2 maximum): if it becomes unstable again, use a powered hub.

**Next:** mount the camera above the table, calibration, label detection, real photos for
CNN v2.

---

## 2026-12-15 (evening): stress test, rotation, live recognition on the tablet

**Stress test.** `training/stress.txt` lists tablet drawings that are not plain capitals:
20 lowercase (`a`, `b`), 30 decorated (calligraphic, star-shaped, looped, odd forms), all from
`HumongousDih`, plus 2 junk drawings from other writers. Lowercase and decorated never go into
training and are tested separately as the stress test; junk is not used at all. The held-out
test is now the writer's 52 plain drawings (5 of them are A's turned sideways or upside down).
Decided: decorated forms are only a stress test, not a goal.

**Rotation.** An overhead camera sees blocks at any angle. Two approaches compared, test
images turned to random angles:

| Model | Held-out plain, any angle | MNIST/EMNIST, any angle | MNIST/EMNIST upright |
|---|---|---|---|
| v1 (trained ±25°) | 42 % | 53 % | **99.3 %** |
| v1 + best of the 4 quarter turns | 94 % | 92 % | 96 % |
| **v1-rot** (trained at any angle, `--max-angle 180`) | **94 %** | **95 %** | 96 % |

Retrained results (best epoch; tablet test sets are small, ±4 % from one or two drawings):

| Run | MNIST/EMNIST val | Tablet val (53) | Held-out plain (52) | Stress (50) |
|---|---|---|---|---|
| v1 | 99.6 % | 96 % | 90 % (the 4 misses: turned A's → 4) | 68 % (C → B ×10) |
| v1-rot | 96.8 % | 89 % | 92 % | 22 % |

Choice: **v1-rot is the default**. It reads any angle without turning the label upright
first, which keeps the camera pipeline simple. The cost is 3 points on upright labels and
more mix-ups of shapes that look alike when turned (`1`/`4`, `A`/`2`/`4`, `C`/`3`; a plain
computer-drawn `C` came out 53 % C / 45 % 3). v1 stays available for setups where labels are
always upright. If the camera can tell the label's orientation (e.g. a line under the
character), v1 + best of 4 turns, or a v1 trained ±45°, would avoid most of these mix-ups.

**Live recognition.** `training/recognizer.py` runs the ONNX model with OpenCV only (no
PyTorch); the vision node can reuse it. The tablet server loads
`training/runs/v1-rot/model.onnx` by default (`--model` to change, `--model ''` to switch off).
After Send/Save the tablet shows the CNN's answer and confidence; the PC page also shows the
next two classes and says when the answer differs from the chosen label.

**Diagram for the report:** `docs/cnn_diagram.png` / `.pdf` (`training/cnn_diagram.py`): a
real tablet `B` through v1-rot, with its actual feature maps, one learned 3×3 filter, the
layer sizes and parameter counts, and the output probabilities (B 99.9 %).

**Next:** draw on the tablet to see how v1-rot behaves on new handwriting, especially
`1`/`4`, `A`/`4` and `C`/`3`; then camera and bin layout.

---

## 2026-12-15 (afternoon): CNN v1 trained

**Done**
- `training/`: `model.py` (CNN v1), `data.py` (dataset), `augment.py`, `train.py`,
  `figures.py`. Run: `source ~/venvs/cv/bin/activate && python training/train.py`.
  Output in `training/runs/v1/` (weights, ONNX, metrics, figures).
- Downloaded MNIST and EMNIST to `~/datasets` (2.3 GB unpacked).
- Added `onnx` 1.17 to the environment. Newer `onnx` pulls in numpy 2, which breaks the system
  OpenCV (built for numpy 1); keep numpy < 2 in `~/venvs/cv`.

**Data used**
- Public: 3,000 training + 500 validation images per class (21,000 + 3,500). Validation comes
  from the official MNIST/EMNIST test splits. EMNIST orientation checked visually.
- Tablet: 374 drawings. 12 were deleted from `raw/` but still in `mnist/`; training now
  skips drawings without a `raw/` copy (raw/ is what people review).
- Held out: writer `HumongousDih`, 102 drawings (95 letters, 7 digits, so it tests letters far
  better than digits). The other writers: 218 training, 54 validation (80/20 per class).
- Tablet training images are repeated 10× per epoch (≈ 9 % of each epoch).

**Results** (best epoch 15 of 20, 6.4 min on the CPU, 19 s per epoch)

| Data | Images | Accuracy |
|---|---|---|
| MNIST/EMNIST validation | 3,500 | 99.7 % |
| Tablet validation (writers seen in training) | 54 | 100 % |
| **Held-out writer** (never seen) | 102 | **78.4 %** |

ONNX export loads in OpenCV 4.6 and matches PyTorch to 8·10⁻⁶. BatchNorm is folded into the
convolutions in the exported file.

**Findings**
1. **Validation is too easy.** It reached 98.8 % after one epoch. Writers seen in training,
   and public data from the same distribution as training, say little about new writers.
   The held-out writer is the honest number.
2. **Most held-out errors are unusual letter forms, not tilt or blur** (`mistakes.png`):
   lowercase `a` for A (→ 2), calligraphic `𝒜` (→ 4), A turned 90° or upside down (→ 4, B),
   and a looped, decorated `C` (→ B, 100 % confident, 10 of 37 C's). Training has nothing like
   them, and EMNIST is mostly plain capitals.
3. **Confidence does not catch them.** The wrong answers come with 95–100 % confidence.
   On the held-out writer, threshold 0.99 rejects 22 % and still accepts 11 wrong;
   0.999 rejects 34 % and accepts 7 wrong. A threshold chosen on the easy validation data
   comes out at 0.3 (no rejections), so the automatic choice in `train.py` is not usable yet.
   Choose it on realistic data (camera photos), and add a "not a label" class in v2.
4. **Rotation matters for the real system.** An overhead camera sees a block at any angle,
   but v1 only learned ±25°. Options: (a) turn the label upright before the CNN (from the
   label's rectangle; leaves 0/90/180/270° open → try all four, keep the most confident),
   (b) train with any rotation (harder: a turned `4` and `A` get close). Prefer (a).
5. Train accuracy (98 %) is below validation (99.7 %) because training images are distorted
   and dropout is on; validation images are clean and dropout is off. Normal.
6. The feature maps (`feature_maps.png`) match the layer roles: layer 1 edges, layer 2 stroke
   pieces, layers 3–4 bigger parts.

**Data to review** (`training/runs/v1/suspects.png` / `suspects.csv`): drawings the model
finds least like their label, e.g. `1/20261215_093049_940337_anon.png` (looks like a `4`)
and `C/20261215_094219_138203_bruh.png` (a small `l`). Most of the list is the held-out
writer's decorated letters, see finding 2.

**Open decision:** what counts as valid handwriting on a label? Plain capitals, tilted and
blurry (the brief), or also decorated and lowercase forms? If plain only, remove the
decorated drawings or keep them as a separate stress test. If all, collect many more of them
from several writers.

**Next:** decide the question above; camera and bin layout; v2 data from real photos.

---

## 2026-12-15: capture tool improvements, PyTorch, CNN v1 design

**Done**
- Handwriting capture (`tools/handwriting`):
  - **Space** on the PC page saves the last drawing.
  - The PC page chooses the label folder (to correct a wrong label) and the dataset folder.
  - **Save** button on the tablet: send and save in one step. **Send** = check on the PC first.
  - **Pen** slider on the tablet (2–15 % of the canvas side); the saved image uses the same width.
  - Tablet layout fills the screen; in landscape the drawing area uses the full height.
    **Full screen** button where the browser allows it.
- Dataset in `~/handwriting_data`: 386 drawings (1: 59, 2: 52, 3: 51, 4: 65, A: 50, B: 52,
  C: 57) from 3 writers (`bruh`, `HumongousDih`, and `anon` = no name given). Some examples
  were deleted by hand after review.
- PyTorch 2.15 (CPU) and torchvision 0.29 installed in a virtual environment `~/venvs/cv`
  (Ubuntu 24.04 blocks `pip install` into the system Python). The environment also sees the
  system packages, so rclpy, OpenCV and numpy work in it.

**Decisions**
- **CPU instead of GPU PyTorch.** The laptop has an RTX 3050 (4 GB), but the CUDA build is a
  3–4 GB download (about 40 min on the current connection). A 28x28 CNN trains in minutes on
  the CPU. The GPU becomes worth it only if we switch to YOLO.
- **Plan: one week** (decided 2026-12-15), day by day:
  1. CNN v1; in parallel mount the camera and fix the bin positions (checked in the simulator).
  2. Camera calibration (pixel → mm on the label plane), label detection, real photos.
  3. CNN v2 (fine-tune on photos) and the vision ROS node.
  4. Pick and place on the real arm, reject bin, tuning.
  5. Full runs, fixes (buffer day).
  6. Measurements and demo video.
  7. Report.

  Cut order if late: tilt/blur measurements → ROS integration (plain script) → CNN v2.

**CNN v1 plan (not trained yet)**

Data
- Tablet drawings + MNIST (digits 1–4) + EMNIST *ByClass* (uppercase A, B, C; the other EMNIST
  splits merge upper and lower case). About 3,000 images per class, balanced.
- EMNIST images are stored transposed: fix the orientation first.
- All sources go through the same `to_mnist()` as the tablet drawings (crop → fit in 20x20 →
  centre of mass in 28x28), because EMNIST is framed differently from MNIST.
- Split: 80 % train / 20 % validation. One writer (e.g. `HumongousDih`) is held out
  completely as a test of unseen handwriting.
- Augmentation, new random values every epoch: rotation ±25°, small shift and scale, blur,
  thicker/thinner strokes, noise.

Model: 4 convolution + 2 fully connected layers (VGG pattern)

| # | Layer | Output | Parameters |
|---|---|---|---|
| | input | 28×28×1 | |
| 1 | conv 3×3, 32 → BN → ReLU | 28×28×32 | 288 + 64 BN |
| 2 | conv 3×3, 32 → BN → ReLU → maxpool 2×2 | 14×14×32 | 9,216 + 64 BN |
| 3 | conv 3×3, 64 → BN → ReLU | 14×14×64 | 18,432 + 128 BN |
| 4 | conv 3×3, 64 → BN → ReLU → maxpool 2×2 | 7×7×64 | 36,864 + 128 BN |
| | flatten | 3,136 | |
| 5 | fully connected → ReLU → dropout 0.5 | 128 | 401,536 |
| 6 | fully connected → softmax | 7 | 903 |
| | **total** | | **≈ 467,600** |

Convolutions have no bias, because the BatchNorm after them makes it useless (saves 192).
86 % of the parameters are in layer 5. Planned experiment: global average pooling instead of
flatten (≈ 70 k parameters).

Training: Adam, learning rate 0.001 (PyTorch default, β₁ = 0.9, β₂ = 0.999), cosine decay,
cross-entropy loss, batch 128, about 20 epochs, keep the epoch with the best validation
accuracy.

Evaluation: accuracy, confusion matrix, accuracy on the held-out writer, choice of the
confidence threshold for the reject bin.

Export: PyTorch weights + ONNX (OpenCV's `cv2.dnn` can run ONNX, so the ROS node might not need
PyTorch).

Known limitation: softmax always picks one of the 7 classes and can be confident on a scratch
or an empty block. CNN v2 should get an 8th class "not a label", trained on camera images.

**Next:** download MNIST + EMNIST, write `training/`, train CNN v1.

**Open:** camera model, block size, the 8 bin positions.

---

## 2026-12-14: project goal, capture tool, ROS docs

**Done**
- Read the repo: ESP32 micro-ROS arm controller (IK, servos), PyQt5 HMI, simulator.
- Tablet → PC handwriting capture: the tablet draws in its browser, the PC renders the strokes
  to a 280x280 image and a 28x28 MNIST-style copy, and saves them by label.
- First version was a ROS node; moved to `tools/handwriting` as plain Python, because it only
  collects training data and does not belong in the ROS graph.
- `docs/ros_topics.pdf`: topic tree and node graph, checked against the running simulator.
- README rewritten around the real goal. Committed and pushed to branch
  `handwritten-label-sorting` (`5ee7d42`).

**Project goal** (course brief, topic 5): blocks carry handwritten digits (1–4) or letters
(A–C), possibly tilted or blurry. A light CNN (or YOLO) reads the label, and the arm sorts the
block into the right bin. Selling point: own CNN design, or fine-tuning from MNIST/EMNIST with
real photos, explained in depth in the report.

**Decisions**
- All 7 classes: `1 2 3 4 A B C`. Seven bins + one reject bin.
- Camera fixed above the table: calibrate once to the arm's `base_link`.
- Low confidence: read again from a new image once; still low → reject bin.
- Data files stay outside git (`~/handwriting_data`). File name = `<time>_<writer>.png`, so a
  writer can be held out for testing.

---

# Code map: `training/` (for the report)

How the pieces connect: `train.py` uses `data.py` and `augment.py` to train the network in
`model.py`, writes the results to `runs/<name>/`, and `recognizer.py` loads the exported
`model.onnx` from there (tablet server now, vision node later).

| File | Role |
|---|---|
| `model.py` | The network (CNN v1): 4 convolution + 2 fully connected layers, 467,623 parameters; class list `1 2 3 4 A B C`; input normalisation is inside the model. |
| `data.py` | Builds the dataset: MNIST (digits), EMNIST ByClass (letters) and the tablet drawings, all prepared with `to_mnist()`. Splits into training, validation, held-out writer and stress test; skips drawings deleted from `raw/` and those in `stress.txt`. |
| `augment.py` | Random distortions of every training batch: rotation, shear, shift, scale, thicker/thinner strokes, blur, faded ink, noise. |
| `train.py` | Training (Adam, lr 0.001, cosine decay, 20 epochs, batch 128), keeps the best epoch, evaluates every split, exports ONNX (checked in OpenCV), writes metrics and figures. `--help` lists the options. |
| `figures.py` | The report figures of a run. |
| `recognizer.py` | Runs a trained model with OpenCV only (no PyTorch): 28×28 image in, class + confidence + next two guesses out. |
| `cnn_diagram.py` | Draws `docs/cnn_diagram.png/.pdf`. |
| `stress.txt` | Drawings kept out of training: `lowercase` and `decorated` = stress test, `junk` = unused. Editable. |

Each run folder (`runs/v1` = trained ±25°, `runs/v1-rot` = any angle, the default):

| File | Contents |
|---|---|
| `best.pt` | Trained weights (PyTorch). |
| `model.onnx` | The same model, portable; used by the server and the vision node. |
| `metrics.json` | All numbers: accuracy per split, confusion matrices, threshold curve, settings, suspects. |
| `history.csv` | Loss and accuracy per epoch. |
| `curves.png` | Loss and accuracy over the epochs. |
| `confusion.png` | Confusion matrix per test set. |
| `threshold.png` | Reject threshold: accuracy of accepted labels vs share rejected. |
| `filters_layer1.png` | The 32 learned 3×3 filters of layer 1. |
| `feature_maps.png` | One drawing through the four convolution layers. |
| `mistakes.png` | Tablet drawings the model got wrong. |
| `suspects.png` / `.csv` | Tablet drawings least like their label (possible wrong labels). |

Figures for the report: `curves.png`, `confusion.png`, `filters_layer1.png`,
`feature_maps.png` and `docs/cnn_diagram.pdf`.

---

# Background notes (for the report)

## Convolution
A filter is a small grid of learned weights, here 3×3 per input channel plus a bias. It slides
over the image; at each position the pixels under it are multiplied by the weights and summed,
giving one value of the output *feature map*. The same weights are used at every position
(weight sharing), so a pattern is detected anywhere in the image with very few parameters.
Filters start random and are learned: early layers find edges and stroke directions, later
layers combine them into curves, corners and loops.

Parameters of a conv layer = filters × (k × k × input channels) (+ 1 bias each).
Example: layer 2 = 32 × (3 × 3 × 32) = 9,216.

Two stacked 3×3 convolutions see a 5×5 area with fewer parameters than one 5×5 convolution,
plus an extra ReLU (the VGG idea).

## What each layer of CNN v1 does
Layers 1–4 extract features; layers 5–6 classify. The receptive field (the input area one
output value depends on) grows with depth; the characters fill about 20×20 of the 28×28 image.

| Layer | Receptive field | Output | Typically learns |
|---|---|---|---|
| 1 conv | 3×3 | 28×28×32 | edges at different angles |
| 2 conv + pool | 5×5 → 6×6 | 14×14×32 | short strokes, corners, line ends, small curves |
| 3 conv | 10×10 | 14×14×64 | arcs, crossings, junctions, the apex of `A` |
| 4 conv + pool | 14×14 → 16×16 | 7×7×64 | character parts: loops, bars, open curves, long lines |
| 5 FC | whole image | 128 | combinations of parts that indicate a class |
| 6 FC + softmax | whole image | 7 | class probabilities; the top one is the confidence |

Corners need two edges combined, so they appear in layer 2, not layer 1. The roles are not
programmed: filters start random and these are what CNNs typically learn. Check after training
by plotting the layer-1 filters and the feature maps of one sample per layer.

Pairs likely to be confused: `4` vs `A` (pointed shape with a crossbar) and `3` vs `B`
(`B` ≈ `3` + vertical line).

## Reading the layer-1 filter figure (`runs/<run>/filters_layer1.png`)
Each square is one of the 32 learned filters of layer 1; each coloured cell is **one weight**
(9 per filter). Red = positive, blue = negative, pale ≈ 0. Every filter is shaded on its own
scale, so compare cells within a square, not between squares.

How a filter is applied: it is placed on a 3×3 patch of the image, each of the 9 pixels is
multiplied by the weight on top of it, the products are summed (then BatchNorm and ReLU), and
the result is one pixel of the output feature map. The filter then moves one pixel and
repeats over every position. With a 1-pixel zero border (padding) it fits 28×28 positions, so
each filter gives a 28×28 map; 32 filters give the 28×28×32 output. The same 9 weights are
used everywhere (weight sharing), so a pattern is found anywhere in the image, and layer 1
has only 32 × 9 = 288 weights.

With white ink (1) on black (0), a filter responds most where ink lies under its red cells and
background under its blue cells; its red/blue layout is the pattern it looks for. In v1-rot:
- **Oriented edges** (most filters): red on one side, blue on the other. E.g. red top row over
  blue = the lower edge of a horizontal stroke (bars of A, B, 4); red top-left vs blue right
  = a diagonal edge (sides of A); red left column = a vertical edge (stem of 1, B).
- **Spot / thin-line detectors**: dark red centre, blue around = a thin stroke or stroke end,
  which suits strokes only 2–3 px wide at 28×28.
- **Many orientations**: v1-rot is trained on labels at any angle, so its edge filters point in
  many directions.

They look less tidy than the stripe-like filters of large photo networks: 3×3 is only 9
numbers, and filters work as a team (BatchNorm can flip and rescale each output, layer 2
combines all 32 maps).

Only layer 1 can be drawn as flat 3×3 squares, because its input has one channel. A layer-2
filter is 3×3×32 = 288 weights: one 3×3 slice per layer-1 map, all summed into one output
value. That is how layer 2 combines edges into strokes and corners.

Report sentence: *Layer 1 learned mostly oriented edge detectors and a few centre-surround
spot detectors, as expected for the first layer of a CNN; because the model was trained on
rotated labels, the edges cover many orientations.* Pair the figure with `feature_maps.png`,
which shows what the filters find in a real drawing.

## Reading the training curves (`runs/<run>/curves.png`, numbers in `history.csv`)
One epoch = every training image seen once (23,170 images). Left: loss; right: accuracy;
blue = training, orange = validation. Numbers below are from v1-rot.

**Loss** is the cross-entropy, `−log(probability given to the correct class)`, averaged over
the images: 0 = 100 % sure of every right answer. v1-rot starts at 1.28 (≈ 28 % on the right
class) and validation ends at 0.13 (≈ 88 %, since e^−0.13 ≈ 0.88). Training lowers it.
**Accuracy** is the share of images whose top guess is right: validation ends at 96 %,
training at 83 %.

What the v1-rot curves show:
1. **Epochs 1–4: fast learning.** Training loss 1.28 → 0.65; the basic shapes come first.
2. **Epoch 2: one bad validation epoch** (loss 1.85, accuracy 62 %). Early on the learning
   rate is at its highest (0.001) and BatchNorm's running averages are still settling; it
   recovers by epoch 4 without lasting effect.
3. **Epochs 8–10: a wobble** (training loss 0.49 → 0.65, validation down to 91 %). The
   learning rate is still fairly high, so steps sometimes overshoot. From about epoch 13 the
   cosine schedule has made the learning rate small and both curves settle.
4. **Training below validation**, which is expected: training images are randomly distorted
   (any angle, blur, noise, thick/thin strokes) and dropout is on; validation images are clean
   and dropout is off.
5. **No overfitting.** Overfitting = training loss still falling while validation loss rises
   (memorising). Here both flatten together.
6. **Slight underfitting.** Training loss is still creeping down at epoch 20 (0.457 → 0.445):
   the any-angle task is hard for this network size, so a few more epochs could add a little.
   The upright-only v1 reached 98 % training accuracy (easier task).

The saved model is the epoch with the best validation accuracy: epoch 19 (96.7 %).

Report sentence: *Validation accuracy stays above training accuracy because of augmentation
and dropout; both losses flatten together without diverging, so the model does not overfit.*

## Max pooling
Keeps the largest value in each 2×2 block: halves width and height, keeps the strongest
response, and makes the network tolerant to small shifts.

## Batch normalisation
For each channel, over the current batch: `y = γ · (x − mean) / sqrt(variance + ε) + β`.
γ and β are learned (2 per channel). Every layer then receives inputs in a stable range, which
makes training faster and more stable, allows a higher learning rate, makes the initial
weights matter less and adds a little regularisation (batch statistics are noisy).
At inference it uses running averages saved during training, not the batch: in PyTorch call
`model.eval()` before predicting, or single images give wrong results.

## Dropout
During training, each neuron's output is set to 0 with probability p (0.5 here), so the
network cannot rely on single neurons; this reduces overfitting. Off at inference.

## ReLU, softmax, cross-entropy
ReLU: `max(0, x)`. Softmax turns the 7 output scores into probabilities that sum to 1.
Cross-entropy loss is `−log(probability of the correct class)`.

## Adam
Gradient descent with a per-parameter step size: it keeps a running mean of the gradients
(momentum, β₁) and of their squares (β₂) and divides one by the square root of the other.
Default learning rate 0.001 works for most problems without tuning.
