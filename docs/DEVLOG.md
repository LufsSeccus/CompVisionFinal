# Dev log

Newest entry first. Each entry: what was done, decisions and why, and what is next.
Background notes for the report are at the end.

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
