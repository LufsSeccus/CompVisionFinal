# Dev log

Newest entry first. Each entry: what was done, decisions and why, and what is next.
Background notes for the report are at the end.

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
