"""Run the trained CNN (ONNX) with OpenCV only. Same as training/recognizer.py, packaged so
the ROS nodes do not depend on the repo layout."""
from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np

CLASSES = ["1", "2", "3", "4", "A", "B", "C"]
DEFAULT_MODEL = Path.home() / "ros2_ws/src/CompVisionFinal/training/runs/v4/model.onnx"   # see README "Runs so far"


def rotations(img28: np.ndarray, n: int) -> np.ndarray:
    """n copies of a 28x28 image turned by 360/n degrees each (about the centre, bilinear)."""
    c = ((img28.shape[1] - 1) / 2.0, (img28.shape[0] - 1) / 2.0)
    return np.stack([cv2.warpAffine(img28, cv2.getRotationMatrix2D(c, 360.0 * k / n, 1.0),
                                    img28.shape[::-1], flags=cv2.INTER_LINEAR)
                     for k in range(n)])


class Cnn:
    """rotations: average the probabilities over this many turned copies of each label
    (test-time augmentation). Labels lie at any angle. Measured with v2 and this code:
    held-back camera photos 76.7 % either way, but readings above 0.9 confidence 85 -> 89 %
    correct; tablet validation 91.5 -> 94.7 %; held-out writer 94.2 -> 96.2 %."""

    def __init__(self, onnx_path=DEFAULT_MODEL, rotations: int = 16):
        self.n_rot = max(1, int(rotations))
        path = Path(onnx_path).expanduser()
        self.net = cv2.dnn.readNetFromONNX(str(path))
        meta = path.with_name("metrics.json")
        self.classes = json.loads(meta.read_text())["classes"] if meta.exists() else CLASSES
        self.path = path

    def probabilities(self, images) -> np.ndarray:
        """(N, 28, 28) uint8 -> (N, classes), averaged over the rotations."""
        images = np.asarray(images)
        if self.n_rot > 1:
            stack = np.concatenate([rotations(im, self.n_rot) for im in images])
            return self._raw(stack).reshape(len(images), self.n_rot, -1).mean(1)
        return self._raw(images)

    def _raw(self, images) -> np.ndarray:
        x = np.asarray(images, np.float32)[:, None] / 255.0
        self.net.setInput(x)
        logits = self.net.forward()
        e = np.exp(logits - logits.max(1, keepdims=True))
        return e / e.sum(1, keepdims=True)

    def read(self, img28) -> dict:
        p = self.probabilities([img28])[0]
        order = np.argsort(-p)
        return {"label": self.classes[order[0]], "confidence": float(p[order[0]]),
                "top": [[self.classes[i], round(float(p[i]), 4)] for i in order[:3]]}
