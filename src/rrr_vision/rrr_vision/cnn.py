"""Run the trained CNN (ONNX) with OpenCV only. Same as training/recognizer.py, packaged so
the ROS nodes do not depend on the repo layout."""
from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np

CLASSES = ["1", "2", "3", "4", "A", "B", "C"]
DEFAULT_MODEL = Path.home() / "ros2_ws/src/CompVisionFinal/training/runs/v1-rot/model.onnx"


class Cnn:
    def __init__(self, onnx_path=DEFAULT_MODEL):
        path = Path(onnx_path).expanduser()
        self.net = cv2.dnn.readNetFromONNX(str(path))
        meta = path.with_name("metrics.json")
        self.classes = json.loads(meta.read_text())["classes"] if meta.exists() else CLASSES
        self.path = path

    def probabilities(self, images) -> np.ndarray:
        """(N, 28, 28) uint8 -> (N, classes)."""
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
