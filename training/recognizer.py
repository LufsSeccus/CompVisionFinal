"""Run the trained CNN with OpenCV only (no PyTorch): used by the tablet server and,
later, by the vision node.

    from recognizer import Recognizer
    r = Recognizer("training/runs/v1-rot/model.onnx")
    r.read(img28)   # -> {"label": "B", "confidence": 0.97, "turn": 0, "top": [["B", 0.97], ...]}

img28 is a 28x28 uint8 image, white ink on black, prepared with
tools/handwriting/imaging.to_mnist().
"""
import json
from pathlib import Path

import cv2
import numpy as np

CLASSES = ["1", "2", "3", "4", "A", "B", "C"]      # same order as model.py


class Recognizer:
    def __init__(self, onnx_path, turns=False):
        """turns: also try the image turned 90/180/270 degrees and keep the most confident.
        Use it with a model trained only for small tilts (v1); a model trained for any
        angle (v1-rot) does not need it."""
        path = Path(onnx_path)
        self.net = cv2.dnn.readNetFromONNX(str(path))
        self.turns = turns
        meta = path.with_name("metrics.json")
        self.classes = json.loads(meta.read_text())["classes"] if meta.exists() else CLASSES

    def probabilities(self, images):
        """(N, 28, 28) uint8 -> (N, classes) probabilities."""
        x = np.asarray(images, np.float32)[:, None] / 255.0
        self.net.setInput(x)
        logits = self.net.forward()
        e = np.exp(logits - logits.max(1, keepdims=True))
        return e / e.sum(1, keepdims=True)

    def read(self, img28):
        candidates = [np.rot90(img28, k) for k in range(4)] if self.turns else [img28]
        p = self.probabilities(candidates)
        k = int(p.max(1).argmax())                  # most confident orientation
        order = np.argsort(p[k])[::-1]
        return {"label": self.classes[order[0]], "confidence": float(p[k, order[0]]),
                "turn": 90 * k, "top": [[self.classes[i], round(float(p[k, i]), 4)] for i in order[:3]]}
