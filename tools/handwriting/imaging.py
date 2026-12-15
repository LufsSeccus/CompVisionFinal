"""Strokes -> images. White ink on black, like MNIST."""
from __future__ import annotations

import cv2
import numpy as np

RAW_SIZE = 280          # px, full drawing
PEN_WIDTH = 0.07        # default pen width, fraction of the canvas side
PEN_RANGE = (0.02, 0.15)   # the tablet slider's range
MNIST_SIZE = 28
MNIST_BOX = 20          # the glyph is scaled to fit this box, as in MNIST
MAX_POINTS = 20000


def check_strokes(strokes) -> list:
    """Validate untrusted input: [[[x, y], ...], ...] with 0 <= x, y <= 1."""
    if not isinstance(strokes, list) or not strokes:
        raise ValueError("empty drawing")
    total = 0
    for stroke in strokes:
        if not isinstance(stroke, list) or not stroke:
            raise ValueError("bad stroke")
        total += len(stroke)
        if total > MAX_POINTS:
            raise ValueError("drawing has too many points")
        for p in stroke:
            if not (isinstance(p, list) and len(p) == 2
                    and all(type(v) in (int, float) and 0 <= v <= 1 for v in p)):
                raise ValueError("bad point")
    return strokes


def check_pen(pen) -> float:
    """Validate an untrusted pen width; None means the default."""
    if pen is None:
        return PEN_WIDTH
    if type(pen) not in (int, float) or not PEN_RANGE[0] <= pen <= PEN_RANGE[1]:
        raise ValueError(f"pen width must be between {PEN_RANGE[0]} and {PEN_RANGE[1]}")
    return float(pen)


def render(strokes, size: int = RAW_SIZE, pen: float = PEN_WIDTH) -> np.ndarray:
    """Draw the strokes as they looked on the tablet (size x size, uint8).

    pen: line width as a fraction of the canvas side, as on the tablet.
    """
    img = np.zeros((size, size), np.uint8)
    width = max(1, round(pen * size))
    shift = 4           # sub-pixel bits
    for stroke in strokes:
        pts = np.round(np.array(stroke, float) * size * (1 << shift)).astype(np.int32)
        if len(pts) == 1:   # a tap: polylines would draw nothing
            pts = np.repeat(pts, 2, axis=0)
        cv2.polylines(img, [pts.reshape(-1, 1, 2)], False, 255, width, cv2.LINE_AA, shift)
    return img


def to_mnist(img: np.ndarray) -> np.ndarray:
    """Crop the ink, fit it in 20x20 and centre its mass in 28x28 (MNIST preprocessing).

    Use the same function at inference time so it matches the training data.
    """
    out = np.zeros((MNIST_SIZE, MNIST_SIZE), np.uint8)
    ys, xs = np.nonzero(img)
    if len(xs) == 0:
        return out
    crop = img[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
    h, w = crop.shape
    k = MNIST_BOX / max(h, w)
    w, h = max(1, round(w * k)), max(1, round(h * k))
    glyph = cv2.resize(crop, (w, h), interpolation=cv2.INTER_AREA)

    mass = glyph.astype(float)
    total = mass.sum() or 1.0
    cx = (mass.sum(axis=0) * (np.arange(w) + 0.5)).sum() / total
    cy = (mass.sum(axis=1) * (np.arange(h) + 0.5)).sum() / total
    x = int(np.clip(round(MNIST_SIZE / 2 - cx), 0, MNIST_SIZE - w))
    y = int(np.clip(round(MNIST_SIZE / 2 - cy), 0, MNIST_SIZE - h))
    out[y:y + h, x:x + w] = glyph
    return out


def png(img: np.ndarray) -> bytes:
    ok, buf = cv2.imencode(".png", img)
    if not ok:
        raise RuntimeError("PNG encoding failed")
    return buf.tobytes()
