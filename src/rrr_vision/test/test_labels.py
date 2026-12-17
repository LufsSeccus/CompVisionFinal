import sys
from pathlib import Path

import cv2
import numpy as np

from rrr_vision.labels import find_labels, to_mnist

REPO = Path(__file__).resolve().parents[3]


def test_to_mnist_matches_training():
    sys.path.insert(0, str(REPO / "tools" / "handwriting"))
    import imaging
    rng = np.random.default_rng(0)
    for _ in range(5):
        img = np.zeros((200, 200), np.uint8)
        pts = rng.integers(20, 180, (6, 2)).astype(np.int32)
        cv2.polylines(img, [pts], False, 255, int(rng.integers(2, 12)))
        assert np.array_equal(to_mnist(img), imaging.to_mnist(img))


def _scene(angle=25.0, side=90):
    """Brown table, one ruled white label with a dark '7'-ish stroke, rotated."""
    img = np.full((400, 600, 3), (30, 60, 110), np.uint8)               # wood, BGR
    lab = np.full((side, side, 3), (150, 150, 150), np.uint8)           # grey-white paper
    for y in range(12, side, 18):
        cv2.line(lab, (0, y), (side, y), (160, 140, 130), 1)            # pale blue ruling
    cv2.polylines(lab, [np.int32([[25, 25], [65, 25], [40, 70]])], False, (60, 60, 60), 3)
    M = cv2.getRotationMatrix2D((side / 2, side / 2), angle, 1.0)
    M[:, 2] += (300 - side / 2, 200 - side / 2)
    mask = cv2.warpAffine(np.full((side, side), 255, np.uint8), M, (600, 400))
    warped = cv2.warpAffine(lab, M, (600, 400))
    img[mask > 0] = warped[mask > 0]
    return img


def test_finds_rotated_label_and_ignores_ruling():
    labels = find_labels(_scene(), side_px=90)
    assert len(labels) == 1
    l = labels[0]
    assert abs(l.center[0] - 300) < 4 and abs(l.center[1] - 200) < 4
    g = l.glyph28
    assert g is not None and (g > 127).sum() > 30
    ys, xs = np.nonzero(g > 127)                   # the stroke, fitted into ~20 px
    assert np.ptp(xs) <= 21 and np.ptp(ys) <= 21


def test_empty_label_and_wrong_sizes():
    img = _scene()
    img[150:250, 250:350] = (150, 150, 150)        # blank paper over it
    labels = find_labels(img, side_px=90)
    assert len(labels) == 1 and labels[0].glyph28 is None
    assert find_labels(img, side_px=200) == []     # far too small for a 200 px label
