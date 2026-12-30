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


def _scene(angle=25.0, side=90, stroke=True):
    """Brown table, one ruled white label with a dark '7'-ish stroke (or none), rotated."""
    img = np.full((400, 600, 3), (25, 50, 85), np.uint8)                # wood, BGR (V 85)
    lab = np.full((side, side, 3), (150, 150, 150), np.uint8)           # grey-white paper
    for y in range(12, side, 18):
        cv2.line(lab, (0, y), (side, y), (160, 140, 130), 1)            # pale blue ruling
    if stroke:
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
    img = _scene(stroke=False)                      # a blank label (paper pasted over it would not be square)
    labels = find_labels(img, side_px=90)
    assert len(labels) == 1 and labels[0].glyph28 is None
    assert find_labels(img, side_px=200) == []     # far too small for a 200 px label


def test_dim_light_and_grey_surface():
    # room light halved (paper V ~75): still found; a plain grey patch as bright as dim paper
    # relative to a bright table is not a label
    dim = (_scene().astype(float) * 0.5).astype(np.uint8)
    assert len(find_labels(dim, side_px=90)) == 1
    img = _scene()
    img[60:150, 60:150] = (95, 95, 95)             # grey, unsaturated, only ~1.1x the table
    assert len(find_labels(img, side_px=90)) == 1


def test_rotation_averaging_matches_plain_read_for_one():
    from rrr_vision.cnn import Cnn, rotations
    img = np.zeros((28, 28), np.uint8)
    cv2.line(img, (8, 6), (20, 22), 255, 2)
    r = rotations(img, 4)
    assert r.shape == (4, 28, 28) and np.array_equal(r[0], img)
    import pytest
    model = REPO / "training" / "runs" / "v2" / "model.onnx"
    if not model.exists():
        pytest.skip("no trained model")
    one, many = Cnn(model, 1), Cnn(model, 16)
    assert np.allclose(one.probabilities([img]).sum(), 1, atol=1e-5)
    assert np.allclose(many.probabilities([img, img]).sum(1), 1, atol=1e-5)


def _mat_scene():
    """Dark desk mat with white printed lines running into a bluish, blue-ruled label."""
    img = np.full((400, 600, 3), (55, 45, 25), np.uint8)
    for x in range(40, 600, 60):
        cv2.line(img, (x, 0), (x, 400), (225, 225, 225), 3)
    lab = np.full((100, 100, 3), (215, 180, 170), np.uint8)
    for y in (25, 60, 90):
        cv2.line(lab, (0, y), (100, y), (205, 130, 110), 2)
    cv2.ellipse(lab, (70, 45), (22, 26), 0, 60, 300, (110, 105, 100), 3)      # a C near the edge
    img[150:250, 250:350] = lab
    return img


def test_printed_mat_and_blue_ruling():
    labels = find_labels(_mat_scene(), side_px=100)
    assert len(labels) == 1 and abs(labels[0].center[0] - 300) < 5 and abs(labels[0].center[1] - 200) < 5
    g = labels[0].glyph28 > 127                      # only the C: one piece, taller than wide
    n, _ = cv2.connectedComponents(g.astype(np.uint8))
    assert n == 2 and 18 <= np.ptp(np.nonzero(g)[0]) <= 21
