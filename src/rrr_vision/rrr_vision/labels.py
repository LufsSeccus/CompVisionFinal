"""Find the paper labels in a camera frame and turn each into the CNN's 28x28 input.

Labels are small white paper squares (hand-cut, ~20 mm, often from ruled notebook paper) on
top of the blocks, written with a thin pen. The table is brown wood. Steps:

1. Paper mask: much less saturated than the table and brighter than it, with both limits taken
   from the frame's median (the table), so it follows the room light (paper_thresholds).
   Holes (the ink) are filled per outer contour.
2. Split touching labels: distance transform; points deeper than 0.3 x the expected side are
   seeds, one per label; watershed grows them back to the full paper.
3. Keep regions whose minimum-area rectangle has the label's size, is roughly square (hand-cut:
   up to 1.6:1) and is mostly filled (> 75 %).
4. Warp each rectangle to 128 x 128, estimate the paper brightness locally (closing + blur),
   ink = clearly darker than the paper. The ruling is only ~10-15 grey levels darker than the
   paper, the pen ~80, so a threshold of max(25, 40 % of the darkest ink) keeps only the pen.
5. Drop ink blobs touching the border (paper edges, shadows, a corner of the block below) and
   specks smaller than 15 % of the biggest blob.
6. Thicken the strokes so that after to_mnist() they are ~2 px wide like MNIST (2.2) and the
   tablet drawings (2.0); a thin pen would otherwise give 1-px lines the CNN never saw.
7. to_mnist(): the same crop / fit 20x20 / centre-of-mass step as the training data.

Rotation is not undone: the label can lie at any angle and CNN v1-rot was trained for that.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import cv2
import numpy as np

WARP = 128               # side of the straightened label image
MARGIN = 6               # px cut from each side of the warp (paper edge)
MNIST_SIZE, MNIST_BOX = 28, 20
TARGET_WIDTH_28 = 2.1    # stroke width after to_mnist (MNIST 2.24, tablet 1.96)


@dataclass
class Label:
    center: tuple            # (u, v) px in the frame
    size: tuple              # (w, h) px of the rectangle
    angle: float             # deg, of the rectangle (0..90; the writing's angle is unknown)
    corners: np.ndarray      # 4 x 2 px
    warp: np.ndarray         # WARP x WARP BGR, straightened label
    glyph28: np.ndarray | None = None   # CNN input, None if no ink was found
    info: dict = field(default_factory=dict)


def to_mnist(img: np.ndarray) -> np.ndarray:
    """Copy of tools/handwriting/imaging.to_mnist (training preprocessing); a test checks they
    stay identical."""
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


def paper_thresholds(bgr: np.ndarray) -> tuple[float, float]:
    """(sat_max, val_min) for paper, from the table, which fills most of the frame.

    Fixed limits failed when the room got darker: paper went from V 149 / S 9 to V 85 / S 70
    (dim, bluish), below V 90 and above S 60. The wood stays far more saturated (S 190-210)
    whatever the light, so paper = clearly less saturated than the table and brighter than
    it (which leaves out black and grey things like the camera stand)."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    s_med = float(np.median(hsv[..., 1]))
    v_med = float(np.median(hsv[..., 2]))
    return min(100.0, max(40.0, 0.5 * s_med)), max(40.0, 1.15 * v_med)


def paper_mask(bgr: np.ndarray, sat_max: float | None = None,
               val_min: float | None = None) -> np.ndarray:
    """Filled paper regions. Thresholds default to paper_thresholds(bgr)."""
    auto_s, auto_v = paper_thresholds(bgr)
    sat_max = auto_s if sat_max is None else sat_max
    val_min = auto_v if val_min is None else val_min
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = ((hsv[..., 1] < sat_max) & (hsv[..., 2] > val_min)).astype(np.uint8) * 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    filled = np.zeros_like(mask)
    cv2.drawContours(filled, cnts, -1, 255, -1)
    return filled


def find_labels(bgr: np.ndarray, side_px: float, sat_max: float | None = None,
                val_min: float | None = None, with_rejects: bool = False):
    """Labels in a BGR frame. side_px = expected label side in this frame's pixels.
    with_rejects: also return the regions that failed the shape test (for debugging)."""
    filled = paper_mask(bgr, sat_max, val_min)
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    v_table = float(np.median(hsv[..., 2]))
    dt = cv2.distanceTransform(filled, cv2.DIST_L2, 5)
    seeds = (dt > 0.3 * side_px).astype(np.uint8)
    n, lab = cv2.connectedComponents(seeds)
    markers = lab.astype(np.int32)
    markers[filled == 0] = n                       # background is a seed of its own
    markers[(filled > 0) & (seeds == 0)] = 0       # to be decided by the watershed
    ws = cv2.watershed(bgr, markers)

    found, rejects = [], []
    for k in range(1, n):
        reg = (ws == k).astype(np.uint8)
        if reg.sum() < 0.3 * side_px ** 2:
            continue
        cnts, _ = cv2.findContours(reg, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        c = max(cnts, key=cv2.contourArea)
        (cx, cy), (w, h), ang = cv2.minAreaRect(c)
        fill = cv2.contourArea(c) / max(w * h, 1.0)
        short, long_ = min(w, h), max(w, h)
        # whole-region brightness: labels were 2.2-2.6x the table in daylight, 1.5x in dim
        # light; a grey surface that passed the per-pixel test was 1.2x
        bright = float(hsv[..., 2][reg > 0].mean()) / max(v_table, 1.0)
        ok = (0.6 * side_px < short and long_ < 1.5 * side_px
              and long_ / max(short, 1.0) < 1.6 and fill > 0.75 and bright > 1.35)
        box = cv2.boxPoints(((cx, cy), (w, h), ang)).astype(np.float32)
        if not ok:
            rejects.append({"center": (cx, cy), "size": (w, h), "fill": fill,
                            "bright": bright, "corners": box})
            continue
        dst = np.float32([[0, WARP - 1], [0, 0], [WARP - 1, 0], [WARP - 1, WARP - 1]])
        warp = cv2.warpPerspective(bgr, cv2.getPerspectiveTransform(box, dst), (WARP, WARP))
        lbl = Label((cx, cy), (w, h), ang, box, warp,
                    info={"fill": round(fill, 2), "bright": round(bright, 2)})
        lbl.glyph28 = glyph28(warp, lbl.info)
        found.append(lbl)
    return (found, rejects) if with_rejects else found


def ink(warp: np.ndarray) -> np.ndarray:
    """Binary pen ink (uint8 0/255) inside the straightened label, without paper edges and
    ruling."""
    g = cv2.cvtColor(warp, cv2.COLOR_BGR2GRAY).astype(np.float32)
    inner = g[MARGIN:WARP - MARGIN, MARGIN:WARP - MARGIN]
    bg = cv2.morphologyEx(inner, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
    bg = cv2.GaussianBlur(bg, (0, 0), 5)
    dark = np.clip(bg - inner, 0, 255)
    thr = max(25.0, 0.4 * float(np.percentile(dark, 99.5)))
    raw = (dark > thr).astype(np.uint8)

    n, cl, st, _ = cv2.connectedComponentsWithStats(raw)
    H, W = raw.shape
    e = 3

    def at_edge(j):
        x, y, w, h = st[j, :4]
        return x <= e or y <= e or x + w >= W - e or y + h >= H - e

    cand = [j for j in range(1, n) if not at_edge(j)]
    big = max((st[j, cv2.CC_STAT_AREA] for j in cand), default=0)
    out = np.zeros_like(raw)
    for j in cand:
        if st[j, cv2.CC_STAT_AREA] >= max(8, 0.15 * big):
            out[cl == j] = 255
    return out


def glyph28(warp: np.ndarray, info: dict | None = None) -> np.ndarray | None:
    """CNN input for a straightened label, or None when there is no ink."""
    g = ink(warp)
    ys, xs = np.nonzero(g)
    if len(xs) < 15:
        return None
    size = max(np.ptp(xs), np.ptp(ys)) + 1
    width = 2.0 * float(cv2.distanceTransform(g, cv2.DIST_L2, 3)[g > 0].mean())
    target = TARGET_WIDTH_28 * size / MNIST_BOX       # width that becomes ~2.1 px in 28x28
    r = int(round(max(0.0, target - width) / 2))
    if r:
        g = cv2.dilate(g, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1)))
    if info is not None:
        info.update(glyph_px=int(size), stroke_px=round(width, 1), dilate=r)
    return to_mnist(g)
