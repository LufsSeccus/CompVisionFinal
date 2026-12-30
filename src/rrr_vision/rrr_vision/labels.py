"""Find the paper labels in a camera frame and turn each into the CNN's 28x28 input.

Labels are small white paper squares (hand-cut, ~20 mm, often from ruled notebook paper) on
top of the blocks, written with a thin pen. The table is brown wood. Steps:

1. Paper masks: bright and nearly colourless. No single limit fits every light and
   background, so nine combinations are tried, on a half-size picture; ink holes are filled
   and thin things (printed text, lines) removed.
2. Split touching labels: points deeper than 0.3 x the expected side are seeds, one per
   label; watershed grows them back to the full paper.
3. Keep rectangles of the label's size, up to 1.6:1 and over 80 % filled, that stand out from
   what is directly around them (brighter, or less colourful than bright wood). Of several
   outlines of the same label the largest clean one wins.
4. Warp each rectangle to 128 x 128, estimate the paper brightness locally (closing + blur),
   ink = clearly darker than the paper in the blue channel: darker by max(25, 40 % of the
   darkest ink). Printed lines that still pass are recognised by running straight across the
   whole label (_ruling).
5. Drop what lies along the border (paper edges, shadows, a corner of the block below), specks
   smaller than 15 % of the biggest piece, and pieces away from it.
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
NEAR_PX = 12             # in the warp: largest gap between two pieces of the same letter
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


SAT_LIMITS = (45, 70, 100)       # paper is nearly colourless, but takes on the light's tint
VAL_SHARES = (0.45, 0.62, 0.78)  # of the brightest parts of the picture (98th percentile)
DETECT_SCALE = 0.5               # the search runs on a half-size picture, the crops do not


def _outline_ok(w, h, area, side_px) -> tuple[bool, float]:
    short, long_, fill = min(w, h), max(w, h), area / max(w * h, 1.0)
    return (0.6 * side_px < short and long_ < 1.5 * side_px
            and long_ / max(short, 1.0) < 1.6 and fill > 0.8), fill


def _square(contour) -> bool:
    """Only square-cornered bright spots are labels: the outline simplifies to 4 corners, convex, each
    within 8 deg of square (labels: within 4), no longer than 1.45:1 (ruled lines can split a label into a part), and
    the outline matches those 4 corners (area within 0.88-1.15 of theirs). A round or oval spot
    also simplifies to 4 corners, but its area is ~1.5x that of the quad inside it; a skewed scrap
    has corners 10-13 deg off; a strip is too long."""
    peri = cv2.arcLength(contour, True)
    approx = cv2.approxPolyDP(contour, 0.06 * peri, True)
    if len(approx) != 4 or not cv2.isContourConvex(approx):
        return False
    quad = cv2.contourArea(approx)
    if quad <= 0 or not 0.88 <= cv2.contourArea(contour) / quad <= 1.15:
        return False
    (_, (w, h), _) = cv2.minAreaRect(contour)
    if max(w, h) > 1.45 * max(min(w, h), 1.0):
        return False
    p = approx.reshape(4, 2).astype(float)
    for i in range(4):
        a, b = p[i - 1] - p[i], p[(i + 1) % 4] - p[i]
        ang = np.degrees(np.arccos(np.clip(a @ b / (np.linalg.norm(a) * np.linalg.norm(b)), -1, 1)))
        if abs(ang - 90) > 8:
            return False
    return True


def _stands_out(hsv, reg, box, side_px, top) -> bool:
    """Paper differs from what lies directly around it: clearly brighter (dark or dim
    background), or clearly less colourful and among the brightest things (bright wood)."""
    x, y, w, h = cv2.boundingRect(np.int32(box))
    m = max(3, int(0.15 * side_px))
    y0, y1, x0, x1 = max(0, y - m), y + h + m, max(0, x - m), x + w + m
    inside = reg[y0:y1, x0:x1]
    near = cv2.dilate(inside, np.ones((3, 3), np.uint8))             # blurred paper edge
    ring = (cv2.dilate(inside, np.ones((2 * m + 1, 2 * m + 1), np.uint8)) > 0) & (near == 0)
    if ring.sum() < 20:
        return False
    sat, val = hsv[y0:y1, x0:x1, 1], hsv[y0:y1, x0:x1, 2]
    v_in, v_out = float(np.median(val[inside > 0])), float(np.median(val[ring]))
    s_in, s_out = float(np.median(sat[inside > 0])), float(np.median(sat[ring]))
    return v_in > 1.35 * v_out or (s_out - s_in > 45 and v_in > 0.7 * max(v_out, top))


def _candidates(bgr, hsv, mask, side_px, top):
    """Label-shaped regions of one paper mask: (outline score, rectangle), and the rest."""
    k = max(3, int(0.09 * side_px) | 1)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    filled = np.zeros_like(mask)
    cv2.drawContours(filled, cnts, -1, 255, -1)                      # ink leaves holes
    filled = cv2.morphologyEx(filled, cv2.MORPH_OPEN, np.ones((k, k), np.uint8))  # printed text, lines
    seeds = (cv2.distanceTransform(filled, cv2.DIST_L2, 5) > 0.3 * side_px).astype(np.uint8)
    n, lab = cv2.connectedComponents(seeds)
    if n < 2:
        return [], []
    markers = lab.astype(np.int32)
    markers[filled == 0] = n                                         # background is a seed too
    markers[(filled > 0) & (seeds == 0)] = 0                         # the watershed decides
    ws = cv2.watershed(bgr, markers)
    good, bad = [], []
    for q in range(1, n):
        reg = (ws == q).astype(np.uint8)
        if reg.sum() < 0.3 * side_px ** 2:
            continue
        cnts, _ = cv2.findContours(reg, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        c = max(cnts, key=cv2.contourArea)
        rect = cv2.minAreaRect(c)
        area = cv2.contourArea(c)
        ok, fill = _outline_ok(*rect[1], area, side_px)
        if ok and _square(c) and _stands_out(hsv, reg, cv2.boxPoints(rect), side_px, top):
            good.append((fill * area ** 0.5, fill, rect))
        else:
            bad.append((fill, rect))
    return good, bad


def find_labels(bgr: np.ndarray, side_px: float, with_rejects: bool = False):
    """Labels in a BGR frame. side_px = expected label side in this frame's pixels (0.6 to 1.5
    times that is accepted). with_rejects: also return regions that were not label-shaped."""
    f = DETECT_SCALE
    small = cv2.resize(bgr, None, fx=f, fy=f, interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    top = float(np.percentile(hsv[..., 2], 98))
    cands, rest = [], []
    for s_max in SAT_LIMITS:
        for share in VAL_SHARES:
            mask = ((hsv[..., 1] < s_max) & (hsv[..., 2] > max(35.0, share * top))).astype(np.uint8) * 255
            good, bad = _candidates(small, hsv, mask, side_px * f, top)
            cands += good
            rest += bad

    # the same label turns up under several limits: keep its largest, cleanest outline
    kept = []
    for score, fill, rect in sorted(cands, key=lambda c: -c[0]):
        if all(np.hypot(rect[0][0] - k[1][0][0], rect[0][1] - k[1][0][1]) > 0.5 * min(*rect[1], *k[1][1])
               for k in kept):
            kept.append((fill, rect))

    def full(rect):
        (cx, cy), (w, h), ang = rect
        return (cx / f, cy / f), (w / f, h / f), ang

    found = []
    for fill, rect in kept:
        center, size, ang = full(rect)
        box = cv2.boxPoints((center, size, ang)).astype(np.float32)
        dst = np.float32([[0, WARP - 1], [0, 0], [WARP - 1, 0], [WARP - 1, WARP - 1]])
        warp = cv2.warpPerspective(bgr, cv2.getPerspectiveTransform(box, dst), (WARP, WARP))
        lbl = Label(center, size, ang, box, warp, info={"fill": round(fill, 2)})
        lbl.glyph28 = glyph28(warp, lbl.info)
        found.append(lbl)
    if not with_rejects:
        return found
    rejects = []
    for fill, rect in rest:
        center, size, ang = full(rect)
        if all(np.hypot(center[0] - o.center[0], center[1] - o.center[1]) > 0.5 * side_px for o in found) and                 all(np.hypot(center[0] - r["center"][0], center[1] - r["center"][1]) > 0.5 * side_px for r in rejects):
            rejects.append({"center": center, "size": size, "fill": fill,
                            "corners": cv2.boxPoints((center, size, ang)).astype(np.float32)})
    return found, rejects


def _ruling(dark: np.ndarray) -> np.ndarray:
    """Pixels of printed lines: thin, even, parallel to the label's edges and running across
    nearly all of it (a pen stroke does not: a '1' is about half the label). Where the pen lies
    on such a line the pixels are much darker than the rest of the line, and stay."""
    side = dark.shape[0]
    faint = (dark > 10).astype(np.uint8)
    out = np.zeros(dark.shape, bool)
    for turn in (False, True):                      # lines along y, then along x
        f, d = (faint.T.copy(), dark.T) if turn else (faint, dark)
        f = cv2.morphologyEx(f, cv2.MORPH_CLOSE, np.ones((9, 1), np.uint8))
        f = cv2.morphologyEx(f, cv2.MORPH_OPEN, np.ones((31, 1), np.uint8))      # long vertical runs
        n, cl, st, _ = cv2.connectedComponentsWithStats(f, connectivity=8)
        for k in range(1, n):
            if st[k, cv2.CC_STAT_HEIGHT] < 0.75 * side or st[k, cv2.CC_STAT_AREA] > 6 * st[k, cv2.CC_STAT_HEIGHT]:
                continue
            line = cl == k
            level = float(np.median(d[line]))
            near = cv2.dilate(line.astype(np.uint8), np.ones((1, 3), np.uint8)) > 0
            hit = near & (d < 1.6 * level)
            out |= hit.T if turn else hit
    return out


def ink(warp: np.ndarray) -> np.ndarray:
    """Binary pen ink (uint8 0/255) inside the straightened label, without paper edges and
    ruling."""
    # blue channel: blue notebook ruling is weakest there, pen and pencil are dark everywhere
    inner = warp[MARGIN:WARP - MARGIN, MARGIN:WARP - MARGIN, 0].astype(np.float32)
    bg = cv2.morphologyEx(inner, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
    dark = np.clip(cv2.GaussianBlur(bg, (0, 0), 5) - inner, 0, 255)
    thr = max(25.0, 0.4 * float(np.percentile(dark, 99.5)))
    raw = ((dark > thr) & ~_ruling(dark)).astype(np.uint8)

    n, cl, st, mid = cv2.connectedComponentsWithStats(raw)
    H, W = raw.shape
    e = 3

    def at_edge(j):
        x, y, w, h = st[j, :4]
        touches = x <= e or y <= e or x + w >= W - e or y + h >= H - e
        # paper edges and shadows lie along the border; a letter written close to it only
        # touches it, its middle is further in
        return touches and min(mid[j][0], mid[j][1], W - mid[j][0], H - mid[j][1]) < 0.15 * W

    cand = [j for j in range(1, n) if not at_edge(j)]
    out = np.zeros_like(raw)
    if not cand:
        return out
    main = max(cand, key=lambda j: st[j, cv2.CC_STAT_AREA])
    big = st[main, cv2.CC_STAT_AREA]
    # pieces of one letter lie close together; leftovers of lines and smudges do not
    away = cv2.distanceTransform((cl != main).astype(np.uint8), cv2.DIST_L2, 3)
    for j in cand:
        if j == main or (st[j, cv2.CC_STAT_AREA] >= max(8, 0.15 * big) and away[cl == j].min() <= NEAR_PX):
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
