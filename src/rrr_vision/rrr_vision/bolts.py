"""Find the two Phillips bolt heads on the gripper: the arm check's reference point is their midpoint.

No marker is glued on the arm. The gripper's jaws are held by bolts; the two furthest from the jaw
tips sit side by side a known distance apart (BOLT_GAP in rrr_arm_hmi/config.py) and do not move
when the gripper opens. The arm check knows from forward kinematics (FK) and the camera model
roughly where each head should be in the picture, so the search here is local:

1. bright round spots of a bolt head's size near the prediction - a difference of Gaussians (DoG)
   at the head's scale; the metal heads are brighter than the wood, the black servo parts and the
   holes around them (dark spots are ignored); the cross in the head is far smaller and blurs away;
2. every pair of spots is tried: about as far apart as the prediction, turned about the same way,
   midpoint near the predicted midpoint. The best pair wins.

The wanted pair is the middle one of a row of bolts across the gripper (gear bolts in the middle,
the jaw-link bolts further out to both sides). So the search is long along the arm (FK's reach and
height errors move the point along it, ~20 mm seen) but short across it: the link pairs are ~33 mm
to the sides, much more than the sideways error (J1 offset, camera turn).
"""
from __future__ import annotations

import math

import cv2
import numpy as np

GAP_TOL = 0.3          # the pair's distance may differ this much (fraction) from the prediction
                       # (an FK height error changes the scale too)
TURN_TOL_DEG = 25.0    # and be turned this much from it


def spots(gray: np.ndarray, radius_px: float, max_n: int = 15, bright: bool = False) -> list:
    """Round spots of about radius_px, bright or dark (bright=True: only bright ones, like metal
    heads): [(u, v, strength)], strongest first, with the centre refined to a fraction of a pixel."""
    s = max(radius_px / math.sqrt(2.0), 0.8)
    g = gray.astype(np.float32)
    r = cv2.GaussianBlur(g, (0, 0), s) - cv2.GaussianBlur(g, (0, 0), 1.6 * s)
    r = np.maximum(r, 0) if bright else np.abs(r)
    k = 2 * max(int(round(radius_px)), 1) + 1
    floor = max(float(r.max()) * 0.15, 2.0)
    vs, us = np.nonzero((r >= cv2.dilate(r, np.ones((k, k), np.uint8))) & (r > floor))
    out, h, w = [], *r.shape
    for i in np.argsort(-r[vs, us])[: 3 * max_n]:
        u, v = int(us[i]), int(vs[i])
        if any(abs(u - a) <= k // 2 and abs(v - b) <= k // 2 for a, b, _ in out):
            continue                                   # flat top: one spot, not several
        a = max(int(round(radius_px)), 1)
        y0, y1, x0, x1 = max(v - a, 0), min(v + a + 1, h), max(u - a, 0), min(u + a + 1, w)
        win = r[y0:y1, x0:x1]
        yy, xx = np.mgrid[y0:y1, x0:x1]
        out.append((float((win * xx).sum() / win.sum()), float((win * yy).sum() / win.sum()), float(r[v, u])))
        if len(out) == max_n:
            break
    return out


def find_pair(gray: np.ndarray, pred_a, pred_b, head_px: float, search_px: float, along_px: float = None,
              bright: bool = True, gap_tol: float = GAP_TOL, row: bool = True):
    """The two bolt heads near the predicted pixels pred_a / pred_b (same order back).

    head_px: a head's diameter in pixels; search_px: how far the found midpoint may be from the
    predicted one across the arm (along the line a-b), along_px: along the arm (default the same).
    gap_tol: allowed gap difference (fraction); row: prefer the middle pair of a row of bolts (for a
    wide first search; off once the prediction is good).
    Returns {"a", "b", "mid": (u, v), "gap_px", "off_px"} or None.
    """
    along_px = search_px if along_px is None else along_px
    a, b = np.asarray(pred_a, float), np.asarray(pred_b, float)
    mid, gap = (a + b) / 2, float(np.linalg.norm(b - a))
    if gap < 2.0:
        return None
    way = (b - a) / gap
    arm = np.array([-way[1], way[0]])                  # along the arm, in the picture
    h, w = gray.shape[:2]
    half = max(search_px + 4 * gap, along_px + gap) + head_px      # wide: the whole row of bolts
    x0, y0 = max(int(mid[0] - half), 0), max(int(mid[1] - half), 0)
    x1, y1 = min(int(mid[0] + half) + 1, w), min(int(mid[1] + half) + 1, h)
    if x1 - x0 < 4 or y1 - y0 < 4:
        return None
    roi = gray[y0:y1, x0:x1]
    cand = heads(roi, head_px / 2)
    if len(cand) < 2:
        cand = [(u, v) for u, v, _ in spots(roi, head_px / 2, max_n=25, bright=bright)]
    cand = [np.array([u + x0, v + y0]) for u, v in cand]
    if len(cand) < 2:
        return None
    best, cos_tol = None, math.cos(math.radians(TURN_TOL_DEG))
    for i in range(len(cand)):
        for j in range(i + 1, len(cand)):
            p, q = cand[i], cand[j]
            d = float(np.linalg.norm(q - p))
            if abs(d - gap) > gap_tol * gap + 1.5:
                continue
            along = float((q - p) @ way) / d
            if abs(along) < cos_tol:
                continue
            if along < 0:
                p, q = q, p
            m = (p + q) / 2
            side, ahead = float((m - mid) @ way) / search_px, float((m - mid) @ arm) / along_px
            if side ** 2 + ahead ** 2 > 1.0:
                continue
            left, right = row_neighbours(cand, p, q) if row else (0, 0)
            cost = (side ** 2 + ahead ** 2) + abs(d - gap) / gap + 0.5 * abs(left - right)
            if best is None or cost < best[0]:
                best = (cost, p, q, m, d, float(np.linalg.norm(m - mid)))
    if best is None:
        return None
    _, p, q, m, d, off = best
    return {"a": tuple(float(v) for v in p), "b": tuple(float(v) for v in q),
            "mid": tuple(float(v) for v in m), "gap_px": d, "off_px": off}


def row_neighbours(cand, p, q):
    """Bolts further out on the same row as the pair p-q: (count beyond p, count beyond q). The
    wanted pair is the middle of the row (gear bolts, jaw-link bolts both sides): equal counts."""
    d = float(np.linalg.norm(q - p))
    u = (q - p) / d
    left = right = 0
    for c in cand:
        t, off = float((c - p) @ u) / d, abs(float(np.cross(u, c - p))) / d
        if off < 0.6:                                  # jaws are links: the row bends a little
            left += -3.5 < t < -0.3
            right += 1.3 < t < 4.5
    return left, right


def heads(gray: np.ndarray, radius_px: float) -> list:
    """Round bolt heads of about radius_px: their crisp outline (Hough circles), each centre then
    refined by fitting a circle to the edge pixels around it. [(u, v)]."""
    g = cv2.GaussianBlur(gray, (0, 0), 1.2)
    c = cv2.HoughCircles(g, cv2.HOUGH_GRADIENT, dp=1, minDist=max(radius_px, 4), param1=80, param2=14,
                         minRadius=max(int(0.65 * radius_px), 3), maxRadius=int(1.45 * radius_px) + 1)
    if c is None:
        return []
    edges = cv2.Canny(g, 40, 100)
    ys, xs = np.nonzero(edges)
    shine_min = max(120.0, float(np.median(gray)))     # metal has a highlight; fakes on the black parts do not
    yy, xx = np.mgrid[0:gray.shape[0], 0:gray.shape[1]]
    out = []
    for u, v, r in c[0]:
        inside = (xx - u) ** 2 + (yy - v) ** 2 <= (0.6 * r) ** 2
        if not inside.any() or np.percentile(gray[inside], 90) < shine_min:
            continue
        dd = np.hypot(xs - u, ys - v)
        k = (dd > 0.7 * r) & (dd < 1.3 * r)
        if k.sum() >= 12:                              # least-squares circle (Kasa) through the rim
            x, y = xs[k].astype(float), ys[k].astype(float)
            A = np.c_[2 * x, 2 * y, np.ones_like(x)]
            cx, cy, _ = np.linalg.lstsq(A, x * x + y * y, rcond=None)[0]
            if np.hypot(cx - u, cy - v) < 0.3 * r:
                u, v = cx, cy
        out.append((float(u), float(v)))
    return out


# ------------------------------------------------------------------ pen X on paper over each bolt
X_ARM = 0.21          # half a stroke of the X, as a fraction of the bolt gap (as drawn: ~18 px at 85 px)
X_SCORE = 0.6          # template match score for an X (the real ones 0.63-0.82, the best other ~0.53)


X_ANGLES = (60, 75, 90)  # angle between the two strokes: hand-drawn X's are seldom square (~70 seen)


def _x_template(arm: float, turn_deg: float, between: float = 90.0) -> np.ndarray:
    """Two dark strokes crossing at `between` degrees on white: arm = half a stroke's length, px."""
    stroke = max(2, int(round(arm / 7)))
    n = int(2 * arm + 2 * stroke + 6) | 1
    t = np.full((n, n), 255, np.uint8)
    c = n // 2
    for a in (turn_deg, turn_deg + between):
        dx, dy = arm * math.cos(math.radians(a)), arm * math.sin(math.radians(a))
        cv2.line(t, (int(round(c - dx)), int(round(c - dy))), (int(round(c + dx)), int(round(c + dy))), 0, stroke,
                 cv2.LINE_AA)
    return t


def _match_x(g: np.ndarray, arm_px: float, turns=None) -> list:
    """[(score, u, v, arm, between, turn)] peaks of the X templates over gray image g (u, v: the
    template centre, refined on the match surface). turns: {(arm, between): [turn]} to try only
    those (refining), else all."""
    found = []
    for arm in (0.75 * arm_px, arm_px, 1.3 * arm_px):
        for between in X_ANGLES:
            tl = (turns or {}).get((round(arm, 2), between))
            if turns is not None and tl is None:
                continue
            acc, best_turn = None, None
            for turn in (tl if tl is not None else range(0, 90 if between == 90 else 180, 10)):
                t = _x_template(arm, turn % 180, between)
                if t.shape[0] >= min(g.shape[:2]):
                    break
                r = cv2.matchTemplate(g, t, cv2.TM_CCOEFF_NORMED)
                if acc is None:
                    acc, best_turn = r, np.full(r.shape, turn, np.int16)
                else:
                    better = r > acc
                    acc, best_turn = np.where(better, r, acc), np.where(better, turn, best_turn)
            if acc is None:
                continue
            off = t.shape[0] // 2
            k = 2 * int(arm) + 1
            peak = (acc >= cv2.dilate(acc, np.ones((k, k), np.uint8))) & (acc > X_SCORE - (0.15 if turns is None else 0.08))
            for y, x in zip(*np.nonzero(peak)):
                dx = dy = 0.0                                  # parabola through the neighbours
                if 0 < x < acc.shape[1] - 1:
                    l, c, r_ = acc[y, x - 1], acc[y, x], acc[y, x + 1]
                    dx = 0.5 * (l - r_) / (l - 2 * c + r_) if (l - 2 * c + r_) < 0 else 0.0
                if 0 < y < acc.shape[0] - 1:
                    l, c, r_ = acc[y - 1, x], acc[y, x], acc[y + 1, x]
                    dy = 0.5 * (l - r_) / (l - 2 * c + r_) if (l - 2 * c + r_) < 0 else 0.0
                found.append((float(acc[y, x]), x + off + dx, y + off + dy, arm, between, int(best_turn[y, x])))
    return found


def x_marks(bgr: np.ndarray, arm_px: float) -> list:
    """Centres of drawn X marks (dark pen strokes on light paper): [(u, v)], best first.

    arm_px: about half the length of one stroke, in pixels. Matched with X templates turned in 10°
    steps, with the strokes crossing at 60, 75 or 90° (hand-drawn X's are seldom square), at 3
    sizes; works whatever the room light (the match is normalised) and when the paper squares
    touch each other or the jaws. Coarse search on a half-size picture, then each candidate is
    matched again at full size around its best template, and its centre refined to a fraction of
    a pixel on the match surface."""
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) if bgr.ndim == 3 else bgr
    g = cv2.GaussianBlur(gray, (0, 0), 1.0)
    if arm_px >= 12:
        small = cv2.resize(g, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
        coarse = [(s, 2 * u, 2 * v, 2 * a, b, t) for s, u, v, a, b, t in _match_x(small, arm_px / 2)]
    else:
        coarse = _match_x(g, arm_px)
    found = []
    for s, u, v, arm, between, turn in coarse:
        if arm_px < 12:
            if s > X_SCORE:
                found.append((s, u, v, arm))
            continue
        h = int(1.5 * arm) + 8                              # full-size window around the candidate
        x0, y0 = max(int(u) - h, 0), max(int(v) - h, 0)
        win = g[y0:int(v) + h, x0:int(u) + h]
        a_full = round(arm_px * {0.75: 0.75, 1.0: 1.0, 1.3: 1.3}[min((0.75, 1.0, 1.3), key=lambda f: abs(f * arm_px - arm))], 2)
        fine = _match_x(win, arm_px, {(a_full, b2): [turn + d for d in (-20, -10, 0, 10, 20)] for b2 in X_ANGLES})
        if fine:
            fs, fu, fv, fa, _, _ = max(fine)
            if fs > X_SCORE:
                found.append((fs, fu + x0, fv + y0, fa))
    found.sort(reverse=True)
    out = []
    for score, u, v, arm in found:                         # one centre per mark (3 sizes find it)
        if all(math.hypot(u - a, v - b) > arm for a, b in out):
            out.append((float(u), float(v)))
    return out


def find_marked_pair(bgr: np.ndarray, pred_a, pred_b, search_px: float, along_px: float = None,
                     gap_tol: float = GAP_TOL):
    """Like find_pair, with the X marks (x_marks) as the candidates. Returns the same dict or None."""
    along_px = search_px if along_px is None else along_px
    a, b = np.asarray(pred_a, float), np.asarray(pred_b, float)
    mid, gap = (a + b) / 2, float(np.linalg.norm(b - a))
    if gap < 2.0:
        return None
    h, w = bgr.shape[:2]
    half = max(search_px, along_px) + gap
    x0, y0 = max(int(mid[0] - half), 0), max(int(mid[1] - half), 0)
    x1, y1 = min(int(mid[0] + half) + 1, w), min(int(mid[1] + half) + 1, h)
    if x1 - x0 < 8 or y1 - y0 < 8:
        return None
    cand = [np.array([u + x0, v + y0]) for u, v in x_marks(bgr[y0:y1, x0:x1], X_ARM * gap)]
    return best_pair(cand, a, b, search_px, along_px, gap_tol)


def best_pair(cand, a, b, search_px, along_px, gap_tol, row=False):
    """The candidate pair most like the predicted pair a-b (see find_pair)."""
    mid, gap = (a + b) / 2, float(np.linalg.norm(b - a))
    way = (b - a) / gap
    arm = np.array([-way[1], way[0]])
    best, cos_tol = None, math.cos(math.radians(TURN_TOL_DEG))
    for i in range(len(cand)):
        for j in range(i + 1, len(cand)):
            p, q = cand[i], cand[j]
            d = float(np.linalg.norm(q - p))
            if abs(d - gap) > gap_tol * gap + 1.5:
                continue
            along = float((q - p) @ way) / d
            if abs(along) < cos_tol:
                continue
            if along < 0:
                p, q = q, p
            m = (p + q) / 2
            side, ahead = float((m - mid) @ way) / search_px, float((m - mid) @ arm) / along_px
            if side ** 2 + ahead ** 2 > 1.0:
                continue
            left, right = row_neighbours(cand, p, q) if row else (0, 0)
            cost = (side ** 2 + ahead ** 2) + abs(d - gap) / gap + 0.5 * abs(left - right)
            if best is None or cost < best[0]:
                best = (cost, p, q, m, d, float(np.linalg.norm(m - mid)))
    if best is None:
        return None
    _, p, q, m, d, off = best
    return {"a": tuple(float(v) for v in p), "b": tuple(float(v) for v in q),
            "mid": tuple(float(v) for v in m), "gap_px": d, "off_px": off}
