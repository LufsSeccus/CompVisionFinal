"""ArUco markers: the one on the arm (to check the arm's kinematics) and printed sheets.

Which dictionary was printed is found by trying the common ones until one gives a marker; after
that only that one is searched (find_markers(..., dicts=[found])).
"""
from __future__ import annotations

import cv2
import numpy as np

_A = cv2.aruco
DICTS = ("DICT_4X4_50", "DICT_5X5_50", "DICT_6X6_50", "DICT_7X7_50", "DICT_ARUCO_ORIGINAL",
         "DICT_APRILTAG_36h11", "DICT_4X4_1000", "DICT_5X5_1000", "DICT_6X6_1000")
_cache = {}


def _detector(name: str):
    if name not in _cache:
        d = _A.getPredefinedDictionary(getattr(_A, name))
        if hasattr(_A, "ArucoDetector"):                       # OpenCV >= 4.7
            p = _A.DetectorParameters()
            p.cornerRefinementMethod = _A.CORNER_REFINE_SUBPIX
            det = _A.ArucoDetector(d, p)
            _cache[name] = lambda g: det.detectMarkers(g)
        else:                                                  # 4.6 (Ubuntu 24.04)
            p = _A.DetectorParameters_create()
            p.cornerRefinementMethod = _A.CORNER_REFINE_SUBPIX
            _cache[name] = lambda g: _A.detectMarkers(g, d, parameters=p)
    return _cache[name]


def centre(corners: np.ndarray) -> np.ndarray:
    """Where the diagonals cross: the true centre of a square seen in perspective (the mean of
    the corners is pulled towards the nearer side)."""
    p0, p1, p2, p3 = np.asarray(corners, np.float64).reshape(4, 2)
    d1, d2 = p2 - p0, p3 - p1
    den = d1[0] * d2[1] - d1[1] * d2[0]
    if abs(den) < 1e-9:
        return np.mean([p0, p1, p2, p3], axis=0)
    s = ((p1 - p0)[0] * d2[1] - (p1 - p0)[1] * d2[0]) / den
    return p0 + s * d1


def find_markers(bgr_or_gray: np.ndarray, dicts=DICTS) -> tuple[str | None, list[dict]]:
    """(dictionary name, [{id, corners 4x2, u, v, side_px}]) for the first dictionary that finds
    something."""
    g = bgr_or_gray if bgr_or_gray.ndim == 2 else cv2.cvtColor(bgr_or_gray, cv2.COLOR_BGR2GRAY)
    for name in dicts:
        corners, ids, _ = _detector(name)(g)
        if ids is None or not len(ids):
            continue
        out = []
        for c, i in zip(corners, ids.ravel()):
            c = c.reshape(4, 2).astype(np.float64)
            u, v = centre(c)
            side = float(np.mean([np.linalg.norm(c[k] - c[(k + 1) % 4]) for k in range(4)]))
            out.append({"id": int(i), "corners": c, "u": float(u), "v": float(v), "side_px": side})
        return name, out
    return None, []
