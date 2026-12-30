"""Camera pixel <-> arm base frame (mm) on the label plane.

The camera looks down at a flat table, so pixels and positions on one plane are related by a
single 3x3 homography H:  [x, y, 1]^T ~ H [u, v, 1]^T.  It is fitted from point pairs (a pixel
and the arm tip position touching the same spot) on top of the blocks, i.e. at label height:
a plane closer to the camera has a different H (parallax), so table-level pairs would be off.

Pixels are stored for the image size used during calibration. Frames of another size (same
camera, same aspect) are rescaled before mapping.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np
import yaml

# Arm geometry the calibration's mm refer to (firmware Config.hpp): table -> shoulder,
# upper arm, elbow -> jaw tips along the forearm, jaws on top of it. Positions recorded with other numbers are in another frame.
ARM_D1, ARM_A2, ARM_A3, ARM_RISE = 82.0, 75.0, 138.0, 20.0
ARM_ZERO = "98.8x1.414/-24.4/180"   # servo offsets J1/J2/J3 (J1 with its gain): changing one moves every position too
ARM_MODEL = f"d{ARM_D1:g}-a{ARM_A2:g}-a{ARM_A3:g}-top{ARM_RISE:g}-zero{ARM_ZERO}"


def reach_at(z_mm: float) -> float:
    """Largest distance from the base axis the jaw tips reach at height z above the table."""
    return max(0.0, (ARM_A2 + ARM_A3) ** 2 + ARM_RISE ** 2 - (ARM_D1 - z_mm) ** 2) ** 0.5


DEFAULT_PATH = Path.home() / ".ros" / "rrr_vision" / "calibration.yaml"


MODELS = ("affine", "homography")
MIN_POINTS = {"affine": 3, "homography": 4}


def fit(px: np.ndarray, mm: np.ndarray, model: str = "homography") -> np.ndarray:
    """Least-squares pixel -> mm map from N x 2 pairs, as a 3x3 matrix.

    homography (8 parameters, >= 4 pairs): any camera tilt.
    affine (6 parameters, >= 3 pairs): camera looking straight down; no perspective terms, so
    it cannot invent a false tilt from noisy or poorly spread points."""
    px, mm = np.asarray(px, np.float64), np.asarray(mm, np.float64)
    if len(px) < MIN_POINTS[model]:
        raise ValueError(f"{model} needs at least {MIN_POINTS[model]} point pairs")
    if model == "affine":
        A = np.c_[px, np.ones(len(px))]
        if np.linalg.matrix_rank(A) < 3:
            raise ValueError("points are degenerate (all on one line?)")
        M = np.linalg.lstsq(A, mm, rcond=None)[0].T
        return np.vstack([M, [0.0, 0.0, 1.0]])
    H, _ = cv2.findHomography(px, mm, 0)
    if H is None:
        raise ValueError("points are degenerate (three or more on one line?)")
    return H / H[2, 2]


def apply(H: np.ndarray, pts: np.ndarray) -> np.ndarray:
    pts = np.asarray(pts, np.float64).reshape(-1, 1, 2)
    return cv2.perspectiveTransform(pts, H).reshape(-1, 2)


def errors(px: np.ndarray, mm: np.ndarray, model: str = "homography") -> dict:
    """Fit errors in mm: per point, RMS, max, and leave-one-out RMS (each point predicted by a
    fit that did not see it - the honest number, needs one point more than the minimum)."""
    px, mm = np.asarray(px, np.float64), np.asarray(mm, np.float64)
    H = fit(px, mm, model)
    each = np.linalg.norm(apply(H, px) - mm, axis=1)
    out = {"model": model, "H": H, "each": each, "rms": float(np.sqrt(np.mean(each ** 2))),
           "max": float(each.max()), "loo_rms": None, "loo_each": None}
    if len(px) > MIN_POINTS[model]:
        loo = []
        for i in range(len(px)):
            keep = np.arange(len(px)) != i
            try:
                q = apply(fit(px[keep], mm[keep], model), px[i:i + 1])[0]
                loo.append(np.linalg.norm(q - mm[i]))
            except ValueError:
                loo.append(np.inf)
        out["loo_each"] = np.array(loo)
        out["loo_rms"] = float(np.sqrt(np.mean(np.square(loo))))
    return out


def best(px: np.ndarray, mm: np.ndarray) -> dict:
    """errors() of the model that predicts left-out points best (affine when it is a tie or
    there are too few points to tell: fewer parameters, safer)."""
    cands = []
    for model in MODELS:
        try:
            cands.append(errors(px, mm, model))
        except ValueError:
            pass
    if not cands:
        raise ValueError("points are degenerate")
    scored = [c for c in cands if c["loo_rms"] is not None]
    if len(scored) < len(cands) or not scored:
        return cands[0]                              # affine
    return min(scored, key=lambda c: (c["loo_rms"] * (1.0 if c["model"] == "affine" else 1.1)))


@dataclass
class TableMap:
    H: np.ndarray                     # pixel -> mm, for image_size
    image_size: tuple[int, int]       # (width, height) of the calibration frames
    label_z_mm: float = 0.0           # arm tip height when the pairs were taken
    points: list = field(default_factory=list)   # [{u, v, x, y, z}]
    info: dict = field(default_factory=dict)

    @classmethod
    def from_points(cls, points: list, image_size, info=None, model=None) -> "TableMap":
        """model None = the better of affine / homography (see best())."""
        px = np.array([[p["u"], p["v"]] for p in points])
        mm = np.array([[p["x"], p["y"]] for p in points])
        z = float(np.mean([p["z"] for p in points]))
        H = fit(px, mm, model) if model else best(px, mm)["H"]
        return cls(H, tuple(image_size), z, list(points), dict(info or {}))

    def _scale(self, image_size) -> np.ndarray:
        if image_size is None or tuple(image_size) == self.image_size:
            return np.eye(3)
        sx = self.image_size[0] / image_size[0]
        sy = self.image_size[1] / image_size[1]
        return np.diag([sx, sy, 1.0])

    def to_mm(self, uv, image_size=None) -> np.ndarray:
        """Pixel(s) -> (x, y) mm in the arm base frame. image_size = size of the frame the
        pixels come from, if it differs from the calibration size."""
        return apply(self.H @ self._scale(image_size), uv)

    def to_px(self, xy, image_size=None) -> np.ndarray:
        """(x, y) mm -> pixel(s)."""
        return apply(np.linalg.inv(self.H @ self._scale(image_size)), xy)

    def save(self, path: Path = DEFAULT_PATH) -> Path:
        path = Path(path).expanduser()
        path.parent.mkdir(parents=True, exist_ok=True)
        data = {
            "created": time.strftime("%Y-%m-%d %H:%M:%S"),
            "image_width": int(self.image_size[0]),
            "image_height": int(self.image_size[1]),
            "label_z_mm": round(self.label_z_mm, 2),
            "homography_px_to_mm": [[float(v) for v in row] for row in self.H],
            "points": [{k: round(float(v), 3) for k, v in p.items()} for p in self.points],
            **self.info,
        }
        path.write_text(yaml.safe_dump(data, sort_keys=False))
        return path

    @classmethod
    def load(cls, path: Path = DEFAULT_PATH) -> "TableMap":
        d = yaml.safe_load(Path(path).expanduser().read_text())
        info = {k: v for k, v in d.items() if k not in (
            "image_width", "image_height", "label_z_mm", "homography_px_to_mm", "points")}
        return cls(np.array(d["homography_px_to_mm"], np.float64),
                   (d["image_width"], d["image_height"]), d.get("label_z_mm", 0.0),
                   d.get("points", []), info)
