"""Full pinhole camera model: lens (focal length, centre, distortion) + where the camera is in the
arm's frame. Unlike the table map (one flat plane), it turns every pixel into a 3-D ray, so it
can place things at ANY height: labels on top of blocks (z = 20) as well as the marker on the
arm (z 40..150), each without parallax error.

    pixel (u, v)  --undistort-->  ray from the camera centre  --meet z = h-->  (x, y) mm

Frames: world = arm base frame (mm; z = 0 is the table, x forwards, y left). rvec/tvec map world
points into the camera (OpenCV convention: X_cam = R X_world + t).

Made by lens_calib_node (lens from checkerboard photos; position from the board laid flat on the
table at a measured spot) and optionally re-placed from the arm marker (HMI arm check).
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np
import yaml

DEFAULT_PATH = Path.home() / ".ros" / "rrr_vision" / "camera.yaml"

# Checkerboards people print, as inner corners (columns, rows); tried in this order
BOARD_SIZES = ((9, 6), (8, 6), (7, 5), (10, 7), (9, 7), (8, 5), (7, 6), (6, 4), (11, 8), (6, 5), (5, 4))


# ------------------------------------------------------------------ checkerboard
def board_points(cols: int, rows: int, square_mm: float) -> np.ndarray:
    """Inner corners on the board itself (z = 0), in the order OpenCV finds them."""
    g = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2).astype(np.float64)
    return np.c_[g * square_mm, np.zeros(len(g))]


def find_board(gray: np.ndarray, size=None, scale: float = 0.5):
    """(size, corners N x 2 in full-frame pixels) or (size, None). size None = try BOARD_SIZES.
    Searches a smaller copy first (fast), then refines the corners on the full picture."""
    small = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA) if scale != 1 else gray
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK
    for s in ([size] if size else BOARD_SIZES):
        ok, c = cv2.findChessboardCorners(small, tuple(s), flags)
        if ok:
            c = (c / scale).astype(np.float32)
            crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.01)
            c = cv2.cornerSubPix(gray, c, (7, 7), (-1, -1), crit)
            return tuple(s), c.reshape(-1, 2).astype(np.float64)
    return size, None


def calibrate_lens(views: list, size_board, square_mm: float, image_size) -> dict:
    """Focal length, centre and distortion from >= 8 views of the board (N x 2 corners each).
    Also returns the reprojection error (px) per view, to spot bad photos, how sure the focal
    length is (fx_std, px) and how far each view was tilted (deg). The error alone can look fine
    while the focal length is not pinned down: with too little tilt, distance and focal length
    trade off against each other."""
    obj = board_points(*size_board, square_mm).astype(np.float32)
    objs = [obj] * len(views)
    imgs = [np.asarray(v, np.float32).reshape(-1, 1, 2) for v in views]
    flags = cv2.CALIB_FIX_K3                 # phone lenses: k1, k2, p1, p2 are plenty
    rms, K, dist, rv, tv, std, _, _ = cv2.calibrateCameraExtended(objs, imgs, tuple(image_size), None, None,
                                                                  flags=flags)
    each, tilt = [], []
    for o, i, r, t in zip(objs, imgs, rv, tv):
        p, _ = cv2.projectPoints(o, r, t, K, dist)
        each.append(float(np.sqrt(np.mean(np.sum((p - i) ** 2, axis=2)))))
        n = cv2.Rodrigues(r)[0][:, 2]                       # board normal, camera frame
        tilt.append(float(np.degrees(np.arccos(min(1.0, abs(n[2]))))))
    std = np.asarray(std).ravel()
    return {"K": K, "dist": dist.ravel(), "rms_px": float(rms), "each_px": each,
            "fx_std": float(std[0]), "cx_std": float(std[2]), "tilt_deg": tilt}


def board_to_world(origin_xy, yaw_deg: float) -> np.ndarray:
    """4x4 transform board -> arm frame. The board lies flat on the table; its first inner corner
    is at origin_xy (mm, arm frame) and its x axis (along the first row) points at yaw_deg
    (0 = straight ahead of the arm, + = turned left)."""
    a = np.radians(yaw_deg)
    T = np.eye(4)
    T[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
    T[:2, 3] = origin_xy
    return T


def pose_from_points(K, dist, world_xyz, uv, guess=None):
    """Camera position from >= 4 known 3-D points and their pixels: (rvec, tvec, rms px)."""
    w = np.asarray(world_xyz, np.float64).reshape(-1, 1, 3)
    p = np.asarray(uv, np.float64).reshape(-1, 1, 2)
    if guess is not None:
        ok, rv, tv = cv2.solvePnP(w, p, K, dist, guess[0].copy(), guess[1].copy(), True, cv2.SOLVEPNP_ITERATIVE)
    else:
        flat = np.ptp(w[:, 0, 2]) < 1e-6
        ok, rv, tv = cv2.solvePnP(w, p, K, dist, flags=cv2.SOLVEPNP_IPPE if flat and len(w) >= 4
                                  else cv2.SOLVEPNP_ITERATIVE)
        if ok:                               # polish with all points
            ok, rv, tv = cv2.solvePnP(w, p, K, dist, rv, tv, True, cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise ValueError("cannot place the camera from these points")
    q, _ = cv2.projectPoints(w, rv, tv, K, dist)
    return rv.ravel(), tv.ravel(), float(np.sqrt(np.mean(np.sum((q - p) ** 2, axis=2))))


def pose_from_board(K, dist, corners, size_board, square_mm, origin_xy, yaw_deg, mirror=False):
    """Camera position in the arm frame from one view of the board lying on the table.
    The order OpenCV finds the corners in fixes the board's x axis (first row) but its second
    axis can point to either side of it: mirror=True = to the right (seen from above)."""
    T = board_to_world(origin_xy, yaw_deg)
    b = board_points(*size_board, square_mm)
    if mirror:
        b[:, 1] *= -1
    w = (T[:3, :3] @ b.T).T + T[:3, 3]
    return pose_from_points(K, dist, w, corners)


# ------------------------------------------------------------------ ChArUco board (the printed paper)
@dataclass
class CharucoLayout:
    """Checkerboard with ArUco markers in the white squares, as printed: squares columns x rows,
    the top-left square black, markers numbered row by row from the top-left. Board frame: origin
    at the pattern's top-left corner (the outer corner of the top-left black square), x along the
    top edge to the right, y towards the top (so rows go to -y), z up out of the paper."""
    cols: int = 5
    rows: int = 7
    square_mm: float = 37.0
    marker_mm: float = 22.0
    dictionary: str = "DICT_6X6_50"

    def marker_corners(self) -> dict:
        """{id: 4 x 3 corners (top-left, top-right, bottom-right, bottom-left as printed)}."""
        out, k, h = {}, 0, self.marker_mm / 2
        for r in range(self.rows):
            for c in range(self.cols):
                if (r + c) % 2 == 1:                       # white square
                    cx, cy = (c + 0.5) * self.square_mm, -(r + 0.5) * self.square_mm
                    out[k] = np.array([[cx - h, cy + h, 0], [cx + h, cy + h, 0],
                                       [cx + h, cy - h, 0], [cx - h, cy - h, 0]], np.float64)
                    k += 1
        return out


@dataclass
class GridLayout:
    """Plain grid of ArUco markers (no checkerboard): cols x rows markers of marker_mm, gap_mm
    apart, numbered row by row. Board frame as for CharucoLayout, at the corner that is measured
    (the pattern's outer corner nearest J1): x along the near edge, rows going to -y.
    far_first: marker 0 is in the far row, at the end opposite the measured corner (the sheet as
    it lies since 2026-12-27: printed upside down for the arm); False: marker 0 at that corner."""
    cols: int = 5
    rows: int = 7
    marker_mm: float = 35.0
    gap_mm: float = 4.0
    far_first: bool = True
    dictionary: str = "DICT_6X6_50"

    @property
    def square_mm(self) -> float:                      # marker pitch (used for drawing)
        return self.marker_mm + self.gap_mm

    def marker_corners(self) -> dict:
        s, step = self.marker_mm, self.marker_mm + self.gap_mm
        W, H = self.cols * step - self.gap_mm, self.rows * step - self.gap_mm
        out = {}
        for r in range(self.rows):
            for c in range(self.cols):
                x0, y0 = c * step, -r * step
                p = np.array([[x0, y0, 0], [x0 + s, y0, 0], [x0 + s, y0 - s, 0], [x0, y0 - s, 0]], np.float64)
                if self.far_first:                     # turned half round about the sheet's centre
                    p[:, 0], p[:, 1] = W - p[:, 0], -H - p[:, 1]
                out[r * self.cols + c] = p
        return out


def pose_from_charuco(K, dist, markers, layout, corner_xy, yaw_deg):
    """Camera position from the markers of the ArUco paper (CharucoLayout or GridLayout) lying
    flat on the table: its measured pattern corner at corner_xy (arm frame, mm), its x axis
    (the near edge) pointing at yaw_deg. markers: find_markers() output. Returns (rvec, tvec, rms px, n)."""
    known = layout.marker_corners()
    T = board_to_world(corner_xy, yaw_deg)
    w, px = [], []
    for m in markers:
        if m["id"] in known:
            w.append((T[:3, :3] @ known[m["id"]].T).T + T[:3, 3])
            px.append(m["corners"])
    if len(w) < 2:
        raise ValueError("fewer than 2 board markers in view")
    rv, tv, rms = pose_from_points(K, dist, np.vstack(w), np.vstack(px))
    return rv, tv, rms, len(w)


def focal_from_height(markers, layout, corner_xy, yaw_deg, image_size, height_mm, f0=970.0):
    """Lens without the checkerboard: centre in the middle of the picture, no distortion (the
    iPhone straightens its video itself), and the one focal length (px) that puts the camera at
    the measured height above the paper. A flat paper seen from above cannot tell focal length
    from distance; the measured height decides. Returns (K, dist, rvec, tvec, rms px, n).
    The height is roughly proportional to the focal length, so f <- f * wanted / got converges
    in a few steps."""
    w, h = image_size
    dist = np.zeros(5)
    f = f0
    for _ in range(30):
        K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]], np.float64)
        rv, tv, rms, n = pose_from_charuco(K, dist, markers, layout, corner_xy, yaw_deg)
        got = float((-cv2.Rodrigues(rv)[0].T @ tv)[2])
        if got <= 0:
            raise ValueError("camera came out under the table")
        if abs(got - height_mm) < 0.05:
            break
        f *= height_mm / got
        if not 100 < f < 20000:
            raise ValueError(f"no sensible focal length fits ({f:.0f} px)")
    return K, dist, rv, tv, rms, n


# ------------------------------------------------------------------ the model
@dataclass
class CameraModel:
    K: np.ndarray                    # 3x3, for image_size
    dist: np.ndarray                 # k1 k2 p1 p2 [k3]
    image_size: tuple[int, int]
    rvec: np.ndarray | None = None   # world -> camera; None = lens only, not placed yet
    tvec: np.ndarray | None = None
    info: dict = field(default_factory=dict)

    @property
    def placed(self) -> bool:
        return self.rvec is not None

    def _K(self, image_size=None) -> np.ndarray:
        """K for frames of another size (same camera, same aspect)."""
        if image_size is None or tuple(image_size) == tuple(self.image_size):
            return self.K
        sx, sy = image_size[0] / self.image_size[0], image_size[1] / self.image_size[1]
        return np.diag([sx, sy, 1.0]) @ self.K

    @property
    def R(self) -> np.ndarray:
        return cv2.Rodrigues(np.asarray(self.rvec, np.float64))[0]

    @property
    def centre(self) -> np.ndarray:
        """Camera position in the arm frame (mm)."""
        return -self.R.T @ np.asarray(self.tvec, np.float64)

    def rays(self, uv, image_size=None) -> np.ndarray:
        """Unit directions (N x 3, arm frame) of the rays through pixels uv."""
        uv = np.asarray(uv, np.float64).reshape(-1, 1, 2)
        n = cv2.undistortPoints(uv, self._K(image_size), self.dist).reshape(-1, 2)
        d = (self.R.T @ np.c_[n, np.ones(len(n))].T).T
        return d / np.linalg.norm(d, axis=1, keepdims=True)

    def to_plane(self, uv, z_mm, image_size=None) -> np.ndarray:
        """Pixels -> (x, y) where their rays meet the horizontal plane z = z_mm (scalar or one
        per pixel)."""
        c, d = self.centre, self.rays(uv, image_size)
        z = np.broadcast_to(np.asarray(z_mm, np.float64), (len(d),))
        s = (z - c[2]) / d[:, 2]
        return (c[None, :] + s[:, None] * d)[:, :2]

    def to_px(self, xyz, image_size=None) -> np.ndarray:
        """3-D points (N x 3, arm frame) -> pixels."""
        w = np.asarray(xyz, np.float64).reshape(-1, 1, 3)
        p, _ = cv2.projectPoints(w, np.asarray(self.rvec, np.float64), np.asarray(self.tvec, np.float64),
                                 self._K(image_size), self.dist)
        return p.reshape(-1, 2)

    def mm_per_px(self, z_mm: float, image_size=None) -> float:
        """Scale at the picture centre on the plane z."""
        w, h = image_size or self.image_size
        xy = self.to_plane([[w / 2, h / 2], [w / 2 + 50, h / 2]], z_mm, image_size)
        return float(np.linalg.norm(xy[1] - xy[0]) / 50.0)

    def placed_like(self, rvec, tvec, **info) -> "CameraModel":
        return CameraModel(self.K, self.dist, self.image_size, np.asarray(rvec, float).ravel(),
                           np.asarray(tvec, float).ravel(), {**self.info, **info})

    # -------------------------------------------------------------- file
    def save(self, path: Path = DEFAULT_PATH) -> Path:
        path = Path(path).expanduser()
        path.parent.mkdir(parents=True, exist_ok=True)
        f = lambda a: [float(v) for v in np.asarray(a).ravel()]
        data = {"created": time.strftime("%Y-%m-%d %H:%M:%S"),
                "image_width": int(self.image_size[0]), "image_height": int(self.image_size[1]),
                "K": [f(r) for r in self.K], "dist": f(self.dist),
                "rvec": None if self.rvec is None else f(self.rvec),
                "tvec": None if self.tvec is None else f(self.tvec)}
        if self.placed:
            data["camera_position_mm"] = [round(v, 1) for v in f(self.centre)]
        data.update(self.info)
        path.write_text(yaml.safe_dump(data, sort_keys=False))
        return path

    @classmethod
    def load(cls, path: Path = DEFAULT_PATH) -> "CameraModel":
        d = yaml.safe_load(Path(path).expanduser().read_text())
        known = ("created", "image_width", "image_height", "K", "dist", "rvec", "tvec", "camera_position_mm")
        arr = lambda k: None if d.get(k) is None else np.array(d[k], np.float64)
        return cls(arr("K"), arr("dist"), (d["image_width"], d["image_height"]), arr("rvec"), arr("tvec"),
                   {k: v for k, v in d.items() if k not in known})
