"""Arm check with the gripper's bolt heads: how far is the arm really from where its forward
kinematics (FK) says? No Qt, no ROS (widgets/arm_check_dialog.py runs it).

The reference point ("ref") is the midpoint of the two Phillips bolt heads that hold the jaws
(config.BOLT_GAP apart, side by side across the gripper; rrr_vision/bolts.py finds them). The arm
visits a set of joint poses. At each, the camera finds both heads near where FK and the camera
model put them. With the camera model (lens + camera position from the ArUco paper on the table,
NOT from the arm) the midpoint pixel is a ray; where that ray crosses the height FK gives for the
point is where the camera says it is. The difference to FK's (x, y) is the arm's error there.

Why the height of FK: a top camera sees sideways errors well, but an error in height moves the
point along the ray, which hardly changes the pixel. So height errors are mostly invisible here
(they show as a small sideways shift away from the picture centre) - use the touch test for z.

From all poses, fit_arm() finds the joint offsets and link lengths that explain the errors best
(kinematic calibration). The camera can also be placed from the arm instead (camera_from_arm):
then the camera and arm agree by construction, which is what picking needs, but the errors that
look like a moved camera (e.g. a J1 offset) disappear from the check.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from . import config as C
from . import kinematics as K

J1S = (-30.0, -10.0, 10.0, 30.0)
J2S = tuple(float(v) for v in range(20, 96, 5))
J3S = tuple(float(v) for v in range(20, 151, 5))
PER_J1 = 6                   # poses per base angle
REF_Z = (35.0, 170.0)        # reference point heights used
TILT_MAX = 40.0              # forearm this far from horizontal at most: the bolt heads must face the camera
TIPS_ABOVE = 25.0            # jaw tips stay this high (blocks may stand around)
GOOD_MM = 3.0


@dataclass
class Arm:
    """The numbers FK uses; the fit changes them."""
    dj: tuple = (0.0, 0.0, 0.0)            # joint offsets added to the reported angles, deg
    d1: float = C.LINK_D1
    a2: float = C.LINK_A2
    along: float = C.MARKER_ALONG
    rise: float = C.MARKER_RISE


def ref_fk(q, arm: Arm = Arm()) -> tuple:
    """Reference point (bolt midpoint) (x, y, z) for reported joint angles q (deg)."""
    t1, t2, t3 = (math.radians(v + d) for v, d in zip(q, arm.dj))
    a = t2 + t3                                  # forearm direction from vertical
    r = arm.a2 * math.sin(t2) + arm.along * math.sin(a) - arm.rise * math.cos(a)
    z = arm.d1 + arm.a2 * math.cos(t2) + arm.along * math.cos(a) + arm.rise * math.sin(a)
    return r * math.cos(t1), r * math.sin(t1), z


def shifted(q, shift=(0.0, 0.0), arm: Arm = Arm()) -> tuple:
    """Reference point moved by shift = (outwards, to the arm's left) mm: where the camera found
    it at a nearby pose. FK errors are smooth, so this predicts the next pose much better."""
    x, y, z = ref_fk(q, arm)
    t1 = math.radians(q[0] + arm.dj[0])
    c, s = math.cos(t1), math.sin(t1)
    return x + shift[0] * c - shift[1] * s, y + shift[0] * s + shift[1] * c, z


def offset_of(q, uv, frame, cam, arm: Arm = Arm()) -> tuple:
    """(outwards, to the left) mm from FK's reference point to where the camera sees it."""
    x, y, z = ref_fk(q, arm)
    cx, cy = cam.to_plane([uv], z, frame)[0]
    t1 = math.radians(q[0] + arm.dj[0])
    c, s = math.cos(t1), math.sin(t1)
    return float((cx - x) * c + (cy - y) * s), float(-(cx - x) * s + (cy - y) * c)


def bolts_fk(q, arm: Arm = Arm(), shift=(0.0, 0.0)) -> tuple:
    """The two bolt heads (x, y, z) each: half the gap to either side of the arm's plane."""
    x, y, z = shifted(q, shift, arm)
    t1 = math.radians(q[0] + arm.dj[0])
    dx, dy = -math.sin(t1) * C.BOLT_GAP / 2, math.cos(t1) * C.BOLT_GAP / 2
    return (x - dx, y - dy, z), (x + dx, y + dy, z)


def forearm_tilt(q) -> float:
    """Degrees the forearm points away from horizontal."""
    return abs(q[1] + q[2] - 90.0)


def poses() -> list[tuple]:
    """Joint poses to visit: per base angle, PER_J1 poses spread over reach and height, the bolt
    heads facing up, the jaw tips clear of the table. Ordered so the arm sweeps back and forth."""
    out = []
    for n, j1 in enumerate(J1S):
        cands = []
        for j2 in J2S:
            for j3 in J3S:
                q = (j1, j2, j3)
                if not all(lo <= v <= hi for v, (lo, hi) in zip(q, C.JOINT_LIMITS)):
                    continue
                x, y, z = ref_fk(q)
                tips = K.forward(K.Joints(*q))[2]
                if forearm_tilt(q) <= TILT_MAX and REF_Z[0] <= z <= REF_Z[1] and tips >= TIPS_ABOVE:
                    cands.append((math.hypot(x, y), z, q))
        if not cands:
            continue
        cands.sort()                                         # near to far
        # spread over the reach; each base angle takes other poses (more variety for the fit)
        m = len(cands)
        shift = n / len(J1S) / max(1, PER_J1 - 1)
        pick = [cands[min(m - 1, round((i / max(1, PER_J1 - 1) * (1 - 1 / PER_J1) + shift) * (m - 1)))]
                for i in range(min(PER_J1, m))]
        qs = [c[2] for c in pick]
        out += qs if n % 2 == 0 else qs[::-1]
    return out


@dataclass
class Sample:
    q: tuple                 # reported joint angles, deg
    uv: tuple                # bolt midpoint, px
    frame: tuple             # picture size the pixel belongs to


def errors(samples, cam, arm: Arm = Arm()) -> np.ndarray:
    """N x 2: camera's (x, y) minus FK's (x, y) at FK's height, mm."""
    out = []
    for s in samples:
        x, y, z = ref_fk(s.q, arm)
        cx, cy = cam.to_plane([s.uv], z, s.frame)[0]
        out.append((cx - x, cy - y))
    return np.array(out).reshape(-1, 2)


def summary(e: np.ndarray) -> dict:
    d = np.linalg.norm(e, axis=1)
    return {"rms": float(np.sqrt(np.mean(d ** 2))), "max": float(d.max()),
            "mean_xy": [float(v) for v in e.mean(0)]}


FIT_NAMES = ("J1 offset", "J2 offset", "J3 offset", "upper arm", "J3 to bolts")
FIT_UNITS = ("°", "°", "°", "mm", "mm")
PRIOR = (5.0, 5.0, 5.0, 5.0, 5.0)        # keeps poorly seen numbers near the measured ones


@dataclass
class Fit:
    arm: Arm
    before: dict
    after: dict
    change: list = field(default_factory=list)        # [(name, value, ±, unit)]


def fit_arm(samples, cam, free=(True, True, True, True, True)) -> Fit:
    """Joint offsets / link lengths that make FK agree with the camera best (least squares on
    the sideways errors, gently pulled towards the measured values)."""
    from scipy.optimize import least_squares
    free = np.array(free, bool)
    base = Arm()

    def arm_of(p):
        v = np.zeros(5)
        v[free] = p
        return Arm(dj=tuple(v[:3]), a2=base.a2 + v[3], along=base.along + v[4])

    def res(p):
        return np.r_[errors(samples, cam, arm_of(p)).ravel(), p / np.array(PRIOR)[free]]

    r = least_squares(res, np.zeros(free.sum()), x_scale=1.0)
    J = r.jac[:-free.sum()] if free.sum() else r.jac
    n, k = 2 * len(samples), free.sum()
    sigma2 = float(np.sum(r.fun[:n] ** 2) / max(1, n - k))
    try:
        std = np.sqrt(np.diag(np.linalg.inv(J.T @ J + np.diag(1 / np.array(PRIOR)[free] ** 2))) * sigma2)
    except np.linalg.LinAlgError:
        std = np.full(k, np.nan)
    arm = arm_of(r.x)
    names = [(nm, u) for nm, u, f in zip(FIT_NAMES, FIT_UNITS, free) if f]
    return Fit(arm, summary(errors(samples, cam)), summary(errors(samples, cam, arm)),
               [(nm, float(v), float(s), u) for (nm, u), v, s in zip(names, r.x, std)])


def camera_from_arm(samples, cam, arm: Arm = Arm()):
    """Camera position from the bolt poses (the arm as the measuring tool): (camera model,
    reprojection rms px). Pixels are scaled to the lens's picture size first."""
    from rrr_vision.camera_model import pose_from_points
    w, h = cam.image_size
    xyz = [ref_fk(s.q, arm) for s in samples]
    uv = [(s.uv[0] * w / s.frame[0], s.uv[1] * h / s.frame[1]) for s in samples]
    guess = (np.asarray(cam.rvec, float), np.asarray(cam.tvec, float)) if cam.placed else None
    rv, tv, rms = pose_from_points(cam.K, cam.dist, xyz, uv, guess)
    return cam.placed_like(rv, tv), rms
