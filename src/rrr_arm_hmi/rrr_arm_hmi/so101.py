"""SO-101 arm (Hugging Face / TheRobotStudio, 5 joints + gripper): kinematics and units. No ROS.

Geometry comes from the official URDF (SO-ARM100 repo, Simulation/SO101/so101_new_calib.urdf):
its joint angles are lerobot's calibrated degrees (0 = the "L" pose held at the calibration's
"middle" step). Its `gripper_frame_link` lies on the FIXED jaw's inner face (the SO-101 closes one
moving jaw against a fixed one; from the meshes: fixed jaw x 0..+17 mm, moving jaw x -16..-80 mm
in that frame). The point used here (TCP) is 10 mm towards the moving jaw: the middle of a 20 mm
block held between them. Centring the URDF point on a block put the fixed jaw on top of it.

Frame used by the rest of the project (the same as for the old arm): mm, origin on the table
straight under the base's turning axis (shoulder_pan), x ahead (shoulder_pan = 0), y to the
arm's left, z up. The URDF's base_link sits on the table, its turning axis PAN_X ahead of it.

Inverse kinematics (damped least squares on a numeric Jacobian): reach the position; among the
ways to do that, prefer the gripper pointing straight down (a softer second goal). If pointing
down is impossible there, the position still wins.
"""
from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
GRIPPER = "gripper"
TIP = "gripper_frame_link"
URDF = Path(__file__).parent / "data" / "so101_new_calib.urdf"   # TheRobotStudio SO-ARM100, Apache-2.0
CALIBRATION = Path.home() / ".cache/huggingface/lerobot/calibration/robots/so_follower/so101_arm.json"
LIMIT_MARGIN = 6.0                # deg: IK keeps joints this far inside their limits. At the limit the
                                  # servo (lerobot writes the range into it) stops it, it sags under the
                                  # arm's weight and never gets within the 2 mm the pick test checks.
TCP = (-10.0, 0.0, 0.0)           # mm in gripper_frame_link: middle of a 20 mm block between the jaws
RAW_MAX = 4095
CENTRE = 2047                     # raw position of the calibration's "middle" (L) pose: lerobot-calibrate
                                  # writes the homing offset so that pose reads half a turn. The URDF's 0.


def _rpy(r, p, y) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_angle(axis, a) -> np.ndarray:
    x, y, z = np.asarray(axis, float) / np.linalg.norm(axis)
    c, s, C = math.cos(a), math.sin(a), 1 - math.cos(a)
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


@dataclass
class _Joint:
    name: str
    T: np.ndarray                  # parent -> joint frame at angle 0 (4x4, metres)
    axis: np.ndarray | None        # None = fixed


def load_chain(urdf: Path = URDF, tip: str = TIP) -> list:
    """The joints from base_link to `tip`, in order."""
    root = ET.parse(urdf).getroot()
    by_child = {}
    for j in root.findall("joint"):
        o = j.find("origin")
        xyz = [float(v) for v in (o.get("xyz", "0 0 0").split() if o is not None else (0, 0, 0))]
        rpy = [float(v) for v in (o.get("rpy", "0 0 0").split() if o is not None else (0, 0, 0))]
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = _rpy(*rpy), xyz
        ax = j.find("axis")
        axis = None if j.get("type") == "fixed" or ax is None else np.array([float(v) for v in ax.get("xyz").split()])
        by_child[j.find("child").get("link")] = (j.find("parent").get("link"), _Joint(j.get("name"), T, axis))
    chain, link = [], tip
    while link in by_child:
        parent, jt = by_child[link]
        chain.append(jt)
        link = parent
    return chain[::-1]


@dataclass
class Arm:
    chain: list = field(default_factory=load_chain)
    limits: dict = field(default_factory=dict)       # joint -> (lo, hi) deg; from the calibration
    base_z: float = 0.0                              # base_link above the table, mm
    tcp: tuple = TCP                                 # working point in gripper_frame_link, mm

    def __post_init__(self):
        moving = [j.name for j in self.chain if j.axis is not None]
        assert tuple(moving) == JOINTS, moving
        pan = next(j for j in self.chain if j.name == "shoulder_pan")
        self.pan_x = float(pan.T[0, 3]) * 1000.0           # turning axis ahead of base_link, mm

    # ---------------------------------------------------------------- forward
    def pose(self, q_deg) -> np.ndarray:
        """4x4 of the grasp point in the project frame (mm)."""
        T, k = np.eye(4), 0
        for j in self.chain:
            T = T @ j.T
            if j.axis is not None:
                R = np.eye(4)
                R[:3, :3] = _axis_angle(j.axis, math.radians(q_deg[k]))
                T = T @ R
                k += 1
        T = T.copy()
        T[:3, 3] = T[:3, 3] * 1000.0 + T[:3, :3] @ np.asarray(self.tcp, float) + (-self.pan_x, 0.0, self.base_z)
        return T

    def forward(self, q_deg) -> tuple:
        return tuple(float(v) for v in self.pose(q_deg)[:3, 3])

    # ---------------------------------------------------------------- inverse
    def _clip(self, q):
        for i, n in enumerate(JOINTS):
            if n in self.limits:
                lo, hi = self.limits[n]
                q[i] = min(max(q[i], lo + LIMIT_MARGIN), hi - LIMIT_MARGIN)
        return q

    def inverse(self, xyz, seed=None, down: bool = True, iters: int = 200):
        """Joint angles (deg, 5) that put the grasp point at xyz (mm), or None if out of reach.
        down: prefer the gripper pointing straight down (soft); position always comes first."""
        target = np.asarray(xyz, float)
        tries = [seed] if seed is not None else []
        tries += [[math.degrees(math.atan2(target[1], target[0])), s, e, w, 0.0]
                  for s, e, w in ((-30, 30, 60), (20, -20, 80), (-60, 60, 40))]
        if seed is not None:                    # next step of a path: stay on the same branch, fast
            q = self._solve(target, np.array(seed, float), down, iters)
            if float(np.linalg.norm(np.asarray(self.forward(q)) - target)) < 1.0:
                return [float(v) for v in q]
        best = None
        for q0 in tries:
            for want_down in ((True, False) if down else (False,)):
                q = self._solve(target, np.array(q0, float), want_down, iters)
                err = float(np.linalg.norm(np.asarray(self.forward(q)) - target))
                tilt = self.tilt_deg(q)
                score = err + (0.02 * tilt if want_down else 0.5 * tilt * 0)
                if err < 1.0 and (best is None or score < best[0]):
                    best = (score, q)
                if err < 1.0 and want_down and tilt < 10:
                    return [float(v) for v in q]
        return None if best is None else [float(v) for v in best[1]]

    def tilt_deg(self, q) -> float:
        """How far the gripper's approach axis is from pointing straight down."""
        a = self.pose(q)[:3, 2]                         # approach axis of gripper_frame_link: its z
        return math.degrees(math.acos(max(-1.0, min(1.0, -a[2]))))

    def _residual(self, q, target, want_down):
        """Position error (mm), then - if wanted - the approach axis' error from straight down,
        weighted 20 mm per unit: a softer goal than the position."""
        T = self.pose(q)
        r = list(T[:3, 3] - target)
        if want_down:
            r += list(20.0 * (T[:3, 2] - (0.0, 0.0, -1.0)))
        return np.array(r)

    def _solve(self, target, q, want_down, iters):
        """Levenberg-Marquardt. Stops when the position is reached and the down-goal no longer
        improves, or when no step helps any more (that is as close as these joints get)."""
        q = self._clip(q.copy())
        lam, r = 1.0, self._residual(q, target, want_down)
        cost = float(r @ r)
        for _ in range(iters):
            J = np.zeros((len(r), 5))
            for i in range(5):
                dq = np.zeros(5)
                dq[i] = 0.1
                J[:, i] = (self._residual(q + dq, target, want_down) - r) / 0.1
            step = -np.linalg.solve(J.T @ J + lam * np.eye(5), J.T @ r)
            q_new = self._clip(q + np.clip(step, -10, 10))
            r_new = self._residual(q_new, target, want_down)
            c_new = float(r_new @ r_new)
            if c_new < cost:
                gain = cost - c_new
                q, r, cost, lam = q_new, r_new, c_new, max(lam * 0.3, 1e-4)
                if np.linalg.norm(r[:3]) < 0.1 and gain < max(1e-4, 0.01 * cost):
                    break                                       # there, and the down-goal barely moves
            else:
                lam *= 5.0
                if lam > 1e5:                                   # no step helps: converged
                    break
        return q


# -------------------------------------------------------------------- units (lerobot calibration)
@dataclass
class Calibration:
    """lerobot's calibration file: per motor id, range_min/max (raw, after the homing offset that
    lerobot-calibrate wrote into the servo; it also writes them into the servo as hard limits).

    0 deg is CENTRE, the pose held at "move to the middle" = the URDF's zero. lerobot's own degree
    mode uses the middle of the recorded range instead, which is the same only if a joint was moved
    equally far both ways: the wrist was 32 deg off that way, the shoulder 46 deg after one run."""
    motors: dict

    @classmethod
    def load(cls, path: Path = CALIBRATION) -> "Calibration":
        return cls(json.loads(Path(path).read_text()))

    def ids(self) -> dict:
        return {n: int(m["id"]) for n, m in self.motors.items()}

    def to_deg(self, name, raw) -> float:
        return (raw - CENTRE) * 360.0 / RAW_MAX

    def to_raw(self, name, deg) -> int:
        m = self.motors[name]
        raw = deg * RAW_MAX / 360.0 + CENTRE
        return int(round(min(max(raw, m["range_min"]), m["range_max"])))

    def grip_pct(self, raw) -> float:
        m = self.motors[GRIPPER]
        return 100.0 * (raw - m["range_min"]) / (m["range_max"] - m["range_min"])

    def grip_raw(self, pct) -> int:
        m = self.motors[GRIPPER]
        return int(round(m["range_min"] + min(max(pct, 0.0), 100.0) / 100.0 * (m["range_max"] - m["range_min"])))

    def limits(self) -> dict:
        """Joint ranges in degrees from the middle pose (not symmetric: as recorded)."""
        return {n: ((self.motors[n]["range_min"] - CENTRE) * 360.0 / RAW_MAX,
                    (self.motors[n]["range_max"] - CENTRE) * 360.0 / RAW_MAX) for n in JOINTS}
