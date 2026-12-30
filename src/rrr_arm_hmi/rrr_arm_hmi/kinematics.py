"""Forward / inverse kinematics of the RRR arm (mirror of firmware Kinematics.cpp).

Used by the HMI to draw the arm and to pre-check operator targets, and by the
simulator. The firmware stays the authority: it re-checks every command.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from . import config as C


@dataclass
class Joints:
    j1: float = 0.0
    j2: float = 0.0
    j3: float = 0.0


# Straight link elbow -> jaw tips and its angle from the forearm (see Kinematics.hpp)
A3E, E3 = math.hypot(C.LINK_A3, C.TOOL_RISE), -math.atan2(C.TOOL_RISE, C.LINK_A3)


def forward(q: Joints, d1=C.LINK_D1, a2=C.LINK_A2):
    """Returns (x, y, z) of the TCP."""
    t1, t2, t3 = (math.radians(v) for v in (q.j1, q.j2, q.j3))
    r = a2 * math.sin(t2) + A3E * math.sin(t2 + t3 + E3)
    return (r * math.cos(t1), r * math.sin(t1), d1 + a2 * math.cos(t2) + A3E * math.cos(t2 + t3 + E3))


def chain_points(q: Joints, d1=C.LINK_D1, a2=C.LINK_A2):
    """Base, shoulder, elbow, gripper mount, jaws' inner end, jaw tips as (x, y, z), for drawing."""
    t1, t2, t3 = (math.radians(v) for v in (q.j1, q.j2, q.j3))
    a = t2 + t3                                       # forearm direction, from vertical
    r_e, z_e = a2 * math.sin(t2), d1 + a2 * math.cos(t2)

    def on_forearm(along, rise):
        return (r_e + along * math.sin(a) - rise * math.cos(a),
                z_e + along * math.cos(a) + rise * math.sin(a))

    rz = [(0.0, 0.0), (0.0, d1), (r_e, z_e), on_forearm(C.FOREARM, 0.0),
          on_forearm(C.FOREARM, C.TOOL_RISE), on_forearm(C.LINK_A3, C.TOOL_RISE)]
    return [(r * math.cos(t1), r * math.sin(t1), z) for r, z in rz]


def _within(q: Joints) -> bool:
    return all(lo - 1e-6 <= v <= hi + 1e-6 for v, (lo, hi) in zip((q.j1, q.j2, q.j3), C.JOINT_LIMITS))


def _planar(t1, r, z, d1, a2, a3):
    zp = z - d1
    d_sq = r * r + zp * zp
    d = math.sqrt(d_sq)
    if d > a2 + a3 + 1e-6 or d < abs(a2 - a3) - 1e-6:
        return None, "out of reach"
    cos_phi3 = max(-1.0, min(1.0, (a2 * a2 + a3 * a3 - d_sq) / (2 * a2 * a3)))
    t3 = math.pi - math.acos(cos_phi3)
    alpha = math.atan2(r, zp)
    if alpha < -math.pi / 2:        # below and behind the shoulder: +184 deg, not -176
        alpha += 2 * math.pi
    beta = 0.0 if d < 1e-6 else math.acos(max(-1.0, min(1.0, (a2 * a2 + d_sq - a3 * a3) / (2 * a2 * d))))
    q = Joints(math.degrees(t1), math.degrees(alpha - beta), math.degrees(t3 - E3))
    return (q, "ok") if _within(q) else (None, "joint limit")


def inverse(x, y, z, d1=C.LINK_D1, a2=C.LINK_A2, a3=A3E):
    """Elbow-up IK. Returns (Joints, "ok") or (None, reason)."""
    rh = math.hypot(x, y)
    yaw = 0.0 if rh < 1e-3 else math.atan2(y, x)
    q, why = _planar(yaw, rh, z, d1, a2, a3)
    if q is None and rh >= 1e-3:
        back = yaw - math.pi if yaw > 0 else yaw + math.pi
        q2, _ = _planar(back, -rh, z, d1, a2, a3)
        if q2 is not None:
            return q2, "ok"
    return q, why


def to_cylindrical(x, y, z):
    """(r, theta_deg, h): distance from the base axis, base angle (0 = +x, + towards +y), height."""
    return math.hypot(x, y), math.degrees(math.atan2(y, x)), z


def cylindrical_delta(pos, dr=0.0, dtheta_deg=0.0, dh=0.0, max_step=C.JOG_MAX_STEP_MM,
                      keep_r=None):
    """Cartesian jog (dx, dy, dz) that moves the tip at pos by dr (mm, outwards), dtheta (deg,
    about the base axis) and dh (mm, up). Rotation steps are scaled down so no axis exceeds
    max_step (the firmware refuses bigger jogs). keep_r: radius to steer back to (held θ jog:
    the arm follows chords, which would otherwise creep outwards). Returns None on the base axis (r ~ 0), where
    the direction of r and theta is undefined."""
    x, y, z = pos
    r, th, _ = to_cylindrical(x, y, z)
    if r < 5.0:
        return None
    t1 = math.radians(th + dtheta_deg)
    r1 = (keep_r if keep_r is not None else r) + dr
    d = (r1 * math.cos(t1) - x, r1 * math.sin(t1) - y, dh)
    worst = max(abs(v) for v in d)
    if worst > max_step:
        d = tuple(v * max_step / worst for v in d)
    return d


# --------------------------------------------------------------------- SO-101 (arm:=so101)
if C.ARM == "so101":
    from . import so101 as _S

    _arm = None
    _cache: dict = {}

    def _so101():
        global _arm
        if _arm is None:
            try:
                limits = _S.Calibration.load().limits()
            except (OSError, ValueError):
                limits = {}
            _arm = _S.Arm(limits=limits)
        return _arm

    def inverse(x, y, z, *_, **__):                                  # noqa: F811
        """SO-101: (Joints(pan, lift, elbow), "ok") or (None, reason); the wrist is chosen by
        so101.Arm.inverse (gripper down where it can be). Cached: the dialogs ask often."""
        key = (round(x, 1), round(y, 1), round(z, 1))
        if key not in _cache:
            q = _so101().inverse((x, y, z))
            _cache[key] = (Joints(*q[:3]), "ok") if q is not None else (None, "out of reach")
            if len(_cache) > 2000:
                _cache.clear()
        return _cache[key]

    def forward(q: Joints, *_, **__):                                # noqa: F811
        """SO-101 with only 3 joints known: the wrist at 60 deg, straight roll (for drawing)."""
        return _so101().forward([q.j1, q.j2, q.j3, 60.0, 0.0])
