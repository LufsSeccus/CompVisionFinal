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


def forward(q: Joints, d1=C.LINK_D1, a2=C.LINK_A2, a3=C.LINK_A3):
    """Returns (x, y, z) of the TCP."""
    t1, t2, t3 = (math.radians(v) for v in (q.j1, q.j2, q.j3))
    r = a2 * math.sin(t2) + a3 * math.sin(t2 + t3)
    return (r * math.cos(t1), r * math.sin(t1), d1 + a2 * math.cos(t2) + a3 * math.cos(t2 + t3))


def chain_points(q: Joints, d1=C.LINK_D1, a2=C.LINK_A2, a3=C.LINK_A3):
    """Base, shoulder, elbow, TCP positions as (x, y, z) tuples, for drawing."""
    t1, t2, t3 = (math.radians(v) for v in (q.j1, q.j2, q.j3))
    c1, s1 = math.cos(t1), math.sin(t1)
    r_e = a2 * math.sin(t2)
    z_e = d1 + a2 * math.cos(t2)
    r_t = r_e + a3 * math.sin(t2 + t3)
    z_t = z_e + a3 * math.cos(t2 + t3)
    return [(0.0, 0.0, 0.0), (0.0, 0.0, d1), (r_e * c1, r_e * s1, z_e), (r_t * c1, r_t * s1, z_t)]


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
    beta = 0.0 if d < 1e-6 else math.acos(max(-1.0, min(1.0, (a2 * a2 + d_sq - a3 * a3) / (2 * a2 * d))))
    q = Joints(math.degrees(t1), math.degrees(alpha - beta), math.degrees(t3))
    return (q, "ok") if _within(q) else (None, "joint limit")


def inverse(x, y, z, d1=C.LINK_D1, a2=C.LINK_A2, a3=C.LINK_A3):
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
