"""Automatic camera calibration: the plan, without Qt or ROS (widgets/calib_dialog.py runs it).

The arm carries one labelled block to a grid of points. At each it puts the block down, turns
aside so the camera has a free view, the camera measures where the label is, and the arm fetches
the block again. Each point gives a pair (pixel, position the arm reports)."""
from __future__ import annotations

import math
from dataclasses import dataclass

from . import config as C
from . import kinematics as K
from .pick_sequence import HOVER_Z, Step

RADII = (128.0, 155.0, 185.0)       # mm from the base axis (pick reach 124-193 since the forearm is 78)
ANGLES = (-25.0, 0.0, 25.0)         # deg, + = left
ASIDE_DEG, ASIDE_R, ASIDE_Z = 55.0, 170.0, 90.0      # where the arm waits while the camera looks (J1 limit 57)
MIN_POINTS = 6
GOOD_MM = 5.0                       # left-out error that is good enough for 20 mm blocks


@dataclass
class Look:
    """Let the camera measure the block at points[index]."""
    index: int


def xy(r, deg):
    return round(r * math.cos(math.radians(deg)), 1), round(r * math.sin(math.radians(deg)), 1)


def grid() -> list[tuple]:
    """The points, in an order that keeps the ways short."""
    out = []
    for i, a in enumerate(ANGLES):
        out += [xy(r, a) for r in (RADII if i % 2 == 0 else RADII[::-1])]
    return out


START = xy(RADII[1], 0.0)


def fetch(grip_z: float) -> list[Step]:
    """To the place where the block is handed over, jaws open."""
    return [Step("Open the gripper", grip=C.GRIP_OPEN),
            Step("Go to the start position", tip=(*START, HOVER_Z), straight=False),
            Step("Go down", tip=(*START, grip_z))]


def tour(points, grip_z: float, grip_close: float) -> list:
    """Steps and looks for all points, starting with the block held at START."""
    out, here = [], START
    for i, p in enumerate(points):
        n = f"point {i + 1} of {len(points)}"
        side = -1.0 if p[1] > 0 else 1.0                 # wait on the other side of the block
        out += [Step(f"Lift the block ({n})", tip=(*here, HOVER_Z)),
                Step(f"Carry it to {n}", tip=(*p, HOVER_Z), straight=False),
                Step(f"Put it down ({n})", tip=(*p, grip_z + 1.0)),
                Step("Let go", grip=C.GRIP_OPEN),
                Step("Go up", tip=(*p, HOVER_Z)),
                Step("Move out of the picture", tip=(*xy(ASIDE_R, side * ASIDE_DEG), ASIDE_Z), straight=False),
                Look(i)]
        if i + 1 < len(points):
            out += [Step("Back to the block", tip=(*p, HOVER_Z), straight=False),
                    Step("Go down", tip=(*p, grip_z)),
                    Step("Take the block", grip=grip_close)]
        here = p
    return out


def lowest_on_the_way(items, start_q) -> tuple[float, str]:
    """Check the whole plan: (lowest tip height during travelling moves, '' or what cannot be
    reached)."""
    q, low = start_q, 1e9
    for s in items:
        if not isinstance(s, Step) or s.tip is None:
            continue
        goal, why = K.inverse(*s.tip)
        if goal is None:
            return low, f"{s.text}: {why}"
        a, b = K.forward(q), s.tip
        for i in range(1, 31):
            if s.straight:
                p = [u + (v - u) * i / 30 for u, v in zip(a, b)]
                if K.inverse(*p)[0] is None:
                    return low, f"{s.text}: leaves the arm's range on the way"
            else:
                m = K.Joints(*[u + (v - u) * i / 30 for u, v in zip((q.j1, q.j2, q.j3), (goal.j1, goal.j2, goal.j3))])
                low = min(low, K.forward(m)[2])
        q = goal
    return low, ""
