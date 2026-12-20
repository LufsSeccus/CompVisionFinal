"""One pick of a block, put back where it was, as a list of steps. No Qt, no ROS: the dialog
(widgets/pick_dialog.py) feeds it telemetry and sends the commands it asks for."""
from __future__ import annotations

import math
import time
from dataclasses import dataclass

from . import config as C
from . import kinematics as K

HOVER_Z = 45.0            # travel height: a carried block (35 mm) clears the others (20 mm)
PLACE_GAP = 2.0           # put the block down this much above the grip height
SPEED = 30.0              # mm/s
NEAR_MM = 2.0
SETTLE_S = 1.5            # standing still this long away from the target = the move was stopped
TIMEOUT_S = 15.0


@dataclass
class Step:
    text: str
    tip: tuple | None = None       # (x, y, z) to move to
    grip: float | None = None      # gripper angle
    straight: bool = True          # straight line; False = turn the joints there directly


def build(x: float, y: float, grip_z: float, grip_close: float) -> list[Step]:
    up, down, put = (x, y, HOVER_Z), (x, y, grip_z), (x, y, grip_z + PLACE_GAP)
    return [
        Step("Open the gripper", grip=C.GRIP_OPEN),
        # a straight line from HOME would leave the shoulder's range on the way to near blocks
        Step(f"Move above the block (h {HOVER_Z:.0f})", tip=up, straight=False),
        Step(f"Go down to the block (h {grip_z:.0f})", tip=down),
        Step(f"Close the gripper ({grip_close:.0f}°)", grip=grip_close),
        Step(f"Lift (h {HOVER_Z:.0f})", tip=up),
        Step(f"Lower it again (h {put[2]:.0f})", tip=put),
        Step("Open the gripper", grip=C.GRIP_OPEN),
        Step(f"Go up (h {HOVER_Z:.0f})", tip=up),
    ]


def unreachable(steps: list[Step]) -> str:
    """'' if every position can be reached, else why not."""
    for s in steps:
        if s.tip and K.inverse(*s.tip)[0] is None:
            return f"cannot reach h {s.tip[2]:.0f} at {math.hypot(*s.tip[:2]):.0f} mm from the base"
    return ""


def jaw_misalignment(x, y, angle_arm) -> float:
    """The jaws close across the base direction (no wrist). Degrees between that and the nearest
    block edge, 0..45."""
    d = (math.degrees(math.atan2(y, x)) - angle_arm) % 90.0
    return min(d, 90.0 - d)


class StepWatch:
    """Tells when a step that was just sent is finished."""

    def __init__(self, step: Step, now: float | None = None):
        self.step = step
        self.t0 = self.still_since = time.monotonic() if now is None else now

    def check(self, t, now: float | None = None) -> str:
        """t: Telemetry. Returns 'running', 'done' or an error text."""
        now = time.monotonic() if now is None else now
        if t.state not in ("IDLE", "MOVING"):
            return f"arm is in {t.state} ({t.fault})"
        if self.step.tip is not None:
            if t.state == "MOVING":
                self.still_since = now
            elif math.dist(t.pos, self.step.tip) < NEAR_MM:
                return "done"
            elif now - self.still_since > SETTLE_S:
                return "the arm stopped before it got there"
        elif abs(t.grip - self.step.grip) < 1.0:
            return "done" if now - self.t0 > 0.5 else "running"
        return "running" if now - self.t0 < TIMEOUT_S else "it took too long"
