from rrr_arm_hmi import pick_sequence as S
from rrr_arm_hmi.protocol import Telemetry

UP = S.Step("up", tip=(130, 0, 60))


def test_every_step_reachable_or_explained():
    assert S.unreachable(S.build(130, 20, 10, 60)) == ""
    assert "cannot reach" in S.unreachable(S.build(90, 0, 10, 60))     # no room to travel that close
    assert "cannot reach" in S.unreachable(S.build(230, 0, 10, 60))


def test_move_is_done_only_at_the_target():
    w = S.StepWatch(UP, now=0.0)
    assert w.check(Telemetry(state="IDLE", pos=(100, 0, 60)), 0.1) == "running"    # not started yet
    assert w.check(Telemetry(state="MOVING", pos=(130, 0, 60)), 1.0) == "running"
    assert w.check(Telemetry(state="IDLE", pos=(129.5, 0, 60)), 2.0) == "done"


def test_stopped_move_faults_and_timeout_are_noticed():
    w = S.StepWatch(UP, now=0.0)
    w.check(Telemetry(state="MOVING", pos=(110, 0, 60)), 1.0)
    assert w.check(Telemetry(state="IDLE", pos=(115, 0, 60)), 1.2) == "running"
    assert "stopped" in w.check(Telemetry(state="IDLE", pos=(115, 0, 60)), 3.0)
    assert "ESTOP" in S.StepWatch(UP, now=0.0).check(Telemetry(state="ESTOP"), 0.1)
    w = S.StepWatch(UP, now=0.0)
    assert "too long" in w.check(Telemetry(state="MOVING", pos=(0, 0, 0)), 16.0)


def test_gripper_step():
    w = S.StepWatch(S.Step("close", grip=60), now=0.0)
    assert w.check(Telemetry(state="IDLE", grip=90), 1.0) == "running"
    assert w.check(Telemetry(state="IDLE", grip=60), 1.2) == "done"


def test_jaw_misalignment():
    assert S.jaw_misalignment(100, 0, 0) == 0 and S.jaw_misalignment(100, 0, 88) == 2
    assert S.jaw_misalignment(100, 100, 0) == 45


def test_straight_steps_stay_in_reach():
    """Every straight step must be reachable all the way, not only at its end."""
    from rrr_arm_hmi import config as C, kinematics as K
    for r in range(125, 194, 10):            # pick reach 124-193 mm (J2 >= 25, forearm 78)
        steps = S.build(r, 0, C.GRIP_Z, 50)
        assert S.unreachable(steps) == ""
        at = None
        for s in (s for s in steps if s.tip):
            if s.straight:
                for i in range(21):
                    p = [a + (b - a) * i / 20 for a, b in zip(at, s.tip)]
                    assert K.inverse(*p)[0] is not None, (r, s.text, p)
            at = s.tip


def test_line_up_steps_and_shift():
    from rrr_arm_hmi import config as C
    steps = S.build(150, 0, C.GRIP_Z, 50, look=True)
    looks = [i for i, s in enumerate(steps) if s.look]
    assert len(looks) == 2 and steps[looks[0] - 1].tip[2] == S.HOVER_Z
    assert S.unreachable(steps) == ""
    S.shift(steps, looks[0] - 1, -3.0, 2.0)
    assert all(s.tip[:2] == (147.0, 2.0) for s in steps[looks[0] - 1:] if s.tip)
    assert S.build(150, 0, C.GRIP_Z, 50)[2].text.startswith("Go down to the block")


def test_jaw_error_from_the_marks():
    """A camera that sees the marks 5 mm further out than FK: the jaws are 5 mm out too."""
    import cv2
    import numpy as np
    from rrr_arm_hmi import arm_check as A
    from rrr_vision.camera_model import CameraModel
    R = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1]], float)
    cam = CameraModel(np.array([[1000.0, 0, 640], [0, 1000.0, 360], [0, 0, 1]]), np.zeros(4), (1280, 720),
                      cv2.Rodrigues(R)[0].ravel(), -R @ np.array([120.0, 0.0, 350.0]))
    q = (20.0, 50.0, 60.0)
    x, y, z = A.ref_fk(q)
    t = np.radians(20.0)
    uv = cam.to_px([(x + 5 * np.cos(t), y + 5 * np.sin(t), z)])[0]
    ex, ey = S.jaw_error(q, tuple(uv), (1280, 720), cam, (150 * np.cos(t), 150 * np.sin(t)))
    assert abs(ex - 5 * np.cos(t)) < 0.1 and abs(ey - 5 * np.sin(t)) < 0.1
