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
    for r in range(105, 186, 10):
        steps = S.build(r, 0, C.GRIP_Z, 50)
        assert S.unreachable(steps) == ""
        at = None
        for s in (s for s in steps if s.tip):
            if s.straight:
                for i in range(21):
                    p = [a + (b - a) * i / 20 for a, b in zip(at, s.tip)]
                    assert K.inverse(*p)[0] is not None, (r, s.text, p)
            at = s.tip
