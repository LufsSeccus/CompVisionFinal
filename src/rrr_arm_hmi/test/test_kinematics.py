"""IK/FK round trip and protocol parsing (no ROS graph needed)."""
import itertools

from rrr_arm_hmi import kinematics as K
from rrr_arm_hmi import protocol as P


def test_ik_roundtrip_elbow_up_range():
    # The controller uses the elbow-up solution only (j3 >= 0); every such
    # pose inside the joint limits must be solved exactly.
    rng = [v * 15.0 for v in range(-6, 7)]
    for j1, j2, j3 in itertools.product(rng, rng, [v for v in rng if v >= 0]):
        p = K.forward(K.Joints(j1, j2, j3))
        q, why = K.inverse(*p)
        assert q is not None, (j1, j2, j3, why)
        p2 = K.forward(q)
        assert max(abs(a - b) for a, b in zip(p, p2)) < 1e-6


def test_unreachable():
    q, why = K.inverse(500, 0, 0)
    assert q is None and why == "out of reach"


def test_status_parse():
    t = P.parse_status('{"state":"IDLE","fault":"NONE","tgt":[1,2,3],"prog":0.5}', (1, 2, 3), (4, 5, 6))
    assert t.state == "IDLE" and t.progress == 0.5 and t.pos == (1, 2, 3) and t.q == (4, 5, 6)
    assert P.parse_status("garbage", (0, 0, 0), (0, 0, 0)) is None


def test_ack_parse():
    a = P.parse_ack('{"cmd":"MOVE","ok":false,"code":"UNREACHABLE","msg":"target out of reach"}')
    assert a.cmd == "MOVE" and not a.ok and a.code == "UNREACHABLE"
