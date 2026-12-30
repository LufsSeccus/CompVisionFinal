"""IK/FK round trip and protocol parsing (no ROS graph needed)."""
import itertools

from rrr_arm_hmi import kinematics as K
from rrr_arm_hmi import protocol as P


def test_ik_roundtrip_elbow_up_range():
    # The controller uses the elbow-up solution only (j3 >= 0); every such
    # pose inside the joint limits must be solved exactly.
    from rrr_arm_hmi import config as C
    rngs = [[lo + k * 15.0 for k in range(int((hi - lo) // 15) + 1)] for lo, hi in C.JOINT_LIMITS]
    for j1, j2, j3 in itertools.product(*rngs):
        if j3 < 10:
            continue     # (nearly) stretched: two poses reach the same tip, and IK may give the other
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


def test_cylindrical_jog():
    import math
    from rrr_arm_hmi import config as C
    p = (100.0, 0.0, 50.0)
    assert K.cylindrical_delta(p, dr=5) == (5.0, 0.0, 0.0)
    assert K.cylindrical_delta(p, dh=-2) == (0.0, 0.0, -2.0)
    dx, dy, dz = K.cylindrical_delta(p, dtheta_deg=2)
    r, th, _ = K.to_cylindrical(p[0] + dx, p[1] + dy, p[2] + dz)
    assert abs(r - 100) < 1e-9 and abs(th - 2) < 1e-9         # radius kept, turned by 2 deg
    big = K.cylindrical_delta((140.0, 0.0, 20.0), dtheta_deg=10)  # 24 mm of chord: scaled down
    assert max(abs(v) for v in big) <= C.JOG_MAX_STEP_MM + 1e-9
    assert K.cylindrical_delta((1.0, 1.0, 200.0), dr=1) is None


def test_home_tip_position():
    # forearm horizontal at HOME: 40 + 42 + 75 cos30 + 20 on top = 167 mm; out 75 sin30 + 138
    x, y, z = K.forward(K.Joints(0, 30, 60))
    assert abs(x - 175.5) < 0.01 and y == 0 and abs(z - 166.95) < 0.01


def test_drawn_arm_ends_at_the_tip():
    for q in (K.Joints(0, 30, 60), K.Joints(-40, 70, 95), K.Joints(25, 10, 5)):
        assert max(abs(a - b) for a, b in zip(K.chain_points(q)[-1], K.forward(q))) < 1e-9
