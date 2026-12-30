"""SO-101 kinematics (so101.py) against lerobot's placo solver on the same URDF, and IK."""
import numpy as np

from rrr_arm_hmi import so101 as S

LIMITS = {"shoulder_pan": (-116, 116), "shoulder_lift": (-112, 19), "elbow_flex": (-99, 97),   # as calibrated
          "wrist_flex": (-106, 102), "wrist_roll": (-180, 180)}                                    # 2026-12-30


def test_forward_matches_lerobot():
    """lerobot RobotKinematics (base_link, m) at three poses, minus the turning axis' 38.8 mm."""
    arm = S.Arm(limits=LIMITS, tcp=(0.0, 0.0, 0.0))          # the URDF's gripper_frame_link itself
    for q, base_link in (([0, 0, 0, 0, 0], (391.4, 0.0, 226.5)),
                         ([30, -97.8, 97.2, 45.4, -6.2], (175.5, -78.0, 17.9)),
                         ([0, 0, 0, 90, 0], (224.2, 0.0, 75.1))):
        x, y, z = arm.forward(q)
        assert abs(x + arm.pan_x - base_link[0]) < 0.2 and abs(y - base_link[1]) < 0.2 and abs(z - base_link[2]) < 0.2
    assert abs(arm.pan_x - 38.8) < 0.1


def test_inverse_reaches_and_points_down():
    arm = S.Arm(limits=LIMITS)
    for xyz in ((160, 0, 10), (120, -100, 20), (200, 80, 20), (100, 0, 10)):
        q = arm.inverse(xyz)
        assert q is not None, xyz
        assert np.linalg.norm(np.array(arm.forward(q)) - xyz) < 1.0
        assert arm.tilt_deg(q) < 15, (xyz, arm.tilt_deg(q))
        assert all(LIMITS[n][0] + S.LIMIT_MARGIN - 1e-6 <= v <= LIMITS[n][1] - S.LIMIT_MARGIN + 1e-6
                   for n, v in zip(S.JOINTS, q))                       # kept off the end stops
    assert arm.inverse((600, 0, 0)) is None


def test_tcp_is_between_the_jaws():
    """The working point is 10 mm from the URDF point, across the jaws (not along them)."""
    a, b = S.Arm(limits=LIMITS), S.Arm(limits=LIMITS, tcp=(0.0, 0.0, 0.0))
    for q in ([0, 0, 0, 0, 0], [20, -30, 40, 60, 30]):
        d = np.array(a.forward(q)) - np.array(b.forward(q))
        assert abs(np.linalg.norm(d) - 10.0) < 1e-6
        assert abs(d @ a.pose(q)[:3, 2]) < 1e-6                      # square to the approach axis


def test_calibration_units():
    cal = S.Calibration({"shoulder_pan": {"id": 1, "range_min": 756, "range_max": 3404},
                         "gripper": {"id": 6, "range_min": 1932, "range_max": 3428}})
    assert cal.to_raw("shoulder_pan", cal.to_deg("shoulder_pan", 2500)) == 2500
    assert cal.to_deg("shoulder_pan", S.CENTRE) == 0.0                     # the middle pose, not the range's
    assert abs(cal.grip_pct(cal.grip_raw(30.0)) - 30.0) < 0.1
    assert cal.grip_raw(150) == 3428
