"""Arm check: errors and the kinematic fit on a made-up camera and a made-up arm error."""
import cv2
import numpy as np

from rrr_arm_hmi import arm_check as A
from rrr_arm_hmi import config as C
from rrr_vision.camera_model import CameraModel


def camera():
    R = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1]], float)
    c = np.array([120.0, 0.0, 350.0])
    K = np.array([[1000.0, 0, 640], [0, 1000.0, 360], [0, 0, 1]])
    return CameraModel(K, np.zeros(4), (1280, 720), cv2.Rodrigues(R)[0].ravel(), -R @ c)


def samples(cam, true_arm, noise=0.0, seed=0):
    rng = np.random.default_rng(seed)
    out = []
    for q in A.poses():
        uv = cam.to_px([A.ref_fk(q, true_arm)])[0] + rng.normal(0, noise, 2)
        out.append(A.Sample(q, tuple(uv), (1280, 720)))
    return out


def test_poses_are_safe_and_spread():
    ps = A.poses()
    assert len(ps) >= 16
    for q in ps:
        assert all(lo <= v <= hi for v, (lo, hi) in zip(q, C.JOINT_LIMITS))
        assert A.forearm_tilt(q) <= A.TILT_MAX
    z = [A.ref_fk(q)[2] for q in ps]
    assert max(z) - min(z) > 60


def test_perfect_arm_has_no_error():
    cam = camera()
    e = A.errors(samples(cam, A.Arm()), cam)
    assert A.summary(e)["rms"] < 1e-6


def test_fit_finds_a_joint_offset():
    cam = camera()
    true = A.Arm(dj=(0.0, 3.0, -2.0), a2=C.LINK_A2 + 2.0)
    s = samples(cam, true, noise=0.3)
    fit = A.fit_arm(s, cam)
    assert fit.before["rms"] > 2.5
    assert fit.after["rms"] < 0.8
    got = {n: v for n, v, _, _ in fit.change}
    assert abs(got["J2 offset"] - 3.0) < 1.0 and abs(got["J3 offset"] + 2.0) < 1.0


def test_camera_from_arm_agrees_with_the_arm():
    cam = camera()
    s = samples(cam, A.Arm(dj=(2.0, 0.0, 0.0)))        # J1 off by 2 deg: looks like a turned camera
    placed, rms = A.camera_from_arm(s, cam)
    assert rms < 0.5
    assert A.summary(A.errors(s, placed))["rms"] < 0.5


def test_bolts_drawn_where_the_real_arm_is_are_found_and_show_its_error():
    """The camera sees the bolt heads of an arm with J2 3° off; the search starts from FK's
    prediction (as the dialog does) and the error comes out as if read from a marker."""
    from rrr_vision.bolts import find_pair
    cam, true_arm = camera(), A.Arm(dj=(0.0, 3.0, 0.0))
    rng = np.random.default_rng(1)
    got = []
    for q in A.poses():
        img = np.clip(rng.normal(70, 5, (720, 1280)), 0, 255).astype(np.uint8)
        for u, v in cam.to_px(A.bolts_fk(q, true_arm)):
            cv2.circle(img, (int(round(u)), int(round(v))), 7, 230, -1, cv2.LINE_AA)
        a, b = cam.to_px(A.bolts_fk(q))                          # where FK says
        gap = float(np.hypot(*(b - a)))
        f = find_pair(img, a, b, gap * C.BOLT_HEAD / C.BOLT_GAP, gap * 15.0 / C.BOLT_GAP)
        assert f is not None, q
        got.append(A.Sample(q, f["mid"], (1280, 720)))
    seen = A.summary(A.errors(got, cam))
    truth = A.summary(A.errors(samples(cam, true_arm), cam))
    assert abs(seen["rms"] - truth["rms"]) < 0.3
    assert truth["rms"] > 2.0


def test_arm_up_pose_is_allowed_and_high():
    from rrr_arm_hmi import kinematics as K
    assert all(lo <= v <= hi for v, (lo, hi) in zip(C.UP_POSE, C.JOINT_LIMITS))
    assert K.forward(K.Joints(*C.UP_POSE))[2] > 200          # jaw tips well above any block
