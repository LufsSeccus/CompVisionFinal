"""Device lookup (no camera or ROS graph needed)."""
import numpy as np

from rrr_vision.camera_node import find_device, fit_frame, hide_login


def test_missing_device():
    assert find_device("/dev/video_does_not_exist") is None
    assert find_device("no camera has this name 12345") is None


def test_stream_address_and_login():
    url = "rtsp://admin:secret@192.168.0.20:8554/live"
    assert find_device(url) == url
    assert hide_login(url) == "rtsp://192.168.0.20:8554/live"


def test_fit_frame_keeps_proportions():
    # 4:3 phone picture with a square in the middle: still square after crop and scale
    img = np.zeros((1440, 1920, 3), np.uint8)
    img[620:820, 860:1060] = 255
    out = fit_frame(img, 1280, 720)
    ys, xs = np.nonzero(out[..., 0] > 127)
    assert out.shape == (720, 1280, 3) and abs(np.ptp(xs) - np.ptp(ys)) <= 1
