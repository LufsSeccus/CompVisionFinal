"""Device lookup (no camera or ROS graph needed)."""
from rrr_vision.camera_node import find_device


def test_missing_device():
    assert find_device("/dev/video_does_not_exist") is None
    assert find_device("no camera has this name 12345") is None
