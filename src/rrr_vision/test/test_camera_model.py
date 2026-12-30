"""Camera model: rays, planes, placing the camera from a board, markers."""
import cv2
import numpy as np

from rrr_vision.camera_model import (CameraModel, board_points, board_to_world, calibrate_lens,
                                     find_board, pose_from_board)
from rrr_vision.markers import centre, find_markers

K = np.array([[1000.0, 0, 640], [0, 1000.0, 360], [0, 0, 1]])
DIST = np.array([0.08, -0.15, 0.0, 0.0])


def camera(height=350.0, tilt_deg=8.0, at=(120.0, 10.0)):
    """Camera above the table looking down, tilted a little, image x roughly along -y."""
    t = np.radians(tilt_deg)
    down = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1]], float)        # world -> camera, straight down
    tilt = cv2.Rodrigues(np.array([t, 0, 0]))[0]
    R = tilt @ down
    c = np.array([*at, height])
    return CameraModel(K, DIST, (1280, 720), cv2.Rodrigues(R)[0].ravel(), -R @ c)


def test_ray_and_plane_round_trip():
    cam = camera()
    pts = np.array([[100, -50, 20], [180, 40, 20], [90, 60, 120], [150, 0, 0]], float)
    uv = cam.to_px(pts)
    for p, q in zip(pts, uv):
        assert np.allclose(cam.to_plane([q], p[2])[0], p[:2], atol=1e-6)
    assert np.allclose(cam.centre, [120, 10, 350])
    # half-size frames give the same answer
    assert np.allclose(cam.to_plane(uv / 2, 20.0, (640, 360))[:2], pts[:2, :2], atol=1e-6)


def test_parallax_is_what_the_table_map_misses():
    """A point 100 mm higher, read on the label plane, is off by about d * dh / H."""
    cam = camera(tilt_deg=0.0, at=(120.0, 0.0))
    uv = cam.to_px([[220.0, 0.0, 120.0]])
    off = np.linalg.norm(cam.to_plane(uv, 20.0)[0] - [220.0, 0.0])
    assert abs(off - 100 * 100 / (350 - 120)) < 1.0


def _board_views(cam, size=(9, 6), sq=25.0, n=14, seed=1):
    rng = np.random.default_rng(seed)
    b = board_points(*size, sq)
    views = []
    while len(views) < n:
        rv = rng.normal(0, 0.35, 3)
        tv = np.array([rng.uniform(-150, 30), rng.uniform(-100, 0), rng.uniform(300, 500)])
        p, _ = cv2.projectPoints(b, rv, tv, cam.K, cam.dist)
        p = p.reshape(-1, 2)
        if (p > 5).all() and (p[:, 0] < 1275).all() and (p[:, 1] < 715).all():
            views.append(p + rng.normal(0, 0.1, p.shape))
    return views


def test_lens_and_board_place_the_camera():
    cam = camera()
    r = calibrate_lens(_board_views(cam), (9, 6), 25.0, (1280, 720))
    assert r["rms_px"] < 0.3
    assert np.allclose(r["K"][:2, :2], K[:2, :2], rtol=0.02)
    # board on the table: first corner at (90, 40), x axis straight ahead, rows going right
    for mirror in (False, True):
        b = board_points(9, 6, 25.0)
        if mirror:
            b[:, 1] *= -1
        T = board_to_world((90.0, 40.0), 0.0)
        w = (T[:3, :3] @ b.T).T + T[:3, 3]
        uv = cam.to_px(w)
        rv, tv, rms = pose_from_board(r["K"], r["dist"], uv, (9, 6), 25.0, (90.0, 40.0), 0.0, mirror=mirror)
        placed = CameraModel(r["K"], r["dist"], (1280, 720), rv, tv)
        assert rms < 0.3
        assert np.linalg.norm(placed.centre - cam.centre) < 5.0
        assert np.linalg.norm(placed.to_plane(cam.to_px([[150, -60, 20]]), 20)[0] - [150, -60]) < 1.0


def test_find_board_and_save_load(tmp_path):
    img = np.full((720, 1280), 255, np.uint8)
    for r in range(7):
        for c in range(10):
            if (r + c) % 2 == 0:
                img[200 + r * 40:240 + r * 40, 300 + c * 40:340 + c * 40] = 0
    size, corners = find_board(img)
    assert size == (9, 6) and corners is not None and len(corners) == 54
    cam = camera()
    cam.info["pose_from"] = "test"
    p = cam.save(tmp_path / "c.yaml")
    back = CameraModel.load(p)
    assert np.allclose(back.K, cam.K) and np.allclose(back.centre, cam.centre) and back.info["pose_from"] == "test"


def test_marker_centre_and_detection():
    sq = np.array([[0, 0], [10, 0], [10, 10], [0, 10]], float)
    assert np.allclose(centre(sq), [5, 5])
    persp = np.array([[0, 0], [12, 0], [10, 8], [2, 8]], float)        # trapezoid: diagonals cross off the mean
    c = centre(persp)
    assert abs(c[1] - 8 * 12 / 20) < 1e-9 and abs(c[0] - 6) < 1e-9
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    m = cv2.aruco.drawMarker(d, 7, 120) if hasattr(cv2.aruco, "drawMarker") else cv2.aruco.generateImageMarker(d, 7, 120)
    img = np.full((480, 640), 255, np.uint8)
    img[200:320, 300:420] = m
    name, found = find_markers(img)
    assert name == "DICT_4X4_50" and found[0]["id"] == 7
    assert abs(found[0]["u"] - 359.5) < 1.5 and abs(found[0]["v"] - 259.5) < 1.5


def test_charuco_paper_places_the_camera():
    from rrr_vision.camera_model import CharucoLayout, pose_from_charuco
    cam = camera()
    lay = CharucoLayout()
    T = board_to_world((46.0, -65.0), 90.0)
    ms = []
    for i, c in lay.marker_corners().items():
        if i == 11:
            continue                                   # hidden under something
        w = (T[:3, :3] @ c.T).T + T[:3, 3]
        ms.append({"id": i, "corners": cam.to_px(w)})
    rv, tv, rms, n = pose_from_charuco(cam.K, cam.dist, ms, lay, (46.0, -65.0), 90.0)
    placed = CameraModel(cam.K, cam.dist, (1280, 720), rv, tv)
    assert n == 16 and rms < 0.1
    assert np.linalg.norm(placed.centre - cam.centre) < 0.5
    # marker 0 sits right of the corner along the top edge, which points to the arm's left
    c0 = (T[:3, :3] @ lay.marker_corners()[0].mean(0)) + T[:3, 3]
    assert np.allclose(c0[:2], [46 + 18.5, -65 + 55.5])



def test_grid_paper_places_the_camera():
    """The 5 x 7 marker grid, marker 0 in the far row: the near corner marker is 34."""
    from rrr_vision.camera_model import GridLayout, pose_from_charuco
    cam, lay = camera(), GridLayout()
    T = board_to_world((46.0, -65.0), 90.0)
    world = lambda c: (T[:3, :3] @ c.T).T + T[:3, 3]
    ms = [{"id": i, "corners": cam.to_px(world(c))} for i, c in lay.marker_corners().items() if i < 30]  # gripper on row 6
    rv, tv, rms, n = pose_from_charuco(cam.K, cam.dist, ms, lay, (46.0, -65.0), 90.0)
    assert n == 30 and rms < 0.1
    assert np.linalg.norm(CameraModel(cam.K, cam.dist, (1280, 720), rv, tv).centre - cam.centre) < 0.5
    corners = lay.marker_corners()
    assert np.allclose(world(corners[34]).mean(0)[:2], [46 + 17.5, -65 + 17.5])       # at the measured corner
    assert np.allclose(world(corners[0]).mean(0)[:2], [46 + 6 * 39 + 17.5, -65 + 4 * 39 + 17.5])



def test_focal_length_from_the_measured_height():
    """No checkerboard: the paper and the camera height give the focal length back."""
    from rrr_vision.camera_model import GridLayout, focal_from_height, pose_from_charuco
    c = camera()
    true = CameraModel(np.array([[1000.0, 0, 640], [0, 1000.0, 360], [0, 0, 1]]), np.zeros(5), (1280, 720),
                       c.rvec, c.tvec)                 # like the iPhone: centre in the middle, no distortion
    lay, T = GridLayout(), board_to_world((60.0, -55.5), 90.0)
    ms = [{"id": i, "corners": true.to_px((T[:3, :3] @ c.T).T + T[:3, 3])} for i, c in lay.marker_corners().items()]
    K, dist, rv, tv, rms, n = focal_from_height(ms, lay, (60.0, -55.5), 90.0, (1280, 720), true.centre[2])
    assert abs(K[0, 0] - 1000.0) < 1.0 and rms < 0.1 and n == 35
    assert np.linalg.norm(CameraModel(K, dist, (1280, 720), rv, tv).centre - true.centre) < 0.5


def _bolt(img, u, v, r, bright=235):
    cv2.circle(img, (int(round(u)), int(round(v))), r, bright, -1, cv2.LINE_AA)
    cv2.line(img, (int(u) - r // 2, int(v)), (int(u) + r // 2, int(v)), 90, 1)     # the Phillips cross
    cv2.line(img, (int(u), int(v) - r // 2), (int(u), int(v) + r // 2), 90, 1)


def test_bolt_pair_found_near_the_prediction():
    from rrr_vision.bolts import find_pair
    rng = np.random.default_rng(3)
    img = np.clip(rng.normal(60, 6, (360, 480)), 0, 255).astype(np.uint8)    # dark gripper
    a, b = np.array([200.0, 150.0]), np.array([228.0, 179.0])                # true heads, ~40 px apart
    for p in (a, b):
        _bolt(img, *p, 6)
    for p in ((246.0, 132.0), (274.0, 161.0)):                              # the pair nearer the tips
        _bolt(img, *p, 6)
    _bolt(img, 190.0, 200.0, 6)                                              # a lone screw
    shift = np.array([5.0, -4.0])                                            # FK is a few px off
    f = find_pair(img, a + shift, b + shift, head_px=12, search_px=14)
    assert f is not None
    assert np.hypot(*(np.array(f["a"]) - a)) < 0.7 and np.hypot(*(np.array(f["b"]) - b)) < 0.7
    assert np.hypot(*(np.array(f["mid"]) - (a + b) / 2)) < 0.5
    # turned the other way round in the prediction: same heads, same order as asked
    g = find_pair(img, b + shift, a + shift, head_px=12, search_px=14)
    assert np.hypot(*(np.array(g["a"]) - b)) < 0.7


def test_bolt_pair_not_invented():
    from rrr_vision.bolts import find_pair
    img = np.full((200, 200), 60, np.uint8)
    _bolt(img, 100.0, 100.0, 6)                                              # only one head
    assert find_pair(img, (80, 100), (120, 100), head_px=12, search_px=14) is None


def test_x_marks_on_paper_found_and_glare_ignored():
    from rrr_vision.bolts import find_marked_pair, x_marks
    rng = np.random.default_rng(5)
    img = np.clip(rng.normal(0, 4, (360, 480, 3)) + (60, 120, 180), 0, 255).astype(np.uint8)   # wood
    for (cx, cy), turn in (((200, 180), 40), ((283, 200), 60)):                                # touching squares
        cv2.rectangle(img, (cx - 42, cy - 42), (cx + 42, cy + 42), (235, 235, 235), -1)          # paper
        for a in (turn, turn + 90):                                                              # blue X
            dx, dy = 18 * np.cos(np.radians(a)), 18 * np.sin(np.radians(a))
            cv2.line(img, (int(cx - dx), int(cy - dy)), (int(cx + dx), int(cy + dy)), (150, 90, 40), 3, cv2.LINE_AA)
    cv2.ellipse(img, (390, 300), (50, 35), 20, 0, 360, (245, 245, 245), -1)                      # glare
    cv2.ellipse(img, (390, 300), (30, 12), 20, 0, 360, (60, 120, 180), -1)                       # wood in it
    marks = sorted(x_marks(img, 18.0))
    assert len(marks) == 2
    assert np.hypot(marks[0][0] - 200, marks[0][1] - 180) < 1.5 and np.hypot(marks[1][0] - 283, marks[1][1] - 200) < 1.5
    f = find_marked_pair(img, (210, 170), (290, 190), search_px=60, along_px=90)
    assert f is not None and np.hypot(f["mid"][0] - 241.5, f["mid"][1] - 190) < 1.5
