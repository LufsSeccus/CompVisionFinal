import numpy as np
import pytest

from rrr_vision.table_map import TableMap, errors, fit


def _true_h():
    # a tilted camera: rotation, scale ~0.6 mm/px, some perspective
    return np.array([[0.02, 0.6, -150.0], [0.6, -0.03, -80.0], [1e-5, 2e-5, 1.0]])


def _pairs(n=8, noise=0.0, seed=0):
    rng = np.random.default_rng(seed)
    px = rng.uniform([40, 30], [440, 240], (n, 2))
    h = np.c_[px, np.ones(n)] @ _true_h().T
    mm = h[:, :2] / h[:, 2:] + rng.normal(0, noise, (n, 2))
    return px, mm


def test_exact_fit_recovers_mapping():
    px, mm = _pairs()
    tm = TableMap.from_points([{"u": u, "v": v, "x": x, "y": y, "z": 20.0}
                               for (u, v), (x, y) in zip(px, mm)], (480, 270))
    assert np.allclose(tm.to_mm(px), mm, atol=1e-6)
    assert np.allclose(tm.to_px(mm), px, atol=1e-4)
    assert errors(px, mm)["rms"] < 1e-4


def test_noise_shows_in_leave_one_out():
    px, mm = _pairs(9, noise=1.0)
    e = errors(px, mm)
    assert 0.2 < e["rms"] < 2.0 and e["loo_rms"] > e["rms"]


def test_rescaled_frames_and_roundtrip(tmp_path):
    px, mm = _pairs()
    tm = TableMap.from_points([{"u": u, "v": v, "x": x, "y": y, "z": 21.0}
                               for (u, v), (x, y) in zip(px, mm)], (480, 270))
    assert np.allclose(tm.to_mm(px * (1280 / 480), (1280, 720)), mm, atol=1e-6)
    back = TableMap.load(tm.save(tmp_path / "c.yaml"))
    assert back.image_size == (480, 270) and back.label_z_mm == 21.0
    assert np.allclose(back.to_mm(px), mm, atol=1e-3)


def test_needs_four_points():
    px, mm = _pairs(3)
    with pytest.raises(ValueError):
        fit(px, mm)


def test_affine_preferred_for_overhead_camera():
    from rrr_vision.table_map import best
    rng = np.random.default_rng(3)
    px = rng.uniform([40, 30], [440, 240], (6, 2))
    A = np.array([[0.0, 0.6, -60.0], [0.6, 0.0, -150.0]])       # straight down: no perspective
    mm = np.c_[px, np.ones(6)] @ A.T + rng.normal(0, 1.5, (6, 2))
    b = best(px, mm)
    assert b["model"] == "affine" and b["loo_rms"] < 5.0
    assert errors(px, mm, "affine")["loo_rms"] <= errors(px, mm, "homography")["loo_rms"]


def test_affine_from_three_points():
    px = np.array([[0.0, 0.0], [100.0, 0.0], [0.0, 100.0]])
    mm = px * 0.5 + [10.0, 20.0]
    assert np.allclose(fit(px, mm, "affine")[2], [0, 0, 1])
    assert np.allclose(errors(px, mm, "affine")["each"], 0, atol=1e-9)
