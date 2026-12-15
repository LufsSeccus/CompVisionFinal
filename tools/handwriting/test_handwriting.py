"""Rendering, saving and the HTTP API."""
import asyncio

import cv2
import numpy as np
import pytest
from aiohttp.test_utils import TestClient, TestServer

import imaging
from dataset import Dataset, check_name
from server import Server

ONE = [[[0.1, 0.1], [0.1, 0.4]]]        # small vertical bar in the top-left corner


def run(tmp_path, scenario, saving=True):
    async def go():
        server = Server(Dataset(tmp_path), ["0", "1"], saving, "http://pc:8080/")
        async with TestClient(TestServer(server.app())) as client:
            await scenario(client)
    asyncio.run(go())


def pngs(root):
    return sorted(str(p.relative_to(root).parent) for p in root.rglob("*.png"))


def test_mnist_is_centred_and_scaled():
    img = imaging.to_mnist(imaging.render(ONE))
    ys, xs = np.nonzero(img)
    assert img.shape == (28, 28) and ys.max() - ys.min() + 1 == 20
    assert abs(xs.mean() - 13.5) <= 1 and abs(ys.mean() - 13.5) <= 1


def test_pen_width():
    thin, thick = (imaging.render(ONE, pen=p) for p in imaging.PEN_RANGE)
    assert np.count_nonzero(thick) > 3 * np.count_nonzero(thin)
    assert imaging.check_pen(None) == imaging.PEN_WIDTH
    for bad in (0.5, 0, "0.1", True, float("nan")):
        with pytest.raises(ValueError):
            imaging.check_pen(bad)


def test_tap_leaves_ink():
    assert imaging.render([[[0.5, 0.5]]]).any()


@pytest.mark.parametrize("bad", [None, [], [[]], [[[0.1]]], [[[2, 0]]], [[[float("nan"), 0]]], [[["a", 0]]]])
def test_bad_strokes(bad):
    with pytest.raises(ValueError):
        imaging.check_strokes(bad)


@pytest.mark.parametrize("bad", ["..", "a/b", "a.b", "x" * 33, 5])
def test_bad_names(bad):
    with pytest.raises(ValueError):
        check_name(bad, "d")


def test_save_undo_and_reload(tmp_path):
    async def scenario(c):
        r = await (await c.post("/api/drawing", json={"strokes": ONE, "label": "1", "writer": "an"})).json()
        assert r["id"].endswith("_an") and r["counts"] == {"1": 1}
        assert pngs(tmp_path) == ["mnist/1", "raw/1"]
        assert Dataset(tmp_path).counts == {"1": 1}
        img = cv2.imread(str(next(tmp_path.glob("mnist/1/*.png"))), cv2.IMREAD_UNCHANGED)
        assert img.shape == (28, 28) and img.max() > 200
        assert (await c.post("/api/undo", json={"id": r["id"]})).status == 200
        assert (await c.post("/api/undo", json={"id": r["id"]})).status == 404
        assert pngs(tmp_path) == []
    run(tmp_path, scenario)


def test_saving_toggle(tmp_path):
    async def scenario(c):
        r = await (await c.post("/api/drawing", json={"strokes": ONE})).json()
        assert r["id"] is None and pngs(tmp_path) == []
        assert (await c.get("/pc/last/mnist.png")).status == 200
        assert (await c.post("/pc/saving", json={"on": True})).status == 200
        await c.post("/api/drawing", json={"strokes": ONE})
        assert pngs(tmp_path) == ["mnist/unlabeled", "raw/unlabeled"]
    run(tmp_path, scenario, saving=False)


def test_rejects(tmp_path):
    async def scenario(c):
        assert (await c.post("/api/drawing", json={"strokes": ONE, "label": "../x"})).status == 400
        assert (await c.post("/api/drawing", json=[])).status == 400
        assert (await c.post("/pc/saving", data='{"on": false}')).status == 415
        assert (await c.get("/pc/state", headers={"Host": "evil.example"})).status == 403
        assert pngs(tmp_path) == []
    run(tmp_path, scenario)


def test_save_from_pc_with_label_and_folder(tmp_path):
    a, b = tmp_path / "a", tmp_path / "b"

    async def scenario(c):
        assert (await c.post("/pc/save", json={"seq": 0})).status == 409     # nothing drawn
        await c.post("/api/drawing", json={"strokes": ONE, "label": "1"})
        assert (await c.post("/pc/save", json={"seq": 0})).status == 409     # stale page
        assert (await c.post("/pc/save", json={"seq": 1, "label": "../x"})).status == 400
        assert pngs(tmp_path) == []
        for _ in range(2):                                                   # no duplicates
            assert (await c.post("/pc/save", json={"seq": 1, "label": "1"})).status == 200
            assert pngs(a) == ["mnist/1", "raw/1"]
        r = await (await c.post("/pc/save", json={"seq": 1, "label": "0"})).json()   # relabel
        assert pngs(a) == ["mnist/0", "raw/0"] and r["counts"]["0"] == 1

        assert (await c.post("/pc/folder", json={"path": "relative"})).status == 400
        assert (await c.post("/pc/folder", json={"path": "/proc/nope"})).status == 400
        assert (await c.post("/pc/folder", json={"path": str(b)})).status == 200
        await c.post("/pc/save", json={"seq": 1, "label": "0"})
        assert pngs(b) == ["mnist/0", "raw/0"] and len(pngs(a)) == 2
    run(a, scenario, saving=False)


def test_tablet_save_button(tmp_path):
    async def scenario(c):
        r = await (await c.post("/api/drawing", json={"strokes": ONE, "label": "A", "save": True})).json()
        assert r["id"] and pngs(tmp_path) == ["mnist/A", "raw/A"]
        assert (await c.post("/api/drawing", json={"strokes": ONE, "save": "yes"})).status == 400
    run(tmp_path, scenario, saving=False)


def test_prediction_is_returned(tmp_path):
    class Fake:
        def read(self, img):
            assert img.shape == (28, 28)
            return {"label": "1", "confidence": 0.9, "turn": 0, "top": [["1", 0.9]]}

    async def go():
        server = Server(Dataset(tmp_path), ["1"], False, "http://pc:8080/", Fake())
        async with TestClient(TestServer(server.app())) as c:
            r = await (await c.post("/api/drawing", json={"strokes": ONE, "label": "1"})).json()
            assert r["prediction"]["label"] == "1"
            assert (await (await c.get("/pc/state")).json())["last"]["prediction"]["confidence"] == 0.9
    asyncio.run(go())
