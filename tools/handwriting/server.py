"""Web server: the tablet draws, the PC previews and saves training images.

    python3 tools/handwriting/server.py --save

Tablet: http://<pc-ip>:8080/     PC: http://localhost:8080/pc

The tablet page is open to everyone on the network. The PC page, which switches
saving on and off, only answers to the PC itself.
"""
from __future__ import annotations

import argparse
import ipaddress
import json
import socket
from pathlib import Path

import cv2
from aiohttp import web

import imaging
from dataset import UNLABELED, Dataset, check_name

WEB = Path(__file__).parent / "web"
REPO = Path(__file__).resolve().parents[2]
DEFAULT_MODEL = REPO / "training" / "runs" / "v1-rot" / "model.onnx"


def load_recognizer(path: str):
    """The trained CNN (ONNX, run by OpenCV), or None to run without it."""
    if not path:
        return None
    if not Path(path).exists():
        print(f"CNN    : off ({path} not found; train it or pass --model)", flush=True)
        return None
    import sys
    sys.path.insert(0, str(REPO / "training"))
    from recognizer import Recognizer
    return Recognizer(path)


def lan_ip() -> str:
    """Address of the interface with the default route (UDP connect sends nothing)."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(("192.0.2.1", 9))
            return s.getsockname()[0]
        except OSError:
            return "127.0.0.1"


class Server:
    def __init__(self, dataset: Dataset, labels: list[str], saving: bool, tablet_url: str,
                 recognizer=None):
        self.dataset, self.labels, self.saving = dataset, labels, saving
        self.tablet_url = tablet_url
        self.recognizer = recognizer
        self.seq = 0                # drawings received, tells the PC page to refresh
        self.last = None            # {"label", "writer", "id"} of the last drawing
        self.last_images = {}       # "raw" / "mnist" -> image array

    def app(self) -> web.Application:
        app = web.Application(client_max_size=2 * 1024 ** 2)
        app.add_routes([
            web.get("/", self.tablet_page),
            web.get("/api/state", self.state),
            web.post("/api/drawing", self.drawing),
            web.post("/api/undo", self.undo),
            web.get("/pc", self.pc_page),
            web.get("/pc/state", self.pc_state),
            web.post("/pc/saving", self.set_saving),
            web.post("/pc/save", self.save_last),
            web.post("/pc/folder", self.set_folder),
            web.get("/pc/last/{kind}.png", self.last_png),
            web.get("/pc/qr.png", self.qr_png),
        ])
        return app

    # -- helpers ---------------------------------------------------------
    @staticmethod
    def _pc_only(request):
        # The Host check stops a website in the PC's browser from reaching this
        # page through a DNS name that points at 127.0.0.1.
        try:
            local = ipaddress.ip_address(request.remote).is_loopback
        except ValueError:
            local = False
        if not local or request.url.host not in ("localhost", "127.0.0.1", "::1"):
            raise web.HTTPForbidden(text="Open this page on the PC: http://localhost:<port>/pc")

    @staticmethod
    async def _json(request) -> dict:
        # Requiring JSON also blocks cross-site form posts.
        if request.content_type != "application/json":
            raise web.HTTPUnsupportedMediaType(text="expected application/json")
        try:
            body = await request.json()
        except ValueError:
            raise web.HTTPBadRequest(text="bad JSON")
        if not isinstance(body, dict):
            raise web.HTTPBadRequest(text="expected a JSON object")
        return body

    def _state(self) -> dict:
        return {"saving": self.saving, "counts": self.dataset.counts}

    def _save(self, raw, mnist, label: str, writer: str) -> str:
        try:
            return self.dataset.save(raw, mnist, label, writer)
        except OSError as e:
            raise web.HTTPInternalServerError(text=f"could not save: {e.strerror}")

    # -- tablet ----------------------------------------------------------
    async def tablet_page(self, request):
        config = json.dumps({"labels": self.labels, "pen": imaging.PEN_WIDTH,
                             "penRange": imaging.PEN_RANGE})
        html = (WEB / "tablet.html").read_text("utf-8").replace("__CONFIG__", config)
        return web.Response(text=html, content_type="text/html")

    async def state(self, request):
        return web.json_response(self._state())

    async def drawing(self, request):
        body = await self._json(request)
        try:
            strokes = imaging.check_strokes(body.get("strokes"))
            pen = imaging.check_pen(body.get("pen"))
            label = check_name(body.get("label"), UNLABELED)
            writer = check_name(body.get("writer"), "anon")
            save = body.get("save", False)
            if not isinstance(save, bool):
                raise ValueError("'save' must be true or false")
        except ValueError as e:
            raise web.HTTPBadRequest(text=str(e))
        raw = imaging.render(strokes, pen=pen)
        mnist = imaging.to_mnist(raw)
        sample_id = None
        if self.saving or save:      # the tablet's Save button saves even without auto-save
            sample_id = self._save(raw, mnist, label, writer)
        prediction = self.recognizer.read(mnist) if self.recognizer else None
        self.last = {"label": label, "writer": writer, "id": sample_id, "prediction": prediction}
        self.last_images = {"raw": raw, "mnist": mnist}
        self.seq += 1
        return web.json_response({"id": sample_id, "prediction": prediction, **self._state()})

    async def undo(self, request):
        sample_id = (await self._json(request)).get("id")
        if not isinstance(sample_id, str) or not self.dataset.undo(sample_id):
            raise web.HTTPNotFound(text="nothing to undo")
        if self.last and self.last["id"] == sample_id:
            self.last["id"] = None
        return web.json_response(self._state())

    # -- PC --------------------------------------------------------------
    async def pc_page(self, request):
        self._pc_only(request)
        return web.FileResponse(WEB / "pc.html")

    async def pc_state(self, request):
        self._pc_only(request)
        return web.json_response({**self._state(), "seq": self.seq, "last": self.last, "labels": self.labels,
                                  "url": self.tablet_url, "folder": str(self.dataset.root)})

    async def set_saving(self, request):
        self._pc_only(request)
        on = (await self._json(request)).get("on")
        if not isinstance(on, bool):
            raise web.HTTPBadRequest(text="'on' must be true or false")
        self.saving = on
        return web.json_response(self._state())

    async def save_last(self, request):
        """Save the last drawing under the chosen label; moves it if already saved."""
        self._pc_only(request)
        body = await self._json(request)
        if self.last is None or body.get("seq") != self.seq:
            raise web.HTTPConflict(text="a new drawing arrived, check it and save again"
                                   if self.last else "nothing to save yet")
        try:
            label = check_name(body.get("label"), self.last["label"])
        except ValueError as e:
            raise web.HTTPBadRequest(text=str(e))
        old_id = self.last["id"]
        if old_id is None or label != self.last["label"]:
            new_id = self._save(self.last_images["raw"], self.last_images["mnist"],
                                label, self.last["writer"])
            if old_id is not None:
                self.dataset.undo(old_id)
            self.last.update(id=new_id, label=label)
        return web.json_response(self._state())

    async def set_folder(self, request):
        self._pc_only(request)
        path = (await self._json(request)).get("path")
        try:
            if not isinstance(path, str) or not path.strip():
                raise ValueError("enter a folder")
            folder = Path(path.strip()).expanduser()
            if not folder.is_absolute():
                raise ValueError("enter a full path, starting with / or ~")
            folder.mkdir(parents=True, exist_ok=True)
            dataset = Dataset(folder)
        except (ValueError, RuntimeError) as e:     # RuntimeError: unknown ~user
            raise web.HTTPBadRequest(text=str(e))
        except OSError as e:
            raise web.HTTPBadRequest(text=f"cannot use this folder: {e.strerror}")
        if dataset.root != self.dataset.root:
            self.dataset = dataset
            if self.last:
                self.last["id"] = None      # not saved in the new folder
        return web.json_response(self._state())

    async def last_png(self, request):
        self._pc_only(request)
        img = self.last_images.get(request.match_info["kind"])
        if img is None:
            raise web.HTTPNotFound()
        return web.Response(body=imaging.png(img), content_type="image/png")

    async def qr_png(self, request):
        self._pc_only(request)
        qr = cv2.QRCodeEncoder_create().encode(self.tablet_url)
        qr = cv2.copyMakeBorder(qr, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
        qr = cv2.resize(qr, None, fx=6, fy=6, interpolation=cv2.INTER_NEAREST)
        return web.Response(body=imaging.png(qr), content_type="image/png")


def main(argv=None):
    ap = argparse.ArgumentParser(description="Draw on a tablet, collect handwriting images on the PC.")
    ap.add_argument("--save", action="store_true",
                    help="start with auto-save ON; when OFF, press Space on the PC page to save")
    ap.add_argument("--data-dir", default="~/handwriting_data", help="dataset folder (default: %(default)s)")
    ap.add_argument("--labels", default="0,1,2,3,4,5,6,7,8,9",
                    help="comma-separated classes (default: %(default)s)")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--ip", help="PC address shown to the tablet (default: auto-detect)")
    ap.add_argument("--model", default=str(DEFAULT_MODEL),
                    help="trained CNN (.onnx) that reads each drawing; '' = off (default: %(default)s)")
    args = ap.parse_args(argv)
    try:
        labels = [check_name(s.strip(), "") for s in args.labels.split(",") if s.strip()]
    except ValueError as e:
        ap.error(f"--labels: {e}")

    dataset = Dataset(args.data_dir)
    url = f"http://{args.ip or lan_ip()}:{args.port}/"
    server = Server(dataset, labels, args.save, url, load_recognizer(args.model))
    print(f"Tablet : {url}   (same Wi-Fi as this PC)\n"
          f"PC     : http://localhost:{args.port}/pc\n"
          f"Saving : {'automatic' if args.save else 'press Space on the PC page'} -> {dataset.root}", flush=True)
    if server.recognizer:
        print(f"CNN    : {args.model}", flush=True)
    web.run_app(server.app(), host="0.0.0.0", port=args.port, print=None, access_log=None)


if __name__ == "__main__":
    main()
