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


def lan_ip() -> str:
    """Address of the interface with the default route (UDP connect sends nothing)."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(("192.0.2.1", 9))
            return s.getsockname()[0]
        except OSError:
            return "127.0.0.1"


class Server:
    def __init__(self, dataset: Dataset, labels: list[str], saving: bool, tablet_url: str):
        self.dataset, self.labels, self.saving = dataset, labels, saving
        self.tablet_url = tablet_url
        self.seq = 0                # drawings received, tells the PC page to refresh
        self.last = None            # {"label", "writer", "id"} of the last drawing
        self.last_images = {}       # "raw" / "mnist" -> PNG bytes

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

    # -- tablet ----------------------------------------------------------
    async def tablet_page(self, request):
        config = json.dumps({"labels": self.labels, "pen": imaging.PEN_WIDTH})
        html = (WEB / "tablet.html").read_text("utf-8").replace("__CONFIG__", config)
        return web.Response(text=html, content_type="text/html")

    async def state(self, request):
        return web.json_response(self._state())

    async def drawing(self, request):
        body = await self._json(request)
        try:
            strokes = imaging.check_strokes(body.get("strokes"))
            label = check_name(body.get("label"), UNLABELED)
            writer = check_name(body.get("writer"), "anon")
        except ValueError as e:
            raise web.HTTPBadRequest(text=str(e))
        raw = imaging.render(strokes)
        mnist = imaging.to_mnist(raw)
        sample_id = None
        if self.saving:
            try:
                sample_id = self.dataset.save(raw, mnist, label, writer)
            except OSError as e:
                raise web.HTTPInternalServerError(text=f"could not save: {e.strerror}")
        self.last = {"label": label, "writer": writer, "id": sample_id}
        self.last_images = {"raw": imaging.png(raw), "mnist": imaging.png(mnist)}
        self.seq += 1
        return web.json_response({"id": sample_id, **self._state()})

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
        return web.json_response({**self._state(), "seq": self.seq, "last": self.last,
                                  "url": self.tablet_url, "folder": str(self.dataset.root)})

    async def set_saving(self, request):
        self._pc_only(request)
        on = (await self._json(request)).get("on")
        if not isinstance(on, bool):
            raise web.HTTPBadRequest(text="'on' must be true or false")
        self.saving = on
        return web.json_response(self._state())

    async def last_png(self, request):
        self._pc_only(request)
        data = self.last_images.get(request.match_info["kind"])
        if data is None:
            raise web.HTTPNotFound()
        return web.Response(body=data, content_type="image/png")

    async def qr_png(self, request):
        self._pc_only(request)
        qr = cv2.QRCodeEncoder_create().encode(self.tablet_url)
        qr = cv2.copyMakeBorder(qr, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
        qr = cv2.resize(qr, None, fx=6, fy=6, interpolation=cv2.INTER_NEAREST)
        return web.Response(body=imaging.png(qr), content_type="image/png")


def main(argv=None):
    ap = argparse.ArgumentParser(description="Draw on a tablet, collect handwriting images on the PC.")
    ap.add_argument("--save", action="store_true",
                    help="start with saving ON (it can be switched any time on the PC page)")
    ap.add_argument("--data-dir", default="~/handwriting_data", help="dataset folder (default: %(default)s)")
    ap.add_argument("--labels", default="0,1,2,3,4,5,6,7,8,9",
                    help="comma-separated classes (default: %(default)s)")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--ip", help="PC address shown to the tablet (default: auto-detect)")
    args = ap.parse_args(argv)
    try:
        labels = [check_name(s.strip(), "") for s in args.labels.split(",") if s.strip()]
    except ValueError as e:
        ap.error(f"--labels: {e}")

    dataset = Dataset(args.data_dir)
    url = f"http://{args.ip or lan_ip()}:{args.port}/"
    server = Server(dataset, labels, args.save, url)
    print(f"Tablet : {url}   (same Wi-Fi as this PC)\n"
          f"PC     : http://localhost:{args.port}/pc\n"
          f"Saving : {'ON' if args.save else 'OFF'} -> {dataset.root}", flush=True)
    web.run_app(server.app(), host="0.0.0.0", port=args.port, print=None, access_log=None)


if __name__ == "__main__":
    main()
